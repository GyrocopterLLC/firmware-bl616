#define _GNU_SOURCE
#include <string.h>      // for strcasestr
#include <stdarg.h>
#include <stdio.h>

#include "utils.h"
#include "cores.h"
#include "overlay.h"
#include "fast_rom_loader.h"

bool srm_ok;
std::string srm_fname;
USB_NOCACHE_RAM_SECTION FIL f_srm;

int loadsnesbsram(const char* fname, unsigned int expected_filesize);

// Fast ROM verification: after every packet, ask the FPGA (command 0x22) what it received
// and compare it with what was sent. Costs ~1-2 ms per packet. Set to 0 to disable.
#ifndef FASTROM_VERIFY
#define FASTROM_VERIFY 1
#endif

#if FASTROM_VERIFY
// Retries: a packet that fails verification is sent again after rewinding the FPGA's ROM load
// address (command 0x23) by the bytes it delivered. A 0x22 query is tried FV_QUERY_TRIES times.
#ifndef FASTROM_MAX_RETRIES
#define FASTROM_MAX_RETRIES 3
#endif
#define FV_QUERY_TRIES 3

// Report rows: the OSD is cleared when loading starts and the report starts at FV_ROW
// (the bottom rows are covered by the logo; the progress line stays on row 27).
#define FV_ROW      6
#define FV_LOG_PATH "sd:fastrom_verify.log"     // a line per load that failed or needed retries

// Reasons a load fails verification (bit mask, also written to the log)
#define FV_BAD_PACKET   0x01    // a packet was still bad (or unverifiable) after all retries
#define FV_BYTES        0x02    // total rom_do bytes != bytes the FPGA reported per attempt
#define FV_CRC          0x04    // CRC of all rom_do bytes != CRC of everything sent (only without retries)
#define FV_FRAMES       0x08    // 0x20 frames the FPGA saw != attempts sent
#define FV_REWINDS      0x10    // 0x23 rewinds the FPGA saw != rewinds sent (load address is off!)
#define FV_END_TIMEOUT  0x20    // the final 0x22 query got no reply

static const char *fv_fname;
static uint32_t fv_load_bytes, fv_load_crc;    // what the FPGA should have put on rom_do
static uint32_t fv_packets, fv_attempts, fv_rewinds, fv_gave_up;
static uint32_t fv_bad_attempts, fv_unknown_attempts;     // failed / unverifiable (no 0x22 reply)
static uint32_t fv_query_retries;              // 0x22 queries answered only after a retry
static uint32_t fv_uf_attempts, fv_bad_uf;     // WO FIFO underflow: all attempts / bad attempts
static int32_t  fv_first_bad;                  // packet index of the first bad attempt, -1 if none
static bool     fv_rewind_mismatch;
uint32_t fastrom_verify_last_reasons;          // reasons of the last load, 0 = OK

// one 32-column OSD line
static void fv_line(int row, const char *fmt, ...) {
    char buf[64];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    size_t n = strlen(buf);
    while (n < 32) buf[n++] = ' ';
    buf[32] = '\0';
    overlay_cursor(0, row);
    overlay_printf("%s", buf);
}

static void fv_reason_str(uint32_t r, char *out, size_t size) {
    static const char *names[] = {"PKT", "BYTES", "CRC", "FRAMES", "REWIND", "ENDTMO"};
    out[0] = '\0';
    for (int i = 0; i < 6; i++) {
        if (r & (1u << i)) {
            if (out[0]) strncat(out, " ", size - strlen(out) - 1);
            strncat(out, names[i], size - strlen(out) - 1);
        }
    }
    if (!out[0]) strncpy(out, "none", size);
}

static void fv_log(const char *line) {
    static USB_NOCACHE_RAM_SECTION FIL f_log;
    if (f_open(&f_log, FV_LOG_PATH, FA_WRITE | FA_OPEN_APPEND) != FR_OK)
        return;
    UINT bw;
    f_write(&f_log, line, strlen(line), &bw);
    f_close(&f_log);
}

static int fv_query(fastrom_debug_t *d) {
    for (int i = 0; i < FV_QUERY_TRIES; i++) {
        if (get_fastrom_debug(d) == 0) {
            if (i) fv_query_retries++;
            return 0;
        }
    }
    return -1;
}

static void fastrom_verify_begin(const char *fname, const uint8_t *header, uint32_t len) {
    fv_fname = fname;
    fv_load_bytes = len;
    fv_load_crc = crc32_update(0, header, len);
    fv_packets = fv_attempts = fv_rewinds = fv_gave_up = 0;
    fv_bad_attempts = fv_unknown_attempts = fv_query_retries = 0;
    fv_uf_attempts = fv_bad_uf = 0;
    fv_first_bad = -1;
    fv_rewind_mismatch = false;
    overlay_clear();
    fv_line(FV_ROW, "FASTROM VERIFY: running");
}

// Check one attempt of packet `pkt`. Returns true if it arrived intact; otherwise sets
// *delivered to the bytes the FPGA put on rom_do (what a rewind has to undo).
static bool fastrom_verify_attempt(const uint8_t *data, uint32_t len, uint32_t pkt, uint32_t *delivered) {
    fastrom_debug_t d;
    fv_attempts++;
    bool uf = fast_rom_last_underflow();
    if (uf) fv_uf_attempts++;
    if (fv_query(&d) < 0) {
        fv_unknown_attempts++;
        *delivered = len;           // best guess: the packet was received
        fv_load_bytes += len;
        return false;
    }
    if (d.load_rewinds != fv_rewinds) fv_rewind_mismatch = true;
    uint32_t crc = crc32_update(0, data, len);
    // pkt_samples is shown but not checked: the pin hand-over in enable_fast_pins() /
    // disable_fast_pins() adds an edge before and after the packet (seen: +2), outside the data.
    bool ok = d.pkt_writes == len + 16
           && d.pkt_pops == len
           && d.pkt_len == len
           && d.pkt_crc == crc
           && (d.flags & (FDBG_FLAG_ALIGNED | FDBG_FLAG_OVERFLOW | FDBG_FLAG_RECV)) == FDBG_FLAG_ALIGNED;
    *delivered = d.pkt_pops;
    fv_load_bytes += d.pkt_pops;
    if (ok) {
        if (fv_attempts == fv_packets + 1)  // no retries so far: whole-load CRC still comparable
            fv_load_crc = crc32_update(fv_load_crc, data, len);
        return true;
    }
    if (uf) fv_bad_uf++;
    if (fv_first_bad < 0) fv_first_bad = pkt;
    if (fv_bad_attempts++ < 4) {    // details of the first few bad attempts (got/expected)
        uint32_t exp_samples = 16 + 4 * len + 64;
        fv_line(FV_ROW + 2, "PKT %lu BAD flags=%02x UF=%d", (unsigned long)pkt, d.flags, uf ? 1 : 0);
        fv_line(FV_ROW + 3, "smp %u/%lu wr %u/%lu", d.pkt_samples, (unsigned long)exp_samples,
                d.pkt_writes, (unsigned long)(len + 16));
        fv_line(FV_ROW + 4, "pop %u/%lu len %u", d.pkt_pops, (unsigned long)len, d.pkt_len);
        fv_line(FV_ROW + 5, "crc %08lx/%08lx", (unsigned long)d.pkt_crc, (unsigned long)crc);
    }
    return false;
}

// Called once per packet after all attempts
static void fastrom_verify_packet_done(bool ok) {
    fv_packets++;
    if (!ok) fv_gave_up++;
}

static void fastrom_verify_rewind(uint32_t n) {
    fastrom_rewind(n);
    fv_rewinds++;
}

static void fastrom_verify_end(void) {
    fastrom_debug_t d;
    uint32_t reasons = 0;
    bool have_end = fv_query(&d) == 0;
    bool retried = fv_attempts != fv_packets;
    if (!have_end) {
        reasons |= FV_END_TIMEOUT;
        memset(&d, 0, sizeof(d));
    }
    if (fv_gave_up) reasons |= FV_BAD_PACKET;
    if (fv_rewind_mismatch) reasons |= FV_REWINDS;
    if (have_end) {
        if (d.load_bytes != fv_load_bytes) reasons |= FV_BYTES;
        if (!retried && d.load_crc != fv_load_crc) reasons |= FV_CRC;
        if (d.load_packets != fv_attempts) reasons |= FV_FRAMES;
        if (d.load_rewinds != fv_rewinds) reasons |= FV_REWINDS;
    }
    fastrom_verify_last_reasons = reasons;

    char why[48];
    fv_reason_str(reasons, why, sizeof(why));
    int r = FV_ROW;
    if (reasons)
        fv_line(r++, "FASTROM VERIFY: FAIL");
    else if (retried)
        fv_line(r++, "FASTROM VERIFY: OK, %lu resent", (unsigned long)fv_rewinds);
    else
        fv_line(r++, "FASTROM VERIFY: OK");
    fv_line(r++, "failed: %s", reasons ? why : "-");
    fv_line(r++, "pkts %lu tries %lu gave up %lu", (unsigned long)fv_packets,
            (unsigned long)fv_attempts, (unsigned long)fv_gave_up);
    fv_line(r++, "bad %lu noreply %lu first %ld", (unsigned long)fv_bad_attempts,
            (unsigned long)fv_unknown_attempts, (long)fv_first_bad);
    fv_line(r++, "query retries %lu", (unsigned long)fv_query_retries);
    fv_line(r++, "bytes %lu/%lu", (unsigned long)d.load_bytes, (unsigned long)fv_load_bytes);
    if (retried)
        fv_line(r++, "crc n/a (packets resent)");
    else
        fv_line(r++, "crc %08lx/%08lx", (unsigned long)d.load_crc, (unsigned long)fv_load_crc);
    fv_line(r++, "0x20 %u/%lu rewind %u/%lu", d.load_packets, (unsigned long)fv_attempts,
            d.load_rewinds, (unsigned long)fv_rewinds);
    fv_line(r++, "underflow %lu bad w/ UF %lu", (unsigned long)fv_uf_attempts, (unsigned long)fv_bad_uf);

    if (reasons || retried || fv_query_retries) {
        const char *base = fv_fname ? strrchr(fv_fname, '/') : NULL;
        base = base ? base + 1 : (fv_fname ? fv_fname : "?");
        char line[320];
        snprintf(line, sizeof(line),
                 "%s %s | %s | pkts %lu tries %lu gave_up %lu bad %lu noreply %lu (first %ld) "
                 "qretry %lu | bytes %lu/%lu crc %08lx/%08lx%s frames %u/%lu rewinds %u/%lu | "
                 "uf %lu bad_uf %lu | t=%lu ms\r\n",
                 reasons ? "FAIL" : (retried ? "RESENT" : "QRETRY"), base, why,
                 (unsigned long)fv_packets, (unsigned long)fv_attempts, (unsigned long)fv_gave_up,
                 (unsigned long)fv_bad_attempts, (unsigned long)fv_unknown_attempts, (long)fv_first_bad,
                 (unsigned long)fv_query_retries,
                 (unsigned long)d.load_bytes, (unsigned long)fv_load_bytes,
                 (unsigned long)d.load_crc, (unsigned long)fv_load_crc, retried ? " (n/a)" : "",
                 d.load_packets, (unsigned long)fv_attempts, d.load_rewinds, (unsigned long)fv_rewinds,
                 (unsigned long)fv_uf_attempts, (unsigned long)fv_bad_uf,
                 (unsigned long)bflb_mtimer_get_time_ms());
        fv_log(line);
        fv_line(r++, "logged to %s", FV_LOG_PATH + 3);
    }
    delay(reasons ? 8000 : (retried ? 3000 : 1000));
}
#endif

// return 0 if snes header is successfully parsed at off
// typ 0: LoROM, 1: HiROM, 2: ExHiROM
int parse_snes_header(FIL *fp, int pos, int file_size, int typ, unsigned char *hdr,
                      int *map_ctrl, int *rom_type_header, int *rom_size,
                      int *ram_size, int *company) {
    unsigned int br;
    if (f_lseek(fp, pos))
        return 1;
    f_read(fp, hdr, 64, &br);
    if (br != 64) return 1;
    int mc = hdr[21];
    int rom = hdr[23];
    int ram = hdr[24];
    int checksum = (hdr[28] << 8) + hdr[29];
    int checksum_compliment = (hdr[30] << 8) + hdr[31];
    int reset = (hdr[61] << 8) + hdr[60];
    int size2 = 1024 << rom;

    overlay_status("size=%d", size2);

    // calc heuristics score
    int score = 0;		
    if (size2 >= file_size) score++;
    if (rom == 1) score++;
    if (checksum + checksum_compliment == 0xffff) score++;
    int all_ascii = 1;
    for (int i = 0; i < 21; i++)
        if (hdr[i] < 32 || hdr[i] > 127)
            all_ascii = 0;
    score += all_ascii;

    overlay_status("pos=%x, type=%d, map_ctrl=%d, rom=%d, ram=%d, checksum=%x, checksum_comp=%x, reset=%x, score=%d\n", 
            pos, typ, mc, rom, ram, checksum, checksum_compliment, reset, score);

    if (rom < 14 && ram <= 7 && score >= 1 && 
        reset >= 0x8000 &&				// reset vector position correct
       ((typ == 0 && (mc & 3) == 0) || 	// normal LoROM
        (typ == 0 && mc == 0x53)    ||	// contra 3 has 0x53 and LoROM
        (typ == 1 && (mc & 3) == 1) ||	// HiROM
        (typ == 2 && (mc & 3) == 2))) {	// ExHiROM
        *map_ctrl = mc;
        *rom_type_header = hdr[22];
        *rom_size = rom;
        *ram_size = ram;
        *company = hdr[26];
        return 0;
    }
    return 1;
}

// TODO: implement bsram backup
// return 0 if successful
int loadsnes(const char *fname) {
    int r = 1;
    DEBUG("loadsnes start");

    // check extension .sfc or .smc
    char *p = strcasestr(fname, ".sfc");
    if (p == NULL)
        p = strcasestr(fname, ".smc");
    if (p == NULL) {
        overlay_message("Only .smc or .sfc supported", 1);
        return r;
    }

    r = f_open(&fcore, fname, FA_READ);
    if (r) {
        overlay_status("Cannot open file");
        return r;
    }

    // Check if we have fast rom loading enabled on this core
    bool fastrom = (get_fast_rom_support() >= 0);
    if(fastrom) { init_fastrom(); }

    unsigned int br, total = 0;
    int size = get_file_size(fname);
    int map_ctrl, rom_type_header, rom_size, ram_size, company;
    // parse SNES header from ROM file
    int off = size & 0x3ff;		// rom header (0 or 512)
    int header_pos;
    overlay_status("snes rom header offset: %d\n", off);
    
    header_pos = 0x7fc0 + off;
    if (parse_snes_header(&fcore, header_pos, size-off, 0, fbuf, &map_ctrl, &rom_type_header, &rom_size, &ram_size, &company)) {
        header_pos = 0xffc0 + off;
        if (parse_snes_header(&fcore, header_pos, size-off, 1, fbuf, &map_ctrl, &rom_type_header, &rom_size, &ram_size, &company)) {
            header_pos = 0x40ffc0 + off;
            if (parse_snes_header(&fcore, header_pos, size-off, 2, fbuf, &map_ctrl, &rom_type_header, &rom_size, &ram_size, &company)) {
                overlay_status("Not a SNES ROM file");
                delay(200);
                goto loadsnes_close_file;
            }
        }
    }

    // load actual ROM
    set_loading_state(1);		// enable game loading, this resets SNES
    core_running = false;

    // Send 64-byte header to snes
    send_fbuf_data(64);
#if FASTROM_VERIFY
    if (fastrom) fastrom_verify_begin(fname, fbuf, 64);
#endif


    // Send rom content to snes
    if ((r = f_lseek(&fcore, off)) != FR_OK) {
        overlay_status("Seek failure");
        goto loadsnes_snes_end;
    }
    do {
        if ((r = f_read(&fcore, fbuf, 1024, &br)) != FR_OK)
            break;
        if (br == 0) break;
        if(fastrom) {
#if FASTROM_VERIFY
          bool pkt_ok = false;
          for (int attempt = 0; ; attempt++) {
#endif
            taskENTER_CRITICAL();
            // send the fastrom enable message
            fpga_tx_header(static_cast<int>(UART_Tx_Msg_Codes::FASTROM_LOAD_DATA), 4);
            
            fpga_tx_byte(1); // enable fastrom
            fpga_tx_byte(br >> 8);
            fpga_tx_byte(br & 0xFF);
            // Now send a little bit of junk to delay the start of fast i/o
            // Sending extra characters after the end of our message is fine,
            // the iosys receiver just ignores until it sees 0xAA
            fpga_tx_byte(0);
            fpga_tx_byte(0);
            fpga_tx_byte_blocking(0);
            
            taskEXIT_CRITICAL();

            fast_rom_send_data_packet(fbuf, br);
#if FASTROM_VERIFY
            uint32_t delivered;
            if (fastrom_verify_attempt(fbuf, br, total / 1024, &delivered)) {
                pkt_ok = true;
                break;
            }
            if (attempt >= FASTROM_MAX_RETRIES)
                break;                                  // give up, reported at the end
            if (delivered)
                fastrom_verify_rewind(delivered);       // undo what this attempt put in SDRAM
          }
          fastrom_verify_packet_done(pkt_ok);
#endif
        } else {
            send_fbuf_data(br);
        }
        total += br;
        if ((total & 0xffff) == 0) {	// display progress every 64KB
            overlay_status("%d/%dK", total >> 10, size >> 10);
            if ((map_ctrl & 3) == 0)
                overlay_printf(" Lo");
            else if ((map_ctrl & 3) == 1)
                overlay_printf(" Hi");
            else if ((map_ctrl & 3) == 2)
                overlay_printf(" ExHi");
            //              01234567890123456789012345678901
            overlay_printf(" ROM=%d RAM=%d                 ", 1 << rom_size, ram_size ? (1 << ram_size) : 0);
        }
    } while (br == 1024);

#if FASTROM_VERIFY
    if (fastrom) fastrom_verify_end();
#endif
    overlay_status("Success");

    // load SRM from memory
    if(ram_size != 0) {
        std::string rom_name{fname};
        std::string save_dir = rom_name.substr(0, rom_name.find_last_of('/'));
        save_dir.append("/saves/");
        int rdir = f_mkdir(save_dir.c_str());
        if(rdir != FR_OK && rdir != FR_EXIST) {
            // saves directory could not be created
            overlay_message("Could not create saves directory",1);
        }

        std::string rom_title{rom_name, rom_name.find_last_of('/')+1};
        rom_title.erase(rom_title.find_last_of('.'));

        srm_fname.clear();
        srm_fname.append(save_dir);
        srm_fname.append(rom_title);
        srm_fname.append(".srm");
        
        loadsnesbsram(srm_fname.c_str(), ((1 << ram_size)*1024));
    }

    core_running = true;

    overlay(0);		// turn off OSD

loadsnes_snes_end:
    set_loading_state(0);	// turn off game loading, this starts SNES
loadsnes_close_file:
    f_close(&fcore);
    return r;
}

const int BSRAM_CHUNK_SIZE = 512;

int loadsnesbsram(const char* fname, unsigned int expected_filesize) {
    int r = 1;
    srm_ok = false;

    DEBUG("loadsnes bsram begin");

    // check extension is .srm (bsram save file)
    char *p = strcasestr(fname, ".srm");
    if(p == NULL) {
        overlay_message("Only .srm files supported", 1);
        return r;
    }
    FILINFO fno;
    r = f_stat(fname, &fno);
    if(FR_NO_FILE == r) {
        overlay_status("Creating new %dK srm file", expected_filesize >> 10);
        r = f_open(&f_srm, fname, FA_WRITE|FA_CREATE_ALWAYS);
        if(FR_OK != r) {
            overlay_status("Failed creating .srm file");
            return r;
        }
        unsigned int bytes_written = 0;
        memset(fbuf, 0, BSRAM_CHUNK_SIZE);
        for(unsigned int i = 0; i < expected_filesize; i += BSRAM_CHUNK_SIZE) {
            r = f_write(&f_srm, fbuf, BSRAM_CHUNK_SIZE, &bytes_written);
            if((FR_OK != r) || (BSRAM_CHUNK_SIZE != bytes_written)) {
                overlay_status(".srm file write failure");
                return r;
            }
        }
        r = f_close(&f_srm);
        srm_ok = true;
        DEBUG("srm file okay");
        if(FR_OK != r) {
            overlay_status (".srm file close failure");
            return r;
        }
    } 
    else if(FR_OK == r) {
        auto filelen = fno.fsize;
        if(filelen != expected_filesize) {
            // Just a warning, don't stop loading the file
            //              01234567890123456789012345678901
            overlay_status("SRM Length %dK != expect %dK", filelen>>10, expected_filesize>>10);
        }
        r = f_open(&f_srm, fname, FA_READ);
        if(FR_OK != r) {
            overlay_status("Cannot open SRM file");
            return r;
        }
        srm_ok = true;
        DEBUG("srm file okay");

        unsigned int bytes_read = 0;
        unsigned int total = 0;
        do {
            if((r = f_read(&f_srm, fbuf, BSRAM_CHUNK_SIZE, &bytes_read)) != FR_OK){
                break;
            }
            if(bytes_read == 0) {
                break;
            }

            // Send bsram address and data for this chunk
            // block num = total / 512
            unsigned int block_num = total >> 9;
            taskENTER_CRITICAL();
            fpga_tx_header(0x0E, BSRAM_CHUNK_SIZE+3); // 0x0e blocknum[15:0] <data> send a sector (512 bytes) of data to BSRAM memory
                                                      // first 2 bytes = block number, followed by 512 bytes of data
            fpga_tx_byte(block_num >> 8);
            fpga_tx_byte(block_num & 0xFF);
            for (int i = 0; i < BSRAM_CHUNK_SIZE; i ++) {
                fpga_tx_byte(fbuf[i]);
            }
            taskEXIT_CRITICAL();
            total += bytes_read;
            if((total & 0x1FFF) == 0) { // display every 8KB of progress
                overlay_status("RAM: %d/%dK", total>>10, (int)(filelen >> 10));
            }
        } while(bytes_read == BSRAM_CHUNK_SIZE);

        f_close(&f_srm);
    }    

    return r;
}

// SnesMenu implementation
SnesMenu::SnesMenu(const char *imgdir) : imgdir(imgdir) {}

void SnesMenu::render() {
    overlay_clear();
    overlay_cursor(0, 10);
    //              012345678901234567890123456789012
    overlay_printf("          --- SNES ---          \n");
    overlay_cursor(0, 13);
    overlay_printf("  << Main Menu\n");
}

std::vector<int> SnesMenu::get_options() {
    return {13};
}

bool SnesMenu::on_choose(int idx) {

    return true;
}
