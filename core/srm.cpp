#include <bitset>
#include <string>

extern "C" {
#include <FreeRTOS.h>
#include <semphr.h>
#include <task.h>
#include "bflb_mtimer.h"
#include "ff.h"
}

#include "utils.h"
#include "overlay.h"
#include "srm.h"

// The UART FIFO holds only 32 bytes (160 us), so during a save uart1_rx_task runs above main_task
// and main_task gets the start of each 10 ms gap between blocks. 4 ms leaves room for the longest
// critical section main_task can start in it (a 1 KB ROM packet over the UART, 5.1 ms).
#define SRM_GAP_MS          4
#define SRM_STALL_MS        500         // no save traffic for this long: the save was cut short

static SemaphoreHandle_t fs_mutex;      // protects target_*, file_open and f_srm
static USB_NOCACHE_RAM_SECTION FIL f_srm;

static std::string target_fname;
static uint32_t target_blocks;          // 0: no save file, ignore saves
static bool target_announce;            // show "Game saved"
static bool file_open;                  // f_srm is open
static bool save_err;                   // something went wrong during this save
static bool save_ignored;               // this save is not for the current target

// The FPGA only sends blocks that changed, and takes a block it has sent as saved. After a failure
// it has to be told to send everything again. (A lost byte can be in any block, so all of them
// count as missing then.)
#define SRM_MAX_BLOCKS      256         // 128 KB
#define SRM_MAX_RETRIES     3           // in a row, so a bad card doesn't cause endless saves
static std::bitset<SRM_MAX_BLOCKS> missing;     // blocks the file doesn't have
static int  retries;
static bool resend_asked;               // the FPGA has been asked since `missing` was set

static volatile bool save_active;       // between "open" and "close"
static uint64_t last_activity_ms;       // uart1_rx_task only
static UBaseType_t normal_priority;     // uart1_rx_task only

void srm_init() {
    fs_mutex = xSemaphoreCreateMutex();
}

void srm_fs_lock() {
    xSemaphoreTake(fs_mutex, portMAX_DELAY);
}

void srm_fs_unlock() {
    xSemaphoreGive(fs_mutex);
}

///// main_task side /////

void srm_clear_target() {
    srm_fs_lock();
    if (file_open) {
        f_close(&f_srm);
        file_open = false;
    }
    save_ignored = true;
    target_blocks = 0;
    target_fname.clear();
    missing.reset();
    retries = 0;
    resend_asked = false;
    srm_fs_unlock();
}

void srm_set_target(const char *fname, uint32_t size, bool announce) {
    srm_clear_target();
    srm_fs_lock();
    target_fname = fname;
    target_blocks = size / SRM_BLOCK_SIZE;
    target_announce = announce;
    srm_fs_unlock();
}

bool srm_wait_idle() {
    uint64_t start = bflb_mtimer_get_time_ms();
    while (save_active) {
        if (bflb_mtimer_get_time_ms() - start > 15000)      // 256 KB takes about 7 s
            return false;
        delay(5);
    }
    return true;
}

///// uart1_rx_task side /////

// Let main_task run for what is left of the first SRM_GAP_MS after `since`
static void give_gap(uint64_t since) {
    uint64_t used = bflb_mtimer_get_time_ms() - since;
    if (used < SRM_GAP_MS)
        vTaskDelay(pdMS_TO_TICKS(SRM_GAP_MS - used));
}

static void save_end() {
    save_active = false;
    vTaskPrioritySet(NULL, normal_priority);
}

void srm_rx_open() {
    uint64_t now = bflb_mtimer_get_time_ms();
    last_activity_ms = now;
    if (!save_active) {
        normal_priority = uxTaskPriorityGet(NULL);
        vTaskPrioritySet(NULL, normal_priority + 1);
        save_active = true;
    }

    srm_fs_lock();
    if (file_open) {                    // the last save never got its "close"
        f_close(&f_srm);
        file_open = false;
    }
    save_err = false;
    save_ignored = target_blocks == 0;
    if (!save_ignored) {
        if (f_open(&f_srm, target_fname.c_str(), FA_WRITE | FA_OPEN_EXISTING) == FR_OK)
            file_open = true;
        else
            save_err = true;
    }
    srm_fs_unlock();
    give_gap(now);
}

void srm_rx_block(uint16_t block, const uint8_t *data) {
    if (!save_active)                   // no "open" before it
        return;
    uint64_t now = bflb_mtimer_get_time_ms();
    last_activity_ms = now;

    srm_fs_lock();
    if (file_open) {
        UINT written = 0;
        if (block >= target_blocks
            || f_lseek(&f_srm, (FSIZE_t)block * SRM_BLOCK_SIZE) != FR_OK
            || f_write(&f_srm, data, SRM_BLOCK_SIZE, &written) != FR_OK
            || written != SRM_BLOCK_SIZE)
            save_err = true;
        else if (block < SRM_MAX_BLOCKS)
            missing.reset(block);
    }
    srm_fs_unlock();
    give_gap(now);
}

// 0x25: mark every block of the save RAM as changed. The FPGA sends them 5-6 seconds later.
static void request_full_save() {
    taskENTER_CRITICAL();
    fpga_tx_header(static_cast<int>(UART_Tx_Msg_Codes::RESAVE_BSRAM), 2);
    fpga_tx_byte(1);
    taskEXIT_CRITICAL();
}

static void finish(bool complete) {
    srm_fs_lock();
    bool report = !save_ignored;
    if (!complete)
        save_err = true;
    if (file_open) {
        if (f_close(&f_srm) != FR_OK)
            save_err = true;
        file_open = false;
    }
    bool failed = save_err;
    bool announce = target_announce;
    bool resend = false;
    if (report && failed) {
        for (uint32_t i = 0; i < target_blocks && i < SRM_MAX_BLOCKS; i++)
            missing.set(i);
        resend = resend_asked = retries < SRM_MAX_RETRIES;
        if (resend) retries++;
    } else if (report) {
        retries = 0;
        if (missing.any()) {            // some blocks from an earlier save are still missing
            report = false;             // "Game saved" comes when they are there
            resend = !resend_asked;     // given up before, but the card works again
            resend_asked = true;
        }
    }
    srm_fs_unlock();

    save_end();
    if (resend)
        request_full_save();
    if (report) {
        if (failed)
            overlay_toast("Save FAILED");
        else if (announce)
            overlay_toast("Game saved");
    }
}

void srm_rx_close() {
    if (save_active)
        finish(true);
}

void srm_rx_error() {
    if (save_active)
        save_err = true;
}

void srm_rx_poll() {
    if (save_active && bflb_mtimer_get_time_ms() - last_activity_ms > SRM_STALL_MS)
        finish(false);
}
