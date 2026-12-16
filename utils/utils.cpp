#include "utils.h"

// Off while a core that does not speak TangCore's protocol owns the UART (psx.cpp): overlay,
// debug and printf frames are dropped instead of reaching it.
static volatile bool fpga_tx_on = true;

void fpga_tx_enable(bool on) {
    fpga_tx_on = on;
}

void fpga_tx_header(int cmd, int len) {
    if (!fpga_tx_on) return;
    bflb_uart_putchar(uart1_dev, 0xAA);
    bflb_uart_putchar(uart1_dev, len >> 8);
    bflb_uart_putchar(uart1_dev, len & 0xFF);
    bflb_uart_putchar(uart1_dev, cmd);
}

void fpga_tx_byte(uint8_t b) {
    if (!fpga_tx_on) return;
    bflb_uart_putchar(uart1_dev, b);
}

void fpga_tx_byte_blocking(uint8_t b) {
    if (!fpga_tx_on) return;
    bflb_uart_putchar(uart1_dev, b);
    bflb_uart_wait_tx_done(uart1_dev);
}

uint32_t get_file_size(const char *fname) {
    FILINFO fno;
    FRESULT r = f_stat(fname, &fno);
    if (r != FR_OK) return 0;
    return fno.fsize;
}

// Send a romdata packet to core of len bytes in `fbuf`
void send_fbuf_data(uint16_t len) {
    taskENTER_CRITICAL();
    fpga_tx_header(0x07, len+1);
    for (int i = 0; i < len; i ++) {
        fpga_tx_byte(fbuf[i]);
    }
    taskEXIT_CRITICAL();
}

// set loading state
void set_loading_state(int state) {
    taskENTER_CRITICAL();
    fpga_tx_header(0x06, 2);
    fpga_tx_byte(state);        
    taskEXIT_CRITICAL();
}


// bring FPGA to a good state by sending a few 0's
void send_blank_packet(void) {
    taskENTER_CRITICAL();
    for (int i = 0; i < 8; i++) {
        fpga_tx_byte(0);
    }
    taskEXIT_CRITICAL();
}

#include <string>
#include <algorithm>

const char *cstr_find_ignore_case(const char *str, const char *substr) {
    std::string s(str);
    std::string ss(substr);
    auto it = std::search(s.begin(), s.end(), ss.begin(), ss.end(), [](char a, char b) {
        return std::tolower(a) == std::tolower(b);
    });
    if (it == s.end()) return NULL;
    return str + (it - s.begin());
}

static uint32_t core_config;

uint32_t get_core_config(void) {
    return core_config;
}

void set_core_config(uint32_t config) {
    core_config = config;
    taskENTER_CRITICAL();
    fpga_tx_header(0x03, 5);
    fpga_tx_byte(config >> 24);
    fpga_tx_byte(config >> 16);
    fpga_tx_byte(config >> 8);
    fpga_tx_byte(config);
    taskEXIT_CRITICAL();
}

/////////////////////////////////////////////////////////////////////////////////
// Shared state among tasks
volatile uint16_t joy1_state = 0;
volatile uint16_t joy2_state = 0;
volatile uint16_t hid1_state = 0;
volatile uint16_t hid2_state = 0;
volatile int16_t core_id = -1;
volatile int16_t fastrom_support = -1;
volatile uint8_t key_buf[4] = {0};
SemaphoreHandle_t state_mutex;              // for all global state access

// read joypad states
void get_joypad_states(uint16_t *joy1, uint16_t *joy2, uint16_t *hid1, uint16_t *hid2)
{
    if (xSemaphoreTake(state_mutex, portMAX_DELAY) == pdTRUE) {
        *joy1 = joy1_state;
        *joy2 = joy2_state;
        *hid1 = hid1_state;
        *hid2 = hid2_state;
        xSemaphoreGive(state_mutex);
    }
}

// query over UART to return if the correct core is loaded
// return >= 0 if request is successful, -1 if timeout (200ms)
int16_t get_core_id(void) {
    if (xSemaphoreTake(state_mutex, portMAX_DELAY) == pdTRUE) {
        core_id = -1;
        xSemaphoreGive(state_mutex);
    }

    // send command 1
    fpga_tx_header(0x01, 1);

    // TODO: use a queue for better performance
    uint64_t start = bflb_mtimer_get_time_ms();
    while (bflb_mtimer_get_time_ms() - start < 200) {
        if (xSemaphoreTake(state_mutex, portMAX_DELAY) == pdTRUE) {
            int16_t res = core_id;
            if (res >= 0) {
                xSemaphoreGive(state_mutex);
                return res;
            }
            xSemaphoreGive(state_mutex);
        }
        delay(10);
    }
    return -1;
}

// query over UART to return if the core supports high speed ROM loading
// return >= 0 if request is successful, -1 if timeout (200ms)

volatile uint8_t fastrom_debug_raw[FASTROM_DEBUG_BYTES];
volatile bool fastrom_debug_valid = false;

int get_fastrom_debug(fastrom_debug_t *out) {
    if (xSemaphoreTake(state_mutex, portMAX_DELAY) == pdTRUE) {
        fastrom_debug_valid = false;
        xSemaphoreGive(state_mutex);
    }

    fpga_tx_header(static_cast<int>(UART_Tx_Msg_Codes::QUERY_FASTROM_DEBUG), 1);

    uint64_t start = bflb_mtimer_get_time_ms();
    while (bflb_mtimer_get_time_ms() - start < 200) {
        if (xSemaphoreTake(state_mutex, portMAX_DELAY) == pdTRUE) {
            if (fastrom_debug_valid) {
                volatile uint8_t *p = fastrom_debug_raw;
                auto u16 = [p](int i) { return (uint16_t)((p[i] << 8) | p[i+1]); };
                auto u32 = [p](int i) {
                    return ((uint32_t)p[i] << 24) | ((uint32_t)p[i+1] << 16) | ((uint32_t)p[i+2] << 8) | p[i+3];
                };
                out->flags        = p[0];
                out->pkt_samples  = u16(1);
                out->pkt_writes   = u16(3);
                out->pkt_pops     = u16(5);
                out->pkt_len      = u16(7);
                out->pkt_crc      = u32(9);
                out->load_bytes   = u32(13);
                out->load_crc     = u32(17);
                out->load_packets = u16(21);
                out->load_rewinds = u16(23);
                xSemaphoreGive(state_mutex);
                return 0;
            }
            xSemaphoreGive(state_mutex);
        }
        delay(1);
    }
    return -1;
}

void fastrom_rewind(uint16_t n) {
    taskENTER_CRITICAL();
    fpga_tx_header(static_cast<int>(UART_Tx_Msg_Codes::FASTROM_REWIND), 3);
    fpga_tx_byte(n >> 8);
    fpga_tx_byte(n & 0xFF);
    taskEXIT_CRITICAL();
}

uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len) {
    crc = ~crc;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int k = 0; k < 8; k++)
            crc = (crc & 1) ? (crc >> 1) ^ 0xEDB88320u : (crc >> 1);
    }
    return ~crc;
}

int16_t get_fast_rom_support(void) {
    if (xSemaphoreTake(state_mutex, portMAX_DELAY) == pdTRUE) {
        fastrom_support = -1;
        xSemaphoreGive(state_mutex);
    }

    // send command
    fpga_tx_header(static_cast<int>(UART_Tx_Msg_Codes::QUERY_FASTROM_SUPPORT), 1);

    // TODO: use a queue for better performance
    uint64_t start = bflb_mtimer_get_time_ms();
    while (bflb_mtimer_get_time_ms() - start < 200) {
        if (xSemaphoreTake(state_mutex, portMAX_DELAY) == pdTRUE) {
            int16_t res = fastrom_support;
            if (res >= 0) {
                xSemaphoreGive(state_mutex);
                return res;
            }
            xSemaphoreGive(state_mutex);
        }
        delay(10);
    }
    return -1;
}

