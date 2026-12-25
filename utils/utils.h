#pragma once

#include <strings.h>
#include <string.h>

extern "C" {
#include "bflb_gpio.h"
#include "bflb_uart.h"

#include <FreeRTOS.h>
#include "task.h"
#include "semphr.h"

// #include "usbh_core.h"
#include "ff.h"
}

#define DEBUG(...) dprint(__VA_ARGS__)
// #define DEBUG(...) do {} while(0)

// UART codes
enum class UART_Tx_Msg_Codes
{
// Command payloads from BL616 to FPGA:
    GET_CORE_ID         = 0x01,
    GET_CORE_CONFIG     = 0x02,
    SET_CORE_CONFIG     = 0x03,
    OVERLAY_XY          = 0x04,
    OVERLAY_STRING      = 0x05,
    SET_LOADING_STATE   = 0x06,
    LOAD_DATA           = 0x07,
    OVERLAY_ON_OFF      = 0x08,
    USB_JOY_DATA        = 0x09,
    SEND_FLOPPY_SECTOR  = 0x0A,
    WRITE_DISK_MGMT     = 0x0B,
    SEND_SCANCODE       = 0x0C,
    DEBUG_PRINTF        = 0x0D,

    // Custom commands for Playstation core
    AE350_RESET         = 0x11,
    AE350_FIRMWARE_WRITE = 0x12,
    ENABLE_TEMP_SENSOR  = 0x13,
    AE350_FIRMWARE_READ = 0x14,

    // Fast rom loading commands
    FASTROM_LOAD_DATA     = 0x20,
    QUERY_FASTROM_SUPPORT = 0x21,
    QUERY_FASTROM_DEBUG   = 0x22,
    FASTROM_REWIND        = 0x23,

    // Send the whole save RAM again (core/srm.cpp)
    RESAVE_BSRAM          = 0x25,

};
enum class UART_Rx_Msg_Codes
{
// Response payloads from FPGA to BL616:
    CORE_ID_RESPONSE    = 0x01,
    CORE_CONFIG_STRING  = 0x02,
    JOY_STATE           = 0x03,
    WRITE_SECTOR        = 0x04,
    READ_SECTOR         = 0x05,

    // Custom commands for Playstation core
    TEMP_SENSOR_DATA    = 0x93,
    AE350_FIRMWARE_READ_REPLY = 0x94,

    // Fast rom loading commands
    FASTROM_SUPPORT_REPLY = 0x21,
    FASTROM_DEBUG_REPLY   = 0x22
};


extern struct bflb_device_s *gpio_dev;

#if defined(TANG_NANO20K)
#define GPIO_PIN_JTAG_TMS GPIO_PIN_16
#define GPIO_PIN_JTAG_TCK GPIO_PIN_10
#define GPIO_PIN_JTAG_TDI GPIO_PIN_14
#define GPIO_PIN_JTAG_TDO GPIO_PIN_12
#else
#define GPIO_PIN_JTAG_TMS GPIO_PIN_0
#define GPIO_PIN_JTAG_TCK GPIO_PIN_1
#define GPIO_PIN_JTAG_TDI GPIO_PIN_3
#define GPIO_PIN_JTAG_TDO GPIO_PIN_2
#endif

extern volatile uint32_t *reg_gpio_tms;
extern volatile uint32_t *reg_gpio_tck;
extern volatile uint32_t *reg_gpio_tdo;
extern volatile uint32_t *reg_gpio_tdi;

#define DERIVE_GPIO_OPS_OUT(GPIO_PIN_XXX)        \
    static inline void GPIO_PIN_XXX##_H(void)    \
    {                                            \
        bflb_gpio_set(gpio_dev, GPIO_PIN_XXX);   \
    }                                            \
                                                 \
    static inline void GPIO_PIN_XXX##_L(void)    \
    {                                            \
        bflb_gpio_reset(gpio_dev, GPIO_PIN_XXX); \
    }                                            \
    static inline void GPIO_PIN_XXX##_W(bool s)  \
    {                                            \
        if (s)                                   \
            GPIO_PIN_XXX##_H();                  \
        else                                     \
            GPIO_PIN_XXX##_L();                  \
    }

#define DERIVE_GPIO_OPS_IN(GPIO_PIN_XXX)               \
    static inline bool GPIO_PIN_XXX##_V(void)          \
    {                                                  \
        return bflb_gpio_read(gpio_dev, GPIO_PIN_XXX); \
    }

DERIVE_GPIO_OPS_OUT(GPIO_PIN_JTAG_TMS);
DERIVE_GPIO_OPS_OUT(GPIO_PIN_JTAG_TCK);
DERIVE_GPIO_OPS_OUT(GPIO_PIN_JTAG_TDI);
DERIVE_GPIO_OPS_IN(GPIO_PIN_JTAG_TDO);

// "sd:" or "usb:"
extern const char *drv;

static inline bool prefix(const char *pre, const char *str)
{
    return strncasecmp(pre, str, strlen(pre)) == 0;
}
extern "C" char *strcasestr(const char *haystack, const char *needle);

// return true if core is ready. then core_id is set.
// return false if timeout after 100ms
bool get_core_status(void);
// read joypad states, joy1/2 comes from FPGA, hid1/2 comes from USB
void get_joypad_states(uint16_t *joy1, uint16_t *joy2, uint16_t *hid1, uint16_t *hid2);
extern int joy_choice(int start_line, int len, int *active, int overlay_key_code);
extern void send_blank_packet(void);

static inline void delay(uint32_t ms)
{
#if defined(TANG_CONSOLE60K) || defined(TANG_CONSOLE138K)
    vTaskDelay(pdMS_TO_TICKS(ms));
#else
    // compensate for 26MHz clock instead of 40MHz
    vTaskDelay(pdMS_TO_TICKS(ms*26/40));
#endif
}

#define OPTION_OSD_KEY_SELECT_START 1
#define OPTION_OSD_KEY_SELECT_RIGHT 2

extern int option_osd_key;
#define OSD_KEY_CODE (option_osd_key == OPTION_OSD_KEY_SELECT_START ? 0xC : 0x84)

extern void set_loading_state(int state);
extern void send_fbuf_data(uint16_t len);
extern void overlay_message(const char *msg, int center);

#ifndef USB_NOCACHE_RAM_SECTION
#define USB_NOCACHE_RAM_SECTION __attribute__((section(".noncacheable")))
#endif

extern bool core_running;
extern USB_NOCACHE_RAM_SECTION FIL fcore;
extern USB_NOCACHE_RAM_SECTION FIL ffloppy;
#define BLOCK_SIZE (8*1024)
extern USB_NOCACHE_RAM_SECTION BYTE __attribute__((aligned(64))) fbuf[BLOCK_SIZE];
extern bool mounted_a;

extern struct bflb_device_s *uart1_dev;

// len: length of payload including the command (>=1)
extern void fpga_tx_header(int cmd, int len);
extern void fpga_tx_enable(bool on);
extern void fpga_tx_byte(uint8_t b);
extern void fpga_tx_byte_blocking(uint8_t b);

extern uint32_t get_file_size(const char *fname);

// Send a romdata packet to core of len bytes in `fbuf`
extern void send_fbuf_data(uint16_t len);
extern void send_blank_packet(void);

extern SemaphoreHandle_t state_mutex;              
extern volatile uint16_t joy1_state;
extern volatile uint16_t joy2_state;
extern volatile uint16_t hid1_state;
extern volatile uint16_t hid2_state;
extern volatile int16_t core_id;
extern volatile int16_t fastrom_support;
extern volatile uint8_t key_buf[4];     // ascii keys when overlay is on, non-zero if key is pressed
                                        // read should take all bytes and clear buffer

extern void get_joypad_states(uint16_t *joy1, uint16_t *joy2, uint16_t *hid1, uint16_t *hid2);
extern int16_t get_core_id(void);
extern uint32_t get_core_config(void);
extern void set_core_config(uint32_t config);
extern int16_t get_fast_rom_support(void);

// Fast ROM debug snapshot (command 0x22, layout in iosys_bl616.v "Fast ROM debug").
// "pkt_*" restart at every 0x20 frame, "load_*" when the loading state goes 0 -> 1.
#define FASTROM_DEBUG_BYTES     25
#define FDBG_FLAG_JTAGSEL       0x01    // JTAG pins are in I/O mode
#define FDBG_FLAG_ALIGNED       0x02    // start byte 0xB8 found in this packet
#define FDBG_FLAG_OVERFLOW      0x04    // FIFO overflowed in this packet (bytes lost)
#define FDBG_FLAG_RECV          0x08    // iosys still waiting for packet bytes
#define FDBG_FLAG_LOADING       0x10    // rom_loading != 0
struct fastrom_debug_t {
    uint8_t  flags;
    uint16_t pkt_samples;       // 2-bit samples (TCK edges); expect 16 + 4*len + 64
    uint16_t pkt_writes;        // bytes into the FIFO; expect len + 16 (trailer)
    uint16_t pkt_pops;          // bytes to rom_do; expect len
    uint16_t pkt_len;           // length from the 0x20 frame
    uint32_t pkt_crc;           // CRC-32 of the popped bytes
    uint32_t load_bytes;        // all rom_do bytes since loading started (incl. 0x07 header)
    uint32_t load_crc;          // CRC-32 of those
    uint16_t load_packets;      // 0x20 frames with a length since loading started
    uint16_t load_rewinds;      // 0x23 rewinds since loading started
};
extern volatile uint8_t fastrom_debug_raw[FASTROM_DEBUG_BYTES];
extern volatile bool fastrom_debug_valid;
// Query the FPGA; returns 0 on success, -1 on timeout (200ms)
extern int get_fastrom_debug(fastrom_debug_t *out);
// Move the FPGA's ROM load address back by n bytes (n even), to resend a fast ROM packet
extern void fastrom_rewind(uint16_t n);
// zlib-compatible CRC-32: start with crc = 0, feed chunks, result is the CRC
extern uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len);

extern const char *cstr_find_ignore_case(const char *str, const char *substr);
