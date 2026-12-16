#include <cstdint>
#include "fast_rom_loader.h"
#include "utils/utils.h"

extern "C" {
#include "board.h"
#include "bflb_gpio.h"
#include "bflb_wo.h"
#include "bflb_dma.h"
#include "bl616_memorymap.h"
#include "hardware/dma_reg.h"
#include "hardware/gpio_reg.h"
#include "hardware/wo_reg.h"
#include "bflb_core.h"
}

#define TCK_HIGH        (1ul << PIN_TCK)
#define TCK_LOW         (1ul << (8+PIN_TCK))
#define TDI_HIGH        (1ul << PIN_TDI)
#define TDI_LOW         (1ul << (8+PIN_TDI))
#define TMS_HIGH        (1ul << PIN_TMS)
#define TMS_LOW         (1ul << (8+PIN_TMS))

#define PREAMBLE_ARRAY_LENGTH   (16)

// Experiments for WO FIFO underflow (see fast_rom_last_underflow()):
// WO FIFO threshold for DMA requests (was 64) and whether the transfer runs in a critical section.
#ifndef FASTROM_WO_FIFO_THRESHOLD
#define FASTROM_WO_FIFO_THRESHOLD   (64)
#endif
#ifndef FASTROM_SEND_CRITICAL
#define FASTROM_SEND_CRITICAL       (0)
#endif

volatile uint32_t fastrom_last_wo_status = 0;

bool fast_rom_last_underflow(void) {
    return (fastrom_last_wo_status & GLB_GPIO_TX_FIFO_UNDERFLOW) != 0;
}

static uint16_t preamble_array[PREAMBLE_ARRAY_LENGTH] = {
    // 12 samples (6 clock cycles) of no data
    TCK_HIGH | TMS_LOW | TDI_LOW,
    TCK_LOW  | TMS_LOW | TDI_LOW,
    TCK_HIGH | TMS_LOW | TDI_LOW,
    TCK_LOW  | TMS_LOW | TDI_LOW,
    TCK_HIGH | TMS_LOW | TDI_LOW,
    TCK_LOW  | TMS_LOW | TDI_LOW,
    TCK_HIGH | TMS_LOW | TDI_LOW,
    TCK_LOW  | TMS_LOW | TDI_LOW,
    TCK_HIGH | TMS_LOW | TDI_LOW,
    TCK_LOW  | TMS_LOW | TDI_LOW,
    TCK_HIGH | TMS_LOW | TDI_LOW,
    TCK_LOW  | TMS_LOW | TDI_LOW,

    // Send the start byte, 0xB8 (0b10.11.10.00)
    TCK_HIGH | TMS_LOW  | TDI_LOW,  // xx.xx.xx.00 (xx)
    TCK_LOW  | TMS_HIGH | TDI_LOW,  // xx.xx.10.00 (x8)
    TCK_HIGH | TMS_HIGH | TDI_HIGH, // xx.11.10.00 (x8)
    TCK_LOW  | TMS_HIGH | TDI_LOW   // 10.11.10.00 (B8)
};


// GPIO configuration registers
// For setting pin modes
volatile uint32_t* PIN_CONFIG_TMS = (volatile uint32_t*) (GLB_BASE + GLB_GPIO_CFG0_OFFSET); // GPIO_0
volatile uint32_t* PIN_CONFIG_TCK = (volatile uint32_t*) (GLB_BASE + GLB_GPIO_CFG0_OFFSET + 4*1); // GPIO_1
volatile uint32_t* PIN_CONFIG_TDI = (volatile uint32_t*) (GLB_BASE + GLB_GPIO_CFG0_OFFSET + 4*3); // GPIO_3

// DMA config registers
// 0x100 is the DMA_CHANNEL_OFFSET, not included in any header file :(
// volatile uint32_t* DMA_C0SrcAddr = (volatile uint32_t*) (DMA_BASE + 0x100 + DMA_CxSRCADDR_OFFSET);
// volatile uint32_t* DMA_C0DstAddr = (volatile uint32_t*) (DMA_BASE + 0x100 + DMA_CxDSTADDR_OFFSET);
// volatile uint32_t* DMA_C0LLi =     (volatile uint32_t*) (DMA_BASE + 0x100 + DMA_CxLLI_OFFSET);
// volatile uint32_t* DMA_C0Control = (volatile uint32_t*) (DMA_BASE + 0x100 + DMA_CxCONTROL_OFFSET);
// volatile uint32_t* DMA_C0Config =  (volatile uint32_t*) (DMA_BASE + 0x100 + DMA_CxCONFIG_OFFSET);

volatile uint32_t* DMA_C0SrcAddr = (volatile uint32_t*)0x2000c100ul;
volatile uint32_t* DMA_C0DstAddr = (volatile uint32_t*)0x2000c104ul;
volatile uint32_t* DMA_C0LLi =     (volatile uint32_t*)0x2000c108ul;
volatile uint32_t* DMA_C0Control = (volatile uint32_t*)0x2000c10Cul;
volatile uint32_t* DMA_C0Config =  (volatile uint32_t*)0x2000c110ul;

const union bflb_dma_lli_control_s default_fast_rom_dma_control = {.bits = {
    .TransferSize = 0,
    .SBSize       = DMA_BURST_INCR8,
    .dst_min_mode = 0,
    .DBSize       = DMA_BURST_INCR8,
    .dst_add_mode = 0,
    .SWidth       = DMA_DATA_WIDTH_16BIT,
    .reserved_20  = 0,
    .DWidth       = DMA_DATA_WIDTH_16BIT,
    .fix_cnt      = 0,
    .SLargerD     = 0,
    .SI           = 1,
    .DI           = 0,
    .Prot         = 0,
    .I            = 0,
}};

// Keep the lli pool out of cache so we don't have to worry about cleaning / invalidating it
#define FASTROM_LLIPOOL_COUNT   (16)
static ATTR_NOCACHE_RAM_SECTION struct bflb_dma_channel_lli_pool_s fastrom_llipool[FASTROM_LLIPOOL_COUNT];

#define FASTROM_BUF_SIZE        (4096) // enough to hold a 1k byte input buffer
static uint16_t fastrom_buf[FASTROM_BUF_SIZE];

#define FASTROM_CLOCK_BUF_SIZE  (64)
static uint16_t clock_buf[FASTROM_CLOCK_BUF_SIZE];
static ATTR_NOCACHE_RAM_SECTION struct bflb_dma_channel_lli_pool_s clock_lli[2];

static int init_linked_list(void* srcptr, uint32_t count, struct bflb_dma_channel_lli_pool_s* llipool, uint32_t poolcount);

void init_fastrom(void) {
    // Sets up the final clock-only portion of each transfer
    for (int i = 0; i < FASTROM_CLOCK_BUF_SIZE; i++) {
        bool clkhigh = ((i % 2) == 0);

        clock_buf[i] = (clkhigh ? TCK_HIGH : TCK_LOW)
            | TMS_LOW
            | TDI_LOW;
    }

    bflb_l1c_dcache_clean_invalidate_range(clock_buf, sizeof(uint16_t) * FASTROM_CLOCK_BUF_SIZE);

    clock_lli[0].dst_addr = DMA_ADDR_WO_TDR;
    // clock_lli[1].dst_addr = DMA_ADDR_WO_TDR;
    clock_lli[0].src_addr = (uint32_t)clock_buf;
    // clock_lli[1].src_addr = (uint32_t)clock_buf;
    clock_lli[0].nextlli = 0;
    // clock_lli[0].nextlli = (uint32_t)(&clock_lli[1]);
    // clock_lli[1].nextlli = 0;
    union bflb_dma_lli_control_s temp_control = default_fast_rom_dma_control;
    temp_control.bits.TransferSize = FASTROM_CLOCK_BUF_SIZE;
    temp_control.bits.I = 1; // set the final transfer interrupt high
    clock_lli[0].control = temp_control;
    // clock_lli[1].control = temp_control;
}

void create_latchmode_array(uint8_t* indata, uint16_t* outdata, uint32_t datalen) {

    // Assumes that outdata is at least datalen * 4 long (4 transfers per byte at 2 bits per transfer)
    uint8_t new_byte = 0;
    uint16_t new_sample = 0;
    for (uint32_t i = 0; i < (4*datalen); i++) {
        // clock high on even-indexed ticks, low on odd
        new_sample =  ((i % 2) == 0) ? TCK_HIGH : TCK_LOW;

        unsigned int shift = 2*(i % 4);

        if (shift == 0) { // 2 bits per sample => grab new byte every 4 ticks
            new_byte = indata[i >> 2];
        }

        new_sample |= (new_byte & (1 << shift)) ? TDI_HIGH : TDI_LOW;
        new_sample |= (new_byte & (2 << shift)) ? TMS_HIGH : TMS_LOW;

        outdata[i] = new_sample;
    }
}


int fast_rom_send_data_packet(uint8_t* data, uint32_t datalen){
    union bflb_dma_lli_control_s temp_control;

    struct bflb_device_s *wo;
    struct bflb_device_s *dma0_ch0;

    if(data == NULL) return -1;

    uint32_t sentbytes = (datalen < (FASTROM_BUF_SIZE/4)) ? datalen : (FASTROM_BUF_SIZE/4);
    // fill the fastrom buffer
    create_latchmode_array(data, fastrom_buf, sentbytes);
    bflb_l1c_dcache_clean_invalidate_range(fastrom_buf, sizeof(uint16_t) * (sentbytes*4));

    // We need to split linked list dma nodes with at most 4064 samples per nodes
    // The final node can reach 4095 (maximum count in the dma length register)
    // but all previous nodes have a lower limit. Maybe it needs to grab the linked
    // list header? Not mentioned in the reference manual but it's in the SDK code.

    if(init_linked_list(fastrom_buf, (sentbytes*4), fastrom_llipool, FASTROM_LLIPOOL_COUNT) < 0) {
        return -1;
    }

    dma0_ch0 = bflb_device_get_by_name("dma0_ch0");
    wo       = bflb_device_get_by_name("wo");

    enable_fast_dma();
    // Send a start byte with a few prior clocks, then send the data
    *DMA_C0SrcAddr = (uint32_t)preamble_array;
    *DMA_C0DstAddr = DMA_ADDR_WO_TDR;
    temp_control = default_fast_rom_dma_control;
    temp_control.bits.TransferSize = PREAMBLE_ARRAY_LENGTH;
    *DMA_C0Control = temp_control.WORD;
    *DMA_C0LLi = (uint32_t)fastrom_llipool;

    bool timeout = false;
    enable_fast_pins();
#if FASTROM_SEND_CRITICAL
    taskENTER_CRITICAL();
#endif
    bflb_dma_channel_start(dma0_ch0);
    uint64_t start = bflb_mtimer_get_time_ms();
    while (bflb_dma_channel_isbusy(dma0_ch0)) {
        if((bflb_mtimer_get_time_ms() - start) > 500) {
            timeout = true;
            break;
        }
    }
    // The WO FIFO still holds the last samples here, so an underflow flag now means the DMA
    // fell behind mid-packet (not the normal drain at the end).
    fastrom_last_wo_status = getreg32(wo->reg_base + GLB_GPIO_CFG143_OFFSET);
#if FASTROM_SEND_CRITICAL
    taskEXIT_CRITICAL();
#endif

    bflb_dma_channel_stop(dma0_ch0);

    // now wait until fifo is empty to know that the gpio stopped
    while(bflb_wo_get_fifo_available_cnt(wo) < 128){
        if((bflb_mtimer_get_time_ms() - start) > 500) {
            timeout = true;
            break;
        }
    }

    disable_fast_pins();

    return (timeout ? -2 : sentbytes);
}

static int init_linked_list(void* srcptr, uint32_t count, struct bflb_dma_channel_lli_pool_s* llipool, uint32_t poolcount)
{
    uint32_t remaining_xfer = count;
    uint32_t poolused = 0;

    if((poolcount == 0) || (count == 0) || (srcptr == NULL) || (llipool == NULL)) {
        return -1;
    }

    uint32_t maxtransfersize = 4095 + ((poolcount - 1) * 4064);
    if(count > maxtransfersize) {
        return -1;
    }

    while (remaining_xfer > 0) {
        bool final_xfer;
        uint32_t this_xfer_size;
        if(remaining_xfer > 4095) {
            final_xfer = false;
            this_xfer_size = 4064;
        } else {
            final_xfer = true;
            this_xfer_size = remaining_xfer;
        }

        llipool[poolused].dst_addr = DMA_ADDR_WO_TDR;
        llipool[poolused].src_addr = (uint32_t)srcptr;
        llipool[poolused].nextlli = 0;
        if(poolused >= 1) {
            // set previous pointer to this one
            llipool[poolused-1].nextlli = (uint32_t) (&llipool[poolused]);
        }
        union bflb_dma_lli_control_s temp_control = default_fast_rom_dma_control;
        temp_control.bits.TransferSize = this_xfer_size;
        llipool[poolused].control = temp_control;

        // link to the clock linked list if we have completed our data
        if(final_xfer) {
            llipool[poolused].nextlli = (uint32_t)clock_lli;
        }

        remaining_xfer -= this_xfer_size;
        // next node continues where this one ends (transfers are 16-bit samples)
        srcptr = (uint16_t*)srcptr + this_xfer_size;
        poolused++;
    }
    return 0;
}

// void enable_clock() {
//     // creates a looping linked list which should send alternating clock bits forever
//     bool clkhigh = true;
//     for (int i = 0; i < 128; i++) {
//         clock_buf[i] = (clkhigh ? TCK_HIGH : TCK_LOW)
//             | TMS_LOW
//             | TDI_LOW;

//         clkhigh = !clkhigh;
//     }
//     //
//     // FOR TEST PURPOSES only sends for 1 second
//     uint32_t control =
//         (1 << 26) | // Source increment
//         (1 << 21) | // Destination width = 16bit
//         (1 << 18) | // Source width = 16bit
//         (2 << 15) | // Destination burst size = 8
//         (2 << 12) | // Source burst size = 8
//         128; // Number of transfers

//     bflb_l1c_dcache_clean_invalidate_range(clock_buf, sizeof(uint16_t) * 128);

//     clock_lli[0].src_addr = (uint32_t)clock_buf;
//     clock_lli[0].dst_addr = DMA_ADDR_WO_TDR;
//     clock_lli[0].nextlli = (uint32_t)(&(clock_lli[1]));
//     clock_lli[0].control.WORD = control;

//     clock_lli[1].src_addr = (uint32_t)clock_buf;
//     clock_lli[1].dst_addr = DMA_ADDR_WO_TDR;
//     clock_lli[1].nextlli = (uint32_t)(&(clock_lli[0]));
//     clock_lli[1].control.WORD = control;

//     enable_fast_pins();
//     enable_fast_dma();

//     *DMA_C0SrcAddr = (uint32_t)clock_buf;
//     *DMA_C0DstAddr = DMA_ADDR_WO_TDR;
//     *DMA_C0LLi = (uint32_t)clock_lli;
//     *DMA_C0Control = control;

//     struct bflb_device_s *dma0_ch0;
//     dma0_ch0 = bflb_device_get_by_name("dma0_ch0");
//     bflb_dma_channel_start(dma0_ch0);

//     delay(1000);

//     bflb_dma_channel_stop(dma0_ch0);
//     disable_fast_pins();
// }
static uint32_t prev_tms_cfg;
static uint32_t prev_tck_cfg;
static uint32_t prev_tdi_cfg;

void enable_fast_pins() {
    struct bflb_wo_cfg_s wo_cfg = {
        .code_total_cnt = 2,
        .code0_first_cnt = 0,
        .code1_first_cnt = 2,
        .code0_first_level = 1,
        .code1_first_level = 1,
        .idle_level = 0,
        .fifo_threshold = FASTROM_WO_FIFO_THRESHOLD,
        .mode = WO_MODE_SET_CLR,
    };

    struct bflb_device_s *wo;
    // save previous configuration settings
    prev_tms_cfg = *PIN_CONFIG_TMS;
    prev_tck_cfg = *PIN_CONFIG_TCK;
    prev_tdi_cfg = *PIN_CONFIG_TDI;

    wo = bflb_device_get_by_name("wo");
    bflb_wo_init(wo, &wo_cfg);
    bflb_wo_pin_init(wo, 0, WO_MODE_SET_CLR);
    bflb_wo_pin_init(wo, 1, WO_MODE_SET_CLR);
    bflb_wo_pin_init(wo, 3, WO_MODE_SET_CLR);
    bflb_wo_enable_dma(wo);
    bflb_wo_clear_fifo(wo);
    bflb_wo_int_clear(wo, WO_INT_END);
    bflb_wo_int_clear(wo, WO_INT_FER);
    bflb_wo_int_unmask(wo, WO_INT_END);
    bflb_wo_int_unmask(wo, WO_INT_FER);
}

void enable_fast_dma() {
    struct bflb_dma_channel_config_s dma_cfg = {
        .direction = DMA_MEMORY_TO_PERIPH,
        .src_req = DMA_REQUEST_NONE,
        .dst_req = DMA_REQUEST_WO,
        .src_addr_inc = DMA_ADDR_INCREMENT_ENABLE,
        .dst_addr_inc = DMA_ADDR_INCREMENT_DISABLE,
        .src_burst_count = DMA_BURST_INCR8,
        .dst_burst_count = DMA_BURST_INCR8,
        .src_width = DMA_DATA_WIDTH_16BIT,
        .dst_width = DMA_DATA_WIDTH_16BIT,
    };

    struct bflb_device_s *dma0_ch0;
    dma0_ch0 = bflb_device_get_by_name("dma0_ch0");
    bflb_dma_channel_tcint_mask(dma0_ch0, 1);
    bflb_dma_channel_init(dma0_ch0, &dma_cfg);
}

void disable_fast_pins() {
    *PIN_CONFIG_TMS = prev_tms_cfg;
    *PIN_CONFIG_TCK = prev_tck_cfg;
    *PIN_CONFIG_TDI = prev_tdi_cfg;
}

