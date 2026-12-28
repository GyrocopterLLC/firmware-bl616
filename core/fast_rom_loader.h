#pragma once

#include <cstdint>


enum class DMA_BurstSize{
    BurstIncr1 = 0,
    BurstIncr4 = 1,
    BurstIncr8 = 2,
    BurstIncr16 = 3
};

enum class DMA_Width {
    Width8 = 0,
    Width16 = 1,
    Width32 = 2
};

enum class DMA_Direction {
    Memory_to_Memory      = 0,
    Memory_to_Periph      = 1,
    Periph_to_Memory      = 2,
    Periph_to_Periph      = 3
};

union DMA_ControlEntry {
    struct
    {
        uint32_t TransferSize : 12; /* [11: 0],        r/w,        0x0 */
        uint32_t SBSize       : 2;  /* [13:12],        r/w,        0x1 */
        uint32_t dst_min_mode : 1;  /* [   14],        r/w,        0x0 */
        uint32_t DBSize       : 2;  /* [16:15],        r/w,        0x1 */
        uint32_t dst_add_mode : 1;  /* [   17],        r/w,        0x0 */
        uint32_t SWidth       : 2;  /* [19:18],        r/w,        0x2 */
        uint32_t reserved_20  : 1;  /* [   20],       rsvd,        0x0 */
        uint32_t DWidth       : 2;  /* [22:21],        r/w,        0x2 */
        uint32_t fix_cnt      : 2;  /* [24:23],        r/w,        0x0 */
        uint32_t SLargerD     : 1;  /* [   25],        r/w,        0x0 */
        uint32_t SI           : 1;  /* [   26],        r/w,        0x1 */
        uint32_t DI           : 1;  /* [   27],        r/w,        0x1 */
        uint32_t Prot         : 3;  /* [30:28],        r/w,        0x0 */
        uint32_t I            : 1;  /* [   31],        r/w,        0x0 */
    } bits;
    uint32_t WORD;
};

union DMA_ConfigEntry {
    struct{
        uint32_t E            : 1; /* [    0],         r/w,        0x0 */
        uint32_t SrcPeriph    : 5; /* [ 5: 1],         r/w,        0x0 */
        uint32_t DstPeriph    : 5; /* [10: 6],         r/w,        0x0 */
        uint32_t FlowCntrl    : 3; /* [13:11],         r/w,        0x0 */
        uint32_t ErrorIntMsk  : 1; /* [   14],         r/w,        0x0 */
        uint32_t TermIntMsk   : 1; /* [   15],         r/w,        0x0 */
        uint32_t Lock         : 1; /* [   16],         r/w,        0x0 */
        uint32_t Active       : 1; /* [   17],           r,        0x0 */
        uint32_t Halt         : 1; /* [   18],         r/w,        0x0 */
        uint32_t reserved_19  : 1; /* [   19],       rsvd,         0x0 */
        uint32_t LLICounter   : 10;/* [29:20],           r,        0x0 */
        uint32_t reserved_30  : 2; /* [31:30],        rsvd,        0x0 */

    };
    uint32_t WORD;
};

constexpr DMA_ControlEntry control_default = {
    .bits
    {
        .TransferSize=0,
        .SBSize=1,
        .dst_min_mode=0,
        .DBSize=1,
        .dst_add_mode=0,
        .SWidth=2,
        .reserved_20=0,
        .DWidth=2,
        .fix_cnt=0,
        .SLargerD=0,
        .SI=1,
        .DI=1,
        .Prot=0,
        .I=0
    }
};




struct DMA_LinkedListEntry {
    uint32_t src_addr;
    uint32_t dst_addr;
    uint32_t nextlli;
    DMA_ControlEntry control;
};

#define PIN_TMS     (0)
#define PIN_TCK     (1)
#define PIN_TDI     (3)

void init_fastrom(void);
void create_latchmode_array(uint8_t* indata, uint16_t* outdata, uint32_t datalen);
int fast_rom_send_data_packet(uint8_t* data, uint32_t datalen);
// WO status (gpio_cfg143) captured when the last packet's DMA finished. If the FIFO
// underflowed mid-packet, the pins were parked at idle_level and the FPGA got wrong samples.
extern volatile uint32_t fastrom_last_wo_status;
bool fast_rom_last_underflow(void);
// void enable_clock();
void enable_fast_pins();
void enable_fast_dma();
void disable_fast_pins();
