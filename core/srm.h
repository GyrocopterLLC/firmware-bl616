#pragma once

#include <stdint.h>

// Battery-backed save RAM (.srm) files.
//
// The FPGA decides when to save. It sends "open" (response 6, value 1), then the 512-byte blocks
// that changed (response 7), then "close" (response 6, value 0). It leaves 10 ms after "open" and after every
// block, which is the time available here to write to the card and to run other tasks.
//
// uart1_rx_task receives the saves, main_task loads games. Everything below is shared safely
// between the two.

#define SRM_BLOCK_SIZE 512

void srm_init();                        // call before the tasks start

///// main_task side /////

// Name of the save file for the running game. Saves are ignored while there is none.
// announce: show "Game saved" after each save. Failures are always shown.
void srm_set_target(const char *fname, uint32_t size, bool announce = true);
void srm_clear_target();

// Wait for a save in progress to end. Returns false if it didn't (it has a timeout of its own).
bool srm_wait_idle();

// Keeps uart1_rx_task away from the file system. Needed around code that uses files with
// interrupts off: waiting for a FatFs lock there would hang.
void srm_fs_lock();
void srm_fs_unlock();

///// uart1_rx_task side /////

void srm_rx_open();
void srm_rx_block(uint16_t block, const uint8_t *data);
void srm_rx_close();
void srm_rx_error();                    // a damaged frame was dropped during a save
void srm_rx_poll();                     // call when no data is waiting: ends a save that stalled
