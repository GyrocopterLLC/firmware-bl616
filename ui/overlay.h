#pragma once

extern int _overlay_on;
extern int overlay_on();
extern void overlay_cursor(int x, int y);
extern void dprint(const char *fmt, ...);
extern void overlay_printf(const char *fmt, ...);
extern void overlay_clear();
extern void overlay_status(const char *fmt, ...);
extern void overlay_message(const char *msg, int center);
extern void overlay(int state);     // turn overlay on/off

// Toast: a short message shown over the running game, without taking the joypads
// (core command 0x24, snestang only for now). Not shown while the menu overlay is on.
enum {
    TOAST_BG_BLACK = 0,         // black band behind the text
    TOAST_BG_NONE  = 1,         // text only, the game shows between the letters
    TOAST_BG_DIM2  = 2,         // game dimmed to 1/2 behind the text
    TOAST_BG_DIM4  = 3,         // game dimmed to 1/4 behind the text
};
extern void overlay_toast(const char *fmt, ...);    // row 1, 2 s, black background
// row: 0-27 (avoid 25-26, the logo); duration: 1/16 s units, 1-255 (0 hides the toast)
extern void overlay_toast_ex(int row, int duration, int bg, const char *fmt, ...);
extern bool overlay_toast_active();                 // true while a toast is on screen
