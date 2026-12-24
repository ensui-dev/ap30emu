/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * AP30 panel controller (JD9853-class, MIPI DCS command set over an 8-bit
 * i8080 bus): native 240x320 portrait GRAM; with MADCTL 0xA0 the glass shows
 * controller columns 24..319 by rows 0..239 as a 296x240 landscape picture.
 * Vendor commands are accepted as opaque data. Sources: AP30 display_input.md
 * (§ Panel controller, § Panel init sequence, § Window), device measurements
 * from the MUNIX M4 runs (refresh ~63 Hz, scroll direction, idle mode, GRAM
 * kept in sleep).
 */
#ifndef AP30EMU_PANEL_H
#define AP30EMU_PANEL_H

#include "../emu.h"

#define PANEL_NATIVE_W 240
#define PANEL_NATIVE_H 320
#define SCREEN_W 296
#define SCREEN_H 240

typedef struct panel panel_t;

panel_t *panel_new(emu_t *e);
void panel_free(panel_t *p);
void panel_power_on(panel_t *p, emu_time_t t);   /* supply on: reset state, undefined picture memory */
void panel_reset_pin(panel_t *p, bool level, emu_time_t t);
/* one bus cycle: rs = 0 command, 1 data */
void panel_bus(panel_t *p, bool rs, uint8_t byte, emu_time_t t);
/* render the visible 296x240 area at time t as 0xRRGGBB (black when the display is off) */
void panel_render(panel_t *p, emu_time_t t, uint32_t *rgb);
/* true (default): the glass shows rows as the scan last copied them (tearing);
 * false: the glass shows GRAM as it is */
void panel_set_scan_model(panel_t *p, bool on);
/* the first time after t at which a whole scan pass is on the glass (in the blanking) */
emu_time_t panel_next_pass_end(panel_t *p, emu_time_t t);
bool panel_display_on(const panel_t *p);

#endif
