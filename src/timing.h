/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * The player's timings: one table with a name, the AP30's value, how well it is known and where it comes from. The
 * models read TM(emu, ID); --set, --timing, the configuration's [timing] and the input script's `set` change it.
 * Times are in picoseconds; other units are plain numbers. Same values, same run: nothing here depends on the host.
 */
#ifndef AP30EMU_TIMING_H
#define AP30EMU_TIMING_H

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

struct emu;

typedef enum {
    TM_WATCH_DELAY, TM_BUS_FAULT_DELAY,
    TM_PLL_LOCK, TM_APB_SETTLE, TM_AUDIO_PLL_LOCK, TM_PD_HIGH_DOWN, TM_PD_HIGH_UP,
    TM_INT_READ, TM_INT_GAP, TM_INT_WRITE, TM_INT_WRITE_SECTOR, TM_INT_PAUSE, TM_INT_PAUSE_EVERY, TM_INT_PAUSE_SEED, TM_INT_TIDY_AFTER, TM_INT_TIDY, TM_INT_TIDY_REST,
    TM_SD_READ, TM_SD_READ_HS, TM_SD_READ_CLOCKS, TM_SD_READ_REGION, TM_SD_READ_WAKE, TM_SD_WAKE_AFTER, TM_SD_READ_AGAIN, TM_SD_READ_PLACE, TM_SD_READ_WRITTEN, TM_SD_READ_LOW, TM_SD_READ_PAGE, TM_SD_GAP,
    TM_SD_WRITE, TM_SD_WRITE_SECTOR, TM_SD_PAUSE, TM_SD_PAUSE_EVERY, TM_SD_PAUSE_SEED,
    TM_ADC, TM_KEY_SETTLE, TM_KEY_BOUNCE, TM_KEY_NOISE, TM_WHEEL_BOUNCE, TM_SCAN, TM_SLEEP_OUT, TM_PANEL_RESET, TM_BACKLIGHT_MIN,
    TM_SYNTH, TM_HIFIACC, TM_USB_LEVEL, TM_DAC_RAMP, TM_DAC_RESUME,
    TM_LOADER_UART, TM_BOOT_ROM, TM_I2C_RISE,
    TM_BT_START, TM_BT_FIRST, TM_BT_FOUND, TM_BT_SCAN, TM_BT_LINK, TM_BT_RELINK, TM_BT_NOLINK, TM_BT_ANSWER,
    TM_PC_DEBOUNCE, TM_PC_RESET, TM_PC_RECOVERY, TM_PC_RETRY, TM_VBUS_FALL, TM_PULL_SUSPEND,
    TM_COUNT
} timing_id_t;

#define TM(e, id) ((e)->tm[TM_##id])
/* the same where the value is applied: counted for --timing-report, with the time it takes (a time's own by default) */
#define TM_USE(e, id) timing_use(e, TM_##id, (e)->tm[TM_##id])
uint64_t timing_use(struct emu *e, timing_id_t id, uint64_t ps);      /* returns the entry's value */
const char *timing_name(unsigned i);
const char *timing_known(unsigned i);
#define TM_OFF UINT64_MAX                        /* "off", where an entry allows it */

void timing_defaults(uint64_t *tm);
/* NAME VALUE. VALUE: 2ms, 40us, 550ns (times) or a plain number; x3 = three times the AP30's; default; off (some).
 * NAME may be a group (storage.microsd), with xN or default. 0, or -1 with a message */
int timing_set(uint64_t *tm, const char *name, const char *value, char *err, int errlen);
int timing_set_pair(uint64_t *tm, const char *pair, char *err, int errlen);          /* "NAME=VALUE" */
int timing_preset(uint64_t *tm, const char *names, char *err, int errlen);           /* "slow-card,flash-pauses" */
void timing_list(const uint64_t *tm, FILE *f);
uint64_t timing_default(unsigned i);            /* the AP30's value of entry i */
void timing_describe(const uint64_t *tm, unsigned i, char *out, size_t n);   /* "screen.scan 20ms" */
bool timing_changed(const uint64_t *tm);         /* anything not the AP30's? */
/* the values that differ from `than` (0 = the AP30's), a log line each; how many */
unsigned timing_log(struct emu *e, const uint64_t *than, const char *what);
/* hand the values on to the models that keep their own copy (the cards); after every change */
void timing_apply(struct emu *e);

#endif
