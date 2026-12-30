/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Is the computer fast enough? Counts how the emulation keeps to real time in the window, and how fast it could go.
 * It only watches: the emulated times never depend on the computer, so nothing here changes a run.
 */
#ifndef AP30EMU_HOSTMON_H
#define AP30EMU_HOSTMON_H

#include "../emu_int.h"

#define HOSTMON_SLOTS 20                         /* half seconds: the last 10 s */
#define HOSTMON_LINES 14
#define HOSTMON_WIDTH 46

typedef struct {
    double speed;                                /* asked for: emulated seconds per second */
    uint64_t wall0, last_wall;                   /* ns */
    emu_time_t last_emu;
    uint64_t wall, busy;                         /* ns running (without pauses), ns of it spent emulating */
    emu_time_t emu;                              /* emulated in that time */
    double slot[HOSTMON_SLOTS];                  /* speed in each half second */
    unsigned nslots;
    uint64_t lost, last_lost, lost_at, longest;  /* ns given up because the computer was too slow; the spell in progress */
    unsigned spells;
    bool any;
    unsigned gaps;                               /* the sound device ran empty while the player was playing */
} hostmon_t;

void hostmon_init(hostmon_t *h, double speed, uint64_t wall, emu_time_t emu);
/* the time since the last tick doesn't count: a pause, a loaded state */
void hostmon_skip(hostmon_t *h, uint64_t wall, emu_time_t emu);
/* once per turn of the loop; `busy`: ns spent emulating in it */
void hostmon_tick(hostmon_t *h, uint64_t wall, emu_time_t emu, uint64_t busy);
/* the emulation was `ns` of real time behind and gave that up */
void hostmon_lost(hostmon_t *h, uint64_t wall, uint64_t ns);
bool hostmon_behind(const hostmon_t *h, uint64_t wall);      /* within the last second */
double hostmon_now(const hostmon_t *h);                      /* speed in the last half second, 0 = not known yet */
double hostmon_lowest(const hostmon_t *h);                   /* in the last 10 s */
double hostmon_could(const hostmon_t *h);                    /* the speed it would reach without waiting */
/* the panel's text; the number of lines */
unsigned hostmon_lines(const hostmon_t *h, const emu_t *e, uint64_t wall, char out[HOSTMON_LINES][HOSTMON_WIDTH]);
/* log lines at the end: `window` = real time was asked for; only trouble unless `all` */
void hostmon_report(const hostmon_t *h, emu_t *e, bool window, bool all);

#endif
