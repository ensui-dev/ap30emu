/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* What a run is counted by for --report and --expect (src/front/report.c). Counters only: nothing in the machine reads
   them, and they aren't part of saved states. */
#ifndef AP30EMU_FIGURES_H
#define AP30EMU_FIGURES_H

#include <stdbool.h>
#include <stdint.h>
#include "timing.h"

typedef struct figures {
    uint64_t idle[2];                            /* ps each core was not executing */
    struct {
        uint64_t commands, active, since, prog_since, slowest_prog;   /* active: a command, data or programming under way */
        bool on, prog;
    } store[2];                                  /* 0 = microSD, 1 = internal */
    uint64_t underruns, gaps, gap_t0, longest_gap;   /* gaps: underruns that cut off sound */
    bool in_gap, sounded;
    uint64_t first_sound, sound_ps;
    struct { uint64_t count, ps, end; } used[TM_COUNT];   /* each timing: how often, how long, when the last one is over */
    void (*key)(void *arg);                      /* a key or wheel step is about to reach the player */
    void *key_arg;
} figures_t;

#endif
