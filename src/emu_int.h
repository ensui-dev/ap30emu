/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* The emulator instance: cores, memories, devices, event queue, options. */
#ifndef AP30EMU_EMU_INT_H
#define AP30EMU_EMU_INT_H

#include <stdio.h>
#include "emu.h"
#include "bus.h"
#include "cpu/cpu.h"

#define MAX_EVENTS   512
#define MAX_HWWARN   64

typedef struct soc soc_t;

typedef struct hwwarn {
    char key[48];
    unsigned count;
    char first[200];
} hwwarn_t;

struct emu {
    core_t core[2];
    bus_map_t *map[2];
    soc_t *soc;

    emu_time_t now;                              /* global time: all cores have reached it */
    emu_time_t quantum;                          /* longest slice a core runs ahead */
    emu_time_t step_until;                       /* end of the step being run; lowered by emu_shrink_step */
    core_t *cur_core;                            /* the core being run (0 while events run) */
    event_t *heap[MAX_EVENTS];
    unsigned nheap;

    /* options */
    int log_level;
    bool strict;
    bool rom_fault;                              /* --rom-write fault: a store to the boot ROM is a bus error */
    bool rom_stop;                               /* --rom-write stop: it ends the run */
    bool no_dwt;                                 /* --dwt off: a core without watchpoints */
    unsigned dwt_delay;                          /* --dwt-delay: cycles from a buffered store to its watchpoint */
    int bus_fault_delay;                         /* --late-bus-faults: cycles to a buffered store's bus fault, < 0: at once */
    bool no_jit;                                 /* --no-jit: interpreter only */
    uint8_t jit_hot;                             /* arrivals before compiling (0 = default; tests use 1) */
    bool ram_random;                             /* --ram-init random: RAM holds noise at power-on, as on a device */
    uint32_t ram_seed;
    FILE *logf;
    uint64_t trace_mask;                         /* --trace-dev: bit per device trace id */

    hwwarn_t hwwarn[MAX_HWWARN];
    unsigned nhwwarn;

    void (*ram_sync)(emu_t *e, emu_time_t now);   /* apply due power-domain changes before a RAM access stalls */
    bool reset_pending;
    bool reset_power;                            /* the pending reset is a power cycle (--power-cut) */
    char reset_why[64];
    unsigned resets;
    bool stop;                                   /* stop the run loop (fatal condition or user) */
    int exit_code;
};

emu_t *emu_new(void);
void emu_free(emu_t *e);
/* run until global time `until` or e->stop */
void emu_run(emu_t *e, emu_time_t until);
void emu_report(emu_t *e);
/* run the pending events due at or before `t` */
void emu_events_until(emu_t *e, emu_time_t t);

#endif
