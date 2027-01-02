/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* The emulator instance: cores, memories, devices, event queue, options. */
#ifndef AP30EMU_EMU_INT_H
#define AP30EMU_EMU_INT_H

#include <stdio.h>
#include "timing.h"
#include "emu.h"
#include "bus.h"
#include "cpu/cpu.h"
#include "figures.h"

#define MAX_EVENTS   512
#define MAX_HWWARN   64

typedef struct soc soc_t;

typedef struct hwwarn {
    char key[48];
    unsigned count;
    char first[200];
} hwwarn_t;

/* where a debugger wants to stop (cpu/debug.c): the address, and the RAM behind it in each core's map */
#define DBG_POINTS 64
typedef struct { uint32_t addr, len; uint8_t kind; struct { ram_t *ram; uint32_t off; } at[2]; } dbg_point_t;

/* An access to a powered-down or unclocked block never ends. On an AP30 the watchdog ended a store to HIGHRAM without its bus clock
 * (MUNIX M3 device runs); the same is assumed for the others. An early M3 run was read as a mailbox access with PD_HIGH off that
 * outlasts the watchdog, which isn't proven: the domain was probably on, and a steady backlight can also be a reset loop. */
enum { BUS_HANG_WATCHDOG, BUS_HANG_HOLD };       /* the watchdog ends it; nothing but a reset from outside does */

enum { WARM_DEVICE, WARM_NO_GPIO, WARM_CLEAN };   /* emu_t.warm_reset */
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

    uint64_t tm[TM_COUNT];                       /* the player's timings (timing.h), read as TM(e, ID) */

    /* options */
    int log_level;
    bool strict;
    bool rom_fault;                              /* --rom-write fault: a store to the boot ROM is a bus error */
    bool rom_stop;                               /* --rom-write stop: it ends the run */
    uint8_t bus_hang;                            /* --bus-hang: does the watchdog end a hung bus access? BUS_HANG_* */
    bool unpowered_hang;                         /* --no-power hang: core A's access to PD_HIGH without power hangs */
    emu_time_t apb_until;                        /* the bus divider has just changed: stores to the I2C controllers are lost until then (clock.apb_settle) */
    uint8_t apb_next;                            /* which stores (cru_write): */
#define APB_I2C 0                                /* the I2C controllers' */
#define APB_NEXT 1                               /* and the next one in any block, unless a DSB comes before it */
#define APB_ONE_GRF 2                            /* only the next store, if it's the GRF's */
#define APB_ONE_ALL 3                            /* only the next store, in any block */
#define APB_ONE_ALL_DSB 4                        /* the same after a DSB: not the I2C controllers' */
    bool bus_hung;                               /* one hangs that the watchdog doesn't end: until a reset */
    event_t irq_event;                           /* the next late interrupt (core_t.irq_due) */
    uint8_t warm_reset;                          /* --warm-reset: what a reset by the firmware leaves as it was (soc.c) */
    bool no_dwt;                                 /* --dwt off: a core without watchpoints */
    bool no_jit;                                 /* --no-jit: interpreter only */
    uint8_t jit_hot;                             /* arrivals before compiling (0 = default; tests use 1) */
    bool ram_random;                             /* --ram-init random: RAM holds noise at power-on, as on a device */
    uint32_t ram_seed;
    FILE *logf;
    uint64_t trace_mask;                         /* --trace-dev: bit per device trace id */

    hwwarn_t hwwarn[MAX_HWWARN];
    unsigned nhwwarn;

    /* the debugger: dbg_stop returns when the user goes on (0 = none is connected) */
    void (*dbg_stop)(void *ctx, core_t *c, int why);
    void *dbg_ctx;
    dbg_point_t bp[DBG_POINTS], wp[DBG_POINTS];
    unsigned nbp, nwp;
    void (*uart_text)(void *arg, unsigned port, const char *s);   /* what the UARTs send, as the log shows it; "\n" ends a line */
    void *uart_text_arg;
    figures_t fig;                               /* counted for --report */
    struct symbols *symbols;                     /* --symbols: names for the addresses in the log (0 = none) */
    bool dbg_reset_halt;                         /* stop core A before its first instruction after the next reset */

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
