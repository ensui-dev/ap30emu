/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Core types shared by every part of the emulator.
 *
 * Time: one global clock in picoseconds (uint64_t: ~213 days). Each core runs
 * ahead of the global clock by at most one quantum and keeps its own local
 * time; devices read the accessing core's local time.
 */
#ifndef AP30EMU_EMU_H
#define AP30EMU_EMU_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef uint64_t emu_time_t;                     /* picoseconds */
#define PS_PER_US   1000000ull
#define PS_PER_MS   1000000000ull
#define PS_PER_S    1000000000000ull

typedef struct emu emu_t;
typedef struct core core_t;

/* ---- devices ------------------------------------------------------------- */
/* A memory-mapped device. Offsets are relative to `base`; size is 1, 2 or 4.
 * A device signals a bus error with bus_error(core). */
typedef struct device {
    const char *name;
    uint32_t base, size;
    void *ctx;
    uint32_t (*read)(void *ctx, core_t *c, uint32_t off, int size);
    void (*write)(void *ctx, core_t *c, uint32_t off, uint32_t val, int size);
    unsigned trace_id;                           /* index into the trace filter */
    bool in_reset;                               /* held by its CRU software reset: stores are lost (soc_soft_resets) */
    bool lost_noted;                             /* a lost store was logged since the reset */
    uint8_t clock_gate;                          /* that gate: 16 * CLKGATE register + bit */
    bool clock_off;                              /* its bus clock is off (CRU CLKGATE): stores are lost (soc_clock_gates) */
} device_t;

/* ---- events ---------------------------------------------------------------- */
typedef void (*event_fn)(emu_t *e, void *arg);
typedef struct event {
    emu_time_t when;
    event_fn fn;
    void *arg;
    int heap_index;                              /* -1 when not queued */
    unsigned order;                              /* among events of the same moment */
} event_t;

void event_init(event_t *ev, event_fn fn, void *arg);
/* an event of the host (input script), not of the machine: left out of save states */
void event_host(event_t *ev);
void event_schedule(emu_t *e, event_t *ev, emu_time_t when);
void event_cancel(emu_t *e, event_t *ev);
static inline bool event_queued(const event_t *ev) { return ev->heap_index >= 0; }

/* ---- interrupts ------------------------------------------------------------ */
#define IRQ_LINES 64                             /* NVIC lines implemented per core */
void irq_set(emu_t *e, unsigned line, bool level);   /* level-sensitive line to both cores */
void irq_set_core(emu_t *e, unsigned core, unsigned line, bool level);   /* to one core only (mailbox) */

/* ---- logging ----------------------------------------------------------------- */
enum { LOG_ERR, LOG_WARN, LOG_INFO, LOG_DEBUG };
void emu_log(emu_t *e, int level, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
/* "real hardware would corrupt / hang here": counted, listed at exit, fatal with --strict */
void emu_hwwarn(emu_t *e, const char *key, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
/* access to a block with its bus clock off, not in reset: a hardware warning; true = the store is lost */
bool emu_clock_off(emu_t *e, const device_t *d, uint32_t off, uint32_t v, bool write, uint32_t pc);
/* a store to a block held in its software reset is lost: logged once per reset (*noted) */
void emu_reset_store(emu_t *e, bool *noted, const char *name, uint32_t off, uint32_t v, uint32_t pc);

emu_time_t emu_now(const emu_t *e);
emu_time_t core_now(const core_t *c);

/* end the current scheduling step no later than t (an event or a newly running core needs it) */
void emu_shrink_step(emu_t *e, emu_time_t t);
/* a sleeping core was woken (interrupt, event): it resumes at the waker's time, interleaving resumes */
void emu_core_woken(emu_t *e, core_t *c);

/* system reset request (AIRCR.SYSRESETREQ, watchdog, CRU global reset) */
void emu_request_reset(emu_t *e, const char *why);
/* the same as a power cut and power-on: RAM loses its contents, the cards restart (--power-cut) */
void emu_request_power_cycle(emu_t *e, const char *why);

#endif
