/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Data Watchpoint and Trace unit (DWT, 0xE0001000), one per core: four comparators that watch data or instruction
 * addresses and raise the DebugMonitor exception. A store through a null pointer goes to the boot ROM, which ignores
 * it; with this unit firmware can notice it all the same.
 *
 * Measured on an AP30 (MUNIX T32, core A): DWT_CTRL 0x4F000000 (four comparators for watchpoints only: no trace, no
 * trigger outputs, no cycle or profiling counters; Cortex-M3 r2p0 TRM table 8-1), masks up to 15 bits, stores of every
 * size and loads caught, an event at too low a priority lost, everything but DWT_COMP cleared by a reset. The rest
 * is from the ARMv7-M Architecture Reference Manual, C1.8. Core B is taken to have the same unit (not measured).
 */
#include "cpu_int.h"
#include "../emu_int.h"

#define DWT_CTRL_VALUE 0x4F000000u
#define DWT_MASK_MAX   15u
#define FN_MATCHED     (1u << 24)
#define DEMCR_TRCENA   (1u << 24)

static uint32_t span(const core_t *c, int i) { return (1u << c->dwt[i].mask) - 1; }

/* after a change of the unit's registers: what each comparator watches; the inline RAM paths look again */
void dwt_update(core_t *c)
{
    c->dwt_rd = c->dwt_wr = c->dwt_pc = 0;
    if (c->demcr & DEMCR_TRCENA)
        for (int i = 0; i < DWT_COMPS; i++) {
            unsigned fn = c->dwt[i].fn & 15, bit = 1u << i;
            if (fn == 5 || fn == 7) c->dwt_rd |= (uint8_t)bit;
            if (fn == 6 || fn == 7) c->dwt_wr |= (uint8_t)bit;
            if (fn == 4) c->dwt_pc |= (uint8_t)bit;
            if (fn && fn - 4 > 3)                /* trace packets, trigger outputs: this unit has neither */
                emu_hwwarn(c->emu, "dwt-function", "%s: DWT_FUNCTION%d = %u needs trace or trigger outputs, which the AP30's "
                           "DWT doesn't have: does nothing here (pc 0x%08x)", c->name, i, fn, c->insn_pc);
            if (fn && (c->dwt[i].comp & span(c, i)))
                emu_hwwarn(c->emu, "dwt-alignment", "%s: DWT_COMP%d = 0x%08x is not a multiple of its range of 0x%x bytes: "
                           "unpredictable (pc 0x%08x)", c->name, i, c->dwt[i].comp, span(c, i) + 1, c->insn_pc);
        }
    c->data_size = c->data2_size = c->fetch_size = 0;
    c->arb = true;                               /* out of the run loops: a watched instruction address is seen by steps */
}

/* does a watch need to see the accesses to [base, base + size)? Loads, and stores if the memory takes them */
bool dwt_covers(const core_t *c, uint32_t base, uint32_t size, bool writable)
{
    unsigned on = c->dwt_rd | (writable ? c->dwt_wr : 0);
    for (int i = 0; on >> i; i++)
        if ((on >> i & 1) && c->dwt[i].comp <= base + (size - 1) && base <= c->dwt[i].comp + span(c, i)) return true;
    return false;
}

static void matched(core_t *c, int i, const char *what, uint32_t addr, unsigned delay)
{
    c->dwt[i].fn |= FN_MATCHED;
    if (c->dwt_said < 20) {
        c->dwt_said++;
        emu_log(c->emu, LOG_INFO, "%s: watchpoint %d: %s 0x%08x by pc 0x%08x lr 0x%08x%s", c->name, i, what, addr, c->insn_pc,
                c->r[14], c->dwt_said == 20 ? " (more are not logged)" : "");
    }
    cpu_late(c, LATE_WATCH, delay);
}

/* a data access of the core; the event comes at once behind a load and a store that is waited for, a few cycles later
 * behind a buffered store (T32: 1 and 3 instructions) */
void dwt_data(core_t *c, uint32_t addr, int size, bool write)
{
    unsigned on = write ? c->dwt_wr : c->dwt_rd;
    uint32_t last = addr + (uint32_t)size - 1;
    for (int i = 0; on >> i; i++)
        if ((on >> i & 1) && addr <= c->dwt[i].comp + span(c, i) && last >= c->dwt[i].comp)
            matched(c, i, write ? "store at" : "load at", addr, write && !(c->actlr & ACTLR_DISDEFWBUF) ? (unsigned)timing_use(c->emu, TM_WATCH_DELAY, TM(c->emu, WATCH_DELAY) * PS_PER_S / c->hz) : 0);
}

/* an instruction that was executed */
void dwt_insn(core_t *c, uint32_t pc)
{
    for (int i = 0; c->dwt_pc >> i; i++)
        if ((c->dwt_pc >> i & 1) && (pc & ~span(c, i)) == c->dwt[i].comp) matched(c, i, "instruction at", pc, 0);
}

void dwt_reset(core_t *c)
{
    for (int i = 0; i < DWT_COMPS; i++) c->dwt[i].fn = 0;
    c->demcr = c->dfsr = 0;
    c->dhcsr_reset = true;
    c->late = 0;
    dwt_update(c);
}

static uint32_t dwt_read(void *ctx, core_t *acc, uint32_t off, int size)
{
    static const uint8_t id[12] = { 0x04, 0, 0, 0, 0x02, 0xB0, 0x3B, 0, 0x0D, 0xE0, 0x05, 0xB1 };
    core_t *c = ctx;
    uint32_t v = 0;
    unsigned i = (off - 0x20) >> 4;
    (void)acc;
    if (c->emu->no_dwt || !cpu_privileged(c)) { c->bus_err = true; return 0; }
    if (off >= 0xFD0) v = id[(off - 0xFD0) >> 2];
    else if (!(c->demcr & DEMCR_TRCENA))         /* unknown values in the architecture */
        emu_hwwarn(c->emu, "dwt-off", "%s: DWT register +0x%03x used while DEMCR.TRCENA is 0: reads as 0, writes are lost here "
                   "(pc 0x%08x)", c->name, off, c->insn_pc);
    else if (off < 4) v = DWT_CTRL_VALUE;
    else if (off >= 0x20 && i < DWT_COMPS)
        switch (off & 0xC) {
        case 0x0: v = c->dwt[i].comp; break;
        case 0x4: v = c->dwt[i].mask; break;
        case 0x8: v = c->dwt[i].fn; c->dwt[i].fn &= ~FN_MATCHED; break;
        }
    return size == 4 ? v : v >> (off & 3) * 8 & (size == 2 ? 0xFFFFu : 0xFFu);
}

static void dwt_write(void *ctx, core_t *acc, uint32_t off, uint32_t v, int size)
{
    core_t *c = ctx;
    unsigned i = (off - 0x20) >> 4;
    (void)acc;
    if (c->emu->no_dwt || !cpu_privileged(c)) { c->bus_err = true; return; }
    if (size != 4) {
        emu_hwwarn(c->emu, "dwt-size", "%s: DWT register +0x%03x written with %d bits: only words are defined, lost here "
                   "(pc 0x%08x)", c->name, off, size * 8, c->insn_pc);
        return;
    }
    if (!(c->demcr & DEMCR_TRCENA)) { (void)dwt_read(ctx, acc, off, 4); return; }
    if (off < 0x20 || i >= DWT_COMPS) return;    /* no counters */
    switch (off & 0xC) {
    case 0x0: c->dwt[i].comp = v; break;
    case 0x4: c->dwt[i].mask = v & DWT_MASK_MAX; break;   /* 0x1F reads back as 15 (T32) */
    case 0x8:
        if (v & 1u << 8)                         /* DATAVMATCH: an option of the core, not tried on the device */
            emu_log(c->emu, LOG_WARN, "%s: DWT_FUNCTION%u: comparing data values is not modelled, the bit reads as 0 (pc 0x%08x)",
                    c->name, i, c->insn_pc);
        c->dwt[i].fn = (c->dwt[i].fn & FN_MATCHED) | (v & 15);
        break;
    default: return;
    }
    dwt_update(c);
}

device_t *dwt_device(core_t *c)
{
    static device_t devs[2];
    device_t *d = &devs[c->id & 1];
    d->name = "dwt";
    d->base = 0xE0001000u;
    d->size = 0x1000;
    d->ctx = c;
    d->read = dwt_read;
    d->write = dwt_write;
    return d;
}
