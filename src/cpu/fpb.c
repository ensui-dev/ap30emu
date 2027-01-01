/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Flash Patch and Breakpoint unit (FPB, 0xE0002000) and the ROM table that lists the debug units (0xE00FF000), one each per core.
 *
 * Measured on an AP30 (MUNIX T34, core A): the table marks SCS, DWT and FPB as present, ITM, TPIU and ETM as absent. How many
 * comparators the FPB has is not measured: six for instructions and two for literals, as the Cortex-M3 has it in every
 * configuration but the smallest, which has one DWT comparator and not the AP30's four. Registers: ARMv7-M Architecture
 * Reference Manual C1.11, Cortex-M3 r2p0 TRM 7.3. A reset clears the enable bits and keeps the rest (TRM; that a SYSRESETREQ
 * does so too is taken from the DWT). Core B is taken to have the same unit.
 *
 * Breakpoints work in the code region, where the AP30 has its RAM: the DebugMonitor exception comes before the instruction.
 * Remapping goes to addresses from 0x20000000 on, where the AP30 has no memory, so it can't be of use there: not modelled.
 */
#include "cpu_int.h"
#include "../emu_int.h"

#define FPB_CODE       6
#define FPB_LIT        2
#define FP_CTRL_VALUE  (FPB_LIT << 8 | FPB_CODE << 4)
#define FP_CTRL_ENABLE 1u
#define FP_CTRL_KEY    2u
#define FP_REMAP_SPT   (1u << 29)

_Static_assert(FPB_CODE + FPB_LIT == FPB_COMPS, "comparators");

static void fpb_update(core_t *c)
{
    c->fpb_on = 0;
    if (c->fpb_enable)
        for (int i = 0; i < FPB_COMPS; i++) {
            if (!(c->fpb_comp[i] & 1)) continue;
            if (i < FPB_CODE && c->fpb_comp[i] >> 30) c->fpb_on |= (uint8_t)(1u << i);
            else
                emu_hwwarn(c->emu, "fpb-remap", "%s: FP_COMP%d = 0x%08x remaps 0x%08x to 0x%08x, where the AP30 has no memory: does "
                           "nothing here (pc 0x%08x)", c->name, i, c->fpb_comp[i], c->fpb_comp[i] & 0x1FFFFFFCu,
                           (c->fpb_remap | FP_REMAP_SPT) + 4u * (unsigned)i, c->insn_pc);
        }
    c->arb = true;                               /* out of the run loops: breakpoints are seen by steps */
}

/* a breakpoint at this instruction, about to be executed? */
bool fpb_hit(const core_t *c, uint32_t pc)
{
    for (int i = 0; c->fpb_on >> i; i++)
        if ((c->fpb_on >> i & 1) && (pc & ~3u) == (c->fpb_comp[i] & 0x1FFFFFFCu) && (c->fpb_comp[i] >> 30 & (pc & 2 ? 2u : 1u)))
            return true;
    return false;
}

void fpb_reset(core_t *c)
{
    c->fpb_enable = false;
    for (int i = 0; i < FPB_COMPS; i++) c->fpb_comp[i] &= ~1u;
    fpb_update(c);
}

static uint32_t part(uint32_t v, uint32_t off, int size)
{
    return size == 4 ? v : v >> (off & 3) * 8 & (size == 2 ? 0xFFFFu : 0xFFu);
}

static uint32_t fpb_read(void *ctx, core_t *acc, uint32_t off, int size)
{
    static const uint8_t id[12] = { 0x04, 0, 0, 0, 0x03, 0xB0, 0x2B, 0, 0x0D, 0xE0, 0x05, 0xB1 };
    core_t *c = ctx;
    uint32_t v = 0;
    (void)acc;
    if (!cpu_privileged(c)) { c->bus_err = true; return 0; }
    if (off >= 0xFD0) v = id[(off - 0xFD0) >> 2];
    else if (off < 4) v = FP_CTRL_VALUE | (c->fpb_enable ? FP_CTRL_ENABLE : 0);
    else if (off < 8) v = c->fpb_remap | FP_REMAP_SPT;
    else if (off < 8 + 4 * FPB_COMPS) v = c->fpb_comp[(off - 8) >> 2];
    return part(v, off, size);
}

static void fpb_write(void *ctx, core_t *acc, uint32_t off, uint32_t v, int size)
{
    core_t *c = ctx;
    (void)acc;
    if (!cpu_privileged(c)) { c->bus_err = true; return; }
    if (size != 4) {
        emu_hwwarn(c->emu, "fpb-size", "%s: FPB register +0x%03x written with %d bits: only words are defined, lost here "
                   "(pc 0x%08x)", c->name, off, size * 8, c->insn_pc);
        return;
    }
    if (off < 4) {
        if (!(v & FP_CTRL_KEY)) return;          /* ignored without the key */
        c->fpb_enable = v & FP_CTRL_ENABLE;
    } else if (off < 8) c->fpb_remap = v & 0x1FFFFFE0u;
    else if (off < 8 + 4 * FPB_COMPS) c->fpb_comp[(off - 8) >> 2] = v & (off < 8 + 4 * FPB_CODE ? 0xDFFFFFFDu : 0x1FFFFFFDu);
    else return;
    fpb_update(c);
}

static uint32_t romtable_read(void *ctx, core_t *acc, uint32_t off, int size)
{
    static const uint32_t unit[6] = { 0xFFF0F003u, 0xFFF02003u, 0xFFF03003u, 0xFFF01002u, 0xFFF41002u, 0xFFF42002u };
    static const uint8_t cid[4] = { 0x0D, 0x10, 0x05, 0xB1 };
    core_t *c = ctx;
    uint32_t v = 0;
    (void)acc;
    if (!cpu_privileged(c)) { c->bus_err = true; return 0; }
    if (off < sizeof unit) v = unit[off >> 2] & ~(uint32_t)(off >> 2 == 1 && c->emu->no_dwt);
    else if (off >> 2 == 0xFCC >> 2) v = 1;      /* MEMTYPE: the system's memory is there too */
    else if (off >= 0xFF0) v = cid[(off - 0xFF0) >> 2];
    return part(v, off, size);
}

static void romtable_write(void *ctx, core_t *acc, uint32_t off, uint32_t v, int size)
{
    core_t *c = ctx;
    (void)acc; (void)off; (void)v; (void)size;
    if (!cpu_privileged(c)) c->bus_err = true;
}

device_t *fpb_device(core_t *c)
{
    static device_t devs[2];
    device_t *d = &devs[c->id & 1];
    d->name = "fpb"; d->base = 0xE0002000u; d->size = 0x1000; d->ctx = c;
    d->read = fpb_read; d->write = fpb_write;
    return d;
}

device_t *romtable_device(core_t *c)
{
    static device_t devs[2];
    device_t *d = &devs[c->id & 1];
    d->name = "debug ROM table"; d->base = 0xE00FF000u; d->size = 0x1000; d->ctx = c;
    d->read = romtable_read; d->write = romtable_write;
    return d;
}
