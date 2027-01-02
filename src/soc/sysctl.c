/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * GRF (0x50010000) and PMU (0x50020000).
 * GRF: RKNanoD TRM V1.0 ch4 (masked writes; read-only status registers;
 * GRF_CPU_ID reads the accessing core: core B reads 1, as measured).
 * PMU: ch5; PD_HIGH power switch with the measured settle times (down ~1.4 us,
 * up ~5 us); HIGHRAM loses its contents across a power-down (measured, M3);
 * PMU_SYS_REG0..3 in the always-on domain (REG3 = boot-slot marker).
 */
#include <stdlib.h>
#include <string.h>
#include "soc.h"

/* ---- GRF ---------------------------------------------------------------------------- */
static uint32_t grf_read(void *ctx, core_t *c, uint32_t off, int size)
{
    soc_t *s = ctx;
    (void)size;
    off &= ~3u;
    switch (off) {
    case 0xE0: case 0xE4: {
        core_t *k = &s->emu->core[off == 0xE0 ? 0 : 1];
        /* TRM order: bit 0 sleeping, 1 sleepdeep, 2 lockup, 3 halted. The device read 2 for core B idling in
         * WFI without SLEEPDEEP (M3 run): modelled with sleeping on bit 1, sleepdeep on bit 0 [inferred] */
        return (k->state == CORE_SLEEP ? 2u : 0) | ((k->state == CORE_SLEEP && (k->scr & 4)) ? 1u : 0) |
               (k->state == CORE_LOCKUP ? 4u : 0) | (k->state == CORE_HELD ? 8u : 0);
    }
    case 0xFC: return c->id;
    default: return off < 0x100 ? s->grf.reg[off / 4] : 0;
    }
}

static void grf_write(void *ctx, core_t *c, uint32_t off, uint32_t v, int size)
{
    soc_t *s = ctx;
    (void)c; (void)size;
    off &= ~3u;
    if (off >= 0x100 || off == 0xE0 || off == 0xE4 || off == 0xE8 || off == 0xFC) return;
    if (off == 0xF8 || off == 0x64) { s->grf.reg[off / 4] = v; return; }   /* 0x64 GRF_PVTM_CON1: 32 bits, no write enables [TRM] */
    uint32_t m = v >> 16, old = s->grf.reg[off / 4];
    uint32_t nv = (old & ~m) | (v & m & 0xFFFF);
    s->grf.reg[off / 4] = nv;
    if ((off == 0xB4 && ((old ^ nv) & 0x600u)) || (off == 0xB8 && ((old ^ nv) & 8u))) usbotg_role_changed(s);
    if (off == 0xC4 && ((old ^ nv) & 0xF040u)) {
        /* one more SRAM response cycle per access: bit 12 SYSRAM0, 13 SYSRAM1, 14 HIGHRAM0, 15 HIGHRAM1, 6 PMU-SRAM */
        s->sysram0->wait = (nv >> 12) & 1; s->sysram1->wait = (nv >> 13) & 1;
        s->highram0->wait = (nv >> 14) & 1; s->highram1->wait = (nv >> 15) & 1; s->pmusram->wait = (nv >> 6) & 1;
        for (int i = 0; i < 2; i++) s->emu->core[i].fetch_size = s->emu->core[i].data_size = s->emu->core[i].data2_size = 0;
        soc_cross_costs(s);
    }
    if (off == 0xC4 && ((old ^ nv) & (1u << 8)))
        emu_hwwarn(s->emu, "noc-remap", "GRF_INTER_CON0.noc_remap changed to %u (PMU-SRAM alias at 0 not modelled)",
                   (nv >> 8) & 1);
}

void grf_init(soc_t *s, device_t *d)
{
    d->name = "grf"; d->base = 0x50010000u; d->size = 0x10000; d->ctx = s;
    d->read = grf_read; d->write = grf_write;
}

/* GRF_USBPHY_CON0-8. CON0-3 and 6 as a player's firmware finds them after a power cut [measured: MUNIX T40; the TRM's reset values
 * of CON1, 2, 6 are 0xE001, 0x82A7, 4; whether the silicon or the boot ROM makes the difference isn't known], the others from TRM
 * ch4. CON6 bit 2: turn_off_diff_receiver (active low) */
static const uint16_t grf_usbphy_reset[9] = { 0x8518, 0xE007, 0x02A7, 0x0200, 0x0002, 0, 0x0005, 0x68C0, 0x0020 };

void grf_reset(soc_t *s)
{
    memset(&s->grf, 0, sizeof s->grf);
    s->grf.reg[0xC4 / 4] = 0x1;                  /* force_jtag = 1 */
    s->sysram0->wait = s->sysram1->wait = s->highram0->wait = s->highram1->wait = s->pmusram->wait = 0;
    s->grf.reg[0xF8 / 4] = 0xDDDDDDDDu;
    for (unsigned i = 0; i < 9; i++) s->grf.reg[0x80 / 4 + i] = grf_usbphy_reset[i];
    s->grf.reg[0xB8 / 4] = 0x8;                  /* GRF_UOC_CON2: utmi_idpullup on [measured: T40; TRM 0] */
}

/* ---- PMU ------------------------------------------------------------------------------ */
#define PD_HIGH (1u << 1)

static void highram_power(soc_t *s, bool on)
{
    ram_t *r[2] = { s->highram0, s->highram1 };
    for (int i = 0; i < 2; i++) {
        if (on && !r[i]->powered) {
            /* contents are lost across a power-down: fill with a pattern that is not zero */
            uint32_t x = 0x9E3779B9u;
            for (uint32_t k = 0; k < r[i]->size; k++) { x ^= x << 13; x ^= x >> 17; x ^= x << 5; r[i]->data[k] = (uint8_t)x; }
            ram_code_invalidate(r[i], 0, r[i]->size);
        }
        r[i]->powered = on;
    }
    for (int i = 0; i < 2; i++)
        s->emu->core[i].fetch_size = s->emu->core[i].data_size = s->emu->core[i].data2_size = 0;   /* drop cached regions */
}

static void pd_settle(emu_t *e, void *arg)
{
    soc_t *s = arg;
    (void)e;
    bool off = s->pmu.reg[0x0C / 4] & PD_HIGH;
    s->pmu.reg[0x10 / 4] = (s->pmu.reg[0x10 / 4] & ~PD_HIGH) | (off ? PD_HIGH : 0);
    highram_power(s, !off);
}

/* apply a PD_HIGH transition that is due at time `now` (a core runs ahead of the event queue by up to a
 * quantum; its own accesses must see the domain change at its local time) */
void pmu_sync(soc_t *s, emu_time_t now)
{
    if (event_queued(&s->pmu.pd_event) && now >= s->pmu.pd_event.when) {
        event_cancel(s->emu, &s->pmu.pd_event);
        pd_settle(s->emu, s);
    }
}

static void ram_sync_hook(emu_t *e, emu_time_t now) { pmu_sync(e->soc, now); }

static uint32_t pmu_read(void *ctx, core_t *c, uint32_t off, int size)
{
    soc_t *s = ctx;
    (void)size;
    pmu_sync(s, core_now(c));
    off &= ~3u;
    return off < 0x50 ? s->pmu.reg[off / 4] : 0;
}

static void pmu_write(void *ctx, core_t *c, uint32_t off, uint32_t v, int size)
{
    soc_t *s = ctx;
    (void)size;
    off &= ~3u;
    if (off >= 0x50 || off == 0x10) return;
    uint32_t old = s->pmu.reg[off / 4];
    s->pmu.reg[off / 4] = v;
    if (off == 0x0C && ((old ^ v) & PD_HIGH)) {
        bool down = v & PD_HIGH;
        emu_log(s->emu, LOG_DEBUG, "PMU: PD_HIGH power %s (PWRDN_CON 0x%08x -> 0x%08x, %s pc 0x%08x)",
                down ? "down" : "up", old, v, c->name, c->insn_pc);
        if (down && s->emu->core[1].state != CORE_HELD)
            emu_hwwarn(s->emu, "pdhigh-off-running", "PD_HIGH powered down while core B is not held in reset");
        emu_time_t dt = down ? TM_USE(s->emu, PD_HIGH_DOWN) : TM_USE(s->emu, PD_HIGH_UP);
        event_schedule(s->emu, &s->pmu.pd_event, core_now(c) + dt);
    }
}

void pmu_init(soc_t *s, device_t *d)
{
    d->name = "pmu"; d->base = 0x50020000u; d->size = 0x10000; d->ctx = s;
    d->read = pmu_read; d->write = pmu_write;
    event_init(&s->pmu.pd_event, pd_settle, s);
    s->emu->ram_sync = ram_sync_hook;
}

void pmu_reset(soc_t *s, bool power_on)
{
    event_cancel(s->emu, &s->pmu.pd_event);
    if (power_on) {
        memset(s->pmu.reg, 0, sizeof s->pmu.reg);
        highram_power(s, true);                  /* PD_HIGH powered at reset (the loader leaves it on) */
    }
}
