/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * CRU (0x40180000): PLL, mode, clock selects, gates, soft resets.
 * Registers: RKNanoD TRM V1.0 ch3.7; masked writes (bits 31:16 enable bits 15:0)
 * on APLL_CON0/1, MODE_CON, CLKSEL, CLKGATE and SOFTRST. Lock bit (APLL_CON1
 * bit 10): the TRM gives 1500 reference cycles as the maximum (ch3.10); the device
 * locked 48 -> 200 MHz in 82 us at a 4 MHz reference (MUNIX M4D), i.e. ~328 cycles.
 * Reset values are the TRM's; soc_boot's state is the loader's hand-off.
 */
#include <string.h>
#include "soc.h"

#define BASE 0x40180000u

static uint32_t masked(uint32_t old, uint32_t v)
{
    uint32_t m = v >> 16;
    return (old & ~m) | (v & m & 0xFFFF);
}

static uint32_t *reg_ptr(cru_t *r, uint32_t off, bool *is_masked)
{
    *is_masked = true;
    if (off == 0x00) return &r->apll_con[0];
    if (off == 0x04) return &r->apll_con[1];
    if (off == 0x08) { *is_masked = false; return &r->apll_con[2]; }
    if (off == 0x10) return &r->mode_con;
    if (off >= 0x14 && off <= 0x44) return &r->clksel[(off - 0x14) / 4];
    if (off == 0x50 || off == 0x54) { *is_masked = false; return &r->fracdiv[(off - 0x50) / 4]; }
    if (off >= 0x80 && off <= 0xA4) return &r->gate[(off - 0x80) / 4];
    if (off >= 0xC0 && off <= 0xCC) return &r->softrst[(off - 0xC0) / 4];
    if (off == 0xE0 || off == 0xE4) { *is_masked = false; return &r->stclk[(off - 0xE0) / 4]; }
    if (off == 0xF8) { *is_masked = false; return &r->glb_cnt_th; }
    return 0;
}

static uint32_t cru_read(void *ctx, core_t *c, uint32_t off, int size)
{
    soc_t *s = ctx;
    cru_t *r = &s->cru;
    bool m;
    uint32_t *p = reg_ptr(r, off & ~3u, &m), v = p ? *p : 0;
    if ((off & ~3u) == 0x04) {
        v &= ~(1u << 10);
        if (!(r->apll_con[1] & (1u << 14)) && core_now(c) >= r->lock_at) v |= 1u << 10;
    }
    (void)size;
    return v;
}

static void cru_write(void *ctx, core_t *c, uint32_t off, uint32_t v, int size)
{
    soc_t *s = ctx;
    cru_t *r = &s->cru;
    if (size != 4) { emu_hwwarn(s->emu, "cru-narrow-write", "CRU +0x%x written with a %d-byte store", off, size); }
    if (off == 0xF4) {
        if ((v & 0xFFFF) == 0xFDB9) emu_request_reset(s->emu, "CRU global soft reset");
        return;
    }
    bool m;
    uint32_t *p = reg_ptr(r, off, &m);
    if (!p) return;
    uint32_t old = *p, nv = m ? masked(old, v) : v;
    if (off == 0x04) nv &= ~(1u << 10);
    *p = nv;
    if (off <= 0x08 && old != nv) {
        uint32_t refdiv = r->apll_con[1] & 0x3F;
        if (!refdiv) refdiv = 1;
        /* (re)lock after power-down release or a factor change */
        emu_time_t lock = (emu_time_t)TM(s->emu, PLL_LOCK) * PS_PER_S / (24000000u / refdiv);
        timing_use(s->emu, TM_PLL_LOCK, lock);
        r->lock_at = core_now(c) + lock;
    }
    /* TRM 3.5: "when power on or changing PLL setting, we must force PLL into slow mode"; 3.10.1: bit 10 says it has locked.
     * The fraction (CON2) is left out: a small step, which the PLL follows */
    if (off <= 0x10 && (r->mode_con & 1) && !(r->apll_con[0] & (1u << 15))) {
        if (off <= 0x04 && old != nv)
            emu_hwwarn(s->emu, "pll-changed-in-use", "PLL changed (APLL_CON%u 0x%08x -> 0x%08x) while the system runs from it: the "
                       "TRM wants slow mode first (CRU_MODE_CON bit 0)", off / 4, old, nv);
        else if (off == 0x10 && !(old & 1) && ((r->apll_con[1] & (1u << 14)) || core_now(c) < r->lock_at))
            emu_hwwarn(s->emu, "pll-not-locked", "the system switched to the PLL %s: wait for the lock bit (APLL_CON1 bit 10)",
                       r->apll_con[1] & (1u << 14) ? "while it is powered down" : "before it has locked");
    }
    if (off == 0xC0 + 4 * 3 && ((old ^ nv) & (1u << 2)))
        soc_coreb_reset(s, nv & (1u << 2));
    if (off >= 0xC0 && off <= 0xCC)
        soc_soft_resets(s, (off - 0xC0) / 4, old, nv);
    /* Stores right after the APB divider changed are lost [measured: MUNIX T39, T45; why isn't known]. From 8 to 2: in the I2C controllers
     * for a while; in the other blocks only if the system clock changed just before, only the first one (of three to the GRF), and not after
     * a DSB. From 8 to 1: the next one, in the GRF always, elsewhere if the system clock changed just before; a DSB saves the I2C
     * controllers only. From 2 to 1 nothing is lost at 24 MHz; the other ways to 1 aren't measured, the official firmware goes them
     * at every start and stores to the CRU at once: nothing is lost there */
    emu_time_t settle = TM(s->emu, APB_SETTLE);
    if (off == 0x10 && ((old ^ nv) & 1)) r->source_at = core_now(c);
    if (off == 0x18 && ((old ^ nv) & 0x300) && ((nv & 0x300) || (old & 0x300) == 0x300) && settle) {
        bool source = r->source_at && core_now(c) - r->source_at < settle;
        s->emu->apb_until = core_now(c) + settle;
        s->emu->apb_next = (nv & 0x300) ? (source ? APB_NEXT : APB_I2C) : source ? APB_ONE_ALL : APB_ONE_GRF;
        timing_use(s->emu, TM_APB_SETTLE, settle);
    }
    if (off <= 0x18)
        soc_clocks_changed(s);
    if (off == 0x20 || off == 0x0C)               /* CLKSEL3 (I2S1 clock), MODE_CON (acodec PLL select) */
        soc_audio_clock_changed(s);
    if (off >= 0x80 && off <= 0xA4 && old != nv)
        soc_clock_gates(s, (off - 0x80) / 4, old, nv, core_now(c));
    if ((off >= 0x80 && off <= 0xA4) || (off >= 0xC0 && off <= 0xCC))
        soc_highram_access(s);
}

void cru_init(soc_t *s, device_t *d)
{
    d->name = "cru";
    d->base = BASE;
    d->size = 0x10000;
    d->ctx = s;
    d->read = cru_read;
    d->write = cru_write;
}

void cru_reset(soc_t *s)
{
    cru_t *r = &s->cru;
    memset(r, 0, sizeof *r);
    /* system core /1, APB /2: the core runs at the PLL's 48 MHz after the loader (measured by T0); the PLL: loader_handoff */
    static const uint16_t clksel[13] = { 0x330, 0x100, 0, 7, 7, 0xF, 0x1F, 0x707, 0x707, 0x707, 0x307, 0x700, 0x707 };
    for (unsigned k = 0; k < 13; k++) r->clksel[k] = clksel[k];   /* the others' reset values: TRM ch. 3 [7 and 10 measured: MUNIX T38] */
    r->fracdiv[0] = r->fracdiv[1] = 0x0BB8EA60u;
    r->softrst[3] = 0x4;                         /* core B held */
    r->stclk[0] = r->stclk[1] = 1;
    r->glb_cnt_th = 0x64;
}
