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
        r->lock_at = core_now(c) + (emu_time_t)328 * PS_PER_S / (24000000u / refdiv);
    }
    if (off == 0xC0 + 4 * 3 && ((old ^ nv) & (1u << 2)))
        soc_coreb_reset(s, nv & (1u << 2));
    if (off == 0xC0 + 4 * 1)                      /* SOFTRST1 bits 10-12: I2C0-2 block reset */
        for (unsigned n = 0; n < 3; n++)
            if (nv & ~old & (1u << (10 + n))) {
                emu_log(s->emu, LOG_DEBUG, "i2c%u: block reset (CRU SOFTRST1)", n);
                i2c_reset(s, n);
            }
    if (off <= 0x18)
        soc_clocks_changed(s);
    if (off == 0x20 || off == 0x0C)               /* CLKSEL3 (I2S1 clock), MODE_CON (acodec PLL select) */
        soc_audio_clock_changed(s);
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
    /* loader hand-off: PLL 48 MHz in normal mode (refdiv 1, fbdiv 32, postdiv 4 x 4), system core /1,
     * APB /2 (platform.md § Boot handoff; core clock 48 MHz measured by T0) */
    r->apll_con[0] = 0x4020;
    r->apll_con[1] = 0x1101;
    r->apll_con[2] = 0x1;
    r->mode_con = 0x1;
    r->clksel[0] = 0x330;
    r->clksel[1] = 0x100;
    r->fracdiv[0] = r->fracdiv[1] = 0x0BB8EA60u;
    r->softrst[3] = 0x4;                         /* core B held */
    r->stclk[0] = r->stclk[1] = 1;
    r->glb_cnt_th = 0x64;
    r->lock_at = 0;
}
