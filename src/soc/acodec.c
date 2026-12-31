/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * ACODEC (0x40090000): only its PLL is used on the AP30, as the I2S1 clock
 * source (AP30 audio.md § Audio clock tree). TRM ch. 9.3.1 / ACODEC_PLLCFG0-5:
 * F = 24 MHz * POSDIV / (PREDIV * OUTDIV), POSDIV = PLLCFG2[7:0] << 3 |
 * PLLCFG1[2:0], PREDIV = PLLCFG3, output divider PLLCFG4[7:4] (codes measured on
 * the Echo Mini: 3 -> /5, 8 -> /9, 9 -> /3, 10 -> /6; other values taken as the
 * divider, as the TRM's example reads), PLLCFG0 bit 2 output enable, bits 4:3
 * input (2 = 24 MHz), PLLCFG5 bit 0 power down, bit 2 reset. Lock 200 us after
 * power-up and reset release (TRM). VCO outside ~184-369 MHz did not lock or ran
 * off frequency on the Echo Mini [EM]: a hardware warning here. The stock 176.4 kHz
 * entry (VCO 564.48 MHz) runs +6837 ppm on the AP30 [measured, MUNIX M7b R1:
 * 177606.1 Hz frames; EM unit -0.28 %, so it may vary per chip]: modelled as that;
 * other out-of-range settings as exact. In-range settings are exact (M7b R1: five
 * rates within the method's +-15 ppm).
 * The other ACODEC registers are kept as plain storage with the TRM reset values
 * (codec not modelled; its ADC feeds I2S0, see i2s0.c).
 */
#include <math.h>
#include <string.h>
#include "soc.h"


static uint32_t reg_get(soc_t *s, unsigned i) { return s->acodec.reg[i]; }

static unsigned outdiv(unsigned code)
{
    switch (code) {
    case 3: return 5;
    case 8: return 9;
    case 9: return 3;
    case 10: return 6;
    default: return code ? code : 1;
    }
}

static void recompute(soc_t *s, emu_time_t now)
{
    acodec_t *a = &s->acodec;
    uint32_t c0 = reg_get(s, 0x200 / 4), c1 = reg_get(s, 0x204 / 4), c2 = reg_get(s, 0x208 / 4),
             c3 = reg_get(s, 0x20C / 4), c4 = reg_get(s, 0x210 / 4), c5 = reg_get(s, 0x214 / 4);
    bool running = !(c5 & 1) && !(c5 & 4);
    if (running && !a->running) a->lock_at = now + TM_USE(s->emu, AUDIO_PLL_LOCK);
    a->running = running;
    unsigned posdiv = ((c2 & 0xFF) << 3) | (c1 & 7), prediv = c3 & 0xFF ? c3 & 0xFF : 1;
    unsigned in_sel = (c0 >> 3) & 3;
    double in = in_sel == 2 ? 24e6 : 0;          /* main clock / I2S SCLK inputs are not used on the AP30 */
    double vco = in * posdiv / prediv;
    a->vco_hz = vco;
    bool m7b = fabs(vco - 564.48e6) < 1e3;       /* the setting measured on the AP30 */
    a->out_hz = (running && (c0 & 4)) ? vco * (m7b ? 1.006837 : 1.0) / outdiv((c4 >> 4) & 15) : 0;
    if (running && vco > 0 && (vco < 184e6 || vco > 369e6) && !a->warned_vco) {
        a->warned_vco = true;
        if (m7b)
            emu_hwwarn(s->emu, "acodec-pll-vco-range", "ACODEC PLL VCO 564.48 MHz outside ~184-369 MHz: runs +0.68 %% "
                       "on the AP30 (MUNIX M7b R1: 176.4 kHz -> 177.6 kHz), modelled as that");
        else
            emu_hwwarn(s->emu, "acodec-pll-vco-range", "ACODEC PLL VCO %.1f MHz outside ~184-369 MHz: on the Echo Mini "
                       "such settings did not lock or ran off frequency [EM]; modelled as exact", vco / 1e6);
    }
}

double acodec_pll_hz(soc_t *s, emu_time_t now, bool *locked)
{
    acodec_t *a = &s->acodec;
    if (locked) *locked = a->running && now >= a->lock_at;
    return a->out_hz;
}

static uint32_t ac_read(void *ctx, core_t *c, uint32_t off, int size)
{
    soc_t *s = ctx;
    (void)c; (void)size;
    off &= 0xFFC;
    return off < sizeof s->acodec.reg ? s->acodec.reg[off / 4] : 0;
}

static void ac_write(void *ctx, core_t *c, uint32_t off, uint32_t v, int size)
{
    soc_t *s = ctx;
    (void)size;
    off &= 0xFFC;
    if (off >= sizeof s->acodec.reg) return;
    s->acodec.reg[off / 4] = v;
    if (off >= 0x200 && off <= 0x214) {
        if (off == 0x200 && (v & 4) && s->acodec.running && core_now(c) < s->acodec.lock_at)
            emu_hwwarn(s->emu, "acodec-pll-unlocked", "ACODEC PLL output enabled %.0f us after power-up: the TRM "
                       "asks for 200 us of lock time", (double)(core_now(c) - (s->acodec.lock_at - TM(s->emu, AUDIO_PLL_LOCK))) / 1e6);
        recompute(s, core_now(c));
        soc_audio_clock_changed(s);
    }
}

void acodec_init(soc_t *s, device_t *d)
{
    d->name = "acodec"; d->base = 0x40090000u; d->size = 0x10000; d->ctx = s;
    d->read = ac_read; d->write = ac_write;
}

void acodec_reset(soc_t *s)
{
    acodec_t *a = &s->acodec;
    memset(a, 0, sizeof *a);
    a->reg[0x200 / 4] = 0x14; a->reg[0x208 / 4] = 0x30; a->reg[0x20C / 4] = 0x19; a->reg[0x210 / 4] = 0x65;
    static const struct { uint16_t off; uint8_t v; } rst[] = {   /* TRM 9.3 register summary, non-zero */
        { 0x040, 0x03 }, { 0x088, 0x07 }, { 0x0C0, 0xD8 }, { 0x0C4, 0xC0 }, { 0x0EC, 0xFF }, { 0x0F0, 0xFF },
        { 0x108, 0x07 }, { 0x140, 0xB0 }, { 0x144, 0x10 }, { 0x188, 0x66 }, { 0x1CC, 0x0F }, { 0x24C, 0x17 },
        { 0x268, 0x17 },
        { 0x190, 0x33 },                         /* LICFG4: mic amps and input muxes off. The TRM prints LICFG3's
                                                  * reset value here; 0x33 measured on an AP30 (MUNIX M7d R1) */
    };
    for (unsigned k = 0; k < sizeof rst / sizeof rst[0]; k++) a->reg[rst[k].off / 4] = rst[k].v;
    a->running = false;
    recompute(s, 0);
    a->running = true;                           /* TRM reset values: powered, not in reset */
    a->lock_at = 0;
    recompute(s, 0);
}
