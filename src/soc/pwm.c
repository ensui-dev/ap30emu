/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * PWM0 (0x400F0000) / PWM1 (0x40100000): per channel (stride 0x10) CNT +0,
 * PERIOD +4, DUTY +8, CTRL +0xC (bit 0 enable, 2:1 mode (01 continuous), 3 duty
 * polarity positive, 4 inactive polarity positive, 5 centre, 8 low power, 9
 * scaled clock). Clocked from pclk. TRM ch21. Only the output waveform is
 * modelled (on fraction and pulse width), for the backlight.
 */
#include <string.h>
#include "soc.h"

static uint32_t pwm_read(void *ctx, core_t *c, uint32_t off, int size)
{
    pwm_t *p = ctx;
    (void)c; (void)size;
    unsigned ch = (off >> 4) & 3;
    if (off >= 0x40) return 0;
    switch (off & 0xC) {
    case 0x0: return 0;
    case 0x4: return p->period[ch];
    case 0x8: return p->duty[ch];
    default: return p->ctrl[ch];
    }
}

static void pwm_write(void *ctx, core_t *c, uint32_t off, uint32_t v, int size)
{
    pwm_t *p = ctx;
    (void)c; (void)size;
    unsigned ch = (off >> 4) & 3;
    if (off >= 0x40) return;
    switch (off & 0xC) {
    case 0x4: p->period[ch] = v; break;
    case 0x8: p->duty[ch] = v; break;
    case 0xC: p->ctrl[ch] = v; break;
    default: break;
    }
}

void pwm_init(soc_t *s, device_t *d, unsigned n, uint32_t base)
{
    pwm_t *p = &s->pwm[n];
    memset(p, 0, sizeof *p);
    p->soc = s;
    d->name = n ? "pwm1" : "pwm0"; d->base = base; d->size = 0x10000; d->ctx = p;
    d->read = pwm_read; d->write = pwm_write;
}

void pwm_block_reset(soc_t *s, unsigned n)
{
    memset(s->pwm[n].period, 0, sizeof s->pwm[n].period);
    memset(s->pwm[n].duty, 0, sizeof s->pwm[n].duty);
    memset(s->pwm[n].ctrl, 0, sizeof s->pwm[n].ctrl);
}

void pwm_reset(soc_t *s)
{
    for (unsigned n = 0; n < 2; n++) pwm_block_reset(s, n);
}

/* fraction of time the output is high (per mille) and the high pulse width in ps; false if off */
bool pwm_output(soc_t *s, unsigned n, unsigned ch, unsigned *high_pm, emu_time_t *pulse_ps)
{
    pwm_t *p = &s->pwm[n];
    uint32_t ctrl = p->ctrl[ch], per = p->period[ch], duty = p->duty[ch];
    if (!(ctrl & 1) || !per) { *high_pm = (ctrl & (1u << 4)) ? 1000 : 0; *pulse_ps = 0; return false; }
    if (duty > per) duty = per;
    /* the duty part is active; active level high when "duty polarity positive" */
    uint64_t act = (uint64_t)duty * 1000 / per;
    *high_pm = (ctrl & (1u << 3)) ? (unsigned)act : (unsigned)(1000 - act);
    uint64_t hz = s->cru.pclk_hz ? s->cru.pclk_hz : 24000000u;
    *pulse_ps = (emu_time_t)((uint64_t)per * PS_PER_S / hz * *high_pm / 1000);
    return true;
}
