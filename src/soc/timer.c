/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * TIMER (0x400E0000, IRQ 19 = ch0, IRQ 18 = ch1) and WDT (0x40120000, IRQ 8).
 *
 * TIMER: two 64-bit down-counters, channel stride 0x20 (load +0/+4, current
 * +8/+0xC, control +0x10: bit 0 enable, bit 1 mode, bit 2 interrupt unmask,
 * status +0x18 write-1-to-clear). The counter loads on enable and, in mode 0
 * (free-running), again at zero. Clocked from the 24 MHz crystal (CRU
 * CLKSEL2 as the kernels set it). TRM ch18; AP30 platform.md § TIMER.
 *
 * WDT: DesignWare. Counts pclk; period 2^(16+TORR) cycles, TORR applies at the
 * next restart (CRR = 0x76). Response mode 1: interrupt on the first timeout,
 * system reset on the second unless the counter was restarted. Reading EOI or a
 * restart clears the interrupt. TRM ch20, fig. 20-2.
 */
#include <string.h>
#include "soc.h"

#define TIMER_HZ 24000000u

static uint64_t ticks_since(emu_time_t t0, emu_time_t now, uint64_t hz)
{
    return now <= t0 ? 0 : (uint64_t)((unsigned __int128)(now - t0) * hz / PS_PER_S);
}

static emu_time_t ticks_to_ps(uint64_t ticks, uint64_t hz)
{
    return (emu_time_t)(((unsigned __int128)ticks * PS_PER_S + hz - 1) / hz);
}

/* ---- TIMER ---------------------------------------------------------------------------------- */
/* clk_timer0 / 1: CRU gate ids 0x0B / 0x0C [TRM's register table; the official firmware opens 0x0B before it starts
 * timer 0. The TRM's clock diagram numbers them one higher] */
static bool timer_gated(const timer_ch_t *t) { return soc_gated(t->soc, 0x0B + (unsigned)(t - t->soc->timer)); }

static uint64_t timer_cur(timer_ch_t *t, emu_time_t now)
{
    if (!(t->ctrl & 1)) return t->load;
    if (timer_gated(t)) return t->held;
    uint64_t n = ticks_since(t->start, now, TIMER_HZ);
    if (n <= t->load) return t->load - n;
    if (t->ctrl & 2) return 0;                   /* user mode: stays at zero */
    uint64_t p = t->load + 1;
    return t->load - ((n - t->load - 1) % p);
}

static void timer_update_irq(timer_ch_t *t)
{
    irq_set(t->soc->emu, t->irq, (t->status & 1) && (t->ctrl & 4));
}

static void timer_sched(timer_ch_t *t)
{
    emu_t *e = t->soc->emu;
    event_cancel(e, &t->ev);
    if (!(t->ctrl & 1) || timer_gated(t) || !t->load) return;   /* started with 0 it never ends [measured: MUNIX T43] */
    event_schedule(e, &t->ev, t->start + ticks_to_ps(t->load, TIMER_HZ));
}

static void timer_fire(emu_t *e, void *arg)
{
    timer_ch_t *t = arg;
    (void)e;
    t->status |= 1;
    timer_update_irq(t);
    if (!(t->ctrl & 2)) {                        /* free-running: reload */
        t->start = t->ev.when + ticks_to_ps(1, TIMER_HZ);
        timer_sched(t);
    }
}

static uint32_t timer_read(void *ctx, core_t *c, uint32_t off, int size)
{
    soc_t *s = ctx;
    (void)size;
    unsigned ch = off / 0x20;
    if (ch > 1) return 0;
    timer_ch_t *t = &s->timer[ch];
    switch (off & 0x1F) {
    case 0x00: return (uint32_t)t->load;
    case 0x04: return (uint32_t)(t->load >> 32);
    case 0x08: return (uint32_t)timer_cur(t, core_now(c));
    case 0x0C: return (uint32_t)(timer_cur(t, core_now(c)) >> 32);
    case 0x10: return t->ctrl;
    case 0x18: return t->status;
    default: return 0;
    }
}

static void timer_write(void *ctx, core_t *c, uint32_t off, uint32_t v, int size)
{
    soc_t *s = ctx;
    (void)size;
    unsigned ch = off / 0x20;
    if (ch > 1) return;
    if (soc_in_reset(s, 0x14 + ch)) {            /* each channel has its own reset */
        emu_reset_store(s->emu, &s->timer_lost_noted[ch], ch ? "timer1" : "timer0", off, v, c->insn_pc);
        return;
    }
    timer_ch_t *t = &s->timer[ch];
    switch (off & 0x1F) {
    case 0x00:
    case 0x04:
        if (t->ctrl & 1)
            emu_hwwarn(s->emu, "timer-load-while-enabled", "TIMER ch%u load written while enabled", ch);
        if ((off & 0x1F) == 0) t->load = (t->load & 0xFFFFFFFF00000000ull) | v;
        else t->load = (t->load & 0xFFFFFFFFull) | ((uint64_t)v << 32);
        break;
    case 0x10: {
        bool was = t->ctrl & 1;
        t->ctrl = v & 7;
        if ((t->ctrl & 1) && !was) {
            t->start = core_now(c);
            t->held = t->load;
            if (timer_gated(t))
                emu_hwwarn(s->emu, ch ? "clock-off-timer1" : "clock-off-timer0", "timer%u: enabled with its clock off "
                           "(CRU CLKGATE0 bit %u): it does not count (pc 0x%08x)", ch, 11 + ch, c->insn_pc);
        }
        timer_sched(t);
        timer_update_irq(t);
        break;
    }
    case 0x18:
        t->status &= ~(v & 1);
        timer_update_irq(t);
        break;
    default:
        break;
    }
}

void timer_init(soc_t *s, device_t *d)
{
    d->name = "timer"; d->base = 0x400E0000u; d->size = 0x10000; d->ctx = s;
    d->read = timer_read; d->write = timer_write;
    for (int i = 0; i < 2; i++) {
        s->timer[i].soc = s;
        s->timer[i].irq = i == 0 ? 19 : 18;
        event_init(&s->timer[i].ev, timer_fire, &s->timer[i]);
    }
}

/* a counter stands still while its clock is off (bit = its gate just went on or off) */
void timer_clock_gate(soc_t *s, unsigned n, bool off, emu_time_t now)
{
    timer_ch_t *t = &s->timer[n];
    if (!(t->ctrl & 1)) return;
    if (off) {
        s->cru.gate[0] &= ~(1u << (11 + n));     /* the value it had with the clock on */
        t->held = timer_cur(t, now);
        s->cru.gate[0] |= 1u << (11 + n);
        event_cancel(s->emu, &t->ev);
    } else {
        /* (a smaller load value written meanwhile, itself a warning: from there) */
        if (t->held > t->load) t->held = t->load;
        t->start = now - ticks_to_ps(t->load - t->held, TIMER_HZ);
        if (t->held || !(t->ctrl & 2)) timer_sched(t);
    }
}

void timer_ch_reset(soc_t *s, unsigned n)
{
    timer_ch_t *t = &s->timer[n];
    s->timer_lost_noted[n] = false;
    event_cancel(s->emu, &t->ev);
    t->load = 0; t->ctrl = 0; t->status = 0; t->start = 0; t->held = 0;
    irq_set(s->emu, t->irq, false);
}

void timer_reset(soc_t *s)
{
    for (unsigned i = 0; i < 2; i++) timer_ch_reset(s, i);
}

/* ---- WDT ---------------------------------------------------------------------------------------- */
static uint64_t wdt_period(wdt_t *w) { return 1ull << (16 + (w->torr_active & 15)); }

static void wdt_restart(wdt_t *w, emu_time_t now) { w->start = now; w->held = 0; w->done = 0; w->hz = w->soc->cru.pclk_hz; }

static void wdt_sched(wdt_t *w)
{
    emu_t *e = w->soc->emu;
    event_cancel(e, &w->ev);
    if (!(w->cr & 1) || !w->soc->cru.pclk_hz || soc_gated(w->soc, 0x8F)) return;
    uint64_t p = wdt_period(w);
    event_schedule(e, &w->ev, w->start + ticks_to_ps(p > w->done ? p - w->done : 0, w->soc->cru.pclk_hz));
}

static void wdt_fire(emu_t *e, void *arg)
{
    wdt_t *w = arg;
    if (e->bus_hung) {
        emu_log(e, LOG_WARN, "wdt: timeout, but no reset: the hung bus access holds it off (--bus-hang)");
        return;
    }
    if ((w->cr & 2) && !w->irq_raised) {
        w->irq_raised = true;
        w->stat = 1;
        irq_set(e, 8, true);
        wdt_restart(w, w->ev.when);
        wdt_sched(w);
        emu_log(e, LOG_DEBUG, "wdt: timeout, interrupt raised");
        return;
    }
    emu_log(e, LOG_INFO, "wdt: timeout, system reset");
    emu_request_reset(e, "watchdog");
}

void wdt_clock_gate(soc_t *s, bool off, emu_time_t now)
{
    wdt_t *w = &s->wdt;
    if (off) w->held = now > w->start ? now - w->start : 0;
    else w->start = now - w->held;
    wdt_sched(w);
}

static uint32_t wdt_read(void *ctx, core_t *c, uint32_t off, int size)
{
    soc_t *s = ctx;
    wdt_t *w = &s->wdt;
    (void)size;
    switch (off) {
    case 0x00: return w->cr;
    case 0x04: return w->torr;
    case 0x08: {
        if (!(w->cr & 1) || !s->cru.pclk_hz) return (uint32_t)(wdt_period(w) - 1);
        uint64_t n = soc_gated(s, 0x8F) ? ticks_since(0, w->held, s->cru.pclk_hz)
                                         : ticks_since(w->start, core_now(c), s->cru.pclk_hz), p = wdt_period(w);
        n += w->done;
        return (uint32_t)(n >= p ? 0 : p - 1 - n);
    }
    case 0x10: return w->stat;
    case 0x14:                                   /* EOI: read clears the interrupt */
        w->stat = 0;
        w->irq_raised = false;
        irq_set(s->emu, 8, false);
        return 0;
    default: return 0;
    }
}

static void wdt_write(void *ctx, core_t *c, uint32_t off, uint32_t v, int size)
{
    soc_t *s = ctx;
    wdt_t *w = &s->wdt;
    (void)size;
    switch (off) {
    case 0x00: {
        bool was = w->cr & 1;
        w->cr = (w->cr & 1) | (v & 0x1F);        /* enable cannot be cleared once set */
        if ((w->cr & 1) && !was) { w->torr_active = w->torr; wdt_restart(w, core_now(c)); }
        wdt_sched(w);
        break;
    }
    case 0x04: w->torr = v & 15; break;
    case 0x0C:
        if ((v & 0xFF) == 0x76) {
            w->torr_active = w->torr;
            wdt_restart(w, core_now(c));
            w->irq_raised = false;               /* a restart after the interrupt avoids the reset, and clears it */
            w->stat = 0;
            irq_set(s->emu, 8, false);
            wdt_sched(w);
        }
        break;
    default:
        break;
    }
}

void wdt_init(soc_t *s, device_t *d)
{
    d->name = "wdt"; d->base = 0x40120000u; d->size = 0x10000; d->ctx = s;
    d->read = wdt_read; d->write = wdt_write;
    s->wdt.soc = s;
    event_init(&s->wdt.ev, wdt_fire, &s->wdt);
}

void wdt_reset(soc_t *s)
{
    wdt_t *w = &s->wdt;
    event_cancel(s->emu, &w->ev);
    w->cr = 0xA;                                 /* [measured: MUNIX T40; the counter reads 0xFFFF] */
    w->start = w->held = 0; w->done = w->hz = 0;
    w->torr = 0; w->torr_active = 0; w->stat = 0; w->irq_raised = false;
    irq_set(s->emu, 8, false);
}

void wdt_clock_changed(soc_t *s)
{
    wdt_t *w = &s->wdt;
    if (!(w->cr & 1)) return;
    /* it goes on counting from where it is, at the new clock */
    uint64_t t = soc_gated(s, 0x8F) ? ticks_since(0, w->held, w->hz) : ticks_since(w->start, s->emu->now, w->hz), done = w->done + t;
    wdt_restart(w, s->emu->now);
    w->done = done;
    wdt_sched(w);
}
