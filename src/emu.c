/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Event queue, two-core scheduler, logging and hardware warnings.
 *
 * Scheduling: one host thread. The global clock advances in steps up to the
 * next event, at most one quantum. In each step core A runs to the step's end,
 * then core B; then due events fire. Deterministic for a given input.
 */
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include "cpu/debug.h"
#include "debug/symbols.h"
#include "emu_int.h"
#include "soc/soc.h"
#include "state.h"

/* ---- event registry: every event in creation order (save states identify events by it) ------------------- */
#define MAX_REG_EVENTS 128
static event_t *g_reg[MAX_REG_EVENTS];
static bool g_reg_host[MAX_REG_EVENTS];
static unsigned g_nreg;
#define HOST_ORDER 0x10000u                      /* the host's events come after the machine's of the same moment */

/* ---- event heap (min-heap on `when`) --------------------------------------------- */
void event_init(event_t *ev, event_fn fn, void *arg)
{
    ev->when = 0;
    ev->fn = fn;
    ev->arg = arg;
    ev->heap_index = -1;
    for (unsigned i = 0; i < g_nreg; i++)
        if (g_reg[i] == ev) { ev->order = i | (g_reg_host[i] ? HOST_ORDER : 0); return; }
    ev->order = g_nreg;
    if (g_nreg < MAX_REG_EVENTS) { g_reg_host[g_nreg] = false; g_reg[g_nreg++] = ev; }
}

unsigned emu_machine_events(void)
{
    unsigned n = 0;
    for (unsigned i = 0; i < g_nreg; i++) n += !g_reg_host[i];
    return n;
}

void event_host(event_t *ev)
{
    for (unsigned i = 0; i < g_nreg; i++)
        if (g_reg[i] == ev) { g_reg_host[i] = true; ev->order = i | HOST_ORDER; }
}

static void heap_swap(emu_t *e, unsigned a, unsigned b)
{
    event_t *t = e->heap[a];
    e->heap[a] = e->heap[b];
    e->heap[b] = t;
    e->heap[a]->heap_index = (int)a;
    e->heap[b]->heap_index = (int)b;
}

/* two events in the same picosecond: in the order they were made, whatever else is queued. So an event of the host's, such as
 * a script's, never changes the order of the player's own */
static bool before(const event_t *a, const event_t *b) { return a->when != b->when ? a->when < b->when : a->order < b->order; }

static void heap_up(emu_t *e, unsigned i)
{
    while (i && before(e->heap[i], e->heap[(i - 1) / 2])) {
        heap_swap(e, i, (i - 1) / 2);
        i = (i - 1) / 2;
    }
}

static void heap_down(emu_t *e, unsigned i)
{
    for (;;) {
        unsigned l = 2 * i + 1, r = l + 1, m = i;
        if (l < e->nheap && before(e->heap[l], e->heap[m])) m = l;
        if (r < e->nheap && before(e->heap[r], e->heap[m])) m = r;
        if (m == i) return;
        heap_swap(e, i, m);
        i = m;
    }
}

void event_cancel(emu_t *e, event_t *ev)
{
    if (ev->heap_index < 0) return;
    unsigned i = (unsigned)ev->heap_index;
    ev->heap_index = -1;
    e->nheap--;
    if (i == e->nheap) return;
    e->heap[i] = e->heap[e->nheap];
    e->heap[i]->heap_index = (int)i;
    heap_up(e, i);
    heap_down(e, (unsigned)e->heap[i]->heap_index);
}

void emu_shrink_step(emu_t *e, emu_time_t t)
{
    if (t >= e->step_until) return;
    e->step_until = t > e->now ? t : e->now + 1;
    e->core[0].arb = e->core[1].arb = true;      /* leave the inner run loop to see the new end */
}

void emu_core_woken(emu_t *e, core_t *c)
{
    emu_time_t t = e->cur_core && e->cur_core != c ? core_now(e->cur_core) : e->now;
    if (core_now(c) < t) {
        e->fig.idle[c == &e->core[1]] += t - core_now(c);
        c->time_base = t;
        c->cycles_base = c->cycles;
    }
    emu_shrink_step(e, t + e->quantum);
}

void event_schedule(emu_t *e, event_t *ev, emu_time_t when)
{
    event_cancel(e, ev);
    emu_shrink_step(e, when);
    if (e->nheap >= MAX_EVENTS) {
        emu_log(e, LOG_ERR, "event queue full");
        abort();
    }
    ev->when = when;
    ev->heap_index = (int)e->nheap;
    e->heap[e->nheap++] = ev;
    heap_up(e, (unsigned)ev->heap_index);
}

void emu_events_until(emu_t *e, emu_time_t t)
{
    while (e->nheap && e->heap[0]->when <= t) {
        event_t *ev = e->heap[0];
        event_cancel(e, ev);
        ev->fn(e, ev->arg);
    }
}

/* ---- logging ---------------------------------------------------------------------------- */
emu_time_t emu_now(const emu_t *e) { return e->now; }

static void vlog(emu_t *e, int level, const char *fmt, va_list ap)
{
    static const char *tag[] = { "error", "warn", "info", "debug" };
    FILE *f = e->logf ? e->logf : stderr;
    double t = (double)e->now / (double)PS_PER_S;
    fprintf(f, "[%11.6f] %-5s ", t, tag[level & 3]);
    if (e->symbols) {
        char line[1024], named[2048];
        vsnprintf(line, sizeof line, fmt, ap);
        symbols_annotate(e->symbols, e, line, named, sizeof named);
        fputs(named, f);
    } else
        vfprintf(f, fmt, ap);
    fputc('\n', f);
}

void emu_log(emu_t *e, int level, const char *fmt, ...)
{
    if (level > e->log_level) return;
    va_list ap;
    va_start(ap, fmt);
    vlog(e, level, fmt, ap);
    va_end(ap);
}

void emu_hwwarn(emu_t *e, const char *key, const char *fmt, ...)
{
    hwwarn_t *w = 0;
    for (unsigned i = 0; i < e->nhwwarn; i++)
        if (!strcmp(e->hwwarn[i].key, key)) { w = &e->hwwarn[i]; break; }
    if (!w && e->nhwwarn < MAX_HWWARN) {
        w = &e->hwwarn[e->nhwwarn++];
        snprintf(w->key, sizeof w->key, "%s", key);
    }
    va_list ap;
    va_start(ap, fmt);
    if (w && w->count == 0)
        vsnprintf(w->first, sizeof w->first, fmt, ap);
    va_end(ap);
    if (w) w->count++;
    if (!w || w->count <= 3) {
        va_start(ap, fmt);
        char buf[256];
        vsnprintf(buf, sizeof buf, fmt, ap);
        va_end(ap);
        emu_log(e, LOG_WARN, "HARDWARE: %s", buf);
    }
    if (e->strict) {
        e->stop = true;
        e->exit_code = 3;
    }
}

/* The official firmware touches a block without its clock only while it also holds it in reset (watchdog restarts, I2S0
 * between two tracks), so elsewhere it is a forgotten clock. */
bool emu_clock_off(emu_t *e, const device_t *d, uint32_t off, uint32_t v, bool write, uint32_t pc)
{
    char key[32];
    if (d->in_reset) return write;
    snprintf(key, sizeof key, "clock-off-%s", d->name);
    if (write)
        emu_hwwarn(e, key, "%s: its bus clock is off (CRU CLKGATE%u bit %u): the store of 0x%08x to +0x%03x is lost (pc 0x%08x)",
                   d->name, d->clock_gate >> 4, d->clock_gate & 15, v, off, pc);
    else
        emu_hwwarn(e, key, "%s: its bus clock is off (CRU CLKGATE%u bit %u): a load from +0x%03x gives the old value (pc 0x%08x)",
                   d->name, d->clock_gate >> 4, d->clock_gate & 15, off, pc);
    return write;
}

/* not a hardware warning: the official firmware does it at every start (one VOP register, watchdog restarts), without harm */
void emu_reset_store(emu_t *e, bool *noted, const char *name, uint32_t off, uint32_t v, uint32_t pc)
{
    if (*noted) return;
    *noted = true;
    emu_log(e, LOG_INFO, "%s: held in reset (CRU SOFTRST): stores to it are lost (first: 0x%08x to +0x%03x, pc 0x%08x)", name, v,
            off, pc);
}

/* ---- interrupts, events between cores, reset ------------------------------------------- */
void irq_set(emu_t *e, unsigned line, bool level)
{
    cpu_set_irq(&e->core[0], line, level);
    cpu_set_irq(&e->core[1], line, level);
}

void irq_set_core(emu_t *e, unsigned core, unsigned line, bool level)
{
    cpu_set_irq(&e->core[core & 1], line, level);
}

void emu_sev_others(emu_t *e, core_t *from)
{
    for (int i = 0; i < 2; i++)
        if (&e->core[i] != from)
            cpu_sev(&e->core[i]);
}

uint64_t emu_systick_ext_hz(emu_t *e, core_t *c)
{
    return soc_stclk_hz(e->soc, c->id);
}

void emu_request_reset(emu_t *e, const char *why)
{
    e->reset_pending = true;
    snprintf(e->reset_why, sizeof e->reset_why, "%s", why);
}

void emu_request_power_cycle(emu_t *e, const char *why)
{
    emu_request_reset(e, why);
    e->reset_power = true;
}

/* ---- scheduler -------------------------------------------------------------------------- */
emu_t *emu_new(void)
{
    emu_t *e = calloc(1, sizeof *e);
    g_nreg = 0;                                  /* one machine per process: its devices register anew */
    /* 250 ns: a core that rings the other one's mailbox doorbell can run at most this far before the other
     * reacts; with 1 us the stock core B overwrote its own unread message in some runs (docs/architecture.md) */
    e->quantum = PS_PER_US / 4;
    timing_defaults(e->tm);
    cpu_irq_init(e);
    e->log_level = LOG_INFO;
    return e;
}

void emu_free(emu_t *e)
{
    if (!e) return;
    soc_free(e->soc);
    symbols_free(e->symbols);
    for (int i = 0; i < 2; i++) bus_free(e->map[i]);
    free(e);
}

void emu_run(emu_t *e, emu_time_t until)
{
    while (!e->stop && e->now < until) {
        /* cores interact only when both execute: then they interleave every quantum; with one core
         * executing (the other held or asleep in WFI / WFE), step straight to the next event (at most
         * 1 ms); a wake-up (emu_core_woken) brings the sleeper in at the waker's time */
        int running = 0;
        for (int i = 0; i < 2; i++)
            if (e->core[i].state == CORE_RUN) running++;
        emu_time_t step = e->now + (running > 1 ? e->quantum : PS_PER_MS);
        if (e->nheap && e->heap[0]->when < step) step = e->heap[0]->when;
        if (step > until) step = until;
        if (step <= e->now) step = e->now + 1;
        e->step_until = step;
        /* run each executing core to the step end; a core woken by the other one during the pass resumes
         * at the waker's time, so passes repeat until no core is behind (bounded) */
        for (int pass = 0; pass < 8; pass++) {
            bool behind = false;
            for (int i = 0; i < 2; i++) {
                core_t *c = &e->core[i];
                emu_time_t end = e->step_until < step ? e->step_until : step;
                if (c->state == CORE_RUN && cpu_can_run(c, end)) {
                    e->cur_core = c;
                    cpu_run(c, end);
                }
            }
            for (int i = 0; i < 2; i++) {
                emu_time_t end = e->step_until < step ? e->step_until : step;
                if (e->core[i].state == CORE_RUN && cpu_can_run(&e->core[i], end)) behind = true;
            }
            if (!behind) break;
        }
        e->cur_core = 0;
        step = e->step_until;                    /* an event scheduled meanwhile may have ended the step early */
        /* cores that are held, asleep, stalled or locked up keep their local time with the global clock; a
         * running core short of the step end by part of a cycle keeps it and goes on from there next step (moving
         * it to the step end lost that part every step: a core whose cycle is as long as the quantum, core A at
         * 4 MHz in slow mode during V1.8.3's clock change, then never ran while core B did) */
        e->now = step;
        for (int i = 0; i < 2; i++) {
            core_t *c = &e->core[i];
            if (c->state != CORE_RUN && core_now(c) < step) {
                e->fig.idle[i] += step - core_now(c);
                c->time_base = step;
                c->cycles_base = c->cycles;
            }
        }
        emu_events_until(e, e->now);
        if (e->reset_pending) {
            bool power = e->reset_power;
            e->reset_pending = e->reset_power = false;
            e->resets++;
            emu_log(e, LOG_INFO, "%s (%s)", power ? "power-on reset" : "system reset", e->reset_why);
            e->bus_hung = false;
            soc_reset(e->soc, power);
            if (e->dbg_reset_halt) {
                e->dbg_reset_halt = false;
                e->core[0].dbg = DBG_HALT;
                e->core[0].dbg_why = DBG_USER;
            }
        }
    }
}

void emu_report(emu_t *e)
{
    for (int i = 0; i < 2; i++) {
        core_t *c = &e->core[i];
        emu_log(e, LOG_INFO, "%s: %s, pc 0x%08x lr 0x%08x sp 0x%08x, %llu instructions", c->name, cpu_state_name(c->state), c->r[15], c->r[14], c->r[13],
                (unsigned long long)c->insn_count);
        if (c->loops_skipped)
            emu_log(e, LOG_INFO, "%s: %llu countdown-loop passes skipped (%.1f %% of the instructions)", c->name,
                    (unsigned long long)c->loops_skipped, 200.0 * (double)c->loops_skipped / (double)(c->insn_count ? c->insn_count : 1));
    }
    uint64_t jb, jbytes;
    jit_stats(&jb, &jbytes);
    if (jb) emu_log(e, LOG_DEBUG, "JIT: %llu blocks compiled, %llu KiB of host code", (unsigned long long)jb,
                    (unsigned long long)(jbytes >> 10));
    if (timing_log(e, 0, "at the end")) emu_log(e, LOG_INFO, "timing: this run was not on the AP30's timing throughout");
    if (e->nhwwarn) {
        emu_log(e, LOG_WARN, "%u kind(s) of hardware warning:", e->nhwwarn);
        for (unsigned i = 0; i < e->nhwwarn; i++)
            emu_log(e, LOG_WARN, "  %-28s x%-6u first: %s", e->hwwarn[i].key, e->hwwarn[i].count, e->hwwarn[i].first);
    }
}

/* ---- save states -------------------------------------------------------------------------------------------- */
void emu_state(st_t *st, emu_t *e)
{
    st_bytes(st, "emu now", &e->now, sizeof e->now);
    st_bytes(st, "emu step", &e->step_until, sizeof e->step_until);
    st_bytes(st, "emu resets", &e->resets, sizeof e->resets);
    st_bytes(st, "emu reset", &e->reset_pending, sizeof e->reset_pending);
    st_bytes(st, "emu reset why", e->reset_why, sizeof e->reset_why);
    st_bytes(st, "emu apb until", &e->apb_until, sizeof e->apb_until);
    st_bytes(st, "emu apb next", &e->apb_next, sizeof e->apb_next);
    st_bytes(st, "emu reset power", &e->reset_power, sizeof e->reset_power);
    st_bytes(st, "emu bus hung", &e->bus_hung, sizeof e->bus_hung);
    st_bytes(st, "emu hwwarn", e->hwwarn, sizeof e->hwwarn);
    st_bytes(st, "emu nhwwarn", &e->nhwwarn, sizeof e->nhwwarn);
}

/* the machine's events (host events left out): each one's time, and the heap array in order (equal times keep their
 * order); events are identified by their place among the machine's events in creation order */
void emu_events_state(st_t *st, emu_t *e)
{
    event_t *mach[MAX_REG_EVENTS];
    unsigned nm = 0;
    for (unsigned i = 0; i < g_nreg; i++)
        if (!g_reg_host[i]) mach[nm++] = g_reg[i];
    unsigned n0 = nm;
    st_bytes(st, "events", &n0, sizeof n0);
    if (st->err || n0 != nm) { st_fail(st, "a different set of devices"); return; }
    emu_time_t when[MAX_REG_EVENTS];
    int16_t order[MAX_EVENTS];
    unsigned n = 0;
    if (!st->load) {
        for (unsigned i = 0; i < nm; i++) when[i] = mach[i]->when;
        for (unsigned h = 0; h < e->nheap; h++)
            for (unsigned i = 0; i < nm; i++)
                if (mach[i] == e->heap[h]) order[n++] = (int16_t)i;
    }
    st_bytes(st, "event times", when, nm * sizeof when[0]);
    st_bytes(st, "event count", &n, sizeof n);
    if (st->err || n > MAX_EVENTS) { st_fail(st, "bad event list"); return; }
    st_bytes(st, "event order", order, n * sizeof order[0]);
    if (!st->load || st->err) return;
    event_t *host[MAX_EVENTS];                   /* the host's queued events stay queued */
    unsigned nh = 0;
    for (unsigned h = 0; h < e->nheap; h++)
        for (unsigned i = 0; i < g_nreg; i++)
            if (g_reg[i] == e->heap[h] && g_reg_host[i]) host[nh++] = e->heap[h];
    for (unsigned i = 0; i < nm; i++) {
        mach[i]->heap_index = -1;
        mach[i]->when = when[i];
    }
    e->nheap = 0;
    for (unsigned k = 0; k < n; k++) {
        if (order[k] < 0 || (unsigned)order[k] >= nm) { st_fail(st, "bad event list"); return; }
        event_t *ev = mach[order[k]];
        ev->heap_index = (int)e->nheap;
        e->heap[e->nheap++] = ev;
    }
    for (unsigned i = e->nheap / 2; i-- > 0;)  /* a no-op when no host event was queued at the save */
        heap_down(e, i);
    for (unsigned k = 0; k < nh; k++) {
        host[k]->heap_index = (int)e->nheap;
        e->heap[e->nheap++] = host[k];
        heap_up(e, (unsigned)host[k]->heap_index);
    }
}
