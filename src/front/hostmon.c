/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* See hostmon.h. */
#include "hostmon.h"

#include <stdio.h>
#include <string.h>

#define HALF 500000000ull                        /* ns */
#define NS_PER_S 1e9

void hostmon_init(hostmon_t *h, double speed, uint64_t wall, emu_time_t emu)
{
    memset(h, 0, sizeof *h);
    h->speed = speed > 0 ? speed : 1.0;
    hostmon_skip(h, wall, emu);
}

void hostmon_skip(hostmon_t *h, uint64_t wall, emu_time_t emu)
{
    h->last_wall = h->wall0 = wall;
    h->last_emu = emu;
}

/* wall0 .. last_wall is the half second in progress; its emulated time is collected in slot[nslots] */
void hostmon_tick(hostmon_t *h, uint64_t wall, emu_time_t emu, uint64_t busy)
{
    if (wall < h->last_wall || emu < h->last_emu) { hostmon_skip(h, wall, emu); return; }
    h->wall += wall - h->last_wall;
    h->emu += emu - h->last_emu;
    h->busy += busy;
    double *s = &h->slot[h->nslots % HOSTMON_SLOTS];
    if (h->last_wall == h->wall0) *s = 0;
    *s += (double)(emu - h->last_emu) / PS_PER_S;
    h->last_wall = wall;
    h->last_emu = emu;
    if (wall - h->wall0 >= HALF) {
        *s /= (double)(wall - h->wall0) / NS_PER_S;
        h->nslots++;
        h->wall0 = wall;
    }
}

void hostmon_lost(hostmon_t *h, uint64_t wall, uint64_t ns)
{
    if (!h->any || wall - h->lost_at > 2 * HALF) {   /* a second without: the next one is a new spell */
        h->spells++;
        h->last_lost = 0;
    }
    h->any = true;
    h->lost_at = wall;
    h->lost += ns;
    h->last_lost += ns;
    if (h->last_lost > h->longest) h->longest = h->last_lost;
}

bool hostmon_behind(const hostmon_t *h, uint64_t wall) { return h->any && wall - h->lost_at <= 2 * HALF; }

double hostmon_now(const hostmon_t *h) { return h->nslots ? h->slot[(h->nslots - 1) % HOSTMON_SLOTS] : 0; }

double hostmon_lowest(const hostmon_t *h)
{
    /* the slot being filled holds no speed yet; once the ring is full it has taken the oldest one's place */
    unsigned n = h->nslots < HOSTMON_SLOTS ? h->nslots : HOSTMON_SLOTS - 1;
    double low = 0;
    for (unsigned i = 1; i <= n; i++) {
        double v = h->slot[(h->nslots - i) % HOSTMON_SLOTS];
        if (i == 1 || v < low) low = v;
    }
    return low;
}

double hostmon_could(const hostmon_t *h) { return h->busy ? (double)h->emu / PS_PER_S / ((double)h->busy / NS_PER_S) : 0; }

static const char *engine(const emu_t *e)
{
#if defined __x86_64__ || defined __aarch64__
    return e->no_jit ? "interpreter (--no-jit)" : "JIT";
#else
    (void)e;
    return "interpreter (no JIT for this computer)";
#endif
}

static const char *advice(const hostmon_t *h, const emu_t *e)
{
#ifndef __OPTIMIZE__
    (void)h; (void)e;
    return "this build isn't optimised (-O2)";
#else
    if (e->no_jit) return "start it without --no-jit";
    if (h->speed > 1) return "ask for a lower --speed";
    return "close other programs, or use --headless";
#endif
}

unsigned hostmon_lines(const hostmon_t *h, const emu_t *e, uint64_t wall, char out[HOSTMON_LINES][HOSTMON_WIDTH])
{
    unsigned n = 0;
#define LINE(...) do { if (n < HOSTMON_LINES) snprintf(out[n++], HOSTMON_WIDTH, __VA_ARGS__); } while (0)
    char want[24] = "real time";
    if (h->speed != 1) snprintf(want, sizeof want, "--speed %.3g", h->speed);
    if (!h->nslots) LINE("COMPUTER: measuring");
    else if (hostmon_behind(h, wall)) LINE("COMPUTER: TOO SLOW for %s", want);
    else LINE("COMPUTER: keeps up with %s", want);
    LINE("now %.0f %%, lowest in 10 s %.0f %%", 100 * hostmon_now(h), 100 * hostmon_lowest(h));
    LINE("could reach %.0f %%, %s", 100 * hostmon_could(h), engine(e));
    LINE("fell behind %u time%s, %.1f s in all", h->spells, h->spells == 1 ? "" : "s", (double)h->lost / NS_PER_S);
    LINE("sound gaps from the computer: %u", h->gaps);
    if (hostmon_behind(h, wall)) LINE("try: %s", advice(h, e));
    LINE("The player's own times stay right.");
    LINE(" ");
    unsigned c = 0;
    char t[HOSTMON_WIDTH - 2];
    for (unsigned i = 0; i < TM_COUNT; i++) c += e->tm[i] != timing_default(i);
    if (!c) LINE("TIMING: the AP30's");
    else {
        LINE("TIMING: not the AP30's, %u changed", c);
        unsigned left = c;
        for (unsigned i = 0; i < TM_COUNT && left; i++) {
            if (e->tm[i] == timing_default(i)) continue;
            if (n == HOSTMON_LINES - 1 && left > 1) { LINE(" and %u more (see the log)", left); break; }
            timing_describe(e->tm, i, t, sizeof t);
            LINE(" %s", t);
            left--;
        }
    }
#undef LINE
    return n;
}

void hostmon_report(const hostmon_t *h, emu_t *e, bool window, bool all)
{
    double wall = (double)h->wall / NS_PER_S, emu = (double)h->emu / PS_PER_S, lost = (double)h->lost / NS_PER_S;
    bool slow = window && lost > 0.1 && lost > 0.005 * wall;
    if (all && wall > 0) {
        emu_log(e, LOG_INFO, "computer: %.1f s of the player's time in %.1f s (%.0f %% of real time), %s", emu, wall, 100 * emu / wall, engine(e));
        if (window) emu_log(e, LOG_INFO, "computer: it could reach %.0f %%; asked for: %.0f %%", 100 * hostmon_could(h), 100 * h->speed);
    }
    if (window && (all || slow))
        emu_log(e, slow ? LOG_WARN : LOG_INFO, "computer: %s: fell behind %u time%s, %.1f s in all, %.1f s at most in one go; gaps in the sound from it: %u",
                slow ? "too slow for the speed asked for" : "fast enough", h->spells, h->spells == 1 ? "" : "s", lost, (double)h->longest / NS_PER_S, h->gaps);
    if (slow) emu_log(e, LOG_WARN, "computer: the player's own times are right all the same; to do about it: %s", advice(h, e));
}
