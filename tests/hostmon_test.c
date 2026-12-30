/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* The computer check (src/front/hostmon.c) with an invented clock. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../src/front/hostmon.h"

#define CHECK(cond, name) do { if (!(cond)) { printf("FAIL %s (line %d)\n", name, __LINE__); exit(1); } printf("ok %s\n", name); } while (0)
#define MS 1000000ull                            /* ns */
static hostmon_t h;
static uint64_t wall = 5000 * MS;
static emu_time_t emu = 7 * PS_PER_S;
static bool near(double a, double b) { return fabs(a - b) < 0.02 * b + 1e-9; }

/* `n` turns of 20 ms in which the player gets on by `ms`, for `busy` ms of work */
static void turns(unsigned n, unsigned ms, unsigned busy)
{
    while (n--) {
        wall += 20 * MS;
        emu += ms * PS_PER_MS;
        hostmon_tick(&h, wall, emu, busy * MS);
        if (ms < 20) hostmon_lost(&h, wall, (20 - ms) * MS);
    }
}

static bool has(const emu_t *e, const char *word)
{
    char t[HOSTMON_LINES][HOSTMON_WIDTH];
    unsigned n = hostmon_lines(&h, e, wall, t);
    for (unsigned i = 0; i < n; i++) if (strstr(t[i], word)) return true;
    return false;
}

int main(void)
{
    emu_t *e = emu_new();
    hostmon_init(&h, 1, wall, emu);
    CHECK(has(e, "measuring") && !hostmon_behind(&h, wall), "nothing known at first");
    turns(100, 20, 5);
    CHECK(near(hostmon_now(&h), 1) && near(hostmon_lowest(&h), 1) && near(hostmon_could(&h), 4), "real time, four times possible");
    CHECK(has(e, "keeps up with real time") && has(e, "TIMING: the AP30's") && !h.spells, "the panel says so");

    turns(50, 10, 20);                           /* a second at half speed */
    CHECK(near(hostmon_now(&h), 0.5) && hostmon_behind(&h, wall) && has(e, "TOO SLOW") && has(e, "try:"), "too slow");
    CHECK(h.spells == 1 && h.lost == 500 * MS && h.longest == 500 * MS, "one spell, half a second lost");
    turns(100, 20, 5);
    CHECK(!hostmon_behind(&h, wall) && near(hostmon_now(&h), 1) && near(hostmon_lowest(&h), 0.5), "recovered, the lowest is kept");
    turns(10, 0, 20);
    CHECK(h.spells == 2 && h.longest == 500 * MS && h.lost == 700 * MS, "a second spell, shorter");
    turns(600, 20, 5);
    CHECK(near(hostmon_lowest(&h), 1), "forgotten after 10 s");

    uint64_t was = h.wall;
    wall += 60000 * MS;                          /* a pause of a minute, then a state from earlier */
    emu -= PS_PER_S;
    hostmon_skip(&h, wall, emu);
    turns(100, 20, 5);
    CHECK(h.wall == was + 2000 * MS && near(hostmon_lowest(&h), 1) && h.spells == 2, "a pause and a loaded state don't count");

    char err[100];
    CHECK(!timing_set(e->tm, "storage", "x2", err, sizeof err) && has(e, "not the AP30's") && has(e, "more (see the log)"), "changed timings are listed, and cut");
    timing_defaults(e->tm);
    CHECK(!timing_set(e->tm, "screen.scan", "20ms", err, sizeof err) && has(e, " screen.scan 20ms") && !has(e, "more (see"), "one changed timing");
    emu_free(e);
    return 0;
}
