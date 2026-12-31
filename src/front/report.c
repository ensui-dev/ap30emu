/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "report.h"
#include "../emu_int.h"
#include "../timing.h"
#include "../board/board.h"
#include "../board/panel.h"

enum { F_TIME, F_RESETS, F_WARNINGS, F_LIGHT, F_KEYS, F_UNANSWERED, F_KEY_MEDIAN, F_KEY_SLOWEST, F_SOUND_FIRST, F_SOUND_TIME, F_GAPS,
       F_LONGEST_GAP, F_UNDERRUNS, F_LOAD_A, F_LOAD_B, F_SD_COMMANDS, F_SD_READ, F_SD_WRITTEN, F_SD_ACTIVE, F_SD_SLOWEST,
       F_IN_COMMANDS, F_IN_READ, F_IN_WRITTEN, F_IN_ACTIVE, F_IN_SLOWEST, F_COUNT };
static const struct { const char *name; char kind; const char *help; } fig[F_COUNT] = {   /* n: a number, s: a time, %: a share */
    { "run.time", 's', "the player's time from the start to the end" },
    { "run.resets", 'n', "resets after the start" },
    { "run.hardware_warnings", 'n', "hardware warnings" },
    { "screen.first_light", 's', "from the start until the backlight comes on" },
    { "key.count", 'n', "keys and wheel steps with the screen on, not counting one that the next overtook" },
    { "key.unanswered", 'n', "of these, without any change of the picture within 1 s" },
    { "key.median", 's', "from a key to the end of the first refresh that shows a change: the middle one" },
    { "key.slowest", 's', "the slowest one" },
    { "sound.first", 's', "from the start to the first audible sample" },
    { "sound.time", 's', "how long there was sound" },
    { "sound.gaps", 'n', "times the firmware delivered too late and cut off sound" },
    { "sound.longest_gap", 's', "the longest of these" },
    { "sound.underruns", 'n', "times it delivered too late, those after silence included" },
    { "core_a.load", '%', "share of the run in which core A executed instructions" },
    { "core_b.load", '%', "the same for core B" },
    { "microsd.commands", 'n', "commands to the microSD" },
    { "microsd.read", 'n', "sectors read from it" },
    { "microsd.written", 'n', "sectors written to it" },
    { "microsd.active", '%', "share of the run with a command, data or programming under way" },
    { "microsd.slowest_write", 's', "the longest it was busy programming" },
    { "internal.commands", 'n', "the same for the internal flash" },
    { "internal.read", 'n', "" },
    { "internal.written", 'n', "" },
    { "internal.active", '%', "" },
    { "internal.slowest_write", 's', "" },
};

enum { OP_LT, OP_LE, OP_GT, OP_GE, OP_EQ, OP_NE };
static const char *const op_text[] = { "<", "<=", ">", ">=", "==", "!=" };
#define PIXELS (SCREEN_W * SCREEN_H)
#define KEY_LIMIT PS_PER_S

struct report {
    soc_t *soc;
    emu_time_t t0;
    unsigned resets0;
    const sdcard_t *cards;
    uint64_t reads0[2], writes0[2];
    struct { int f, op; double v; char text[80]; } *ex;
    unsigned nex;
    event_t light_ev, key_ev;
    emu_time_t light, key_t;
    bool lit, key_open;
    uint32_t before[PIXELS], now[PIXELS];
    uint64_t *took;                              /* each answered key's time */
    unsigned ntook, cap, unanswered;
    double v[F_COUNT];                           /* NAN: it never happened */
    bool done;
};

report_t *report_new(void) { return calloc(1, sizeof(report_t)); }

void report_list(FILE *f)
{
    fprintf(f, "Figures for --report and --expect. Times take s, ms or us; shares %%:\n");
    for (int i = 0; i < F_COUNT; i++) fprintf(f, "  %-24s %s\n", fig[i].name, fig[i].help);
}

bool report_expect(report_t *r, const char *what, char *err, size_t n)
{
    char name[40] = "", unit[8] = "", rest[4] = "";
    char op[3] = "";
    double v;
    int f = 0, o = 0;
    if (sscanf(what, " %39[a-z_.] %2[<>=!] %lf %7[a-z%] %3s", name, op, &v, unit, rest) < 3 || *rest) goto bad;
    while (f < F_COUNT && strcmp(fig[f].name, name)) f++;
    while (o < 6 && strcmp(op_text[o], op)) o++;
    if (f == F_COUNT) { snprintf(err, n, "--expect: no figure \"%s\"; --expect list shows them", name); return false; }
    if (o == 6 || !isfinite(v)) goto bad;
    if (fig[f].kind == 's') {
        if (!strcmp(unit, "ms")) v /= 1e3;
        else if (!strcmp(unit, "us")) v /= 1e6;
        else if (strcmp(unit, "s")) { snprintf(err, n, "--expect: %s is a time: give s, ms or us", name); return false; }
    } else if (strcmp(unit, fig[f].kind == '%' ? "%" : "") && *unit) goto bad;
    void *p = realloc(r->ex, (r->nex + 1) * sizeof *r->ex);
    if (!p) { snprintf(err, n, "no memory"); return false; }
    r->ex = p;
    r->ex[r->nex].f = f;
    r->ex[r->nex].op = o;
    r->ex[r->nex].v = v;
    snprintf(r->ex[r->nex++].text, sizeof r->ex->text, "%s", what);
    return true;
bad:
    snprintf(err, n, "--expect: not understood: \"%s\". Example: --expect \"key.slowest < 100ms\"; --expect list shows the figures", what);
    return false;
}

/* ---- during the run --------------------------------------------------------------------------------------------------- */
static void light_tick(emu_t *e, void *arg)
{
    report_t *r = arg;
    if (board_backlight(r->soc->board)) { r->lit = true; r->light = e->now - r->t0; return; }
    event_schedule(e, &r->light_ev, e->now + PS_PER_MS);
}

static void key_tick(emu_t *e, void *arg)
{
    report_t *r = arg;
    board_render(r->soc->board, e->now, r->now);
    if (memcmp(r->now, r->before, sizeof r->now)) {
        r->key_open = false;
        if (r->ntook == r->cap) {
            unsigned cap = r->cap ? 2 * r->cap : 64;
            uint64_t *p = realloc(r->took, cap * sizeof *p);
            if (!p) return;
            r->took = p;
            r->cap = cap;
        }
        r->took[r->ntook++] = e->now - r->key_t;
        return;
    }
    if (e->now - r->key_t >= KEY_LIMIT) { r->key_open = false; r->unanswered++; return; }
    event_schedule(e, &r->key_ev, board_next_pass_end(r->soc->board, e->now + 1));
}

static void key_down(void *arg)
{
    report_t *r = arg;
    emu_t *e = r->soc->emu;
    r->key_open = false;                         /* overtaken: whose change comes next can't be told */
    event_cancel(e, &r->key_ev);
    if (!board_backlight(r->soc->board) || board_powered_off(r->soc->board)) return;
    r->key_open = true;
    r->key_t = e->now;
    board_render(r->soc->board, e->now, r->before);
    event_schedule(e, &r->key_ev, board_next_pass_end(r->soc->board, e->now + 1));
}

void report_start(report_t *r, soc_t *s, const sdcard_t *cards)
{
    emu_t *e = s->emu;
    r->soc = s;
    r->t0 = e->now;
    r->resets0 = e->resets;
    r->cards = cards;
    for (int k = 0; k < 2; k++) { r->reads0[k] = cards[k].reads; r->writes0[k] = cards[k].writes; }
    memset(&e->fig, 0, sizeof e->fig);
    e->fig.key = key_down;
    e->fig.key_arg = r;
    event_init(&r->light_ev, light_tick, r);
    event_host(&r->light_ev);
    event_init(&r->key_ev, key_tick, r);
    event_host(&r->key_ev);
    event_schedule(e, &r->light_ev, e->now);
}

/* ---- at the end --------------------------------------------------------------------------------------------------------- */
static int by_size(const void *a, const void *b) { uint64_t x = *(const uint64_t *)a, y = *(const uint64_t *)b; return (x > y) - (x < y); }

static void collect(report_t *r)
{
    if (r->done) return;
    r->done = true;
    emu_t *e = r->soc->emu;
    figures_t *g = &e->fig;
    double t = (double)(e->now - r->t0), s = (double)PS_PER_S, *v = r->v;
    v[F_TIME] = t / s;
    v[F_RESETS] = e->resets - r->resets0;
    for (unsigned i = 0; i < e->nhwwarn; i++) v[F_WARNINGS] += e->hwwarn[i].count;
    v[F_LIGHT] = r->lit ? (double)r->light / s : NAN;
    v[F_KEYS] = r->ntook + r->unanswered;
    v[F_UNANSWERED] = r->unanswered;
    qsort(r->took, r->ntook, sizeof *r->took, by_size);
    v[F_KEY_MEDIAN] = r->ntook ? (double)r->took[(r->ntook - 1) / 2] / s : NAN;
    v[F_KEY_SLOWEST] = r->ntook ? (double)r->took[r->ntook - 1] / s : NAN;
    v[F_SOUND_FIRST] = g->sounded ? (double)(g->first_sound - r->t0) / s : NAN;
    v[F_SOUND_TIME] = (double)g->sound_ps / s;
    v[F_GAPS] = (double)g->gaps;
    if (g->in_gap && e->now - g->gap_t0 > g->longest_gap) g->longest_gap = e->now - g->gap_t0;
    v[F_LONGEST_GAP] = g->gaps ? (double)g->longest_gap / s : NAN;
    v[F_UNDERRUNS] = (double)g->underruns;
    for (int k = 0; k < 2; k++) {
        v[F_LOAD_A + k] = t > 0 ? 100.0 * (t - (double)g->idle[k]) / t : NAN;
        if (v[F_LOAD_A + k] < 0) v[F_LOAD_A + k] = 0;
        double *c = v + (k ? F_IN_COMMANDS : F_SD_COMMANDS);
        uint64_t active = g->store[k].active + (g->store[k].on ? e->now - g->store[k].since : 0);
        c[0] = (double)g->store[k].commands;
        c[1] = (double)(r->cards[k].reads - r->reads0[k]);
        c[2] = (double)(r->cards[k].writes - r->writes0[k]);
        c[3] = t > 0 ? 100.0 * (double)active / t : NAN;
        c[4] = g->store[k].slowest_prog ? (double)g->store[k].slowest_prog / s : NAN;
    }
}

static void shown(int f, double v, char *o, size_t n)
{
    if (isnan(v)) snprintf(o, n, "it never happened");
    else if (fig[f].kind == 's') snprintf(o, n, v < 1 ? "%.3f ms" : "%.3f s", v < 1 ? v * 1e3 : v);
    else snprintf(o, n, fig[f].kind == '%' ? "%.2f %%" : "%.0f", v);
}

void report_judge(report_t *r, unsigned *all, unsigned *failed)
{
    *all = *failed = 0;
    if (!r) return;
    collect(r);
    for (unsigned i = 0; i < r->nex; i++) {
        double v = r->v[r->ex[i].f], w = r->ex[i].v;
        bool ok = false;
        char t[40];
        switch (r->ex[i].op) {
        case OP_LT: ok = v < w; break;
        case OP_LE: ok = v <= w; break;
        case OP_GT: ok = v > w; break;
        case OP_GE: ok = v >= w; break;
        case OP_EQ: ok = v == w; break;
        default: ok = !isnan(v) && v != w; break;
        }
        shown(r->ex[i].f, v, t, sizeof t);
        emu_log(r->soc->emu, ok ? LOG_INFO : LOG_ERR, "expectation: %s: %s: %s", r->ex[i].text, t, ok ? "met" : "NOT met");
        ++*all;
        *failed += !ok;
    }
}

/* the time of entry i that lay inside the run; waits still going at the end count up to it */
static double used_ps(report_t *r, unsigned i)
{
    uint64_t ps = r->soc->emu->fig.used[i].ps, end = r->soc->emu->fig.used[i].end, now = r->soc->emu->now;
    uint64_t over = end > now ? end - now : 0;
    return (double)(ps > over ? ps - over : 0);
}

void report_timings(report_t *r)
{
    static const struct { const char *known, *say; } G[] = {
        { "guessed", "guessed: nobody has measured these" }, { "fitted", "fitted: chosen so that measured results come out" },
        { "documented", "from data sheets and standards" }, { "measured", "measured on an AP30" } };
    emu_t *e = r->soc->emu;
    double run = (double)(e->now - r->t0);
    emu_log(e, LOG_INFO, "timing report: the timings this run used, how often, and how long they took together");
    for (unsigned g = 0; g < 4; g++) {
        bool head = false;
        for (unsigned i = 0; i < TM_COUNT; i++) {
            if (!e->fig.used[i].count || strcmp(timing_known(i), G[g].known)) continue;
            if (!head) emu_log(e, LOG_INFO, "timing report: %s", G[g].say);
            head = true;
            char v[80];
            timing_describe(e->tm, i, v, sizeof v);
            emu_log(e, LOG_INFO, "timing report:   %-44s %8llu x %12.3f ms %6.2f %%%s", v, (unsigned long long)e->fig.used[i].count,
                    used_ps(r, i) / PS_PER_MS, run > 0 ? 100 * used_ps(r, i) / run : 0, e->tm[i] != timing_default(i) ? "  (changed)" : "");
        }
    }
    emu_log(e, LOG_INFO, "timing report: shares are of the whole run; the firmware may do something else meanwhile. Not counted: instructions, memory, DMA, the display bus");
}

static void json_text(FILE *f, const char *s)
{
    fputc('"', f);
    for (; *s; s++) {
        if (*s == '"' || *s == '\\') fputc('\\', f);
        if ((unsigned char)*s < 0x20) fprintf(f, "\\u%04x", *s);
        else fputc(*s, f);
    }
    fputc('"', f);
}

const char *report_write(report_t *r, const char *path, const char *version, const char *image, int status)
{
    collect(r);
    bool out = !strcmp(path, "-");
    FILE *f = out ? stdout : fopen(path, "w");
    if (!f) return strerror(errno);
    const char *base = image;
    for (const char *p = image; *p; p++) if (*p == '/' || *p == '\\') base = p + 1;
    fprintf(f, "{\n  \"ap30emu\": ");
    json_text(f, version);
    fprintf(f, ",\n  \"image\": ");
    json_text(f, base);
    fprintf(f, ",\n  \"exit_status\": %d,\n  \"ap30_timing\": %s,\n  \"figures\": {", status, timing_changed(r->soc->emu->tm) ? "false" : "true");
    for (int i = 0; i < F_COUNT; i++) {
        fprintf(f, "%s\n    \"%s\": ", i ? "," : "", fig[i].name);
        if (isnan(r->v[i])) fprintf(f, "null");
        else fprintf(f, fig[i].kind == 'n' ? "%.0f" : fig[i].kind == '%' ? "%.4f" : "%.9f", r->v[i]);
    }
    fprintf(f, "\n  },\n  \"timings\": {");
    for (unsigned i = 0, n = 0; i < TM_COUNT; i++) {
        if (!r->soc->emu->fig.used[i].count) continue;
        fprintf(f, "%s\n    \"%s\": { \"known\": \"%s\", \"changed\": %s, \"uses\": %llu, \"time\": %.9f }", n++ ? "," : "", timing_name(i),
                timing_known(i), r->soc->emu->tm[i] != timing_default(i) ? "true" : "false", (unsigned long long)r->soc->emu->fig.used[i].count,
                used_ps(r, i) / (double)PS_PER_S);
    }
    fprintf(f, "\n  },\n  \"expectations\": [");
    for (unsigned i = 0; i < r->nex; i++) { fprintf(f, "%s", i ? ", " : ""); json_text(f, r->ex[i].text); }
    fprintf(f, "]\n}\n");
    bool bad = ferror(f);
    if (out ? fflush(f) : fclose(f)) bad = true;
    return bad ? "write failed" : 0;
}

void report_free(report_t *r)
{
    if (!r) return;
    free(r->ex);
    free(r->took);
    free(r);
}
