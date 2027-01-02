/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* The fetch unit's timing: a prefetch of three words that shares its RAM bank with data accesses to the same bank.
 *
 * fu_t is the model: what is in the buffer and on the bank, in cycles relative to the start of the next instruction.
 * Few of its states can be told apart later, so fetch_init() walks all that can be reached and numbers them; the
 * interpreter and the JITs carry a number (core_t.fs) and look the costs up. */
#include <string.h>
#include <stdlib.h>
#include "cpu_int.h"

struct fetch_tab fetch_tab[4];
static bool core_b;                              /* fetch_init: the table being made is core B's */

typedef struct {
    int8_t n;                                    /* words requested and not yet used up (0-3), the one PC is in first */
    int8_t arr[3];                               /* when each arrives (the last cycle of its data phase, + 1) */
    int8_t end;                                  /* when the bank is free */
    int8_t ifetch;                               /* it was a fetch: data waits one cycle more */
    int8_t sb;                                   /* when the write buffer is free */
    int8_t pos;                                  /* the next instruction's halfword in its word */
} fu_t;

static int max(int a, int b) { return a > b ? a : b; }

static void request(fu_t *f, int s, int w)       /* a word's data phase starts at s */
{
    f->end = (int8_t)(s + 1 + w);
    f->arr[f->n++] = f->end;
    f->ifetch = 1;
}

/* what can't matter any more is made equal: fewer states */
static void settle(fu_t *f)
{
    for (int i = 0; i < 3; i++) f->arr[i] = (int8_t)(i < f->n ? max(f->arr[i], -1) : 0);
    if (f->sb <= 1) f->sb = 0;
    if (f->end <= 0) f->ifetch = 0;              /* data comes in an instruction's cycle 1 at the earliest */
    if (f->end <= 0) f->end = 0;
}

/* the prefetch until cycle t: a word whenever the buffer has room and the bank is free */
static void run(fu_t *f, int t, int w)
{
    while (f->n < 3) {
        int s = max(f->end, 0);
        if (s >= t) break;
        request(f, s, w);
    }
}

/* the next instruction (hw halfwords) starts: returns how long it waits for its words */
static unsigned start(fu_t *f, unsigned hw, int w)
{
    int k = (f->pos + (int)hw - 1) >> 1, done = (f->pos + (int)hw) >> 1;
    while (f->n <= k) request(f, max(f->end, 0), w);
    int d = max(f->arr[k] + 1, 0);
    run(f, d, w);                                /* the prefetch goes on meanwhile */
    for (int i = 0; i < f->n; i++) f->arr[i] = (int8_t)(f->arr[i] - d);
    f->end = (int8_t)(f->end - d);
    f->sb = (int8_t)(f->sb - d);
    for (int i = done; i < f->n; i++) f->arr[i - done] = f->arr[i];
    f->n = (int8_t)(f->n - done);
    f->pos = (int8_t)((f->pos + hw) & 1);
    return (unsigned)d;
}

/* it takes n cycles and does ev: returns the cycles this adds, and makes its end cycle 0 */
static unsigned finish(fu_t *f, unsigned ev, int n, int w)
{
    int n0 = n;
    switch (ev) {
    case FE_DATA:                                /* data elsewhere: only the write buffer matters */
        n += max(f->sb - 1, 0);
        break;
    case FE_LOAD: case FE_LOADM: {               /* data from the code's bank: its last cycles, the next word after it */
        /* a single load in the other two cases of ld_cost [fitted: MUNIX T10 R3's J3 / J4, T22's K1-K3]: pipelined (1 cycle
         * + w) it waits 2 cycles more after a fetch; alone before a NOP (2 + w) it goes at once at w = 0, 3 cycles later at 1 */
        const bool piped = ev == FE_LOAD && n == 1 + w, alone = ev == FE_LOAD && n == 2 + w;
        int occ = ev == FE_LOAD ? 1 + w : max(n - 2, 1 + w), t = max(n - occ, 1);
        if (f->sb > t) { n += f->sb - t; t = f->sb; }
        run(f, t, w);
        /* left alone, the bank serves the fetch side, for nothing when the buffer is full: a load that doesn't follow
         * data directly waits for one such access, 1 + w cycles [measured: MUNIX T10 R3 at w = 0 / 1, dependent loads
         * (J6) 4.12 / 5.90 cycles, 3 / 4 from another RAM; that it is a fetch is inferred] */
        int s = piped ? max(f->end + 2 * f->ifetch, t) : alone ? max(f->end, t + 3 * w)
                      : max(f->end + f->ifetch, t + (f->end >= t && !f->ifetch ? 0 : 1 + w));
        n += s - t;
        f->end = (int8_t)(s + occ);
        f->ifetch = 0;
        break;
    }
    case FE_STORE: case FE_STOREM: {             /* from the write buffer, a cycle a word whatever the wait state */
        int t = 1;
        if (f->sb > t) { n += f->sb - t; t = f->sb; }
        run(f, t, w);
        if (core_b) n++;                         /* core B's own RAMs: a cycle more, for the store and for the bank [fitted: MUNIX
                                                  * T45 at four clock settings; core A's rows don't have it] */
        f->end = f->sb = (int8_t)(max(f->end, t + 1) + core_b + (ev == FE_STORE ? 1 : max(n0 - 1, 1)));   /* [fitted: T10's H7 and
                                                  * J5, T22's K4-K6; a multiple store's the same, inferred] */
        f->ifetch = 0;
        break;
    }
    case FE_NOTTAKEN:                            /* its target was fetched meanwhile, for nothing */
        f->end = (int8_t)(max(f->end, 0) + 1 + w);
        f->ifetch = 1;
        break;
    case FE_TAKEN: case FE_TAKEN + 1: {          /* the target's address goes out in the last cycle but one */
        run(f, n - 2, w);
        int s = max(f->end, n - 2);
        f->n = 0;
        request(f, s, w);
        f->pos = (int8_t)(ev - FE_TAKEN);
        break;
    }
    case FE_RESET: case FE_RESET + 1:            /* exception entry / return: their cycles include the refill */
        *f = (fu_t){ .n = 1, .arr = { (int8_t)(n - 1) }, .end = (int8_t)(n - 1), .pos = (int8_t)(ev - FE_RESET) };
        break;
    default:
        break;
    }
    run(f, n, w);
    for (int i = 0; i < f->n; i++) f->arr[i] = (int8_t)(f->arr[i] - n);   /* from its end on */
    f->end = (int8_t)(f->end - n);
    f->sb = (int8_t)(f->sb - n);
    settle(f);
    return (unsigned)(n - n0);
}

static unsigned find(fu_t *all, unsigned *cnt, unsigned room, const fu_t *f)
{
    for (unsigned i = 0; i < *cnt; i++)
        if (!memcmp(&all[i], f, sizeof *f)) return i;
    if (*cnt == room) abort();                   /* the model changed: more states than cpu_int.h has room for */
    all[*cnt] = *f;
    return (*cnt)++;
}

void fetch_init(void)
{
    static bool done;
    if (done) return;
    done = true;
    for (int tab = 0; tab < 4; tab++) {
        const int w = tab & 1;
        struct fetch_tab *t = &fetch_tab[tab];
        core_b = tab >> 1;
        static fu_t all[FS_MAX];                 /* between instructions */
        static fu_t in[FS_IN];                   /* an instruction has its words and starts */
        unsigned na = 0, ni = 0, di = 0;
        for (unsigned p = 0; p < 2; p++) {       /* states 0 / 1: after a reset, PC at halfword 0 / 1 */
            fu_t f = { 0 };
            finish(&f, FE_RESET + p, 1, w);
            find(all, &na, FS_MAX, &f);
        }
        for (unsigned a = 0; a < na; a++) {
            for (unsigned hw = 1; hw <= 2; hw++) {
                fu_t f = all[a];
                unsigned d = start(&f, hw, w);
                settle(&f);
                t->start[hw - 1][a] = (struct fs_step){ (uint8_t)find(in, &ni, FS_IN, &f), (uint8_t)d };
            }
            for (; di < ni; di++)
                for (unsigned ev = 0; ev < FE_COUNT; ev++)
                    for (unsigned n = 1; n < FE_CYC; n++) {
                        fu_t f = in[di];
                        unsigned x = finish(&f, ev, (int)n, w);
                        t->finish[ev][n][di] = (struct fs_step){ (uint8_t)find(all, &na, FS_MAX, &f), (uint8_t)x };
                    }
        }
        t->nstate = na; t->nin = ni;
        for (unsigned a = 0; a < na; a++)
            for (unsigned hw = 0; hw < 2; hw++) {   /* a 1-cycle register instruction, both steps */
                struct fs_step s = t->start[hw][a], e = t->finish[FE_PLAIN][1][s.fs];
                t->one[hw][a] = (struct fs_step){ e.fs, (uint8_t)(1 + s.add + e.add) };
                for (unsigned p = 0; p < 2; p++) {
                    e = t->finish[FE_TAKEN + p][2][s.fs];
                    t->taken[hw][p][a] = (struct fs_step){ e.fs, (uint8_t)(2 + s.add + e.add) };
                }
            }
        for (unsigned i = 0; i < ni; i++) {      /* "subs; bne to it" from the SUBS's start: a pass that ends as it began */
            struct fs_step a = t->finish[FE_PLAIN][1][i], b = t->start[0][a.fs];
            struct fs_step d = t->finish[FE_TAKEN + !in[i].pos][2][b.fs], e = t->start[0][d.fs];
            t->loop[i] = e.fs == i ? (uint8_t)(3 + a.add + b.add + d.add + e.add) : 0;
        }
    }
}

struct frun { struct frun *next; uint8_t k, w, before; uint16_t step[64]; struct fs_step t[]; };

const struct fs_step *fetch_run(unsigned w, const uint16_t *step, unsigned k, unsigned *before)
{
    static struct frun *hash[1024];              /* kept: programs have few different ones */
    const struct fetch_tab *t = &fetch_tab[w];
    uint32_t h = w;
    for (unsigned i = 0; i < k; i++) h = h * 31 + step[i];
    struct frun **head = &hash[(h ^ h >> 10) & 1023], *r;
    for (r = *head; r; r = r->next)
        if (r->k == k && r->w == w && !memcmp(r->step, step, k * sizeof *step)) break;
    if (!r) {
        r = calloc(1, sizeof *r + t->nstate * sizeof r->t[0]);
        if (!r || k > sizeof r->step / sizeof r->step[0]) abort();
        r->k = (uint8_t)k; r->w = (uint8_t)w;
        memcpy(r->step, step, k * sizeof *step);
        for (unsigned a = 0; a < t->nstate; a++) {
            unsigned fs = a, sum = 0;
            for (unsigned i = 0; i < k; i++) {
                if (i + 1 == k && sum > r->before) r->before = (uint8_t)sum;
                unsigned cyc = step[i] >> 1 & 15;
                struct fs_step s = t->start[step[i] & 1][fs], e = t->finish[step[i] >> 5][cyc][s.fs];
                sum += s.add + cyc + e.add;
                fs = e.fs;
            }
            r->t[a] = (struct fs_step){ (uint8_t)fs, (uint8_t)sum };
        }
        r->next = *head;
        *head = r;
    }
    if (before) *before = r->before;
    return r->t;
}

struct flast { struct flast *next; uint16_t v[4], step[64]; uint8_t k, w, wide; int8_t late; struct fs_step t[4][FS_MAX]; };

const struct fs_step *fetch_run_last(unsigned w, const uint16_t *step, unsigned k, bool wide, const uint16_t v[4],
                                     int late)
{
    static struct flast *hash[1024];
    const struct fetch_tab *t = &fetch_tab[w];
    uint32_t h = (uint32_t)(late + 8) * 8 + w * 2 + wide;
    for (unsigned i = 0; i < k; i++) h = h * 31 + step[i];
    for (unsigned i = 0; i < 4; i++) h = h * 31 + v[i];
    struct flast **head = &hash[(h ^ h >> 10) & 1023], *r;
    for (r = *head; r; r = r->next)
        if (r->k == k && r->w == w && r->wide == wide && r->late == late && !memcmp(r->v, v, sizeof r->v) &&
            !memcmp(r->step, step, k * sizeof *step)) break;
    if (!r) {
        r = calloc(1, sizeof *r);
        if (!r || k >= sizeof r->step / sizeof r->step[0]) abort();
        r->k = (uint8_t)k; r->w = (uint8_t)w; r->wide = wide; r->late = (int8_t)late;
        memcpy(r->v, v, sizeof r->v);
        memcpy(r->step, step, k * sizeof *step);
        const struct fs_step *run = k ? fetch_run(w, step, k, 0) : 0;
        for (unsigned i = 0; i < 4; i++) {
            unsigned ev = v[i] >> 8;
            for (unsigned a = 0; a < t->nstate; a++) {
                struct fs_step p = run ? run[a] : (struct fs_step){ (uint8_t)a, 0 }, q = t->start[wide][p.fs];
                unsigned cyc = (unsigned)((v[i] & 0xFF) + (q.add ? late : 0));
                struct fs_step e = t->finish[ev][cyc < FE_CYC ? cyc : FE_CYC - 1][q.fs];
                r->t[i][a] = (struct fs_step){ e.fs, (uint8_t)(p.add + q.add + cyc + e.add) };
            }
        }
        r->next = *head;
        *head = r;
    }
    return r->t[0];
}
