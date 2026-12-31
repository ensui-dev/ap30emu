/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include "session.h"
#include "../board/board.h"
#include "../emu_int.h"

typedef struct { action_t a; bool down; } key_ev_t;
struct session {
    soc_t *soc;
    event_t ev;
    emu_time_t t0;
    key_ev_t wait[64];                           /* noticed, not at the player yet */
    unsigned nwait;
    char *text;                                  /* the script so far */
    size_t len, cap;
    FILE *live;
    const char *broken;
};

static void put(session_t *q, const char *s)
{
    size_t n = strlen(s);
    if (q->len + n + 1 > q->cap) {
        size_t cap = 2 * (q->len + n + 1);
        char *p = realloc(q->text, cap);
        if (!p) { q->broken = "no memory"; return; }
        q->text = p;
        q->cap = cap;
    }
    memcpy(q->text + q->len, s, n + 1);
    q->len += n;
    if (q->live) { fputs(s, q->live); fflush(q->live); }
}

static void stamp(const session_t *q, emu_time_t now, const char *what, char *out, size_t n)
{
    emu_time_t us = (now - q->t0) / PS_PER_US;
    snprintf(out, n, "%llu.%06llus %s\n", (unsigned long long)(us / 1000000), (unsigned long long)(us % 1000000), what);
}

static void deliver(emu_t *e, void *arg)
{
    session_t *q = arg;
    board_t *b = q->soc->board;
    for (unsigned i = 0; i < q->nwait; i++) {
        action_t a = q->wait[i].a;
        bool down = q->wait[i].down;
        char what[64], line[100];
        if ((a <= A_POWER && down) || a == A_WHEEL_UP || a == A_WHEEL_DOWN) if (e->fig.key) e->fig.key(e->fig.key_arg);
        input_apply(q->soc, a, down);
        if (a <= A_POWER) snprintf(what, sizeof what, "%s %s", down ? "press" : "release", action_name(a));
        else if (a == A_WHEEL_UP || a == A_WHEEL_DOWN) snprintf(what, sizeof what, "wheel %s", a == A_WHEEL_UP ? "+1" : "-1");
        else snprintf(what, sizeof what, "%s %s", action_name(a), (a == A_VBUS ? board_vbus(b) : a == A_MICROSD ? board_sd(b) :
                                                                    board_headphone(b, a == A_HP44)) ? "on" : "off");
        stamp(q, e->now, what, line, sizeof line);
        if (!q->broken) put(q, line);
    }
    q->nwait = 0;
}

session_t *session_new(soc_t *s, const char *head, const char *live, char *err, int errlen)
{
    session_t *q = calloc(1, sizeof *q);
    if (!q) { snprintf(err, (size_t)errlen, "no memory"); return 0; }
    if (live && !(q->live = fopen(live, "w"))) {
        snprintf(err, (size_t)errlen, "--record: cannot write %s: %s", live, strerror(errno));
        free(q);
        return 0;
    }
    q->soc = s;
    q->t0 = emu_now(s->emu);
    event_init(&q->ev, deliver, q);
    event_host(&q->ev);                          /* not part of save states */
    put(q, head);
    return q;
}

void session_input(session_t *q, action_t a, bool down)
{
    if (a > A_MICROSD || (a > A_POWER && !down) || q->nwait == sizeof q->wait / sizeof q->wait[0]) return;
    q->wait[q->nwait++] = (key_ev_t){ a, down };
    if (!event_queued(&q->ev)) event_schedule(q->soc->emu, &q->ev, emu_now(q->soc->emu) + PS_PER_MS / 2);
}

void session_break(session_t *q, const char *why)
{
    if (q->broken) return;
    char line[200];
    snprintf(line, sizeof line, "# %s: what came after isn't recorded\n", why);
    put(q, line);
    q->broken = why;
}

const char *session_save(session_t *q, const char *path)
{
    if (q->broken) return q->broken;
    FILE *f = fopen(path, "w");
    if (!f) return strerror(errno);
    char end[64];
    stamp(q, emu_now(q->soc->emu), "quit", end, sizeof end);
    bool ok = fputs(q->text, f) >= 0 && fputs(end, f) >= 0;
    return fclose(f) || !ok ? "write failed" : 0;
}

void session_free(session_t *q)
{
    if (!q) return;
    if (q->live) {
        char end[64];
        stamp(q, emu_now(q->soc->emu), "quit", end, sizeof end);
        if (!q->broken) fputs(end, q->live);
        fclose(q->live);
    }
    event_cancel(q->soc->emu, &q->ev);
    free(q->text);
    free(q);
}
