/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * The AP30's Bluetooth module: a chip with its own Bluetooth stack (JieLi), a transmitter to headphones. GPIO2_7 powers
 * it, UART1 (GPIO2_16 / GPIO2_17, 115200 8N1) carries short ASCII frames: 'C', a letter, two decimal digits with the
 * payload's length, the payload; a frame ends when the line falls silent. The frames are those of the public AP30
 * documentation (hardware/bluetooth.md, "Protocol").
 * No sound goes over this link: the module digitises the player's analog output [inferred there], so what the
 * headphones play is what --wav records while the stream is on.
 * What the module answers, and when, follows that page and runs with one module and one speaker on an AP30 (MUNIX
 * docs/t27.md and docs/t37.md). Not seen there, so assumed: several devices found in one search, a device that isn't
 * there, the poll's answer while connecting, and the CTOK, both after a CT and when the headphones are switched off.
 */
#include <stdio.h>
#include <string.h>
#include "../soc/soc.h"
#include "btmodule.h"
#include "../state.h"

#define FRAME_END   (2 * PS_PER_MS)              /* silence that ends a frame */
#define FRAME_GAP   (5 * PS_PER_MS)              /* silence between two messages of the module [assumption] */
#define BAUD        115200.0

enum { IDLE, SCANNING, LINKING, CONNECTED };

#define LOGI(m, ...) emu_log((m)->soc->emu, LOG_INFO, "bluetooth: " __VA_ARGS__)

static emu_time_t char_ps(void) { return (emu_time_t)(10e12 / BAUD); }

/* at: when it may begin; it waits for those before it */
static void queue(btmodule_t *m, const void *p, unsigned n, bool raw, emu_time_t at)
{
    if (m->qn == BT_QUEUE || n > BT_FRAME) return;
    unsigned i = (m->qhead + m->qn++) % BT_QUEUE;
    memcpy(m->q[i].b, p, n);
    m->q[i].n = n & 0x7F;
    m->q[i].raw = raw;
    m->q[i].at = at;
    if (!event_queued(&m->tx_ev)) event_schedule(m->soc->emu, &m->tx_ev, at + char_ps());
}
static void send(btmodule_t *m, const void *p, unsigned n, emu_time_t t) { queue(m, p, n, false, t); }
static emu_time_t answer(btmodule_t *m, emu_time_t t) { return t + TM_USE(m->soc->emu, BT_ANSWER); }
static void say(btmodule_t *m, const char *s, emu_time_t t) { send(m, s, (unsigned)strlen(s), t); }

static void say_device(btmodule_t *m, const char *what, const bt_device_t *d, emu_time_t t)
{
    uint8_t f[BT_FRAME];
    unsigned len = (unsigned)strlen(d->name), n = (unsigned)snprintf((char *)f, sizeof f, "%s%02u", what, 6 + len);
    memcpy(f + n, d->addr, 6);
    memcpy(f + n + 6, d->name, len);
    send(m, f, n + 6 + len, t);
}

static void tx_byte(emu_t *e, void *arg)
{
    btmodule_t *m = arg;
    emu_time_t t = m->tx_ev.when;
    if (!m->qn) return;
    uint8_t b = m->q[m->qhead].b[m->qpos++];
    if (((m->soc->grf.reg[0x48 / 4] >> 2) & 3) == 1) uart_receive(m->soc, 1, b, t);   /* GPIO2_17 as uart1a_rx */
    else if (!m->pins_noted) {
        m->pins_noted = true;
        LOGI(m, "the module sends, but GPIO2_17 is not UART1's receive pin");
    }
    bool last = m->qpos == m->q[m->qhead].n;
    if (last) { m->qpos = 0; m->qhead = (m->qhead + 1) % BT_QUEUE; m->qn--; }
    if (!m->qn) return;
    if (last) {
        if (!m->q[m->qhead].raw) t += FRAME_GAP;
        if (t < m->q[m->qhead].at) t = m->q[m->qhead].at;
    }
    event_schedule(e, &m->tx_ev, t + char_ps());
}

static void later(btmodule_t *m, emu_time_t t) { event_schedule(m->soc->emu, &m->ev, t); }

static void step(emu_t *e, void *arg)
{
    btmodule_t *m = arg;
    emu_time_t t = m->ev.when;
    (void)e;
    if (!m->ready) {
        m->ready = true;
        LOGI(m, "module ready");
        say(m, "CV13", t);
        return;
    }
    if (m->state == SCANNING) {
        unsigned n = m->away ? 0 : m->ndev;
        if (m->found < n && t < m->scan_end) {
            say_device(m, "CS", &m->dev[m->found++], t);
            emu_time_t next = t + TM_USE(m->soc->emu, BT_FOUND);
            later(m, m->found < n && next < m->scan_end ? next : m->scan_end > t ? m->scan_end : t + 1);
            return;
        }
        m->state = IDLE;
        say(m, "CSEN", t);
    } else if (m->state == LINKING) {
        if (m->target < m->ndev && !m->away) {
            m->state = CONNECTED;
            LOGI(m, "connected to \"%s\"", m->dev[m->target].name);
            say(m, m->again ? "CHOK" : "CLOK", t);
        } else {
            m->state = IDLE;
            LOGI(m, "nothing answers at that address");
            say(m, m->again ? "CHER" : "CLER", t);
        }
    }
}

static void link_down(btmodule_t *m, const char *why)
{
    if (m->state == CONNECTED) LOGI(m, "disconnected from \"%s\" (%s)", m->dev[m->target].name, why);
    m->state = IDLE;
    m->stream = 0;
    event_cancel(m->soc->emu, &m->ev);
}

static void frame(btmodule_t *m, emu_time_t t)
{
    const uint8_t *f = memchr(m->in, 'C', m->nin);
    unsigned n = f ? m->nin - (unsigned)(f - m->in) : 0;
    if (!m->ready || n < 2) return;              /* still starting, or not a frame (a boot message, a crash report) */
    switch (f[1]) {
    case 'S':
        if (m->state == CONNECTED || m->state == LINKING) link_down(m, "a scan starts");
        LOGI(m, "scanning (%u in reach)", m->away ? 0 : m->ndev);
        m->state = SCANNING;
        m->found = 0;
        event_cancel(m->soc->emu, &m->ev);
        say(m, "CKKK", answer(m, t));
        m->scan_end = t + TM_USE(m->soc->emu, BT_SCAN);
        later(m, m->ndev && !m->away ? t + TM_USE(m->soc->emu, BT_FIRST) : m->scan_end);
        break;
    case 'P':
        if (m->state == SCANNING) { m->state = IDLE; event_cancel(m->soc->emu, &m->ev); }
        say(m, "CKKKCPOK", answer(m, t));
        break;
    case 'L': case 'H':
        if (n < 10) return;
        if (m->state == CONNECTED && !memcmp(m->dev[m->target].addr, f + 4, 6)) {
            say(m, f[1] == 'H' ? "CHOK" : "CLOK", answer(m, t));
            break;
        }
        link_down(m, "another connection starts");
        for (m->target = 0; m->target < m->ndev && memcmp(m->dev[m->target].addr, f + 4, 6); m->target++) { }
        m->again = f[1] == 'H';
        m->state = LINKING;
        LOGI(m, "connecting to %02X:%02X:%02X:%02X:%02X:%02X", f[4], f[5], f[6], f[7], f[8], f[9]);
        bool there = m->target < m->ndev && !m->away;
        if (there && m->again) {                 /* whom it calls, and then that they are connected */
            say_device(m, "CKKKCH", &m->dev[m->target], answer(m, t));
            later(m, answer(m, t) + TM_USE(m->soc->emu, BT_RELINK));
        } else {
            say(m, "CKKK", answer(m, t));
            later(m, t + (there ? TM_USE(m->soc->emu, BT_LINK) : TM_USE(m->soc->emu, BT_NOLINK)));
        }
        break;
    case 'T':
        link_down(m, "by the player");
        say(m, "CTOK", answer(m, t));
        break;
    case 'Q':
        if (m->state == CONNECTED) say_device(m, "CQO", &m->dev[m->target], answer(m, t));
        else say(m, m->state == SCANNING ? "CQSOK" : m->state == LINKING ? "CQL" : "CQIOK", answer(m, t));
        break;
    case 'Y':
        if (n < 4) return;
        if (!m->stream != !f[3]) LOGI(m, "stream %s", f[3] ? "on" : "off");
        m->stream = f[3];
        say(m, "CKKKCYOK", answer(m, t));
        break;
    case 'C':
        say(m, "CKKK", answer(m, t));
        break;
    default:
        LOGI(m, "frame C%c not known", f[1] >= 0x20 && f[1] < 0x7F ? f[1] : '?');
    }
}

static void rx_quiet(emu_t *e, void *arg)
{
    btmodule_t *m = arg;
    (void)e;
    frame(m, m->rx_ev.when);
    m->nin = 0;
}

void bt_byte(btmodule_t *m, uint8_t b, double baud, emu_time_t t)
{
    if (!m->power || m->absent) return;
    if (baud < BAUD * 0.96 || baud > BAUD * 1.04) {
        if (!m->baud_noted) LOGI(m, "bytes at %.0f baud: the module listens at 115200", baud);
        m->baud_noted = true;
        return;
    }
    if (m->nin < sizeof m->in) m->in[m->nin++] = b;
    event_cancel(m->soc->emu, &m->rx_ev);
    event_schedule(m->soc->emu, &m->rx_ev, t + FRAME_END);
}

void bt_power(btmodule_t *m, bool on, emu_time_t t)
{
    if (on == m->power) return;
    m->power = on;
    emu_t *e = m->soc->emu;
    event_cancel(e, &m->ev); event_cancel(e, &m->rx_ev); event_cancel(e, &m->tx_ev);
    m->ready = m->again = m->turn = false;
    m->state = IDLE;
    m->stream = m->found = 0;
    m->nin = m->qn = m->qpos = 0;
    if (m->absent) return;
    LOGI(m, "module powered %s (GPIO2_7)", on ? "on" : "off");
    if (on) later(m, t + TM_USE(m->soc->emu, BT_START));
}

void bt_remote(btmodule_t *m, bt_remote_t key)
{
    /* for play and pause two words that take turns, whatever plays (MUNIX docs/t37.md); which comes first is assumed */
    const char *const f[] = { m->turn ? "CCOK" : "CPOK", "CBOK", "CAOK" };   /* play, next, previous */
    const char *word = f[key];
    if (m->state != CONNECTED) { LOGI(m, "a button on the headphones, but they are not connected"); return; }
    if (key == BT_REMOTE_PLAY) m->turn = !m->turn;
    say(m, word, emu_now(m->soc->emu));
}

void bt_set_away(btmodule_t *m, bool away)
{
    m->away = away;
    if (away && m->state == CONNECTED) { link_down(m, "switched off"); say(m, "CTOK", emu_now(m->soc->emu)); }
}

void bt_send(btmodule_t *m, const void *p, unsigned n)
{
    if (!m->power) { LOGI(m, "nothing sent: the module has no power (GPIO2_7)"); return; }
    if (m->qn == BT_QUEUE) { LOGI(m, "nothing sent: %d frames are waiting already", BT_QUEUE); return; }
    queue(m, p, n, true, emu_now(m->soc->emu));
}

bool bt_streaming(const btmodule_t *m) { return m->state == CONNECTED && m->stream; }

bool bt_add(btmodule_t *m, const char *spec)
{
    if (!strcmp(spec, "none")) { m->absent = true; return true; }
    if (m->ndev == BT_DEVICES) return false;
    bt_device_t *d = &m->dev[m->ndev];
    const char *eq = strrchr(spec, '=');
    size_t n = eq ? (size_t)(eq - spec) : strlen(spec);
    if (!n || n > BT_NAME_MAX) return false;
    memcpy(d->name, spec, n);
    d->name[n] = 0;
    static const uint8_t base[6] = { 0x02, 0x41, 0x50, 0x33, 0x30, 0x01 };   /* a locally administered address */
    memcpy(d->addr, base, 6);
    d->addr[5] = (uint8_t)(d->addr[5] + m->ndev);
    if (eq) {
        unsigned a[6];
        int used = 0;
        if (sscanf(eq + 1, "%2x:%2x:%2x:%2x:%2x:%2x%n", &a[0], &a[1], &a[2], &a[3], &a[4], &a[5], &used) != 6 ||
            eq[1 + used]) return false;
        for (int i = 0; i < 6; i++) d->addr[i] = (uint8_t)a[i];
    }
    m->ndev++;
    return true;
}

void bt_init(btmodule_t *m, soc_t *s)
{
    memset(m, 0, sizeof *m);
    m->soc = s;
    event_init(&m->rx_ev, rx_quiet, m);
    event_init(&m->tx_ev, tx_byte, m);
    event_init(&m->ev, step, m);
}

void bt_state(st_t *st, btmodule_t *m)
{
    ST_STRUCT(st, "bluetooth", m, ST_KEEP(btmodule_t, soc), ST_KEEP(btmodule_t, rx_ev.fn), ST_KEEP(btmodule_t, rx_ev.arg),
              ST_KEEP(btmodule_t, tx_ev.fn), ST_KEEP(btmodule_t, tx_ev.arg), ST_KEEP(btmodule_t, ev.fn),
              ST_KEEP(btmodule_t, ev.arg));
}
