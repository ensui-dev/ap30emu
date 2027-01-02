/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Built-in USB host (see host.h). Timing follows the USB 2.0 specification where it sets one: 100 ms attach
 * debounce (7.1.7.3) with the bus idle, so the device suspends after 3 ms (7.1.7.6), 50 ms root-port reset (7.1.7.5, TDRSTR), 10 ms reset recovery (TRSTRCY), 2 ms after
 * SET_ADDRESS (9.2.6.3). A packet takes its high-speed wire time. A NAKed transaction is tried again every
 * usb.pc_retry, as a host controller keeps polling: the first try after the device side changed (an endpoint enabled,
 * FIFO written) gets through.
 * When the firmware switches the data lines to the board's USB audio chip (board.c), the RKNanoD's side sees an idle bus
 * and the PC a different device. That chip runs its own firmware: its identity is logged, as read from an AP30,
 * and the PC can play a file through it (usbaudio.c).
 * Mass storage: USB Mass Storage Class Bulk-Only Transport 1.0 with SCSI commands (SPC / SBC).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "host.h"
#include "host_int.h"
#include "../soc/soc.h"
#include "../soc/usbotg.h"
#include "../board/board.h"
#include "../state.h"
#include "../board/usbaudio.h"

enum { H_OFF, H_AWAY, H_WAIT_PULLUP, H_BUS_IDLE, H_DEBOUNCE, H_RESET, H_RECOVERY, H_RUN, H_IDLE };
enum { X_CTRL, X_BULK_IN, X_BULK_OUT };
enum { R_OK = 0, R_STALL = -1, R_TIMEOUT = -2 };

typedef struct usbhost usbhost_t;
typedef void (*done_fn)(usbhost_t *h, int res);

typedef struct xfer {
    int kind;
    unsigned ep;
    uint8_t setup[8];
    uint8_t *buf;
    unsigned len, done;
    int stage;                                   /* control: 0 SETUP, 1 data, 2 status */
    bool data_in;
    bool on_wire;                                /* an IN packet is being sent: the device learns of its success at the end */
    bool zlp, zlp_sent;                          /* bulk OUT: end a transfer of whole packets with a zero-length one */
    bool no_timeout;                             /* a client (USB/IP) times out on its own and unlinks */
    emu_time_t start;
    done_fn fn;
} xfer_t;

struct usbhost {
    soc_t *s;
    emu_t *e;
    event_t ev;
    int state;
    bool busy, waiting;                          /* a transfer is running / it got NAKed and waits for the device */
    xfer_t x;
    emu_time_t t_attach;
    uint64_t naks;
    emu_time_t t_nak;                            /* when the running transfer was first told "not yet" */
    bool probe;                                  /* built-in PC: configure and probe; else export (USB/IP) */
    bool ready;                                  /* export: addressed, descriptors read */
    unsigned ep_mps[2][16];                      /* [in][ep] from the configuration descriptor */
    usbhost_done_fn api_fn;
    void *api_ctx;
    void (*listener)(void *ctx, bool ready);
    void *listener_ctx;

    /* enumeration */
    int step;
    unsigned mps0, nstr, cur_str, enum_tries;
    uint8_t dev[18], cfg[1024];
    unsigned cfg_len;
    uint16_t lang;
    uint8_t buf[4096];

    /* mass storage */
    int msc_if, msc_in, msc_out;
    unsigned msc_mps_in, msc_mps_out;
    unsigned max_lun, lun, tries;
    uint32_t tag;
    int mstep;
    uint8_t cbw[31], csw[13], data[131072];  /* data: up to the largest READ of a series */
    uint8_t blk0[512];                           /* block 0 of the LUN, to check the multi-block READ against */
    uint32_t bs, nblocks;
    emu_time_t rd_start;
    unsigned data_len;
    bool data_in;
    void (*cmd_done)(usbhost_t *h, int status);

    /* a series of reads (usbhost_read_series) */
    unsigned rs_size, rs_n;                      /* which size, which read of it */
    uint32_t rs_lba;
    emu_time_t rs_cmd, rs_cbw, rs_dat;           /* this command's start, the end of its CBW and of its data */
    emu_time_t rs_sum[3], rs_min, rs_max, rs_t0; /* CBW, data, CSW */
};

#define RS_SIZES 8u
static struct { unsigned kib[RS_SIZES], sizes, count; } g_series;    /* the command line's, not part of a state */

#define LOGI(h, ...) emu_log((h)->e, LOG_INFO, "usb host: " __VA_ARGS__)
#define LOGD(h, ...) emu_log((h)->e, LOG_DEBUG, "usb host: " __VA_ARGS__)

static unsigned g_speed;                         /* of the device being talked to: 0 high, 1 full, 2 low */
static usbhost_t *g_host;                        /* the one host (the controller has one port) */
static emu_time_t wire_ps(unsigned bytes)        /* a packet on the wire: 480 / 12 / 1.5 Mbit/s */
{
    return g_speed == 0 ? PS_PER_US + (emu_time_t)bytes * 16667 : g_speed == 1 ? 5 * PS_PER_US + (emu_time_t)bytes * 666667
           : 40 * PS_PER_US + (emu_time_t)bytes * 5333333;
}

static void at(usbhost_t *h, emu_time_t t) { event_schedule(h->e, &h->ev, t); }
static void after(usbhost_t *h, emu_time_t dt) { at(h, emu_now(h->e) + dt); }

/* ---- transfers -------------------------------------------------------------------------------------------------- */
static void start(usbhost_t *h, emu_time_t delay)
{
    h->busy = true;
    h->waiting = false;
    h->x.done = 0;
    h->x.stage = 0;
    h->x.start = emu_now(h->e) + delay;
    after(h, delay);
}

static void control(usbhost_t *h, uint8_t rt, uint8_t req, uint16_t val, uint16_t idx, uint16_t len, uint8_t *buf,
                    done_fn fn, emu_time_t delay)
{
    xfer_t *x = &h->x;
    memset(x, 0, sizeof *x);
    x->kind = X_CTRL;
    uint8_t s[8] = { rt, req, (uint8_t)val, (uint8_t)(val >> 8), (uint8_t)idx, (uint8_t)(idx >> 8), (uint8_t)len,
                     (uint8_t)(len >> 8) };
    memcpy(x->setup, s, 8);
    x->buf = buf;
    x->len = len;
    x->data_in = rt & 0x80;
    x->fn = fn;
    start(h, delay);
}

static void bulk(usbhost_t *h, bool in, unsigned ep, uint8_t *buf, unsigned len, done_fn fn)
{
    xfer_t *x = &h->x;
    memset(x, 0, sizeof *x);
    x->kind = in ? X_BULK_IN : X_BULK_OUT;
    x->ep = ep;
    x->buf = buf;
    x->len = len;
    x->fn = fn;
    start(h, 20 * PS_PER_US);
}

static void finish(usbhost_t *h, int res)
{
    h->busy = false;
    h->waiting = false;
    if (h->x.fn) h->x.fn(h, res);
}

/* one transaction of the running transfer */
static void transact(usbhost_t *h)
{
    xfer_t *x = &h->x;
    soc_t *s = h->s;
    usb_res_t r;
    unsigned n = 0, mps;
    emu_time_t cost = wire_ps(0);
    bool next_stage = false, complete = false, sent = x->on_wire;
    if (!sent && (x->kind == X_BULK_IN || (x->kind == X_CTRL && x->stage && (x->stage == 1) == (x->data_in && x->len)))) {
        int bytes = usbotg_in_ready(s, x->kind == X_CTRL ? 0 : x->ep);
        if (bytes >= 0) {
            x->on_wire = true;
            h->waiting = false;
            after(h, wire_ps((unsigned)bytes));
            return;
        }
    }
    x->on_wire = false;
    if (x->kind == X_CTRL) {
        mps = h->mps0;
        if (x->stage == 0) {
            r = usbotg_setup(s, x->setup);
            cost = wire_ps(8);
            if (r == USB_ACK) { x->stage = x->len ? 1 : 2; next_stage = true; }
        } else if (x->stage == 1 && x->data_in) {
            unsigned want = x->len - x->done < mps ? x->len - x->done : mps;
            r = usbotg_in(s, 0, x->buf + x->done, want, &n);
            cost = wire_ps(n);
            if (r == USB_ACK) { x->done += n; if (n < mps || x->done >= x->len) { x->stage = 2; next_stage = true; } }
        } else if (x->stage == 1) {
            unsigned chunk = x->len - x->done < mps ? x->len - x->done : mps;
            r = usbotg_out(s, 0, x->buf + x->done, chunk);
            cost = wire_ps(chunk);
            if (r == USB_ACK) { x->done += chunk; if (x->done >= x->len) { x->stage = 2; next_stage = true; } }
        } else {                                 /* status: the opposite direction, zero length */
            if (x->data_in && x->len) r = usbotg_out(s, 0, 0, 0);
            else r = usbotg_in(s, 0, h->buf, 0, &n);
            if (r == USB_ACK) complete = true;
        }
    } else if (x->kind == X_BULK_IN) {
        mps = h->ep_mps[1][x->ep & 15] ? h->ep_mps[1][x->ep & 15] : g_speed ? 64 : 512;
        unsigned want = x->len - x->done < mps ? x->len - x->done : mps;
        r = usbotg_in(s, x->ep, x->buf + x->done, want, &n);
        cost = wire_ps(n);
        if (r == USB_ACK) { x->done += n; if (n < mps || x->done >= x->len) complete = true; }
    } else {
        mps = h->ep_mps[0][x->ep & 15] ? h->ep_mps[0][x->ep & 15] : g_speed ? 64 : 512;
        unsigned chunk = x->len - x->done < mps ? x->len - x->done : mps;
        bool zlp_now = x->done >= x->len && x->len;
        r = usbotg_out(s, x->ep, x->buf + x->done, zlp_now ? 0 : chunk);
        cost = wire_ps(zlp_now ? 0 : chunk);
        if (r == USB_ACK) {
            if (zlp_now) complete = true;
            else {
                x->done += chunk;
                if (x->done >= x->len && !(x->zlp && x->len % mps == 0)) complete = true;
            }
        }
    }
    if (r == USB_STALL) {
        LOGD(h, "STALL (%s, ep %u, stage %d)", x->kind == X_CTRL ? "control" : "bulk", x->ep, x->stage);
        finish(h, R_STALL);
        return;
    }
    if (r == USB_NAK) {
        h->naks++;
        if (!h->waiting) h->t_nak = emu_now(h->e);
        h->waiting = true;
        emu_time_t limit = x->kind == X_CTRL ? 5 * PS_PER_S : 30 * PS_PER_S;
        if (!x->no_timeout && emu_now(h->e) - x->start > limit) {
            LOGI(h, "%s transfer on endpoint %u got no answer for %llu s: given up", x->kind == X_CTRL ? "control" :
                 "bulk", x->ep, (unsigned long long)(limit / PS_PER_S));
            finish(h, R_TIMEOUT);
            return;
        }
        after(h, PS_PER_MS);                     /* or earlier, when the device side changes (kick) */
        return;
    }
    h->waiting = false;
    if (sent) cost = 0;                          /* spent already */
    if (complete) {
        at(h, emu_now(h->e) + cost);             /* the handshake ends after the packet */
        h->x.stage = 3;
        return;
    }
    after(h, cost + (next_stage ? 2 * PS_PER_US : 0));
}

/* ---- descriptors ------------------------------------------------------------------------------------------------ */
static void ascii_of(const uint8_t *d, unsigned n, char *out, unsigned cap)
{
    unsigned k = 0;
    for (unsigned i = 2; i + 1 < n && k + 1 < cap; i += 2) {
        unsigned c = d[i] | d[i + 1] << 8;
        out[k++] = c >= 32 && c < 127 ? (char)c : '?';
    }
    out[k] = 0;
}

static const char *class_name(unsigned c, unsigned sub, unsigned proto)
{
    if (c == 8) return sub == 6 && proto == 0x50 ? "mass storage, SCSI, bulk-only" : "mass storage";
    if (c == 1) return sub == 1 ? "audio control" : sub == 2 ? "audio streaming" : "audio";
    if (c == 3) return "HID";
    if (c == 0xFF) return "vendor";
    return "?";
}

static void log_config(usbhost_t *h)
{
    const uint8_t *d = h->cfg;
    unsigned n = h->cfg_len;
    if (n >= 9)
        LOGI(h, "configuration %u: %u interface(s), %s-powered, %u mA", d[5], d[4], (d[7] & 0x40) ? "self" : "bus",
             d[8] * 2u);
    for (unsigned i = 0; i + 2 <= n && d[i] >= 2; i += d[i]) {
        const uint8_t *p = d + i;
        if (p[1] == 4 && p[0] >= 9) {
            LOGI(h, "  interface %u alt %u: class %02x/%02x/%02x (%s), %u endpoint(s)", p[2], p[3], p[5], p[6], p[7],
                 class_name(p[5], p[6], p[7]), p[4]);
            if (p[5] == 8 && p[6] == 6 && p[7] == 0x50 && h->msc_if < 0) h->msc_if = p[2];
        } else if (p[1] == 5 && p[0] >= 7) {
            static const char *type[4] = { "control", "isochronous", "bulk", "interrupt" };
            unsigned mps = p[4] | (p[5] & 7) << 8;
            h->ep_mps[(p[2] & 0x80) ? 1 : 0][p[2] & 15] = mps;
            LOGI(h, "    endpoint 0x%02x %s %s, %u bytes", p[2], (p[2] & 0x80) ? "IN" : "OUT", type[p[3] & 3], mps);
            if ((p[3] & 3) == 2 && h->msc_if >= 0) {
                if ((p[2] & 0x80) && h->msc_in < 0) { h->msc_in = p[2] & 15; h->msc_mps_in = mps; }
                if (!(p[2] & 0x80) && h->msc_out < 0) { h->msc_out = p[2] & 15; h->msc_mps_out = mps; }
            }
        }
    }
}

/* ---- mass storage (bulk-only transport) ------------------------------------------------------------------------ */
static void msc_next(usbhost_t *h, int status);

static void bot_csw_done(usbhost_t *h, int res)
{
    uint32_t sig = h->csw[0] | h->csw[1] << 8 | h->csw[2] << 16 | (uint32_t)h->csw[3] << 24;
    uint32_t tag = h->csw[4] | h->csw[5] << 8 | h->csw[6] << 16 | (uint32_t)h->csw[7] << 24;
    if (res || h->x.done != 13 || sig != 0x53425355u || tag != h->tag) {
        LOGI(h, "bad CSW (result %d, %u bytes, signature 0x%08x, tag %u for %u)", res, h->x.done, sig, tag, h->tag);
        h->cmd_done(h, -1);
        return;
    }
    h->cmd_done(h, h->csw[12]);
}

static void bot_read_csw(usbhost_t *h, int res)
{
    (void)res;
    bulk(h, true, (unsigned)h->msc_in, h->csw, 13, bot_csw_done);
}

static void bot_data_done(usbhost_t *h, int res)
{
    h->data_len = h->x.done;
    h->rs_dat = emu_now(h->e);
    if (res == R_STALL) {                        /* clear the halt, then the CSW */
        control(h, 0x02, 0x01, 0, (uint16_t)(h->data_in ? 0x80 | h->msc_in : h->msc_out), 0, 0, bot_read_csw,
                20 * PS_PER_US);
        return;
    }
    bot_read_csw(h, res);
}

static void bot_cbw_done(usbhost_t *h, int res)
{
    if (res) { h->cmd_done(h, -1); return; }
    h->rs_cbw = emu_now(h->e);
    unsigned len = h->cbw[8] | h->cbw[9] << 8 | h->cbw[10] << 16 | (unsigned)h->cbw[11] << 24;
    if (!len) { bot_read_csw(h, 0); return; }
    if (h->data_in) bulk(h, true, (unsigned)h->msc_in, h->data, len, bot_data_done);
    else bulk(h, false, (unsigned)h->msc_out, h->data, len, bot_data_done);
}

static void scsi(usbhost_t *h, const uint8_t *cb, unsigned cblen, unsigned len, bool in,
                 void (*fn)(usbhost_t *h, int status))
{
    memset(h->cbw, 0, sizeof h->cbw);
    uint32_t tag = ++h->tag;
    uint8_t head[15] = { 0x55, 0x53, 0x42, 0x43, (uint8_t)tag, (uint8_t)(tag >> 8), (uint8_t)(tag >> 16),
                         (uint8_t)(tag >> 24), (uint8_t)len, (uint8_t)(len >> 8), (uint8_t)(len >> 16),
                         (uint8_t)(len >> 24), (uint8_t)(in ? 0x80 : 0), (uint8_t)h->lun, (uint8_t)cblen };
    memcpy(h->cbw, head, 15);
    memcpy(h->cbw + 15, cb, cblen);
    h->data_in = in;
    h->data_len = 0;
    h->cmd_done = fn;
    h->rs_cmd = emu_now(h->e);
    bulk(h, false, (unsigned)h->msc_out, h->cbw, 31, bot_cbw_done);
}

static void trim(char *s) { for (size_t n = strlen(s); n && s[n - 1] == ' '; n--) s[n - 1] = 0; }

static void log_block0(usbhost_t *h)
{
    const uint8_t *b = h->data;
    if (h->data_len < 512) { LOGI(h, "LUN %u block 0: %u bytes", h->lun, h->data_len); return; }
    bool sig = b[510] == 0x55 && b[511] == 0xAA;
    if (sig && (b[0] == 0xEB || b[0] == 0xE9) && !memcmp(b + 82, "FAT32", 5))
        LOGI(h, "LUN %u block 0: FAT32 boot sector, volume label \"%.11s\"", h->lun, (const char *)b + 71);
    else if (sig && (b[0] == 0xEB || b[0] == 0xE9) && !memcmp(b + 54, "FAT", 3))
        LOGI(h, "LUN %u block 0: FAT boot sector, volume label \"%.11s\"", h->lun, (const char *)b + 43);
    else if (sig) {
        const uint8_t *p = b + 446;
        LOGI(h, "LUN %u block 0: partition table, first partition type 0x%02x at block %u, %u blocks", h->lun, p[4],
             p[8] | p[9] << 8 | p[10] << 16 | (unsigned)p[11] << 24, p[12] | p[13] << 8 | p[14] << 16 | (unsigned)p[15] << 24);
    } else
        LOGI(h, "LUN %u block 0: no boot signature", h->lun);
}

static void msc_next(usbhost_t *h, int status);
static void series_next(usbhost_t *h, int status);

/* one READ(10) of the series */
static void series_read(usbhost_t *h)
{
    uint32_t n = g_series.kib[h->rs_size] * 1024u / h->bs;
    if (n > h->nblocks - h->rs_lba) h->rs_lba = 0;
    uint32_t a = h->rs_lba;
    uint8_t rd[10] = { 0x28, 0, (uint8_t)(a >> 24), (uint8_t)(a >> 16), (uint8_t)(a >> 8), (uint8_t)a, 0,
                       (uint8_t)(n >> 8), (uint8_t)n, 0 };
    h->rs_lba += n;
    scsi(h, rd, 10, n * h->bs, true, series_next);
}

static bool series_start(usbhost_t *h)
{
    if (!g_series.sizes || h->bs != 512) return false;
    for (unsigned i = 0; i < g_series.sizes; i++)
        if (g_series.kib[i] * 2u > h->nblocks) { LOGI(h, "LUN %u: read series: the disk is smaller than %u KiB", h->lun, g_series.kib[i]); return false; }
    h->rs_size = h->rs_n = 0;
    h->rs_lba = h->nblocks > 4096 ? 2048 : 0;
    memset(h->rs_sum, 0, sizeof h->rs_sum);
    h->rs_min = ~(emu_time_t)0;
    h->rs_max = 0;
    h->rs_t0 = emu_now(h->e);
    series_read(h);
    return true;
}

static void msc_lun_done(usbhost_t *h);
static void series_next(usbhost_t *h, int status)
{
    emu_time_t now = emu_now(h->e), data = h->rs_dat - h->rs_cbw;
    unsigned kib = g_series.kib[h->rs_size], n = g_series.count;
    if (status || h->data_len != kib * 1024u) {
        LOGI(h, "LUN %u: read series: a READ of %u KiB failed (status %d, %u bytes)", h->lun, kib, status, h->data_len);
        msc_lun_done(h);
        return;
    }
    h->rs_sum[0] += h->rs_cbw - h->rs_cmd;
    h->rs_sum[1] += data;
    h->rs_sum[2] += now - h->rs_dat;
    if (data < h->rs_min) h->rs_min = data;
    if (data > h->rs_max) h->rs_max = data;
    if (++h->rs_n == n) {
        double us = (double)PS_PER_US * n;
        LOGI(h, "LUN %u: %u reads of %u KiB: %.2f MB/s; command %.0f, data %.0f (%.0f to %.0f), status %.0f us", h->lun, n,
             kib, (double)n * kib * 1024 / ((double)(now - h->rs_t0) / (double)PS_PER_US), (double)h->rs_sum[0] / us,
             (double)h->rs_sum[1] / us, (double)h->rs_min / (double)PS_PER_US, (double)h->rs_max / (double)PS_PER_US,
             (double)h->rs_sum[2] / us);
        if (++h->rs_size == g_series.sizes) { msc_lun_done(h); return; }
        h->rs_n = 0;
        memset(h->rs_sum, 0, sizeof h->rs_sum);
        h->rs_min = ~(emu_time_t)0;
        h->rs_max = 0;
        h->rs_t0 = now;
    }
    series_read(h);
}

int usbhost_read_series(const char *list)
{
    memset(&g_series, 0, sizeof g_series);
    g_series.count = 20;
    for (const char *p = list; ; p++) {
        char *end;
        unsigned long v = strtoul(p, &end, 10);
        if (end == p || *p < '0' || *p > '9' || !v || v > 128 || g_series.sizes == RS_SIZES) return -1;
        g_series.kib[g_series.sizes++] = (unsigned)v;
        p = end;
        if (*p == 'x') {
            v = strtoul(p + 1, &end, 10);
            if (end == p + 1 || p[1] < '0' || p[1] > '9' || !v || v > 100000 || *end) return -1;
            g_series.count = (unsigned)v;
            return 0;
        }
        if (!*p) return 0;
        if (*p != ',') return -1;
    }
}

static void msc_lun_done(usbhost_t *h)
{
    if (h->lun < h->max_lun) {
        h->lun++;
        h->mstep = 0;
        msc_next(h, 0);
    } else {
        LOGI(h, "mass storage probe done, %.3f s after the cable went in",
             (double)(emu_now(h->e) - h->t_attach) / (double)PS_PER_S);
        h->state = H_IDLE;
    }
}

/* per LUN: INQUIRY -> TEST UNIT READY (retried while not ready) -> READ CAPACITY -> READ block 0 -> READ of the
 * first 64 KiB in one command, as a PC's first reads are (a transfer of many packets: a device whose endpoint
 * transfer counters are too narrow for it shows up here) */
static void msc_next(usbhost_t *h, int status)
{
    static const uint8_t inquiry[6] = { 0x12, 0, 0, 0, 36, 0 }, tur[6] = { 0 }, sense[6] = { 0x03, 0, 0, 0, 18, 0 };
    static const uint8_t cap[10] = { 0x25 }, rd[10] = { 0x28, 0, 0, 0, 0, 0, 0, 0, 1, 0 };
    switch (h->mstep++) {
    case 0:
        scsi(h, inquiry, 6, 36, true, msc_next);
        break;
    case 1: {
        if (status) { LOGI(h, "LUN %u: INQUIRY failed (status %d)", h->lun, status); h->mstep = 6; msc_next(h, 0); break; }
        char vendor[9], product[17], rev[5];
        memcpy(vendor, h->data + 8, 8); vendor[8] = 0; trim(vendor);
        memcpy(product, h->data + 16, 16); product[16] = 0; trim(product);
        memcpy(rev, h->data + 32, 4); rev[4] = 0; trim(rev);
        LOGI(h, "LUN %u: \"%s\" \"%s\" \"%s\", type %u%s", h->lun, vendor, product, rev, h->data[0] & 31,
             (h->data[1] & 0x80) ? ", removable" : "");
        h->tries = 0;
        scsi(h, tur, 6, 0, false, msc_next);
        break;
    }
    case 2:
        if (status) {                            /* not ready: sense, then try again a little later */
            h->mstep = 20;
            scsi(h, sense, 6, 18, true, msc_next);
            break;
        }
        scsi(h, cap, 10, 8, true, msc_next);
        break;
    case 3: {
        if (status || h->data_len < 8) { LOGI(h, "LUN %u: READ CAPACITY failed", h->lun); h->mstep = 6; msc_next(h, 0); break; }
        uint32_t last = (uint32_t)h->data[0] << 24 | h->data[1] << 16 | h->data[2] << 8 | h->data[3];
        uint32_t bs = (uint32_t)h->data[4] << 24 | h->data[5] << 16 | h->data[6] << 8 | h->data[7];
        double bytes = (last + 1.0) * bs;
        LOGI(h, "LUN %u: %u blocks of %u bytes (%.1f %s)", h->lun, last + 1, bs,
             bytes >= 1048576.0 ? bytes / 1048576.0 : bytes / 1024.0, bytes >= 1048576.0 ? "MiB" : "KiB");
        h->bs = bs;
        h->nblocks = last + 1;
        scsi(h, rd, 10, 512, true, msc_next);
        break;
    }
    case 4: {
        if (status) { LOGI(h, "LUN %u: READ of block 0 failed (status %d)", h->lun, status); msc_lun_done(h); break; }
        log_block0(h);
        uint32_t n = h->bs >= 512 && h->bs <= 65536u ? (uint32_t)(65536u / h->bs) : 0;
        if (n > h->nblocks) n = h->nblocks;
        if (n < 2 || h->data_len < 512) { msc_lun_done(h); break; }
        memcpy(h->blk0, h->data, 512);
        uint8_t rdn[10] = { 0x28, 0, 0, 0, 0, 0, 0, (uint8_t)(n >> 8), (uint8_t)n, 0 };
        h->rd_start = emu_now(h->e);
        scsi(h, rdn, 10, n * h->bs, true, msc_next);
        break;
    }
    case 5: {
        uint32_t n = (uint32_t)(65536u / h->bs);
        if (n > h->nblocks) n = h->nblocks;
        double s = (double)(emu_now(h->e) - h->rd_start) / (double)PS_PER_S;
        if (status || h->data_len != n * h->bs)
            LOGI(h, "LUN %u: READ of blocks 0-%u failed (status %d, %u of %u bytes)", h->lun, n - 1, status,
                 h->data_len, n * h->bs);
        else
            LOGI(h, "LUN %u: blocks 0-%u (%u KiB) in one READ, %s, %.2f ms (%.1f MB/s)", h->lun, n - 1,
                 n * h->bs / 1024, memcmp(h->data, h->blk0, 512) ? "block 0 DIFFERS from the single read" :
                 "block 0 as read alone", s * 1e3, s > 0 ? n * h->bs / s / 1e6 : 0.0);
        if (!status && series_start(h)) break;
        msc_lun_done(h);
        break;
    }
    case 6:
        msc_lun_done(h);
        break;
    case 20: {                                   /* sense data of a failed TEST UNIT READY */
        unsigned key = h->data_len >= 14 ? h->data[2] & 15 : 0, asc = h->data_len >= 14 ? h->data[12] : 0;
        if (key == 2 && asc == 0x3A) {           /* medium not present: final, as a PC treats it */
            LOGI(h, "LUN %u: no medium", h->lun);
            h->mstep = 6;
            msc_next(h, 0);
            break;
        }
        if (h->tries++ == 0 || h->tries % 10 == 0)
            LOGI(h, "LUN %u: not ready (sense key %u, ASC 0x%02x)%s", h->lun, key, asc,
                 h->tries > 1 ? ", still" : ", trying again every 0.5 s");
        if (h->tries > 120) { LOGI(h, "LUN %u: never became ready", h->lun); h->mstep = 6; msc_next(h, 0); break; }
        h->mstep = 21;                           /* wait, then TEST UNIT READY again (tick calls back) */
        after(h, PS_PER_S / 2);
        break;
    }
    case 21:
        h->mstep = 2;
        scsi(h, tur, 6, 0, false, msc_next);
        break;
    }
}

static void max_lun_done(usbhost_t *h, int res)
{
    h->max_lun = res == R_OK && h->x.done == 1 ? h->buf[0] : 0;
    LOGI(h, "mass storage: %u LUN(s)%s", h->max_lun + 1, res == R_STALL ? " (GET MAX LUN stalled)" : "");
    h->lun = 0;
    h->mstep = 0;
    msc_next(h, 0);
}

/* ---- enumeration ------------------------------------------------------------------------------------------------ */
static void enum_next(usbhost_t *h, int res);

/* manufacturer, product, serial number (those the device descriptor names), then SET_CONFIGURATION */
static void next_string(usbhost_t *h)
{
    while (h->nstr < 3 && !h->dev[14 + h->nstr]) h->nstr++;
    if (h->nstr < 3) {
        h->cur_str = h->nstr++;
        h->step = 7;
        control(h, 0x80, 6, (uint16_t)(0x0300 | h->dev[14 + h->cur_str]), h->lang, 255, h->buf, enum_next,
                20 * PS_PER_US);
        return;
    }
    h->msc_if = h->msc_in = h->msc_out = -1;
    memset(h->ep_mps, 0, sizeof h->ep_mps);
    log_config(h);
    if (!h->probe) {                             /* export: the client configures the device itself */
        h->ready = true;
        h->state = H_IDLE;
        LOGI(h, "ready to export, %.3f s after the cable went in", (double)(emu_now(h->e) - h->t_attach) / (double)PS_PER_S);
        if (h->listener) h->listener(h->listener_ctx, true);
        return;
    }
    h->step = 10;
    control(h, 0x00, 9, h->cfg[5], 0, 0, 0, enum_next, 20 * PS_PER_US);   /* SET_CONFIGURATION */
}

static void enum_next(usbhost_t *h, int res)
{
    if (res == R_STALL && (h->step == 6 || h->step == 8)) {   /* no texts, or not this one: a PC goes on without */
        if (h->step == 6) { h->nstr = 3; LOGI(h, "no texts (the device refuses them)"); }
        next_string(h);
        return;
    }
    if (res) {                                   /* as a PC does: reset the port and start over, a few times */
        LOGI(h, "enumeration step %d failed (%s)%s", h->step, res == R_STALL ? "STALL" : "no answer",
             h->enum_tries < 5 ? ": resetting the port" : ": given up");
        if (h->enum_tries++ < 5) {
            h->state = H_DEBOUNCE;
            after(h, 100 * PS_PER_MS);
        } else
            h->state = H_IDLE;
        return;
    }
    switch (h->step++) {
    case 0:                                      /* the first 64 bytes of the device descriptor, at address 0 */
        control(h, 0x80, 6, 0x0100, 0, 64, h->buf, enum_next, 0);
        break;
    case 1:
        if (h->x.done >= 8) h->mps0 = h->buf[7];
        if (h->mps0 != 8 && h->mps0 != 16 && h->mps0 != 32 && h->mps0 != 64) h->mps0 = 64;
        control(h, 0x00, 5, 1, 0, 0, 0, enum_next, 20 * PS_PER_US);   /* SET_ADDRESS 1 */
        break;
    case 2:
        control(h, 0x80, 6, 0x0100, 0, 18, h->dev, enum_next, 2 * PS_PER_MS);
        break;
    case 3:
        LOGI(h, "device %04x:%04x at %s speed, USB %x.%02x, class %02x, EP0 %u bytes, release %x.%02x, %u configuration(s)",
             h->dev[8] | h->dev[9] << 8, h->dev[10] | h->dev[11] << 8, g_speed == 0 ? "high" : g_speed == 1 ? "full" : "low",
             h->dev[3], h->dev[2], h->dev[4], h->dev[7],
             h->dev[13], h->dev[12], h->dev[17]);
        control(h, 0x80, 6, 0x0200, 0, 9, h->cfg, enum_next, 20 * PS_PER_US);
        break;
    case 4: {
        unsigned total = h->cfg[2] | h->cfg[3] << 8;
        if (total > sizeof h->cfg) total = sizeof h->cfg;
        control(h, 0x80, 6, 0x0200, 0, (uint16_t)total, h->cfg, enum_next, 20 * PS_PER_US);
        break;
    }
    case 5:
        h->cfg_len = h->x.done;
        control(h, 0x80, 6, 0x0300, 0, 255, h->buf, enum_next, 20 * PS_PER_US);   /* languages */
        break;
    case 6:
        h->lang = h->x.done >= 4 ? (uint16_t)(h->buf[2] | h->buf[3] << 8) : 0x0409;
        h->nstr = 0;
        next_string(h);
        break;
    case 7: {                                    /* a string came back */
        static const char *what[3] = { "manufacturer", "product", "serial number" };
        char text[128];
        ascii_of(h->buf, h->x.done, text, sizeof text);
        LOGI(h, "%s \"%s\"", what[h->cur_str], text);
        next_string(h);
        break;
    }
    case 10:
        LOGI(h, "configured, %.3f s after the cable went in", (double)(emu_now(h->e) - h->t_attach) / (double)PS_PER_S);
        if (h->msc_if >= 0 && h->msc_in > 0 && h->msc_out > 0)
            control(h, 0xA1, 0xFE, 0, (uint16_t)h->msc_if, 1, h->buf, max_lun_done, 100 * PS_PER_US);
        else
            h->state = H_IDLE;
        break;
    }
}

/* ---- the API for an exporting client (USB/IP, host_int.h) --------------------------------------------------------- */
static void api_done(usbhost_t *h, int res)
{
    usbhost_done_fn fn = h->api_fn;
    h->api_fn = 0;
    if (fn) fn(h->api_ctx, res == R_OK ? 0 : res == R_STALL ? USBHOST_STALL : USBHOST_TIMEOUT, h->x.done);
}

void usbhost_control(usbhost_t *h, const uint8_t setup[8], uint8_t *buf, usbhost_done_fn fn, void *ctx)
{
    control(h, setup[0], setup[1], (uint16_t)(setup[2] | setup[3] << 8), (uint16_t)(setup[4] | setup[5] << 8),
            (uint16_t)(setup[6] | setup[7] << 8), buf, api_done, 2 * PS_PER_US);
    h->x.no_timeout = true;
    h->api_fn = fn;
    h->api_ctx = ctx;
}

void usbhost_bulk(usbhost_t *h, bool in, unsigned ep, uint8_t *buf, unsigned len, bool zlp, usbhost_done_fn fn,
                  void *ctx)
{
    bulk(h, in, ep, buf, len, api_done);
    h->x.zlp = zlp;
    h->x.no_timeout = true;
    h->api_fn = fn;
    h->api_ctx = ctx;
}

bool usbhost_ready(const usbhost_t *h) { return h->ready; }
bool usbhost_busy(const usbhost_t *h) { return h->busy; }

void usbhost_cancel(usbhost_t *h)
{
    if (!h->busy) return;
    event_cancel(h->e, &h->ev);
    h->busy = h->waiting = false;
    h->api_fn = 0;
}

const uint8_t *usbhost_device_desc(const usbhost_t *h) { return h->dev; }
const uint8_t *usbhost_config_desc(const usbhost_t *h, unsigned *len) { *len = h->cfg_len; return h->cfg; }

void usbhost_set_listener(usbhost_t *h, void (*fn)(void *ctx, bool ready), void *ctx)
{
    h->listener = fn;
    h->listener_ctx = ctx;
}

/* the device went away (unplugged, disconnected, reset again): a client's transfer fails, the export ends */
static void lost(usbhost_t *h)
{
    if (h->busy && h->api_fn) {
        usbhost_done_fn fn = h->api_fn;
        h->api_fn = 0;
        h->busy = h->waiting = false;
        fn(h->api_ctx, USBHOST_GONE, h->x.done);
    }
    if (h->ready) {
        h->ready = false;
        if (h->listener) h->listener(h->listener_ctx, false);
    }
}

/* ---- connection ------------------------------------------------------------------------------------------------- */
static void lines_away(usbhost_t *h, emu_time_t when)
{
    LOGI(h, "the data lines go to the USB audio chip (GPIO0_14 low)");
    event_cancel(h->e, &h->ev);
    lost(h);
    h->busy = h->waiting = false;
    h->state = H_AWAY;
    h->step = 0;
    at(h, when + 3 * PS_PER_MS);
}

static void tick(emu_t *e, void *arg)
{
    usbhost_t *h = arg;
    (void)e;
    switch (h->state) {
    case H_AWAY:
        if (!h->step++) {                        /* no traffic for 3 ms: the RKNanoD's controller sees a suspend */
            if (usbotg_pullup(h->s)) usbotg_bus_idle(h->s);
            after(h, TM_USE(h->e, PC_DEBOUNCE) + TM_USE(h->e, PC_RESET) + TM_USE(h->e, PC_RECOVERY));    /* the PC's debounce, reset and recovery; the chip's own time [?] */
        } else {
            LOGI(h, "device 0bda:4a35 at high speed, \"Realtek\" \"AP30\": the USB audio chip (USB audio and HID)");
            usbaudio_connect(board_usbaudio(h->s->board), h->ev.when);
        }
        break;
    case H_BUS_IDLE:                             /* no traffic during the debounce: the device suspends after 3 ms */
        usbotg_bus_idle(h->s);
        h->state = H_DEBOUNCE;
        after(h, TM_USE(h->e, PC_DEBOUNCE));
        break;
    case H_DEBOUNCE:
        lost(h);
        LOGD(h, "bus reset");
        usbotg_bus_reset(h->s, true);
        h->state = H_RESET;
        after(h, TM_USE(h->e, PC_RESET));
        break;
    case H_RESET:
        usbotg_bus_reset(h->s, false);
        h->state = H_RECOVERY;
        after(h, TM_USE(h->e, PC_RECOVERY));
        break;
    case H_RECOVERY:
        g_speed = usbotg_speed(h->s);
        h->state = H_RUN;
        h->step = 0;
        h->mps0 = 64;
        enum_next(h, 0);
        break;
    case H_RUN: case H_IDLE:
        if (!h->busy) {                          /* a pause between transfers ended */
            if (h->mstep == 21) msc_next(h, 0);
            break;
        }
        if (h->x.stage == 3) { finish(h, R_OK); break; }
        transact(h);
        break;
    default:
        break;
    }
}

static void kick(void *arg, uint64_t when)
{
    usbhost_t *h = arg;
    bool away = board_usb_lines_away(h->s->board);
    if (h->state > H_AWAY && away) {
        lines_away(h, (emu_time_t)when);
        return;
    }
    if (h->state == H_AWAY) {
        if (away) return;
        LOGI(h, "the data lines are back at the RKNanoD");
        usbaudio_disconnect(board_usbaudio(h->s->board));
        event_cancel(h->e, &h->ev);
        h->state = H_WAIT_PULLUP;
    }
    if (h->state == H_WAIT_PULLUP && usbotg_pullup(h->s)) {
        LOGD(h, "device pull-up seen");
        h->state = H_BUS_IDLE;
        at(h, (emu_time_t)when + 3 * PS_PER_MS);
        return;
    }
    if (h->state >= H_BUS_IDLE && !usbotg_pullup(h->s)) {
        LOGI(h, "the device disconnected (pull-up off)");
        event_cancel(h->e, &h->ev);
        lost(h);
        h->busy = h->waiting = false;
        h->state = H_WAIT_PULLUP;
        return;
    }
    if (h->busy && h->waiting) {
        /* the PC asks again every usb.pc_retry after the first "not yet"; its next question after the change counts */
        emu_time_t p = TM_USE(h->e, PC_RETRY), t = (emu_time_t)when;
        if (!p) p = 1;
        t = t > h->t_nak ? h->t_nak + (t - h->t_nak + p - 1) / p * p : h->t_nak + p;
        if (!event_queued(&h->ev) || h->ev.when > t) at(h, t);
    }
}

static void on_vbus(void *ctx, bool on)
{
    usbhost_t *h = ctx;
    if (on && h->state == H_OFF) {
        h->t_attach = emu_now(h->e);
        h->enum_tries = 0;
        h->state = H_WAIT_PULLUP;
        LOGD(h, "cable in");
        kick(h, emu_now(h->e));
    } else if (!on && h->state != H_OFF) {
        LOGI(h, "cable out");
        usbaudio_disconnect(board_usbaudio(h->s->board));
        event_cancel(h->e, &h->ev);
        lost(h);
        usbotg_detach(h->s);
        h->busy = h->waiting = false;
        h->state = H_OFF;
    }
}

usbhost_t *usbhost_new(soc_t *s, bool probe)
{
    usbhost_t *h = calloc(1, sizeof *h);
    h->probe = probe;
    h->s = s;
    h->e = s->emu;
    h->msc_if = h->msc_in = h->msc_out = -1;
    event_init(&h->ev, tick, h);
    if (!probe) event_host(&h->ev);              /* export: driven by a client outside, not in save states */
    g_host = h;
    usbotg_set_host(s, kick, h);
    board_on_usb(s->board, on_vbus, kick, h);
    if (board_vbus(s->board)) on_vbus(h, true);
    return h;
}

void usbhost_report(usbhost_t *h)
{
    if (h && h->naks) LOGD(h, "%llu NAKs", (unsigned long long)h->naks);
}

void usbhost_free(usbhost_t *h)
{
    if (!h) return;
    usbotg_set_host(h->s, 0, 0);
    board_on_usb(h->s->board, 0, 0, 0);
    if (g_host == h) g_host = 0;
    free(h);
}

/* ---- save states ------------------------------------------------------------------------------------------------ */
int usbhost_mode(void) { return !g_host ? 0 : g_host->probe ? 1 : 2; }

/* The built-in PC is part of the saved machine: a loaded run continues the session exactly where it was (mid
 * enumeration, mid SCSI command). Callbacks and buffers are saved as indices and offsets. A USB/IP client lives
 * outside and can't be saved: after a load the computer sees the device go and plugs it in afresh (bus reset,
 * enumeration), as a real one does when the device resets. Called after the board (VBUS) is restored. */
void usbhost_state(st_t *st)
{
    usbhost_t *h = g_host;
    if (!h) return;
    if (!h->probe) {
        if (st->load && !st->err) {
            event_cancel(h->e, &h->ev);
            lost(h);
            h->busy = h->waiting = false;
            h->state = H_OFF;
            if (board_vbus(h->s->board)) on_vbus(h, true);
        }
        return;
    }
    static const done_fn fns[] = { 0, bot_csw_done, bot_read_csw, bot_data_done, bot_cbw_done, msc_next, max_lun_done,
                                   enum_next, series_next };
    const unsigned nfns = sizeof fns / sizeof fns[0];
    struct { uint32_t xfn, cmd, buf; uint32_t speed; } v = { 0, 0, 0, g_speed };
    if (!st->load) {
        while (v.xfn < nfns && fns[v.xfn] != h->x.fn) v.xfn++;
        while (v.cmd < nfns && fns[v.cmd] != h->cmd_done) v.cmd++;
        const uint8_t *b = h->x.buf, *base = (const uint8_t *)h;
        if (b && (b < base || b >= base + sizeof *h)) { st_fail(st, "usb host: a transfer buffer outside the host"); return; }
        v.buf = b ? (uint32_t)(b - base) + 1 : 0;
        if (v.xfn == nfns || v.cmd == nfns) { st_fail(st, "usb host: an unknown callback"); return; }
    }
    ST_STRUCT(st, "usb host", h, ST_KEEP(usbhost_t, s), ST_KEEP(usbhost_t, e), ST_KEEP(usbhost_t, ev),
              ST_KEEP(usbhost_t, x.buf), ST_KEEP(usbhost_t, x.fn), ST_KEEP(usbhost_t, api_fn),
              ST_KEEP(usbhost_t, api_ctx), ST_KEEP(usbhost_t, listener), ST_KEEP(usbhost_t, listener_ctx),
              ST_KEEP(usbhost_t, cmd_done));
    st_bytes(st, "usb host links", &v, sizeof v);
    if (!st->load || st->err) return;
    if (v.xfn >= nfns || v.cmd >= nfns || v.buf > sizeof *h) { st_fail(st, "usb host: bad links"); return; }
    if (fns[v.cmd] == series_next && (h->rs_size >= g_series.sizes || h->rs_n >= g_series.count ||
                                      h->data_len > g_series.kib[h->rs_size] * 1024u)) {
        st_fail(st, "saved in the middle of --usb pc:read=: this run needs the same list");
        return;
    }
    h->x.fn = fns[v.xfn];
    h->cmd_done = fns[v.cmd];
    h->x.buf = v.buf ? (uint8_t *)h + v.buf - 1 : 0;
    g_speed = v.speed;
}
