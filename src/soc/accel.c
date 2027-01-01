/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Core B's audio accelerators, behavioural models from AP30 dualcore.md § Accelerator behaviour (register use
 * of the stock core-B modules, [EM] measurements; nothing measured on an AP30 yet). Own code.
 *
 * IMDCT36 (0x60010000, core B IRQ 7): the store of the 18th input word (+0x044) starts
 *   y[i] = sum_k X[k] cos(pi/72 (2i + 1 + 18)(2k + 1)), i = 0..35, outputs at +0x048..+0x0d4; mode (+0x800)
 *   bit 1 = the output shift used by stock (x 2^-12 of the Q28 input); without it the outputs are not
 *   understood (they saturate on the device) and the model warns. IRQ 7 rises 1 us after the start and stays
 *   high until a write to +0x80c; no status is readable.
 * SYNTH (0x60050000, core B IRQ 1): MPEG-1 subband synthesis of one time slot; +0x804 = channel | (15 - phase)
 *   << 1, then the 32 inputs (Q28); the store to +0x07c starts it. After 3 us the 32 PCM samples (sign-
 *   extended 16 bit) replace the inputs, +0x80c reads non-zero and IRQ 1 rises; a write to +0x80c or +0x810
 *   drops the IRQ (which one does on the device is open; the spec says to drop it on either), a write to
 *   +0x80c clears the status. The model keeps its own history per channel and advances it one slot per run;
 *   any store into SRAM1 (+0x1000..+0x1ffc, the device's history: stock zeroes it at every decoder reset)
 *   clears both histories.
 * HIFIACC (0x01060000): FLAC (function 5) and ALAC (function 3) filters, exact integer maths (bit-exact on the
 *   device for orders >= 3; orders 1-2 are wrong on the device and warn here). Input FIFO +0x40, output FIFO
 *   +0xa0 (DMAC2 requests 1 / 0): the words are filtered one after the other, a core-B clock for each coefficient of the
 *   order [fitted: MUNIX M12a on an AP30 at 100 MHz, core B's share with FLAC of order 32 (54 and 13 %) and 12 (45 %); ALAC
 *   the same, inferred; APE: no time, not measured], and queued for the output; a read before that makes a DMA channel wait. +0x08 bit 15 = all n samples done, only while +0x04
 *   bit 15 is set; bit 0 = input room; bit 16 = 8 outputs queued. APE (functions 0 and 1, one per channel):
 *   Monkey's Audio's NN filters of compression levels 2000-5000, chosen by +0x20 (orders and shifts, bit 31 =
 *   file version 3980 or later), each channel keeping its own filter memories across blocks; a write to +0x20
 *   with bit 21 set clears both (the stock module does it when a stream opens). Register use from the stock
 *   module as run here and from echo-mini-newfw's HIFIACC notes ([EM], from the Echo Mini's stock module); the
 *   filter maths is the format's, exact as decoders compute it; not checked on a device. FFT (2) and MAC (4)
 *   are not modelled: the input passes through unchanged with a hardware warning.
 */
#include <math.h>
#include <string.h>
#include "soc.h"
#include "../state.h"

#ifndef M_PI                                     /* not in strict C11 math.h on every host (MinGW) */
#define M_PI 3.14159265358979323846
#endif

#define IRQ_SYNTH 1
#define IRQ_IMDCT 7
#define HIFI_MAXN 8192
#define APE_MAXORDER 1280
#define APE_SLACK 512

typedef struct {                                 /* one NN filter's memory */
    int16_t coef[APE_MAXORDER], d[APE_MAXORDER + APE_SLACK], a[APE_MAXORDER + APE_SLACK];
    int pos;                                     /* the next value goes to d[pos] / a[pos] */
    int32_t avg;
} ape_nn_t;

typedef struct accel {
    soc_t *soc;
    /* IMDCT36 */
    int32_t im_in[18], im_out[36];
    uint32_t im_mode;
    event_t im_ev;
    double im_cos[36][18];
    /* SYNTH */
    int32_t sy_ram0[32];
    uint32_t sy_ram1[1024], sy_on, sy_ctl, sy_status;
    double sy_v[2][16][64];                      /* per channel: the last 16 slots' 64-value vectors */
    unsigned sy_pos[2];
    event_t sy_ev;
    double sy_n[64][32];
    bool sy_warned_off;
    /* HIFIACC */
    uint32_t hf_reg[0x40 / 4];
    int32_t hf_coef[0x1000];                     /* +0x9000..+0xcfff: ALAC at 0, FLAC at 0x800 words */
    int32_t hf_y[HIFI_MAXN];
    int32_t hf_q[HIFI_MAXN];
    emu_time_t hf_rdy[HIFI_MAXN], hf_last;       /* when each queued word is done; the last one */
    unsigned hf_func, hf_n, hf_nin, hf_qhead, hf_qtail;
    bool hf_run;
    uint32_t hf_runs, hf_stall_at;               /* runs since power-on; a script's `hifiacc stall`: that one (0 = none) */
    bool hf_stall_always, hf_stall_came, hf_stalled;
    /* HIFIACC's APE filters: per channel (function 0 / 1), up to three NN filters run in a row */
    ape_nn_t ape[2][3];
    int ape_set;                                 /* the filter set ape[][] holds: -1 none, else an index of ape_sets */
} accel_t;

static accel_t g_acc;

/* ---- IMDCT36 ------------------------------------------------------------------------------------- */
static void im_done(emu_t *e, void *arg)
{
    accel_t *a = arg;
    double scale = (a->im_mode & 2) ? 1.0 / 4096.0 : 1.0;
    for (int i = 0; i < 36; i++) {
        double y = 0;
        for (int k = 0; k < 18; k++) y += (double)a->im_in[k] * a->im_cos[i][k];
        y = nearbyint(y * scale);
        a->im_out[i] = y > 2147483647.0 ? INT32_MAX : y < -2147483648.0 ? INT32_MIN : (int32_t)y;
    }
    irq_set_core(e, 1, IRQ_IMDCT, true);
}

static uint32_t im_read(void *ctx, core_t *c, uint32_t off, int size)
{
    accel_t *a = ctx;
    (void)c; (void)size;
    off &= ~3u;
    if (off < 0x48) return (uint32_t)a->im_in[off / 4];
    if (off < 0xd8) return (uint32_t)a->im_out[(off - 0x48) / 4];
    if (off == 0x800) return a->im_mode;
    return 0;                                    /* +0x80c: no completion status */
}

static void im_write(void *ctx, core_t *c, uint32_t off, uint32_t v, int size)
{
    accel_t *a = ctx;
    emu_t *e = a->soc->emu;
    (void)size;
    off &= ~3u;
    if (off < 0x48) {
        a->im_in[off / 4] = (int32_t)v;
        if (off == 0x44) {
            if (!(a->im_mode & 1))
                emu_hwwarn(e, "imdct-off", "imdct: transform started with +0x800 bit 0 clear (block off)");
            else if (!(a->im_mode & 2))
                emu_hwwarn(e, "imdct-mode", "imdct: transform without the output shift (+0x800 bit 1): the device "
                           "saturates in that mode; the model returns the unscaled transform");
            event_schedule(e, &a->im_ev, core_now(c) + PS_PER_US);
        }
        return;
    }
    if (off == 0x800) { a->im_mode = v; return; }
    if (off == 0x80c) { irq_set_core(e, 1, IRQ_IMDCT, false); return; }
}

/* ---- SYNTH ------------------------------------------------------------------------------------ */
extern const double synth_window[512];         /* synth_window.c: the MPEG-1 synthesis window D[i] */
extern const bool synth_window_present;

static void sy_done(emu_t *e, void *arg)
{
    accel_t *a = arg;
    unsigned ch = a->sy_ctl & 1, p = a->sy_pos[ch] = (a->sy_pos[ch] + 15) & 15;   /* newest slot */
    double *v = a->sy_v[ch][p];
    for (int i = 0; i < 64; i++) {
        double s = 0;
        for (int k = 0; k < 32; k++) s += a->sy_n[i][k] * (double)a->sy_ram0[k];
        v[i] = s;
    }
    if (!synth_window_present)
        emu_hwwarn(e, "synth-window", "synth: no synthesis window table in this build: output is silence");
    for (int j = 0; j < 32; j++) {
        double y = 0;
        if (synth_window_present)
            for (int i = 0; i < 8; i++) {
                const double *v0 = a->sy_v[ch][(p + 2 * i) & 15], *v1 = a->sy_v[ch][(p + 2 * i + 1) & 15];
                y += v0[j] * synth_window[i * 64 + j] + v1[32 + j] * synth_window[i * 64 + 32 + j];
            }
        y = nearbyint(y / 8192.0);
        a->sy_ram0[j] = y > 32767 ? 32767 : y < -32768 ? -32768 : (int32_t)y;
    }
    a->sy_status = 1;
    irq_set_core(e, 1, IRQ_SYNTH, true);
}

static uint32_t sy_read(void *ctx, core_t *c, uint32_t off, int size)
{
    accel_t *a = ctx;
    (void)c;
    uint32_t w = 0, o = off & ~3u;
    if (o < 0x80) w = (uint32_t)a->sy_ram0[o / 4];
    else if (o >= 0x1000 && o < 0x2000) w = a->sy_ram1[(o - 0x1000) / 4];
    else if (o == 0x800) w = a->sy_on;
    else if (o == 0x804) w = a->sy_ctl;
    else if (o == 0x80c) w = a->sy_status;
    return size == 4 ? w : (w >> ((off & 3) * 8)) & (size == 2 ? 0xFFFFu : 0xFFu);
}

static void sy_write(void *ctx, core_t *c, uint32_t off, uint32_t v, int size)
{
    accel_t *a = ctx;
    emu_t *e = a->soc->emu;
    (void)size;
    off &= ~3u;
    if (off < 0x80) {
        a->sy_ram0[off / 4] = (int32_t)v;
        if (off == 0x7c) {
            if (!(a->sy_on & 1) && !a->sy_warned_off) {
                a->sy_warned_off = true;
                emu_hwwarn(e, "synth-off", "synth: slot started with +0x800 = 0 (block off)");
            }
            a->sy_status = 0;
            event_schedule(e, &a->sy_ev, core_now(c) + TM_USE(e, SYNTH));
        }
        return;
    }
    if (off >= 0x1000 && off < 0x2000) {          /* the device's history: stock only ever zeroes it */
        a->sy_ram1[(off - 0x1000) / 4] = v;
        memset(a->sy_v, 0, sizeof a->sy_v);
        return;
    }
    switch (off) {
    case 0x800: a->sy_on = v; break;
    case 0x804: a->sy_ctl = v; break;
    case 0x80c: a->sy_status = 0; irq_set_core(e, 1, IRQ_SYNTH, false); break;
    case 0x810: irq_set_core(e, 1, IRQ_SYNTH, false); break;
    default: break;
    }
}

/* ---- HIFIACC ------------------------------------------------------------------------------------ */
static int32_t sext(int64_t v, unsigned bits)
{
    if (bits == 0 || bits >= 32) return (int32_t)v;
    uint32_t m = 1u << (bits - 1), x = (uint32_t)v & ((m << 1) - 1);
    return (int32_t)((x ^ m) - m);
}

static int sign(int64_t v) { return (v > 0) - (v < 0); }

/* The APE filters: Monkey's Audio's NN filters (the format's public decoder behaviour), one channel at a time,
 * the smallest filter first. +0x20 (bit 31 = file version 3980 or later) selects the set of a compression level:
 * the order bits (26-30) and the shifts (nibbles at 16, 12, 8) the stock module writes are matched as a whole. */
static const struct { uint32_t cfg; int n, order[3], shift[3]; } ape_sets[] = {
    { 0x040b0000u, 1, { 16 }, { 11 } },                          /* level 2000 */
    { 0x100b0000u, 1, { 64 }, { 11 } },                          /* 3000 */
    { 0x280ad000u, 2, { 32, 256 }, { 10, 13 } },                 /* 4000 */
    { 0x440bdf00u, 3, { 16, 256, 1280 }, { 11, 13, 15 } },       /* 5000 */
};
#define APE_CFG_MASK 0x7C0FFF00u
#define APE_CFG_NEW 0x80000000u                  /* version 3980 and later: the newer adaptation */
#define APE_CFG_CLEAR 0x00200000u                /* written once when a stream opens: clears both channels */

static void ape_clear(accel_t *a)
{
    memset(a->ape, 0, sizeof a->ape);
    for (int c = 0; c < 2; c++)
        for (int k = 0; k < 3; k++) a->ape[c][k].pos = APE_MAXORDER;
}

static int ape_find(uint32_t cfg)
{
    for (int i = 0; i < (int)(sizeof ape_sets / sizeof ape_sets[0]); i++)
        if ((cfg & APE_CFG_MASK) == ape_sets[i].cfg) return i;
    return -1;
}

static int32_t ape_filter(accel_t *a, int32_t x)
{
    int set = a->ape_set;
    if (set < 0) return x;
    bool newer = a->hf_reg[0x20 / 4] & APE_CFG_NEW;
    for (int k = 0; k < ape_sets[set].n; k++) {
        ape_nn_t *f = &a->ape[a->hf_func & 1][k];
        int order = ape_sets[set].order[k], shift = ape_sets[set].shift[k], sg = -sign(x);
        const int16_t *d = f->d + f->pos - order, *ad = f->a + f->pos - order;
        uint32_t dot = 0;
        for (int i = 0; i < order; i++) {
            dot += (uint32_t)(f->coef[i] * d[i]);
            f->coef[i] = (int16_t)(f->coef[i] + sg * ad[i]);
        }
        int32_t y = (int32_t)((uint32_t)x + (uint32_t)(int32_t)(((int64_t)(int32_t)dot + (1ll << (shift - 1))) >> shift));
        int16_t *ap = f->a + f->pos;
        f->d[f->pos] = y > 32767 ? 32767 : y < -32768 ? -32768 : (int16_t)y;
        if (newer) {
            uint32_t m = y < 0 ? 0u - (uint32_t)y : (uint32_t)y;
            *ap = m ? (int16_t)(-sign(y) * (8 << ((m > f->avg * 3ll) + (m > (uint32_t)(f->avg + f->avg / 3))))) : 0;
            f->avg += (int32_t)(m - (uint32_t)f->avg) / 16;
            ap[-1] >>= 1; ap[-2] >>= 1; ap[-8] >>= 1;
        } else {
            *ap = y == 0 ? 0 : (int16_t)(((y >> 28) & 8) - 4);
            ap[-4] >>= 1; ap[-8] >>= 1;
        }
        if (++f->pos == APE_MAXORDER + APE_SLACK) {
            memmove(f->d, f->d + APE_SLACK, APE_MAXORDER * sizeof f->d[0]);
            memmove(f->a, f->a + APE_SLACK, APE_MAXORDER * sizeof f->a[0]);
            f->pos = APE_MAXORDER;
        }
        x = y;
    }
    return x;
}

static void hf_start(accel_t *a, uint32_t v)
{
    emu_t *e = a->soc->emu;
    a->hf_func = v >> 29;
    a->hf_n = (v >> 15) & 0x1FFF;
    a->hf_nin = a->hf_qhead = a->hf_qtail = 0;
    a->hf_last = 0;
    a->hf_run = true;
    a->hf_runs++;
    a->hf_stalled = a->hf_stall_at && (a->hf_stall_always ? a->hf_runs >= a->hf_stall_at : a->hf_runs == a->hf_stall_at);
    if (a->hf_stalled) {
        emu_log(e, a->hf_stall_came ? LOG_DEBUG : LOG_INFO, "hifiacc: run %u stalls, as the script asked: no output, until it is stopped or reset", a->hf_runs);
        a->hf_stall_came = true;
    }
    uint32_t order = (a->hf_reg[a->hf_func == 3 ? 0x28 / 4 : 0x2c / 4] >> 16) & 0xFF;
    if ((a->hf_func == 3 || a->hf_func == 5) && order && order < 3)
        emu_hwwarn(e, "hifiacc-order", "hifiacc: %s filter of order %u: the device gives wrong results below "
                   "order 3 ([EM]); the model computes the exact filter", a->hf_func == 3 ? "ALAC" : "FLAC", order);
    if (a->hf_func < 2) {
        int set = ape_find(a->hf_reg[0x20 / 4]);
        if (set < 0)
            emu_hwwarn(e, "hifiacc-ape-config", "hifiacc: APE filter configuration 0x%08x is none the stock module "
                       "writes (levels 2000-5000): input passes through", a->hf_reg[0x20 / 4]);
        if (set != a->ape_set) ape_clear(a);    /* another level: the memories hold nothing useful [?] */
        a->ape_set = set;
    } else if (a->hf_func != 3 && a->hf_func != 5)
        emu_hwwarn(e, "hifiacc-function", "hifiacc: function %u (%s) is not modelled: input passes through",
                   a->hf_func, a->hf_func == 2 ? "FFT" : "MAC");
}

static int32_t hf_filter(accel_t *a, int32_t x)
{
    unsigned i = a->hf_nin;
    int32_t *y = a->hf_y;
    if (a->hf_func == 5) {                       /* FLAC: COEF[k] = qlp[order - 1 - k] */
        unsigned order = (a->hf_reg[0x2c / 4] >> 16) & 0xFF, shift = (a->hf_reg[0x2c / 4] >> 8) & 0xFF;
        if (i < order || order > 32) return x;
        const int32_t *c = &a->hf_coef[0x800];
        int64_t sum = 0;
        for (unsigned k = 0; k < order; k++) sum += (int64_t)c[k] * y[i - order + k];
        return (int32_t)(x + (sum >> shift));
    }
    if (a->hf_func == 3) {                       /* ALAC: adaptive predictor, coefficients updated in place */
        uint32_t cfg = a->hf_reg[0x28 / 4];
        unsigned bps = cfg >> 24, order = (cfg >> 16) & 0xFF, q = (cfg >> 8) & 0xFF;
        if (i < order + 1 || order > 32 || q == 0 || q > 30) return x;
        int32_t *c = a->hf_coef, d = y[i - order - 1];
        int64_t sum = 0;
        for (unsigned j = 0; j < order; j++) sum += (int64_t)c[j] * (y[i - order + j] - d);
        int32_t p = (int32_t)((sum + (1ll << (q - 1))) >> q), out = sext((int64_t)p + d + x, bps);
        int64_t err = x;
        int sg = sign(x);
        for (unsigned j = 0; j < order && sign(err) == sg && sg; j++) {
            int64_t diff = (int64_t)d - y[i - order + j];
            int s = sign(diff) * sg;
            c[j] -= s;
            err -= ((diff * s) >> q) * (int64_t)(j + 1);
        }
        return out;
    }
    if (a->hf_func < 2) return ape_filter(a, x);
    return x;
}

static emu_time_t hf_word_ps(accel_t *a)         /* the time one word takes */
{
    soc_t *s = a->soc;
    uint64_t order = a->hf_func == 3 || a->hf_func == 5 ? (a->hf_reg[a->hf_func == 3 ? 0x28 / 4 : 0x2c / 4] >> 16) & 0xFF : 0;
    uint64_t n = order * (uint64_t)TM_USE(s->emu, HIFIACC);
    return n ? (emu_time_t)(n * PS_PER_S / (s->cru.coreb_hz ? s->cru.coreb_hz : 24000000u)) : 0;
}

static uint32_t hf_read(void *ctx, core_t *c, uint32_t off, int size)
{
    accel_t *a = ctx;
    (void)size;
    off &= ~3u;
    if (off == 0x08) {
        emu_time_t now = core_now(c);
        unsigned queued = 0;
        while (queued < 8 && queued < a->hf_qtail - a->hf_qhead && a->hf_rdy[(a->hf_qhead + queued) % HIFI_MAXN] <= now) queued++;
        bool done = a->hf_run && !a->hf_stalled && a->hf_nin >= a->hf_n && a->hf_last <= now;
        return ((done && (a->hf_reg[0x04 / 4] & 0x8000)) ? 0x8000u : 0) | 1u | (queued >= 8 ? 0x10000u : 0);
    }
    if (off == 0xa0) {
        emu_time_t now = core_now(c), at = a->hf_rdy[a->hf_qhead % HIFI_MAXN];
        if (c->id >= 2 && a->hf_qhead != a->hf_qtail && at > now)   /* the DMA channel waits for it */
            c->cycles += (uint64_t)((unsigned __int128)(at - now) * c->hz / PS_PER_S) + 1;
        else if (a->hf_qhead == a->hf_qtail || at > now) {
            if (c->id >= 2) c->bus_wait = true;  /* a DMA channel waits for the next output */
            else emu_hwwarn(a->soc->emu, "hifiacc-fifo-empty", "hifiacc: output FIFO read while empty (pc 0x%08x)",
                            c->insn_pc);
            return 0;
        }
        return (uint32_t)a->hf_q[a->hf_qhead++ % HIFI_MAXN];
    }
    if (off < 0x40) return a->hf_reg[off / 4];
    if (off >= 0x9000 && off < 0xd000) return (uint32_t)a->hf_coef[(off - 0x9000) / 4];
    return 0;
}

static void hf_write(void *ctx, core_t *c, uint32_t off, uint32_t v, int size)
{
    accel_t *a = ctx;
    (void)size;
    off &= ~3u;
    if (off == 0x40) {
        if (!a->hf_run || a->hf_nin >= a->hf_n || a->hf_qtail - a->hf_qhead >= HIFI_MAXN) {
            emu_hwwarn(a->soc->emu, "hifiacc-fifo-overrun", "hifiacc: input word beyond the block (n %u)", a->hf_n);
            return;
        }
        int32_t y = hf_filter(a, (int32_t)v);
        a->hf_y[a->hf_nin++] = y;
        if (a->hf_stalled) return;               /* takes its input [assumed] and gives nothing */
        emu_time_t now = core_now(c);
        a->hf_last = (a->hf_last > now ? a->hf_last : now) + hf_word_ps(a);
        a->hf_rdy[a->hf_qtail % HIFI_MAXN] = a->hf_last;
        a->hf_q[a->hf_qtail++ % HIFI_MAXN] = y;
        return;
    }
    if (off < 0x40) {
        a->hf_reg[off / 4] = v;
        if (off == 0x20 && (v & APE_CFG_CLEAR)) ape_clear(a);
        if (off == 0x0c) {
            if ((v & 3) == 3) hf_start(a, v);
            else a->hf_run = false;
        }
        return;
    }
    if (off >= 0x9000 && off < 0xd000) a->hf_coef[(off - 0x9000) / 4] = (int32_t)v;
}

/* ---- set-up ---------------------------------------------------------------------------------- */
void accel_init(soc_t *s, device_t *imdct, device_t *synth, device_t *hifi)
{
    accel_t *a = &g_acc;
    memset(a, 0, sizeof *a);
    a->soc = s;
    for (int i = 0; i < 36; i++)
        for (int k = 0; k < 18; k++) a->im_cos[i][k] = cos(M_PI / 72.0 * (2 * i + 1 + 18) * (2 * k + 1));
    for (int i = 0; i < 64; i++)
        for (int k = 0; k < 32; k++) a->sy_n[i][k] = cos((16 + i) * (2 * k + 1) * M_PI / 64.0);
    event_init(&a->im_ev, im_done, a);
    event_init(&a->sy_ev, sy_done, a);
    *imdct = (device_t){ .name = "imdct", .base = 0x60010000u, .size = 0x10000, .ctx = a, .read = im_read,
                         .write = im_write, .trace_id = imdct->trace_id };
    *synth = (device_t){ .name = "synth", .base = 0x60050000u, .size = 0x10000, .ctx = a, .read = sy_read,
                         .write = sy_write, .trace_id = synth->trace_id };
    *hifi = (device_t){ .name = "hifiacc", .base = 0x01060000u, .size = 0x10000, .ctx = a, .read = hf_read,
                        .write = hf_write, .trace_id = hifi->trace_id };
}

/* CRU software reset of one block: its registers and what it is doing; memories keep their contents, as RAM does
 * [inferred: SYNTH's history and work RAM, HIFIACC's filter memories] */
void accel_block_reset(soc_t *s, unsigned which)
{
    accel_t *a = &g_acc;
    if (which == 0) {
        event_cancel(s->emu, &a->im_ev);
        a->im_mode = 0;
        irq_set_core(s->emu, 1, IRQ_IMDCT, false);
    } else if (which == 1) {
        event_cancel(s->emu, &a->sy_ev);
        a->sy_on = a->sy_ctl = a->sy_status = 0;
        irq_set_core(s->emu, 1, IRQ_SYNTH, false);
    } else {
        memset(a->hf_reg, 0, sizeof a->hf_reg);
        a->hf_run = false;
        a->hf_nin = a->hf_qhead = a->hf_qtail = 0;
        a->ape_set = -1;
    }
}

void hifiacc_stall(uint32_t run, bool always)
{
    accel_t *a = &g_acc;
    a->hf_stall_at = run;
    a->hf_stall_always = always;
    a->hf_stall_came = false;
}

uint32_t hifiacc_runs(uint32_t *stall, bool *came)
{
    *stall = g_acc.hf_stall_at;
    *came = g_acc.hf_stall_came;
    return g_acc.hf_runs;
}

void accel_reset(soc_t *s)
{
    accel_t *a = &g_acc;
    event_cancel(s->emu, &a->im_ev);
    event_cancel(s->emu, &a->sy_ev);
    memset(a->im_in, 0, sizeof a->im_in);
    memset(a->im_out, 0, sizeof a->im_out);
    memset(a->sy_ram0, 0, sizeof a->sy_ram0);
    memset(a->sy_ram1, 0, sizeof a->sy_ram1);
    memset(a->sy_v, 0, sizeof a->sy_v);
    memset(a->hf_reg, 0, sizeof a->hf_reg);
    a->im_mode = a->sy_on = a->sy_ctl = a->sy_status = 0;
    a->sy_pos[0] = a->sy_pos[1] = 0;
    a->hf_run = false;
    a->hf_nin = a->hf_qhead = a->hf_qtail = 0;
    ape_clear(a);
    a->ape_set = -1;
    irq_set_core(s->emu, 1, IRQ_SYNTH, false);
    irq_set_core(s->emu, 1, IRQ_IMDCT, false);
}

void accel_state(st_t *st)
{
    accel_t *a = &g_acc;
    ST_STRUCT(st, "accel", a, ST_KEEP(accel_t, soc), ST_KEEP(accel_t, im_ev.fn), ST_KEEP(accel_t, im_ev.arg),
              ST_KEEP(accel_t, sy_ev.fn), ST_KEEP(accel_t, sy_ev.arg));
}
