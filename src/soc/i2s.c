/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * I2S1 (0x40030000), the AP30's audio output (RKNanoD TRM ch. 13): TXCR (VDW
 * 4:0, TFS 5, IBM 10:9, FBM 11, SJM 12, HWT 14 (16-bit only), CSR 16:15), CKR (TSD 7:0, RSD
 * 15:8, MDIV 23:16, MSS 27), FIFOLR (TX level 5:0), DMACR (TDL 4:0, TDE 8),
 * INTCR / INTSR (TX empty / underrun; INTSR.TXUI is set when the FIFO runs dry
 * whether or not TXUIE is on [?: the TRM does not say], cleared by INTCR.TXUIC; the
 * enabled flags drive interrupt 32, level, active high: TRM table 2-1), XFER (bit 0 TX start), CLR, TXDR window
 * 0x400-0x7FC, and TXDR at 0x24 as well: the stock firmware's DMA writes there
 * and plays on the device; the TRM lists only the window (older Rockchip I2S
 * blocks have TXDR at 0x24) [AP30, inferred from emulation]. A 32-word TX FIFO drains one word per channel slot at the frame
 * rate from the clock tree: ACODEC PLL or SoC PLL -> CRU_CLKSEL3 -> MCLK ->
 * CKR.MDIV -> SCLK -> CKR.TSD -> LRCK. Each drained frame goes to the board (the
 * DAC). A DMA write to a full FIFO waits for the next slot (the request
 * handshake, DMAC1 request 2); a CPU write to a full FIFO is lost.
 * Underruns are counted and reported at the end; one that cuts off non-zero samples is an audible gap on the
 * device, one after silence (a session fed only zeros, the end after the firmware's fade) is not.
 * Hardware warnings: writes to a full
 * FIFO, DMA without TDE, TXCR / CKR changed while running (the TRM forbids it),
 * starting with the PLL not locked.
 */
#include <string.h>
#include "soc.h"
#include "../state.h"
#include "../board/board.h"

#define FIFO 32
#define DMA_LINE_TX 2                            /* DMAC1 request number [TRM table 2-2] */
#define I2S1_IRQ 32                              /* TRM table 2-1: int32 = i2s1_int */

typedef struct i2s {
    soc_t *soc;
    uint32_t txcr, rxcr, ckr, dmacr, intcr, intsr, xfer;
    uint32_t fifo[FIFO];
    unsigned head, count;
    bool running, right;                         /* next word is the right channel */
    int32_t left;
    double fs;
    emu_time_t t_next, period;                   /* next word departure, time per word */
    uint64_t underrun_words, underruns, run_words;   /* run_words: silent slots of the current underrun */
    uint64_t audible_underruns;                  /* underruns that cut off non-zero samples */
    uint32_t last_word[2];                       /* the last two words played (one frame) */
    bool in_underrun;
    event_t ev;
    bool warned_full, warned_tde, irq_level;
} i2s_t;

static i2s_t g_i2s;

/* HWT applies only with 16-bit data (TRM 13.4.2, TXCR bit 14): HWT = 0 packs left (bits 15:0) and right
 * (31:16) in one word; HWT = 1 uses the low 16 bits of each word, one sample per word */
static bool packed16(const i2s_t *i) { return (i->txcr & 31) == 15 && !(i->txcr & (1u << 14)); }
static unsigned words_per_frame(i2s_t *i) { return packed16(i) ? 1 : 2; }

static uint64_t mclk_hz(soc_t *s, emu_time_t now, bool *locked)
{
    uint32_t sel = s->cru.clksel[3];
    unsigned src = (sel >> 8) & 3, div = (sel & 0x7F) + 1;
    *locked = true;
    /* gates: clk_i2s1 behind the source select, clk_i2s1_src before the divider (the 12 MHz source bypasses it) */
    if (soc_gated(s, 0x13) || (src != 2 && soc_gated(s, 0x10))) return 0;
    double in;
    if (src == 2) in = 12e6;
    else {
        if (src == 1) {
            static bool noted;
            if (!noted) emu_log(s->emu, LOG_WARN, "I2S1: fractional divider source not modelled; using the PLL path");
            noted = true;
        }
        in = (sel & (1u << 15)) ? acodec_pll_hz(s, now, locked) : (double)s->cru.pll_hz;
    }
    return (uint64_t)(in / div + 0.5);
}

static void compute_rate(i2s_t *i, emu_time_t now)
{
    soc_t *s = i->soc;
    bool locked;
    uint64_t mclk = mclk_hz(s, now, &locked);
    unsigned mdiv = ((i->ckr >> 16) & 0xFF) + 1;
    if (mdiv > 1 && (mdiv & 1)) mdiv++;          /* TRM, CKR: 0 = MCLK itself, 1 = /2, 2 and 3 = /4, 4 and 5 = /6, ... */
    unsigned frame = (i->ckr & 0xFF) + 1;
    i->fs = mclk ? (double)mclk / mdiv / frame : 0;
    i->period = i->fs > 0 ? (emu_time_t)(PS_PER_S / (i->fs * words_per_frame(i)) + 0.5) : 0;
    if (i->running && !locked)
        emu_hwwarn(s->emu, "i2s-pll-unlocked", "I2S1 runs from the ACODEC PLL before it has locked (200 us)");
}

/* tell the DAC whether SCLK / LRCK run (the SoC is the clock master) */
static void serial_clock(i2s_t *i, emu_time_t now)
{
    if (i->soc->board) board_audio_clock(i->soc->board, i->running && i->period, now);
}

static int32_t to_left_aligned(i2s_t *i, uint32_t w)
{
    unsigned vdw = (i->txcr & 31) + 1;
    if (vdw == 16 && (i->txcr & (1u << 14))) return (int32_t)(w << 16);          /* HWT: low half valid */
    if (vdw == 32) return (int32_t)w;
    if (i->txcr & (1u << 12)) return (int32_t)(w & (0xFFFFFFFFu << (32 - vdw)));   /* SJM: left-justified */
    return (int32_t)(w << (32 - vdw));
}

static void emit(i2s_t *i, uint32_t w, bool silent)
{
    board_t *b = i->soc->board;
    if (packed16(i)) {                           /* left in bits 15:0, right in 31:16 */
        int32_t l = silent ? 0 : (int32_t)(w << 16), r = silent ? 0 : (int32_t)(w & 0xFFFF0000u);
        board_audio_frame(b, i->t_next, i->fs, l, r);
        return;
    }
    int32_t v = silent ? 0 : to_left_aligned(i, w);
    if (!i->right) { i->left = v; i->right = true; return; }
    i->right = false;
    board_audio_frame(b, i->t_next, i->fs, i->left, v);
}

static void update_irq_flags(i2s_t *i)
{
    unsigned tft = (i->intcr >> 4) & 31;
    if (i->count <= tft) i->intsr |= 1; else i->intsr &= ~1u;
    bool level = (i->intsr & i->intcr & 3) != 0;  /* TXEI & TXEIE, TXUI & TXUIE */
    if (level != i->irq_level) {
        i->irq_level = level;
        irq_set(i->soc->emu, I2S1_IRQ, level);
    }
}

/* next drain event: every 1 ms, sooner when an enabled interrupt condition starts (the FIFO dropping to TFT,
 * or its first empty slot) so the interrupt rises on time */
static void schedule(i2s_t *i, emu_time_t now)
{
    if (!i->running || !i->period) return;
    emu_time_t when = now + PS_PER_MS;
    unsigned tft = (i->intcr >> 4) & 31;
    if ((i->intcr & 1) && i->count > tft) {
        emu_time_t t = i->t_next + (emu_time_t)(i->count - tft - 1) * i->period;
        if (t < when) when = t;
    }
    if ((i->intcr & 2) && !(i->intsr & 2)) {
        emu_time_t t = i->t_next + (emu_time_t)i->count * i->period;
        if (t < when) when = t;
    }
    event_schedule(i->soc->emu, &i->ev, when > now ? when : now + 1);
}

static void gap_ends(i2s_t *i, emu_time_t t)     /* --report */
{
    figures_t *g = &i->soc->emu->fig;
    if (g->in_gap && t > g->gap_t0 && t - g->gap_t0 > g->longest_gap) g->longest_gap = t - g->gap_t0;
    g->in_gap = false;
}

/* move the FIFO forward to time `now` */
static void advance(i2s_t *i, emu_time_t now)
{
    if (!i->running || !i->period) return;
    while (i->t_next <= now) {
        if (i->count) {
            if (i->in_underrun) {
                /* the device keeps frame alignment: after an underrun the FIFO resumes at a left slot, a right slot
                 * in between stays silent [measured: MUNIX T10, a left-only tone stayed left after gaps of 1-8
                 * slots, odd and even, and after an empty-FIFO start] */
                if (i->right && words_per_frame(i) == 2) {
                    emit(i, 0, true);
                    i->run_words++;
                    i->underrun_words++;
                    i->t_next += i->period;
                    continue;
                }
                i->in_underrun = false;
                gap_ends(i, i->t_next);
                emu_log(i->soc->emu, LOG_DEBUG, "I2S1: underrun ends at %.6f s, %llu silent slots", (double)i->t_next / PS_PER_S,
                        (unsigned long long)i->run_words);
            }
            uint32_t w = i->fifo[i->head];
            i->head = (i->head + 1) % FIFO;
            i->count--;
            i->last_word[1] = i->last_word[0];
            i->last_word[0] = w;
            emit(i, w, false);
            i->t_next += i->period;
        } else {
            /* empty: silence until now (in bulk) */
            uint64_t n = (now - i->t_next) / i->period + 1;
            if (!i->in_underrun) {
                bool sound = i->last_word[0] || i->last_word[1];
                i->underruns++; i->in_underrun = true; i->run_words = 0;
                i->soc->emu->fig.underruns++;
                if (sound) {
                    i->audible_underruns++;
                    i->soc->emu->fig.gaps++;
                    i->soc->emu->fig.in_gap = true;
                    i->soc->emu->fig.gap_t0 = i->t_next;
                }
                emu_log(i->soc->emu, LOG_DEBUG, "I2S1: underrun starts at %.6f s%s", (double)i->t_next / PS_PER_S,
                        sound ? ", cutting off sound" : ", after silence");
            }
            i->run_words += n;
            i->underrun_words += n;
            i->intsr |= 2;
            for (uint64_t k = 0; k < n && k < 4 * 192000; k++) emit(i, 0, true);
            i->t_next += n * i->period;
        }
    }
    update_irq_flags(i);
}

static void tick(emu_t *e, void *arg)
{
    i2s_t *i = arg;
    advance(i, e->now);
    schedule(i, e->now);
}

/* a DMA channel on the transmit request line waits until DMACR.TDE is set; from then on push() paces it */
static int dma_req(void *ctx) { return ((i2s_t *)ctx)->dmacr & (1u << 8) ? DMA_REQ_PACED : DMA_REQ_NONE; }

static bool is_cpu(soc_t *s, core_t *c) { return c == &s->emu->core[0] || c == &s->emu->core[1]; }

static void push(i2s_t *i, core_t *c, uint32_t v)
{
    soc_t *s = i->soc;
    emu_time_t now = core_now(c);
    advance(i, now);
    if (!is_cpu(s, c) && !(i->dmacr & (1u << 8)) && !i->warned_tde) {
        i->warned_tde = true;
        emu_hwwarn(s->emu, "i2s-dma-without-tde", "DMA writes to I2S1 TXDR with DMACR.TDE = 0, by a channel "
                   "that does not wait for its request (DMAC1 line 2)");
    }
    if (i->count == FIFO) {
        if (!is_cpu(s, c) && i->running && i->period) {   /* DMA handshake: wait for the next slot */
            uint64_t extra = (uint64_t)((unsigned __int128)(i->t_next - now) * c->hz / PS_PER_S) + 1;
            c->cycles += extra;
            advance(i, core_now(c));
        }
        if (i->count == FIFO && !is_cpu(s, c)) {      /* no DMA request while full: the channel waits */
            c->bus_wait = true;
            return;
        }
        if (i->count == FIFO) {
            if (!i->warned_full) emu_hwwarn(s->emu, "i2s-fifo-overrun", "write to the full I2S1 TX FIFO (by %s): "
                                            "the word is lost", c->name);
            i->warned_full = true;
            return;
        }
    }
    i->fifo[(i->head + i->count) % FIFO] = v;
    i->count++;
    update_irq_flags(i);
    if (i->intcr & 3) schedule(i, now);
}

static uint32_t i2s_read(void *ctx, core_t *c, uint32_t off, int size)
{
    i2s_t *i = ctx;
    (void)size;
    advance(i, core_now(c));
    switch (off & ~3u) {
    case 0x00: return i->txcr;
    case 0x04: return i->rxcr;
    case 0x08: return i->ckr;
    case 0x0C: return i->count & 0x3F;
    case 0x10: return i->dmacr;
    case 0x14: return i->intcr;
    case 0x18: return i->intsr;
    case 0x1C: return i->xfer;
    default: return 0;
    }
}

static void stop_tx(i2s_t *i, emu_time_t now)
{
    if (!i->running) return;                     /* XFER and CLR both stop: log once */
    advance(i, now);
    i->running = false;
    serial_clock(i, now);
    event_cancel(i->soc->emu, &i->ev);
    emu_log(i->soc->emu, LOG_DEBUG, "I2S1: TX stop at %.6f s%s", (double)now / PS_PER_S,
            i->in_underrun ? " (in an underrun)" : "");
    i->in_underrun = false;
    gap_ends(i, now);
    i->last_word[0] = i->last_word[1] = 0;
}

static void i2s_write(void *ctx, core_t *c, uint32_t off, uint32_t v, int size)
{
    i2s_t *i = ctx;
    soc_t *s = i->soc;
    (void)size;
    emu_time_t now = core_now(c);
    if ((off >= 0x400 && off < 0x800) || (off & ~3u) == 0x24) { push(i, c, v); return; }
    switch (off & ~3u) {
    case 0x00:
        if (i->running && v != i->txcr)
            emu_hwwarn(s->emu, "i2s-config-while-running", "I2S1 TXCR written while TX runs (TRM: only while XFER.TXS = 0)");
        i->txcr = v & 0x7FFFFF;
        compute_rate(i, now);
        break;
    case 0x04: i->rxcr = v; break;
    case 0x08:
        if (i->running && v != i->ckr)
            emu_hwwarn(s->emu, "i2s-config-while-running", "I2S1 CKR written while TX runs (TRM: only while stopped)");
        i->ckr = v & 0x0FFFFFFF;
        compute_rate(i, now);
        serial_clock(i, now);
        break;
    case 0x10:
        i->dmacr = v & 0x011F011F;
        if (i->dmacr & (1u << 8)) dmac_hs_request(s, 0, DMA_LINE_TX, now);
        break;
    case 0x14:
        if (v & 4) i->intsr &= ~2u;              /* TXUIC */
        advance(i, now);
        i->intcr = v & 0x01F301F3;
        update_irq_flags(i);
        schedule(i, now);
        break;
    case 0x1C: {
        bool start = v & 1;
        if (start && !i->running) {
            compute_rate(i, now);
            if (!i->period) {
                emu_hwwarn(s->emu, "i2s-no-clock", "I2S1 TX started without a clock (MCLK 0)");
            } else {
                i->running = true;
                i->right = false;
                i->t_next = now + i->period;
                serial_clock(i, now);
                schedule(i, now);
                emu_log(s->emu, LOG_DEBUG, "I2S1: TX start, %.1f Hz, %u-bit%s", i->fs, (i->txcr & 31) + 1,
                        words_per_frame(i) == 1 ? " (two per word)" : "");
            }
        } else if (!start && i->running) {
            stop_tx(i, now);
        }
        i->xfer = v & 7;
        break;
    }
    case 0x20:
        if (v & 1) {                             /* TXC: clear the TX logic and FIFO */
            stop_tx(i, now);
            i->head = i->count = 0;
            i->right = false;
            update_irq_flags(i);
        }
        break;
    default: break;
    }
}

void i2s_init(soc_t *s, device_t *d)
{
    i2s_t *i = &g_i2s;
    memset(i, 0, sizeof *i);
    i->soc = s;
    event_init(&i->ev, tick, i);
    d->name = "i2s1"; d->base = 0x40030000u; d->size = 0x10000; d->ctx = i;
    d->read = i2s_read; d->write = i2s_write;
    dmac_hs_connect(0, DMA_LINE_TX, dma_req, i);
}

void i2s_reset(soc_t *s)
{
    i2s_t *i = &g_i2s;
    event_cancel(s->emu, &i->ev);
    i->txcr = 0x0F; i->rxcr = 0x0F; i->ckr = 0x00071F1F; i->dmacr = 0x001F0000; i->intcr = i->intsr = i->xfer = 0;
    if (i->irq_level) { i->irq_level = false; irq_set(s->emu, I2S1_IRQ, false); }
    i->head = i->count = 0;
    i->running = false;
    i->fs = 0;
    serial_clock(i, emu_now(s->emu));
}

void soc_audio_clock_changed(soc_t *s)
{
    i2s_t *i = &g_i2s;
    if (!i->running) return;
    double old = i->fs;
    bool had = i->period != 0;
    advance(i, emu_now(s->emu));
    compute_rate(i, emu_now(s->emu));
    serial_clock(i, emu_now(s->emu));
    if (i->period && !had) { i->t_next = emu_now(s->emu) + i->period; schedule(i, emu_now(s->emu)); }   /* runs again */
    if (i->fs != old)
        emu_log(s->emu, LOG_DEBUG, "I2S1: clock changed while running: %.1f -> %.1f Hz", old, i->fs);
}

void i2s_report(soc_t *s)
{
    i2s_t *i = &g_i2s;
    if (i->underruns)
        emu_log(s->emu, LOG_INFO, "I2S1: %llu underrun(s), %llu silent sample slots; %llu cut off sound (audible gaps "
                "on the device), the rest followed silence", (unsigned long long)i->underruns,
                (unsigned long long)i->underrun_words, (unsigned long long)i->audible_underruns);
}

void i2s_state(st_t *st)
{
    ST_STRUCT(st, "i2s1", &g_i2s, ST_KEEP(i2s_t, soc), ST_KEEP(i2s_t, ev.fn), ST_KEEP(i2s_t, ev.arg));
}

double i2s_out_rate(soc_t *s)
{
    (void)s;
    return g_i2s.running ? g_i2s.fs : 0;
}
