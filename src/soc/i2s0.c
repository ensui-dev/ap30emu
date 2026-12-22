/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * I2S0 (0x40020000) receive path from the ACODEC's ADC (RKNanoD TRM ch. 13, ch. 9.3). The path works on the
 * device, but no working microphone is on the ADC's inputs [measured: MUNIX M7d].
 * Registers: TXCR / RXCR / CKR / DMACR stored; FIFOLR RFL 29:24; INTCR RFT 24:20,
 * RXOIC 18 (write 1 clears RXOI), RXOIE 17, RXFIE 16; INTSR RXOI 17, RXFI 16
 * (RFL >= RFT + 1); XFER bit 1 RXS; CLR bit 1 empties the receive side; RXDR at
 * 0x28 and the window 0x800-0xBFC (TRM 13.4: the table lists only the window, the
 * detail page 0x28). 32-word receive FIFO.
 * Clock: I2S0 as slave (CKR.MSS = 1) of the ACODEC's I2S master (ACODEC_I2SCKM
 * MST bit 0, SCK_EN bit 2), GRF_IOMUX_CON bit 12 = 1 (I2S0 to the ACODEC, TRM
 * 13.5). clk_i2s0 = CRU_CLKSEL4 source (bit 15: ACODEC PLL / SoC PLL; bits 9:8: 0
 * PLL, 2 12 MHz) / (div 6:0 + 1); SCK = clk_i2s0 / (I2SCKM.MCK_DIV 7:4 + 1); LRCK
 * = SCK / 64 (I2STXCR0.SCKD = 0) [TRM register pages; the TRM's worked example
 * divides by 5 more, an error: MUNIX M7c / M7d measured 48000-48005 / 47985-48009 Hz where this gives 48000].
 * Data: each word is one channel sample, 24 bits right-justified (upper bits
 * zero). With the ADC powered (ADCCFG0 bits 7:6 = 0), unmuted (ADCCFG1 bits 7:6 =
 * 0), its clocks on (CLKE bits 5:4) and enabled (DIGEN bit 5): a small DC per
 * channel (+40 / -25 LSB) plus +-64 LSB noise (about -102 dBFS); otherwise 0. This
 * is a stand-in, not a measurement of what the AP30's input carries.
 * Words arriving at a full FIFO are lost and set RXOI. Interrupt line and DMA are
 * not modelled (a log line when enabled).
 */
#include <string.h>
#include "soc.h"
#include "../state.h"

#define FIFO 32

typedef struct i2s0 {
    soc_t *soc;
    uint32_t txcr, rxcr, ckr, dmacr, intcr, intsr, xfer;
    uint32_t fifo[FIFO];
    unsigned head, count;
    emu_time_t t;                                /* produced up to here */
    double frac;                                 /* words owed below one */
    bool right;
    uint32_t lcg;
    uint64_t lost, read, read_live;              /* words lost to overruns, read, read non-zero */
    bool warned_master, warned_dma, warned_irq;
} i2s0_t;

static i2s0_t g_i2s0;

static uint32_t ac(soc_t *s, uint32_t off) { return s->acodec.reg[off / 4]; }

/* words per second, 0 when no clock reaches the receiver */
static double word_rate(i2s0_t *i, emu_time_t now)
{
    soc_t *s = i->soc;
    if (!(i->xfer & 2) || !(s->grf.reg[0xBC / 4] & (1u << 12))) return 0;
    if (!(i->ckr & (1u << 27))) {
        if (!i->warned_master) {
            i->warned_master = true;
            emu_log(s->emu, LOG_WARN, "I2S0: master mode receive not modelled (only slave of the ACODEC)");
        }
        return 0;
    }
    uint32_t ckm = ac(s, 0x240);
    if ((ckm & 5) != 5) return 0;                /* ACODEC I2S not master or SCK off */
    uint32_t sel = s->cru.clksel[4];
    double in;
    unsigned src = (sel >> 8) & 3;
    if (src == 2) in = 12e6;
    else if (src == 0) in = (sel & (1u << 15)) ? acodec_pll_hz(s, now, 0) : (double)s->cru.pll_hz;
    else return 0;                               /* fractional divider: not modelled */
    double clk = in / ((sel & 0x7F) + 1);
    double fs = clk / (((ckm >> 4) & 15) + 1) / 64;
    return fs * 2;
}

static bool adc_live(soc_t *s)
{
    return !(ac(s, 0x0C0) & 0xC0) && !(ac(s, 0x0C4) & 0xC0) && (ac(s, 0x060) & 0x30) == 0x30 &&
           (ac(s, 0x058) & 0x20);
}

static uint32_t sample(i2s0_t *i, bool live)
{
    bool r = i->right;
    i->right = !i->right;
    if (!live) return 0;
    i->lcg = i->lcg * 1103515245u + 12345u;
    int32_t v = (r ? -25 : 40) + (int32_t)((i->lcg >> 16) & 0x7F) - 64;
    return (uint32_t)v & 0xFFFFFF;
}

static void sync(i2s0_t *i, emu_time_t now)
{
    double wr = word_rate(i, now);
    if (now <= i->t || wr <= 0) { i->t = now > i->t ? now : i->t; i->frac = 0; return; }
    double owed = (double)(now - i->t) * wr / (double)PS_PER_S + i->frac;
    i->t = now;
    uint64_t n = (uint64_t)owed;
    i->frac = owed - (double)n;
    if (!n) return;
    bool live = adc_live(i->soc);
    unsigned room = FIFO - i->count;
    uint64_t keep = n < room ? n : room;
    for (uint64_t k = 0; k < keep; k++) {
        i->fifo[(i->head + i->count) % FIFO] = sample(i, live);
        i->count++;
    }
    if (n > keep) {
        if ((n - keep) & 1) i->right = !i->right;
        i->lost += n - keep;
        i->intsr |= 1u << 17;                    /* RXOI */
    }
}

static uint32_t pop(i2s0_t *i)
{
    if (!i->count) return 0;
    uint32_t v = i->fifo[i->head];
    i->read++;
    if (v) i->read_live++;
    i->head = (i->head + 1) % FIFO;
    i->count--;
    return v;
}

static uint32_t rd(void *ctx, core_t *c, uint32_t off, int size)
{
    i2s0_t *i = ctx;
    (void)size;
    off &= 0xFFFC;
    sync(i, core_now(c));
    switch (off) {
    case 0x00: return i->txcr;
    case 0x04: return i->rxcr;
    case 0x08: return i->ckr;
    case 0x0C: return (uint32_t)i->count << 24;
    case 0x10: return i->dmacr;
    case 0x14: return i->intcr;
    case 0x18: {
        uint32_t rft = (i->intcr >> 20) & 31, v = i->intsr & (1u << 17);
        if (i->count >= rft + 1) v |= 1u << 16;
        return v;
    }
    case 0x1C: return i->xfer;
    case 0x28: return pop(i);
    default: break;
    }
    if (off >= 0x800 && off < 0xC00) return pop(i);
    return 0;
}

static void wr(void *ctx, core_t *c, uint32_t off, uint32_t v, int size)
{
    i2s0_t *i = ctx;
    soc_t *s = i->soc;
    (void)size;
    off &= 0xFFFC;
    sync(i, core_now(c));
    switch (off) {
    case 0x00: i->txcr = v; break;
    case 0x04: i->rxcr = v; break;
    case 0x08: i->ckr = v; break;
    case 0x10:
        i->dmacr = v;
        if ((v & (1u << 24)) && !i->warned_dma) {
            i->warned_dma = true;
            emu_log(s->emu, LOG_WARN, "I2S0: receive DMA not modelled");
        }
        break;
    case 0x14:
        if (v & (1u << 18)) i->intsr &= ~(1u << 17);
        i->intcr = v & ~((1u << 18) | (1u << 2));
        if ((v & (3u << 16)) && !i->warned_irq) {
            i->warned_irq = true;
            emu_log(s->emu, LOG_WARN, "I2S0: receive interrupts enabled; the I2S0 interrupt line is not modelled");
        }
        break;
    case 0x1C:
        if ((v & 2) && !(i->xfer & 2)) { i->t = core_now(c); i->frac = 0; i->right = false; }
        i->xfer = v & 3;
        break;
    case 0x20:
        if (v & 2) { i->head = i->count = 0; i->right = false; }
        break;
    default: break;
    }
}

void i2s0_init(soc_t *s, device_t *d)
{
    memset(&g_i2s0, 0, sizeof g_i2s0);
    g_i2s0.soc = s;
    d->name = "i2s0"; d->base = 0x40020000u; d->size = 0x10000; d->ctx = &g_i2s0;
    d->read = rd; d->write = wr;
}

void i2s0_reset(soc_t *s)
{
    i2s0_t *i = &g_i2s0;
    (void)s;
    i->txcr = 0x0F; i->rxcr = 0x0F; i->ckr = 0x00071F1F; i->dmacr = 0x001F0000;
    i->intcr = i->intsr = i->xfer = 0;
    i->head = i->count = 0;
    i->t = 0; i->frac = 0; i->right = false;
    i->lcg = 0x2545F491u;
    i->lost = i->read = i->read_live = 0;
    i->warned_master = i->warned_dma = i->warned_irq = false;
}

void i2s0_report(soc_t *s)
{
    i2s0_t *i = &g_i2s0;
    if (i->read || i->lost)
        emu_log(s->emu, LOG_INFO, "I2S0: %llu words read (%llu non-zero, from the ADC stand-in), %llu lost to overruns",
                (unsigned long long)i->read, (unsigned long long)i->read_live, (unsigned long long)i->lost);
}

void i2s0_state(st_t *st)
{
    ST_STRUCT(st, "i2s0", &g_i2s0, ST_KEEP(i2s0_t, soc));
}
