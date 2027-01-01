/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Serial flash controller (SFC, 0x60060000, IRQ 0; RKNanoD TRM ch. 25). The AP30 has no SPI flash: its data lines
 * read as ones [assumed], so an ID read returns 0xFF bytes. The boot loader looks for one at every start.
 * Modelled: commands with or without an address, reads and writes through the two FIFOs (16 words each, by the
 * level fields' width [inferred]) at the speed of clk_sfc (CRU_CLKSEL10) and the line widths in SFC_CTRL; a transfer
 * waits while its FIFO is full or empty [inferred]; RCVR ends everything at once and reads 0; the interrupt status with
 * its mask and clear registers. A command with an address starts when the address is written, one without when the
 * command is [TRM 25.6].
 * Not modelled: DMA (a warning), continuous read mode, a flash.
 */
#include <string.h>
#include "soc.h"
#include "../state.h"

#define FIFO 16
enum { I_RXF = 1, I_RXU = 2, I_TXO = 4, I_TXE = 8, I_DONE = 16 };

typedef struct sfc {
    soc_t *soc;
    uint32_t ctrl, imr, ftlr, ax, abit, isr, dmaaddr, cmd, addr;
    unsigned rx, tx, left;                       /* words in the FIFOs, bytes still to transfer */
    bool busy, stalled;                          /* a command runs; its clock waits for a FIFO */
    event_t ev;
} sfc_t;

static sfc_t g_sfc;

static void update(sfc_t *f)
{
    unsigned rx_at = (f->ftlr >> 8) & 0xFF;
    if (rx_at && f->rx >= rx_at) f->isr |= I_RXF;
    if (f->busy && (f->cmd & 1u << 12) && f->tx <= (f->ftlr & 0xFF)) f->isr |= I_TXE;
    irq_set(f->soc->emu, 0, (f->isr & ~f->imr & 0xFF) != 0);
}

static emu_time_t clocks(sfc_t *f, uint64_t n)
{
    const cru_t *r = &f->soc->cru;
    uint32_t sel = r->clksel[10];
    uint64_t hz = (sel & 0x8000 ? 24000000ull : r->pll_hz) / (((sel >> 8) & 31) + 1);
    return (emu_time_t)(n * PS_PER_S / (hz ? hz : 24000000ull));
}

static unsigned lines(const sfc_t *f, unsigned at) { return 1u << ((f->ctrl >> at) & 3) % 3; }   /* 1, 2 or 4 */

static void next(sfc_t *f, emu_time_t t)         /* the next word, or the end */
{
    bool wr = f->cmd & 1u << 12;
    f->stalled = f->left && (wr ? f->tx == 0 : f->rx == FIFO);
    if (f->stalled) return;
    unsigned n = f->left < 4 ? f->left : 4;
    event_schedule(f->soc->emu, &f->ev, t + clocks(f, n ? n * 8 / lines(f, 12) : 1));
}

static void word_done(emu_t *e, void *arg)
{
    sfc_t *f = arg;
    if (f->left) {
        f->left -= f->left < 4 ? f->left : 4;
        if (f->cmd & 1u << 12) f->tx--;
        else f->rx++;
        next(f, e->now);
    } else {
        f->busy = false;
        f->isr |= I_DONE;
    }
    update(f);
}

static void start(sfc_t *f, emu_time_t now)
{
    static const uint8_t addr_bits[4] = { 0, 24, 32, 0 };
    unsigned a = (f->cmd >> 14) & 3, bits = a == 3 ? (f->abit & 31) + 1 : addr_bits[a];
    f->busy = true;
    f->left = (f->cmd >> 16) & 0x3FFF;
    next(f, now + clocks(f, 8 / lines(f, 8) + (bits + lines(f, 10) - 1) / lines(f, 10) + ((f->cmd >> 8) & 15)));
    update(f);
}

static void recover(sfc_t *f)
{
    event_cancel(f->soc->emu, &f->ev);
    f->busy = f->stalled = false;
    f->rx = f->tx = f->left = 0;
}

static uint32_t sfc_read(void *ctx, core_t *c, uint32_t off, int size)
{
    sfc_t *f = ctx;
    (void)size;
    switch (off & ~3u) {
    case 0x00: return f->ctrl;
    case 0x04: return f->imr;
    case 0x0C: return f->ftlr;
    case 0x14: return f->ax;
    case 0x18: return f->abit;
    case 0x1C: return f->isr;
    case 0x20: return f->rx << 16 | (FIFO - f->tx) << 8 | (f->rx == FIFO ? 8u : 0) | (f->rx ? 0 : 4u) | (f->tx ? 0 : 2u) | (f->tx == FIFO);
    case 0x24: return f->busy;
    case 0x84: return f->dmaaddr;
    case 0x100: return f->cmd;
    case 0x104: return f->addr;
    case 0x108:
        if (!f->rx) f->isr |= I_RXU;
        else {
            f->rx--;
            if (f->stalled) next(f, core_now(c));
        }
        update(f);
        return 0xFFFFFFFFu;
    default: return 0;
    }
}

static void sfc_write(void *ctx, core_t *c, uint32_t off, uint32_t v, int size)
{
    sfc_t *f = ctx;
    emu_t *e = f->soc->emu;
    (void)size;
    switch (off & ~3u) {
    case 0x00:
        if (f->busy) emu_hwwarn(e, "sfc-busy", "sfc: SFC_CTRL written while a command runs (TRM 25.3: it can't be set then): ignored");
        else f->ctrl = v & 0x3FF3;
        break;
    case 0x04: f->imr = v & 0xFF; break;
    case 0x08: f->isr &= ~v; break;
    case 0x0C: f->ftlr = v & 0xFFFF; break;
    case 0x10: if (v & 1) recover(f); break;
    case 0x14: f->ax = v & 0xFF; break;
    case 0x18: f->abit = v & 31; break;
    case 0x80: if (v & 1) emu_hwwarn(e, "sfc-dma", "sfc: its DMA is not modelled: nothing is transferred"); break;
    case 0x84: f->dmaaddr = v; break;
    case 0x100:
        if (f->busy) { emu_hwwarn(e, "sfc-busy-command", "sfc: a command written while another runs: ignored"); break; }
        f->cmd = v;
        if (!(v & 0xC000)) start(f, core_now(c));
        break;
    case 0x104:
        f->addr = v;
        if ((f->cmd & 0xC000) && !f->busy) start(f, core_now(c));
        break;
    case 0x108:
        if (f->tx == FIFO) f->isr |= I_TXO;
        else {
            f->tx++;
            if (f->stalled) next(f, core_now(c));
        }
        break;
    }
    update(f);
}

void sfc_init(soc_t *s, device_t *d)
{
    sfc_t *f = &g_sfc;
    memset(f, 0, sizeof *f);
    f->soc = s;
    event_init(&f->ev, word_done, f);
    d->name = "sfc"; d->base = 0x60060000u; d->size = 0x10000; d->ctx = f;
    d->read = sfc_read; d->write = sfc_write;
}

void sfc_reset(soc_t *s)
{
    sfc_t *f = &g_sfc;
    recover(f);
    f->ctrl = f->imr = f->ftlr = f->ax = f->abit = f->isr = f->dmaaddr = f->cmd = f->addr = 0;
    irq_set(s->emu, 0, false);
}

void sfc_state(st_t *st)
{
    ST_STRUCT(st, "sfc", &g_sfc, ST_KEEP(sfc_t, soc), ST_KEEP(sfc_t, ev.fn), ST_KEEP(sfc_t, ev.arg));
}
