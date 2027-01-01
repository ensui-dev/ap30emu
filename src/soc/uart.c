/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * UART0-5 (DesignWare 16550-compatible, 32-bit register stride; TRM ch. 23). Characters take their time on the line:
 * the clock from CRU_CLKSEL9-12, the divisor latch and the frame format in LCR. 32-byte FIFOs both ways (FCR bit 0; one
 * byte without). Interrupts: received data at the FCR trigger level, character timeout (four characters without
 * traffic), receiver line status (overrun), transmit FIFO empty.
 * Transmitted lines go to the log, and each byte to what the board has on the pins: on the AP30, UART1 is the
 * Bluetooth module's link (btmodule.c). With the divisor latch at 0 the real UART sends nothing; here such text goes
 * to the log at once and nowhere else, which small test programs rely on.
 * Not modelled: DMA requests, modem lines and automatic flow control, parity and framing errors, break, the
 * programmable THRE mode's threshold, the fractional clock dividers.
 */
#include <string.h>
#include "soc.h"
#include "../board/board.h"

#define FIFO UART_FIFO
static const unsigned irq_line[6] = { 26, 25, 24, 23, 22, 21 };   /* TRM table 2-1 */

static void flush_line(uart_t *u)
{
    if (!u->len) return;
    u->line[u->len] = 0;
    emu_log(u->soc->emu, LOG_INFO, "uart%u> %s", u->n, u->line);
    u->len = 0;
}

static void log_byte(uart_t *u, uint8_t b)
{
    if (b == '\n' || u->len >= sizeof u->line - 1) flush_line(u);
    emu_t *e = u->soc->emu;
    if (b == '\n' && e->uart_text) e->uart_text(e->uart_text_arg, u->n, "\n");
    if (b == '\n' || b == '\r' || !b) return;
    char shown[5] = { (char)b };
    if (b < 0x20 || b > 0x7E) {                  /* binary fields of a protocol: shown as \xNN */
        static const char hex[] = "0123456789ABCDEF";
        if (u->len + 5 > sizeof u->line) flush_line(u);
        shown[0] = '\\'; shown[1] = 'x'; shown[2] = hex[b >> 4]; shown[3] = hex[b & 15];
        memcpy(u->line + u->len, shown, 4);
        u->len += 4;
    } else u->line[u->len++] = (char)b;
    if (e->uart_text) e->uart_text(e->uart_text_arg, u->n, shown);
}

static double clock_hz(const uart_t *u)
{
    const cru_t *r = &u->soc->cru;
    static const struct { uint8_t reg, high; } where[6] = { { 9, 1 }, { 9, 0 }, { 10, 0 }, { 11, 1 }, { 12, 0 }, { 12, 1 } };
    uint32_t v = r->clksel[where[u->n].reg] >> (where[u->n].high ? 8 : 0);
    double in = v & 0x80 && u->n == 1 ? 480e6 : v & (u->n == 1 ? 0x40u : 0x80u) ? 24e6 : (double)r->pll_hz;
    return in / ((v & 0x3F) + 1);
}

double uart_baud(const uart_t *u)
{
    unsigned div = u->dlh << 8 | u->dll;
    return div ? clock_hz(u) / (16.0 * div) : 0;
}

/* one character: start, 5-8 data, parity, 1 or 2 stop bits (1.5 with 5 data bits) */
static emu_time_t char_time(const uart_t *u)
{
    double baud = uart_baud(u);
    if (baud < 1) return 0;
    unsigned data = 5 + (u->lcr & 3);
    double bits = 1 + data + ((u->lcr >> 3) & 1) + (u->lcr & 4 ? (data == 5 ? 1.5 : 2) : 1);
    return (emu_time_t)(bits * 1e12 / baud);
}

static unsigned depth(const uart_t *u) { return u->fcr & 1 ? FIFO : 1; }

static unsigned rx_trigger(const uart_t *u)
{
    static const uint8_t level[4] = { 1, FIFO / 4, FIFO / 2, FIFO - 2 };
    return u->fcr & 1 ? level[(u->fcr >> 6) & 3] : 1;
}

static unsigned pending(const uart_t *u)         /* the highest-priority interrupt's identification (IIR 3:0) */
{
    if ((u->ier & 4) && u->overrun) return 0x6;
    if ((u->ier & 1) && u->rx.n >= rx_trigger(u)) return 0x4;
    if ((u->ier & 1) && u->rx_timeout && u->rx.n) return 0xC;
    if ((u->ier & 2) && u->thre) return 0x2;
    return 0x1;
}

static void update_irq(uart_t *u) { irq_set(u->soc->emu, irq_line[u->n], pending(u) != 1); }

static void put(uart_fifo_t *f, uint8_t b) { f->b[(f->head + f->n++) % FIFO] = b; }
static uint8_t take(uart_fifo_t *f)
{
    uint8_t b = f->b[f->head];
    f->head = (f->head + 1) % FIFO;
    f->n--;
    return b;
}

static void tx_done(emu_t *e, void *arg)
{
    uart_t *u = arg;
    emu_time_t t = u->tx_ev.when;
    u->shifting = false;
    if (u->quiet) u->quiet--;
    else {
        log_byte(u, u->shift);
        board_uart_byte(u->soc->board, u->n, u->shift, uart_baud(u), t);
    }
    if (!u->tx.n) return;
    u->shift = take(&u->tx);
    u->shifting = true;
    if (!u->tx.n) { u->thre = true; update_irq(u); }
    emu_time_t c = char_time(u);
    event_schedule(e, &u->tx_ev, t + (c ? c : PS_PER_US));
}

static void rx_quiet(emu_t *e, void *arg)
{
    uart_t *u = arg;
    (void)e;
    u->rx_timeout = u->rx.n != 0;
    update_irq(u);
}

static void restart_timeout(uart_t *u, emu_time_t t)
{
    event_cancel(u->soc->emu, &u->rx_ev);
    u->rx_timeout = false;
    emu_time_t c = char_time(u);
    if ((u->fcr & 1) && u->rx.n && c) event_schedule(u->soc->emu, &u->rx_ev, t + 4 * c);
}

void uart_receive(soc_t *s, unsigned n, uint8_t b, emu_time_t t)
{
    uart_t *u = &s->uart[n];
    if (soc_gated(s, 0x88 + n) || soc_in_reset(s, n < 3 ? 0x07 + n : 0x25 + n - 3)) return;
    if (u->rx.n >= depth(u)) u->overrun = true;
    else put(&u->rx, b);
    restart_timeout(u, t);
    update_irq(u);
}

static uint32_t uart_read(void *ctx, core_t *c, uint32_t off, int size)
{
    uart_t *u = ctx;
    (void)size;
    switch (off & ~3u) {
    case 0x00: {
        if (u->lcr & 0x80) return u->dll;
        if (!u->rx.n) return 0;
        uint8_t b = take(&u->rx);
        restart_timeout(u, core_now(c));
        update_irq(u);
        return b;
    }
    case 0x04: return (u->lcr & 0x80) ? u->dlh : u->ier;
    case 0x08: {
        uint32_t id = pending(u);
        if (id == 2) { u->thre = false; update_irq(u); }
        return (u->fcr & 1 ? 0xC0u : 0) | id;
    }
    case 0x0C: return u->lcr;
    case 0x10: return u->mcr;
    case 0x14: {
        uint32_t v = (u->rx.n ? 1u : 0) | (u->overrun ? 2u : 0) | (u->tx.n ? 0 : 0x20u) |
                     (u->tx.n || u->shifting ? 0 : 0x40u);
        if ((u->ier & 0x80) && (u->fcr & 1)) v = (v & ~0x20u) | (u->tx.n >= FIFO ? 0x20u : 0);   /* THRE mode: full */
        if (u->overrun) { u->overrun = false; update_irq(u); }
        return v;
    }
    case 0x1C: return u->scr;
    case 0x7C:                                   /* USR: busy, transmit not full / empty, receive not empty / full */
        return (u->shifting ? 1u : 0) | (u->tx.n < depth(u) ? 2u : 0) | (u->tx.n ? 0 : 4u) | (u->rx.n ? 8u : 0) |
               (u->rx.n >= depth(u) ? 16u : 0);
    case 0x80: return u->tx.n;
    case 0x84: return u->rx.n;
    case 0x8C: return (u->mcr >> 1) & 1;
    case 0x90: return (u->lcr >> 6) & 1;
    case 0x94: return (u->fcr >> 3) & 1;
    case 0x98: return u->fcr & 1;
    case 0x9C: return (u->fcr >> 6) & 3;
    case 0xA0: return (u->fcr >> 4) & 3;
    default: return 0;
    }
}

static void rx_clear(uart_t *u)
{
    u->rx.n = 0;
    u->rx_timeout = false;
    event_cancel(u->soc->emu, &u->rx_ev);
}

static void tx_clear(uart_t *u)
{
    u->tx.n = 0;
    u->thre = true;
    if (u->quiet) u->quiet = u->shifting;
}

static void set_fcr(uart_t *u, uint32_t v)
{
    if ((v ^ u->fcr) & 1) v |= 6;                /* switching the FIFOs on or off empties both */
    if (v & 2) rx_clear(u);
    if (v & 4) tx_clear(u);
    u->fcr = v & 0xF9;
}

static void uart_write(void *ctx, core_t *c, uint32_t off, uint32_t v, int size)
{
    uart_t *u = ctx;
    (void)size;
    v &= 0xFF;
    switch (off & ~3u) {
    case 0x00:
        if (u->lcr & 0x80) { u->dll = v; break; }
        if (!char_time(u)) { log_byte(u, (uint8_t)v); break; }
        u->thre = false;
        if (!u->shifting) {
            u->shift = (uint8_t)v;
            u->shifting = u->thre = true;
            event_schedule(u->soc->emu, &u->tx_ev, core_now(c) + char_time(u));
        } else if (u->tx.n < depth(u)) put(&u->tx, (uint8_t)v);
        else if (!u->lost_noted) {
            u->lost_noted = true;
            emu_hwwarn(u->soc->emu, "uart-tx-overflow", "uart%u: a byte written with the transmit FIFO full is lost "
                       "(pc 0x%08x)", u->n, c->insn_pc);
        }
        break;
    case 0x04:
        if (u->lcr & 0x80) { u->dlh = v; break; }
        if ((v & 2) && !(u->ier & 2) && !u->tx.n) u->thre = true;
        u->ier = v & 0x8F;
        break;
    case 0x08:
        set_fcr(u, v);
        break;
    case 0x0C: u->lcr = v; break;
    case 0x10: u->mcr = v; break;
    case 0x1C: u->scr = v; break;
    case 0x88:                                   /* SRR */
        if (v & 1) { uart_reset(u->soc, u->n); break; }
        if (v & 2) rx_clear(u);
        if (v & 4) tx_clear(u);
        break;
    /* shadows: single fields of MCR, LCR and FCR, to write without the rest */
    case 0x8C: u->mcr = (u->mcr & ~2u) | (v & 1) << 1; break;
    case 0x90: u->lcr = (u->lcr & ~0x40u) | (v & 1) << 6; break;
    case 0x94: set_fcr(u, (u->fcr & ~8u) | (v & 1) << 3); break;
    case 0x98: set_fcr(u, (u->fcr & ~1u) | (v & 1)); break;
    case 0x9C: set_fcr(u, (u->fcr & ~0xC0u) | (v & 3) << 6); break;
    case 0xA0: set_fcr(u, (u->fcr & ~0x30u) | (v & 3) << 4); break;
    default: return;
    }
    update_irq(u);
}

void uart_reset(soc_t *s, unsigned n)
{
    uart_t *u = &s->uart[n];
    flush_line(u);
    event_cancel(s->emu, &u->tx_ev);
    rx_clear(u);
    u->lcr = u->ier = u->mcr = u->dll = u->dlh = u->scr = u->fcr = 0;
    u->tx.n = 0;
    u->shifting = u->overrun = u->thre = false;
    u->quiet = 0;
    irq_set(s->emu, irq_line[n], false);
}

/* UART1 as the boot loader leaves it: 115200 8N1 from the 24 MHz crystal, FIFOs on, and the end of its last line still on
 * the way out for `tail` (0: as after a reset). Those characters are not logged: the log is the image's. */
void uart_loader(soc_t *s, emu_time_t tail)
{
    uart_t *u = &s->uart[1];
    if (!tail) return;
    u->lcr = 3;
    u->dll = 13;
    u->fcr = 1;
    emu_time_t c = char_time(u);
    uint64_t n = (tail + c / 2) / c;
    if (n > FIFO + 1) n = FIFO + 1;              /* the FIFO and the character being sent */
    if (!n) return;
    u->quiet = (uint8_t)n;
    u->shift = ' ';
    u->shifting = true;
    while (--n) put(&u->tx, ' ');
    event_schedule(s->emu, &u->tx_ev, s->emu->now + c);
}

void uart_init(soc_t *s, device_t *d, unsigned n, uint32_t base)
{
    uart_t *u = &s->uart[n];
    memset(u, 0, sizeof *u);
    u->n = n;
    u->soc = s;
    event_init(&u->tx_ev, tx_done, u);
    event_init(&u->rx_ev, rx_quiet, u);
    static const char *names[6] = { "uart0", "uart1", "uart2", "uart3", "uart4", "uart5" };
    d->name = names[n]; d->base = base; d->size = 0x10000; d->ctx = u;
    d->read = uart_read; d->write = uart_write;
}
