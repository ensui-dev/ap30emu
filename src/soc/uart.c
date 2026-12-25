/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * UART0-5 (DesignWare 16550-compatible, 32-bit register stride): transmit
 * only for now. THR +0x00 (DLL when LCR.DLAB), IER +0x04 (DLH), FCR +0x08,
 * LCR +0x0C, MCR +0x10, LSR +0x14 (THRE + TEMT always set), SCR +0x1C,
 * USR +0x7C (TFNF + TFE). Transmitted lines go to the log. TRM ch14.
 * On the AP30, UART1 TX (GPIO2_16) drives the Bluetooth module's RX.
 */
#include <string.h>
#include "soc.h"

static void flush_line(uart_t *u)
{
    if (!u->len) return;
    u->line[u->len] = 0;
    emu_log(u->soc->emu, LOG_INFO, "uart%u> %s", u->n, u->line);
    u->len = 0;
}

static uint32_t uart_read(void *ctx, core_t *c, uint32_t off, int size)
{
    uart_t *u = ctx;
    (void)c; (void)size;
    switch (off & ~3u) {
    case 0x00: return (u->lcr & 0x80) ? u->dll : 0;
    case 0x04: return (u->lcr & 0x80) ? u->dlh : u->ier;
    case 0x08: return 0x01;                      /* IIR: no interrupt pending */
    case 0x0C: return u->lcr;
    case 0x10: return u->mcr;
    case 0x14: return 0x60;                      /* LSR: THRE | TEMT */
    case 0x1C: return u->scr;
    case 0x7C: return 0x06;                      /* USR: TFNF | TFE */
    default: return 0;
    }
}

static void uart_write(void *ctx, core_t *c, uint32_t off, uint32_t v, int size)
{
    uart_t *u = ctx;
    (void)c; (void)size;
    switch (off & ~3u) {
    case 0x00:
        if (u->lcr & 0x80) { u->dll = v & 0xFF; break; }
        if ((v & 0xFF) == '\n' || u->len >= sizeof u->line - 1) flush_line(u);
        else if ((v & 0xFF) != '\r') u->line[u->len++] = (char)(v & 0xFF);
        break;
    case 0x04: if (u->lcr & 0x80) u->dlh = v & 0xFF; else u->ier = v & 0xFF; break;
    case 0x08: u->fcr = v & 0xFF; break;
    case 0x0C: u->lcr = v & 0xFF; break;
    case 0x10: u->mcr = v & 0xFF; break;
    case 0x1C: u->scr = v & 0xFF; break;
    default: break;
    }
}

void uart_reset(soc_t *s, unsigned n)
{
    uart_t *u = &s->uart[n];
    flush_line(u);
    u->lcr = u->ier = u->mcr = u->dll = u->dlh = u->scr = u->fcr = 0;
}

void uart_init(soc_t *s, device_t *d, unsigned n, uint32_t base)
{
    uart_t *u = &s->uart[n];
    memset(u, 0, sizeof *u);
    u->n = n;
    u->soc = s;
    static const char *names[6] = { "uart0", "uart1", "uart2", "uart3", "uart4", "uart5" };
    d->name = names[n]; d->base = base; d->size = 0x10000; d->ctx = u;
    d->read = uart_read; d->write = uart_write;
}
