/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * GPIO0/1 (0x40160000 / 0x40170000, IRQ 38 / 37) and GPIO2 (0x50030000, IRQ 36):
 * DesignWare-style port A. DR +0x00, DDR +0x04 (1 = output), INTEN +0x30,
 * INTMASK +0x34, INTTYPE_LEVEL +0x38 (1 = edge), INT_POLARITY +0x3C (1 = high /
 * rising), INT_STATUS +0x40, RAW_INT_STATUS +0x44, DEBOUNCE +0x48, EOI +0x4C,
 * EXT_PORT +0x50, LS_SYNC +0x60. TRM ch19.
 * EXT_PORT reads the driven level for outputs and the board's level for inputs.
 */
#include <string.h>
#include "soc.h"
#include "../board/board.h"

static uint32_t ext_levels(const gpio_t *g)
{
    return (g->dr & g->ddr) | (g->input & ~g->ddr);
}

static void gpio_eval(gpio_t *g)
{
    uint32_t lv = ext_levels(g);
    uint32_t rose = lv & ~g->last_ext, fell = ~lv & g->last_ext;
    for (unsigned i = 0; i < 32; i++) {
        uint32_t b = 1u << i;
        if (!(g->inten & b) || (g->ddr & b)) continue;
        bool edge = g->inttype & b, high = g->intpol & b;
        if (edge) {
            if ((high && (rose & b)) || (!high && (fell & b))) g->rawint |= b;
        } else {
            if ((high && (lv & b)) || (!high && !(lv & b))) g->rawint |= b;
            else g->rawint &= ~b;
        }
    }
    g->last_ext = lv;
    irq_set(g->soc->emu, g->irq, (g->rawint & g->inten & ~g->intmask) != 0);
}

static uint32_t gpio_read(void *ctx, core_t *c, uint32_t off, int size)
{
    gpio_t *g = ctx;
    (void)c; (void)size;
    switch (off & ~3u) {
    case 0x00: return g->dr;
    case 0x04: return g->ddr;
    case 0x30: return g->inten;
    case 0x34: return g->intmask;
    case 0x38: return g->inttype;
    case 0x3C: return g->intpol;
    case 0x40: return g->rawint & g->inten & ~g->intmask;
    case 0x44: return g->rawint;
    case 0x48: return g->debounce;
    case 0x50: return ext_levels(g);
    case 0x60: return g->ls_sync;
    default: return 0;
    }
}

static void gpio_write(void *ctx, core_t *c, uint32_t off, uint32_t v, int size)
{
    gpio_t *g = ctx;
    (void)c; (void)size;
    uint32_t old_dr = g->dr, old_ddr = g->ddr;
    switch (off & ~3u) {
    case 0x00: g->dr = v; break;
    case 0x04: g->ddr = v; break;
    case 0x30: g->inten = v; break;
    case 0x34: g->intmask = v; break;
    case 0x38: g->inttype = v; break;
    case 0x3C: g->intpol = v; break;
    case 0x48: g->debounce = v; break;
    case 0x4C: g->rawint &= ~(v & g->inttype); break;   /* EOI clears edge interrupts */
    case 0x60: g->ls_sync = v & 1; break;
    default: return;
    }
    uint32_t out_old = old_dr & old_ddr, out_new = g->dr & g->ddr;
    uint32_t changed = (out_old ^ out_new) | (old_ddr ^ g->ddr);
    if (changed)
        board_gpio_changed(g->soc->board, g->bank, changed, out_new, g->ddr, core_now(c));
    gpio_eval(g);
}

void gpio_init(soc_t *s, device_t *d, unsigned bank, uint32_t base, unsigned irq)
{
    gpio_t *g = &s->gpio[bank];
    memset(g, 0, sizeof *g);
    g->bank = bank;
    g->irq = irq;
    g->soc = s;
    static const char *names[3] = { "gpio0", "gpio1", "gpio2" };
    d->name = names[bank]; d->base = base; d->size = 0x10000; d->ctx = g;
    d->read = gpio_read; d->write = gpio_write;
}

void gpio_reset(gpio_t *g)
{
    uint32_t in = g->input;
    g->dr = g->ddr = g->inten = g->intmask = g->inttype = g->intpol = g->rawint = g->debounce = g->ls_sync = 0;
    g->input = in;
    g->last_ext = ext_levels(g);
}

/* the bank's software reset: every register to 0, the pins it drove become inputs */
void gpio_soft_reset(soc_t *s, unsigned bank)
{
    gpio_t *g = &s->gpio[bank];
    uint32_t was = g->ddr;
    gpio_reset(g);
    if (was) board_gpio_changed(s->board, bank, was, 0, 0, emu_now(s->emu));
    gpio_eval(g);
}

void gpio_set_input(soc_t *s, unsigned bank, unsigned pin, bool level)
{
    gpio_t *g = &s->gpio[bank];
    g->input = level ? (g->input | (1u << pin)) : (g->input & ~(1u << pin));
    gpio_eval(g);
}

bool gpio_output_level(soc_t *s, unsigned bank, unsigned pin, bool *is_output)
{
    gpio_t *g = &s->gpio[bank];
    if (is_output) *is_output = (g->ddr >> pin) & 1;
    return (ext_levels(g) >> pin) & 1;
}
