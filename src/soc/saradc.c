/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * SAR-ADC (0x400D0000, IRQ 20): DATA +0x00 (10-bit result), STAS +0x04 (bit 0
 * = busy), CTRL +0x08 (2:0 channel, 3 power, 4 start, 5 interrupt enable,
 * 6 interrupt status, write 0 to clear). One conversion takes 13 ADC clocks
 * (1 MHz as the loader sets it). The board drives the channel levels
 * (channel 1: key ladder). TRM ch17; AP30 platform.md § SAR-ADC.
 */
#include "soc.h"
#include "../board/board.h"

static void conv_done(emu_t *e, void *arg)
{
    saradc_t *a = arg;
    unsigned ch = a->ctrl & 7;
    a->data = ch == 1 ? board_key_adc(a->soc->board, a->ev.when) : a->level[ch] & 0x3FF;
    if (a->ctrl & 1u << 5) a->ctrl |= 1u << 6;   /* only with the interrupt enabled [measured: MUNIX T38, after the loader's polled one] */
    irq_set(e, 20, (a->ctrl & (1u << 5)) != 0);
}

static uint32_t sar_read(void *ctx, core_t *c, uint32_t off, int size)
{
    saradc_t *a = ctx;
    (void)size;
    switch (off & ~3u) {
    case 0x00: return a->data;
    case 0x04: return (event_queued(&a->ev) && core_now(c) < a->ev.when) ? 1u : 0u;
    case 0x08: return a->ctrl;
    default: return 0;
    }
}

static void sar_write(void *ctx, core_t *c, uint32_t off, uint32_t v, int size)
{
    saradc_t *a = ctx;
    (void)size;
    if ((off & ~3u) != 0x08) return;
    uint32_t keep_st = (v & (1u << 6)) ? (a->ctrl & (1u << 6)) : 0;
    a->ctrl = (v & 0x2F) | keep_st;
    if (!keep_st) irq_set(a->soc->emu, 20, false);
    if ((v & (1u << 4)) && (v & (1u << 3)) && soc_gated(a->soc, 0x0A))
        emu_hwwarn(a->soc->emu, "clock-off-conversion", "saradc: conversion started with its clock off (CRU CLKGATE0 bit 10): "
                   "it never ends (pc 0x%08x)", c->insn_pc);
    else if ((v & (1u << 4)) && (v & (1u << 3)))
        event_schedule(a->soc->emu, &a->ev, core_now(c) + TM_USE(a->soc->emu, ADC));
}

void saradc_init(soc_t *s, device_t *d)
{
    saradc_t *a = &s->saradc;
    a->soc = s;
    event_init(&a->ev, conv_done, a);
    d->name = "saradc"; d->base = 0x400D0000u; d->size = 0x10000; d->ctx = a;
    d->read = sar_read; d->write = sar_write;
}

void saradc_reset(soc_t *s)
{
    saradc_t *a = &s->saradc;
    event_cancel(s->emu, &a->ev);
    a->ctrl = 1u << 3;                           /* the loader leaves it powered */
    a->data = 0;
    irq_set(s->emu, 20, false);
}
