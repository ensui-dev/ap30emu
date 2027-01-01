/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Test firmware for what a reset keeps: start 1 changes settings and asks for a SYSRESETREQ, start 2 notes what is left, changes them again
 * and asks for the CRU's global soft reset, start 3 notes again. */
#include <stdint.h>
#define R(a) (*(volatile uint32_t *)(a))
#define START  R(0x03090000u)                    /* PMU-SRAM keeps it */
#define OUT(n) R(0x03080000u + 4 * (n))          /* seen by --watch: 0 after the SYSRESETREQ, 1 after the other */
#define CRU    0x40180000u
#define GRF    0x50010000u
#define GPIO0  0x40160000u
#define GPIO2  0x50030000u
#define TIMER1 0x400E0020u

static uint32_t left(void)
{
    uint32_t v = 0;
    v |= (R(CRU + 0x40) & 0xFF) == 0x5A;                             /* CLKSEL11 */
    v |= ((R(CRU + 0x80 + 4) & 0x8000) != 0) << 1;                   /* a clock gate */
    v |= ((R(GRF + 0xC4) & 1) == 0) << 2;                            /* force_jtag, 1 after a reset */
    v |= ((R(GRF + 0x50) & 0xC0) == 0x80) << 3;                      /* a pull */
    v |= ((R(GPIO0) & R(GPIO0 + 4) & 0x1000) != 0) << 4;
    v |= (R(TIMER1 + 0x10) == 3 && R(TIMER1 + 8) < 0xFFFFFFF0u) << 5;
    /* set by the loader every time: POWERHOLD, UART1's clock and pin, the flash's pins, the PLL, core B held */
    v |= ((R(GPIO2) & R(GPIO2 + 4) & 0x40) != 0) << 8;
    v |= ((R(CRU + 0x38) & 0xFF) == 0x40 && (R(GRF + 0x48) & 3) == 1) << 9;
    v |= (R(GRF) == 0x5555) << 10;
    v |= (R(CRU) == 0x4020 && (R(CRU + 0xCC) & 4)) << 11;
    return v;
}
static void change(void)
{
    R(CRU + 0x40) = 0xFF005A; R(CRU + 0x84) = 0x80008000;
    R(CRU + 0x38) = 0xFF0000; R(GRF + 0x48) = 0x30000; R(GRF) = 0xFFFF0000;
    R(GRF + 0xC4) = 0x10000; R(GRF + 0x50) = 0xC00080;
    R(GPIO0) |= 0x1000; R(GPIO0 + 4) |= 0x1000;
    R(TIMER1 + 0x10) = 0; R(TIMER1) = 0xFFFFFFFF; R(TIMER1 + 4) = 0; R(TIMER1 + 0x10) = 3;
}

int main(void)
{
    uint32_t n = START >= 3 ? 1 : START + 1;
    START = n;
    if (n > 1) OUT(n - 2) = 0x10000 | left();
    if (n < 3) {
        change();
        if (n == 1) R(0xE000ED0Cu) = 0x05FA0004;
        else R(CRU + 0xF4) = 0xFDB9;
    }
    for (;;) { }
}
