/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Test firmware for what MUNIX T43 found on an AP30: what the phases of an I2C transfer take, that a receive in mode 2 sends no address, and
 * that a timer started with 0 never ends. APB 12 MHz, so that I2C0 runs at 375 kHz; times in ticks of the 24 MHz timer. */
#include <stdint.h>
#define R(a) (*(volatile uint32_t *)(a))
#define OUT(n) R(0x03080000u + 4 * (n))
#define CRU  0x40180000u
#define I2C0 0x40040000u
#define T0   0x400E0000u
#define NOW  R(0x400E0028u)                      /* timer 1 counts down */

static void wait(void) { __asm volatile("dsb"); for (volatile int i = 0; i < 4000; i++) { } }

/* from the store that starts a phase until one of `bits` is there */
static uint32_t phase(uint32_t reg, uint32_t v, uint32_t bits)
{
    R(I2C0 + 0x1C) = 0x7F;
    uint32_t t = NOW;
    R(I2C0 + reg) = v;
    while (!(R(I2C0 + 0x1C) & bits)) { }
    return t - NOW;
}

int main(void)
{
    R(CRU + 0x10) = 0x10000; R(CRU + 0x14) = 0x70000; R(CRU + 0x18) = 0x03000100;
    wait();
    R(0x400E0030u) = 0; R(0x400E0020u) = 0xFFFFFFFFu; R(0x400E0030u) = 1;
    R(I2C0 + 0x04) = 0x00010001;
    R(I2C0) = 1 | 2u << 1;                       /* on, mode 2: receive only */
    OUT(0) = phase(0x00, 1 | 2u << 1 | 8, 16);
    R(I2C0) = 1 | 2u << 1;
    R(I2C0 + 0x08) = 0x10000A1;                  /* an address that mode 2 must not send: nobody is there, so it would end with a NAK */
    uint32_t one = phase(0x14, 1, 8 | 64), end = R(I2C0 + 0x1C), got = R(I2C0 + 0x200) & 0xFF;
    OUT(1) = one;
    OUT(2) = phase(0x14, 6, 8 | 64);
    OUT(3) = phase(0x00, 1 | 2u << 1 | 16, 32);
    /* timer 0: with 0, then with 2400 */
    uint32_t v = got | (end & 64) << 2;
    for (int i = 0; i < 2; i++) {
        R(T0 + 0x10) = 0; R(T0 + 0x18) = 1;
        R(T0) = i ? 2400 : 0; R(T0 + 0x10) = 1;
        for (uint32_t t = NOW; t - NOW < 24 * 300;) { }
        v |= (R(T0 + 0x18) & 1) << (12 + i);
    }
    OUT(4) = 0x10000 | v;
    for (;;) { }
}
