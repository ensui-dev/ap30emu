/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Test firmware for what MUNIX T39 found on an AP30: stores lost right after the APB divider changed, and the blocks, core B and its
 * memory over a SYSRESETREQ and over the clock unit's global reset. */
#include <stdint.h>
#define R(a) (*(volatile uint32_t *)(a))
#define START  R(0x03090000u)
#define OUT(n) R(0x03080000u + 4 * (n))
#define CRU    0x40180000u
#define GRF_SPARE  R(0x50010060u)                /* GRF_PVTM_CON0: a divider nobody uses */
#define I2C_DIV    R(0x40040004u)
#define UART0_SCR  R(0x4008001Cu)
#define TIMER0 R(0x400E0000u)
#define COUNT  R(0x01000040u)                    /* core B counts here */

static void wait(void) { __asm volatile("dsb"); for (volatile int i = 0; i < 2000; i++) { } }

/* the divider from 8 to 2; `slow`: the clock goes from the PLL to the crystal just before. Returns what was lost, a bit each */
static uint32_t lost(int slow, int dsb, int pause)
{
    uint32_t v = 0;
    R(CRU + 0x10) = 0x10000; wait();
    R(CRU + 0x18) = 0x03000300; wait();
    if (slow) { R(CRU + 0x10) = 0x10001; wait(); }
    I2C_DIV = 0x60006; GRF_SPARE = 0x7F00000; wait();
    if (slow) R(CRU + 0x10) = 0x10000;
    R(CRU + 0x18) = 0x03000100;
    if (dsb) __asm volatile("dsb");
    if (pause) wait();
    GRF_SPARE = 0x100010; GRF_SPARE = 0x200020;
    wait();
    v |= (~GRF_SPARE >> 4) & 3;
    R(CRU + 0x18) = 0x03000300; wait();
    if (slow) { R(CRU + 0x10) = 0x10001; wait(); R(CRU + 0x10) = 0x10000; }
    R(CRU + 0x18) = 0x03000100;
    if (dsb) __asm volatile("dsb");
    if (pause) wait();
    I2C_DIV = 0x110022;
    wait();
    v |= (uint32_t)(I2C_DIV != 0x110022) << 2;
    R(CRU + 0x10) = 0x10001; wait();
    return v;
}
static uint32_t left(void)
{
    uint32_t a = COUNT, v = (I2C_DIV == 0x330044) | (UART0_SCR == 0x5A) << 1;
    wait();
    return v | (COUNT != a) << 2 | ((R(CRU + 0xCC) & 4) != 0) << 3;
}
static void change(void)
{
    static const uint16_t count[] = { 0x2100, 0x2040, 0x3101, 0x6001, 0xE7FC };   /* r1 = 0; r0 = 0x40; r1++; [r0] = r1; again */
    R(CRU + 0xCC) = 0x40004;
    R(0x01000000u) = 0x1000; R(0x01000004u) = 0x101;
    for (unsigned i = 0; i < 5; i++) *(volatile uint16_t *)(0x01000100u + 2 * i) = count[i];
    COUNT = 0;
    I2C_DIV = 0x330044; UART0_SCR = 0x5A;
    R(CRU + 0xCC) = 0x40000;
    wait();
}

int main(void)
{
    uint32_t n = START >= 3 ? 1 : START + 1;
    START = n;
    if (n == 1) OUT(2) = 0x10000 | lost(1, 0, 0) | lost(1, 1, 0) << 4 | lost(0, 0, 0) << 8 | lost(1, 0, 1) << 12;
    else OUT(n - 2) = 0x10000 | left();
    if (n < 3) {
        change();
        if (n == 1) R(0xE000ED0Cu) = 0x05FA0004;
        else R(CRU + 0xF4) = 0xFDB9;
    }
    for (;;) { }
}
