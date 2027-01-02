/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Test firmware for what MUNIX T45 found on an AP30: the store lost when the APB divider goes to 1, and the cycles of core B's stores to
 * the RAM its code runs from and of its reads from a timer. */
#include <stdint.h>
#define R(a) (*(volatile uint32_t *)(a))
#define OUT(n) R(0x03080000u + 4 * (n))
#define CRU    0x40180000u
#define GRF_SPARE  R(0x50010060u)                /* GRF_PVTM_CON0: a divider nobody uses */
#define I2C_DIV    R(0x40040004u)
#define B(n)   R(0x01001000u + 4 * (n))

static void wait(void) { __asm volatile("dsb"); for (volatile int i = 0; i < 2000; i++) { } }

/* bit 0: a store to the GRF was lost, bit 1: one to I2C0. from: the divider before (log2); slow: the clock goes to the crystal just before */
static uint32_t lost(uint32_t from, int slow, int dsb)
{
    uint32_t v = 0;
    for (int i2c = 0; i2c < 2; i2c++) {
        R(CRU + 0x10) = 0x10000; wait();
        R(CRU + 0x18) = 0x03000000 | from << 8; wait();
        if (slow) { R(CRU + 0x10) = 0x10001; wait(); }
        I2C_DIV = 0x60006; GRF_SPARE = 0x7F00000; wait();
        if (slow) R(CRU + 0x10) = 0x10000;
        R(CRU + 0x18) = 0x03000000;
        if (dsb) __asm volatile("dsb");
        if (i2c) I2C_DIV = 0x110022; else GRF_SPARE = 0x100010;
        wait();
        v |= i2c ? (uint32_t)(I2C_DIV != 0x110022) << 1 : !(GRF_SPARE & 0x10);
    }
    return v;
}

/* core B: [0] which loop, [1] rounds, [2] cycles, [3] done */
__asm(".pushsection .rodata.b, \"a\"\n .balign 4\n .syntax unified\n .thumb\n"
      "b_start: .word 0x01001800, 0x01000041\n .space 56\n"
      " ldr r0, 20f\n ldr r1, 21f\n ldr r7, 22f\n ldr r2, [r1, #4]\n ldr r4, [r1]\n"
      " mvn r3, #0xFF000000\n str r3, [r7, #4]\n movs r3, #5\n str r3, [r7]\n dsb\n ldr r5, [r7, #8]\n"
      " cmp r4, #1\n beq 1f\n cmp r4, #2\n beq 2f\n .balign 4\n"
      "10: subs r2, r2, #1\n bne 10b\n b 9f\n .balign 4\n"
      "1: str r3, [r1, #20]\n subs r2, r2, #1\n bne 1b\n b 9f\n .balign 4\n"
      "2: ldr r3, [r0]\n subs r2, r2, #1\n bne 2b\n"
      "9: ldr r6, [r7, #8]\n subs r5, r5, r6\n str r5, [r1, #8]\n movs r3, #1\n str r3, [r1, #12]\n dsb\n8: b 8b\n .balign 4\n"
      "20: .word 0x400E0028\n21: .word 0x01001000\n22: .word 0xE000E010\nb_end:\n .popsection\n");
extern const uint32_t b_start[], b_end[];

static uint32_t loop(uint32_t which)             /* cycles a round */
{
    R(CRU + 0xCC) = 0x40004;
    for (unsigned i = 0; &b_start[i] < b_end; i++) R(0x01000000u + 4 * i) = b_start[i];
    B(0) = which; B(1) = 2000; B(3) = 0;
    R(CRU + 0xCC) = 0x40000;
    while (!B(3)) wait();
    return (B(2) + 1000) / 2000;
}

int main(void)
{
    /* 8 to 1: alone, + DSB, with the clock's source, + DSB; 2 to 1 the same, a bit each */
    OUT(0) = 0x10000 | lost(3, 0, 0) | lost(3, 0, 1) << 2 | lost(3, 1, 0) << 4 | lost(3, 1, 1) << 6 |
             lost(1, 0, 0) << 8 | lost(1, 1, 0) << 10;
    R(CRU + 0x10) = 0x10000;                     /* both cores at 24 MHz, the APB at 12 */
    R(CRU + 0x14) = 0xF0070000;
    R(CRU + 0x18) = 0x03000100;
    wait();
    OUT(1) = 0x1000000 | loop(0) | loop(1) << 8 | loop(2) << 16;
    for (;;) { }
}
