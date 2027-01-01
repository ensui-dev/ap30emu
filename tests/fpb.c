/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Test firmware for the breakpoint unit (FPB) and the ROM table of debug units. RESULT: 0x100, or the line that went wrong. */
#include <stdint.h>
#define R(a) (*(volatile uint32_t *)(a))
#define RESULT R(0x03080000u)
#define HITS   R(0x03080010u)                    /* DebugMonitor exceptions, the last one's return address */
#define PC     R(0x03080014u)
#define VECTORS 0x03080200u
#define DFSR   R(0xE000ED30u)
#define DEMCR  R(0xE000EDFCu)
#define FP_CTRL    R(0xE0002000u)
#define FP_REMAP   R(0xE0002004u)
#define FP_COMP(n) R(0xE0002008u + 4 * (n))
#define ROM(n)     R(0xE00FF000u + 4 * (n))
#define CHECK(x) do { if (!(x)) { RESULT = __LINE__; for (;;) { } } } while (0)

/* counts and switches the unit off, or the breakpoint would come again at once */
__attribute__((naked)) static void monitor(void)
{
    __asm__ volatile("ldr r0, =0x03080010\n ldr r1, [r0]\n adds r1, #1\n str r1, [r0]\n ldr r1, [sp, #24]\n str r1, [r0, #4]\n"
                     "ldr r0, =0xE0002000\n movs r1, #2\n str r1, [r0]\n dsb\n isb\n bx lr\n .ltorg\n");
}
__attribute__((naked)) static void fault(void) { __asm__ volatile("ldr r0, =0x03080000\n ldr r1, =0xBAD\n str r1, [r0]\n b .\n .ltorg\n"); }

/* x * 8 + 7 in four instructions of two bytes, from a multiple of 4 */
__attribute__((naked, noinline, aligned(4))) static uint32_t code(uint32_t x __attribute__((unused)))
{
    __asm__ volatile("adds r0, r0, r0\n adds r0, #1\n lsls r0, r0, #2\n adds r0, #3\n bx lr\n");
}
static void on(void) { FP_CTRL = 3; __asm__ volatile("dsb\n isb"); }

int main(void)
{
    uint32_t at = (uint32_t)code & ~1u;
    RESULT = HITS = 0;
    for (unsigned i = 0; i < 64; i++) R(VECTORS + 4 * i) = (uint32_t)fault | 1;
    R(VECTORS + 4 * 12) = (uint32_t)monitor | 1;
    R(0xE000ED08u) = VECTORS;
    __asm__ volatile("cpsie i");

    CHECK(ROM(0) == 0xFFF0F003 && (ROM(1) | 1) == 0xFFF02003 && ROM(2) == 0xFFF03003);
    CHECK(ROM(3) == 0xFFF01002 && ROM(4) == 0xFFF41002 && ROM(5) == 0xFFF42002 && !ROM(6));
    CHECK(FP_CTRL == 0x260);
    FP_CTRL = 1; CHECK(FP_CTRL == 0x260);        /* no key */
    FP_CTRL = 3; CHECK(FP_CTRL == 0x261);
    FP_CTRL = 2; CHECK(FP_CTRL == 0x260);
    FP_REMAP = 0xFFFFFFFF; CHECK(FP_REMAP == 0x3FFFFFE0);
    for (unsigned n = 0; n < 8; n++) {
        FP_COMP(n) = 0xFFFFFFFF;
        CHECK(FP_COMP(n) == (n < 6 ? 0xDFFFFFFD : 0x1FFFFFFD));
        FP_COMP(n) = 0;
    }
    CHECK(R(0xE0002FE0u) == 3 && R(0xE0002FF0u) == 0x0D);

    for (unsigned k = 0; k < 40; k++) CHECK(code(k) == k * 8 + 7);     /* may be compiled by now */
    FP_COMP(0) = at | 1u << 30 | 1; on();
    CHECK(code(5) == 47 && !HITS && !DFSR);      /* no monitor: passed over */
    DEMCR = 1u << 16;
    for (unsigned k = 0; k < 20; k++) {
        HITS = 0;
        FP_COMP(0) = at | 1u << 30 | 1; on();
        CHECK(code(k) == k * 8 + 7 && HITS == 1 && PC == at && DFSR == 2); DFSR = 2;
        FP_COMP(0) = at | 2u << 30 | 1; on();    /* the upper half */
        CHECK(code(k) == k * 8 + 7 && HITS == 2 && PC == at + 2);
        FP_COMP(0) = 0; FP_COMP(5) = (at + 4) | 3u << 30 | 1; on();    /* the last one; the first half comes first */
        CHECK(code(k) == k * 8 + 7 && HITS == 3 && PC == at + 4);
        FP_COMP(5) = (at + 4) | 3u << 30; on();  /* off by its own bit */
        CHECK(code(k) == k * 8 + 7 && HITS == 3);
        FP_COMP(5) = at | 1u << 30 | 1; FP_CTRL = 2;
        CHECK(code(k) == k * 8 + 7 && HITS == 3);
        FP_COMP(5) = 0; DFSR = 2;
    }
    FP_COMP(6) = at | 1; on();                   /* a remap: a warning, no effect */
    CHECK(code(1) == 15 && HITS == 3);
    RESULT = 0x100;
    for (;;) { }
}
