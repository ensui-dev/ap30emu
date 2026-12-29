/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Test firmware for stores to the boot ROM, the accesses of MUNIX T31 (core A, REMAP 0). RESULT: 0x100 + the number of
 * faults the ROM stores raised, or the line that went wrong. */
#include <stdint.h>
#define R(a) (*(volatile uint32_t *)(a))
#define RESULT R(0x03080000u)
#define FAULTS R(0x03080010u)
#define CFSR   R(0x03080014u)
#define BFAR   R(0x03080018u)
#define VECTORS 0x03080200u
#define CHECK(x) do { if (!(x)) { RESULT = __LINE__; for (;;) { } } } while (0)

/* count it, keep what the core says, go on after the instruction (4 bytes each here) */
__attribute__((naked)) static void hardfault(void)
{
    __asm__ volatile(
        "ldr r0, [sp, #24]\n adds r0, #4\n str r0, [sp, #24]\n"
        "ldr r0, =0x03080010\n ldr r1, [r0]\n adds r1, #1\n str r1, [r0]\n"
        "ldr r1, =0xE000ED28\n ldr r2, [r1]\n str r2, [r0, #4]\n str r2, [r1]\n"
        "ldr r2, [r1, #16]\n str r2, [r0, #8]\n bx lr\n .ltorg\n");
}

static void st4(uint32_t a, uint32_t v) { __asm__ volatile("str.w %1, [%0]\n dsb" : : "r"(a), "r"(v) : "memory"); }
static void st2(uint32_t a, uint32_t v) { __asm__ volatile("strh.w %1, [%0]\n dsb" : : "r"(a), "r"(v) : "memory"); }
static void st1(uint32_t a, uint32_t v) { __asm__ volatile("strb.w %1, [%0]\n dsb" : : "r"(a), "r"(v) : "memory"); }
static uint32_t ld4(uint32_t a) { uint32_t v = 0; __asm__ volatile("ldr.w %0, [%1]\n dsb" : "+r"(v) : "r"(a) : "memory"); return v; }

static uint32_t sum(void)
{
    uint32_t s = 0;
    for (uint32_t a = 0; a < 0x4000; a += 4) s = (s << 1 | s >> 31) ^ ld4(a);
    return s;
}

int main(void)
{
    RESULT = 0;
    FAULTS = 0;
    for (unsigned i = 0; i < 64; i++) R(VECTORS + 4 * i) = (uint32_t)hardfault | 1;
    R(0xE000ED08u) = VECTORS;
    R(0xE000E008u) = 2;                          /* no write buffer, as in T31: a fault belongs to its store */
    uint32_t before = sum();
    CHECK(!FAULTS);
    static const uint32_t at[3] = { 0x0, 0x8C, 0x3FFC };
    for (unsigned n = 0; n < 20; n++)            /* often enough to be compiled */
        for (unsigned i = 0; i < 3; i++) { st4(at[i], 0xA5A5A5A5u); st2(at[i], 0x5A5A); st1(at[i], 0xC3); }
    uint32_t rom = FAULTS;
    CHECK(sum() == before && FAULTS == rom);
    static const uint32_t bad[3] = { 0x4000, 0xFFFC, 0x02000000 };
    for (unsigned i = 0; i < 3; i++) {           /* past the ROM and unmapped: faults on the device too */
        FAULTS = 0;
        (void)ld4(bad[i]);
        CHECK(FAULTS == 1 && CFSR == 0x8200 && BFAR == bad[i]);
    }
    FAULTS = 0;
    st4(0x02000000, 1);
    CHECK(FAULTS == 1);
    RESULT = 0x100 + rom;
    for (;;) { }
}
