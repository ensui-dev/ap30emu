/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Test firmware for the time of DMAC1 memory copies: RESULT ends as 1 if all went well, else as the line. */
#include <stdint.h>
#define R(a) (*(volatile uint32_t *)(a))
#define RESULT R(0x03080000u)
#define SRAM1 0x03060000u
#define SRAM1B 0x03070000u
#define SRAM0 0x03010000u
#define T1 0x400E0020u                           /* timer 1, counts down at 24 MHz */
#define WORDS 4000u
#define CHECK(x) do { if (!(x)) { RESULT = __LINE__; for (;;) { } } } while (0)

/* ticks of a copy of WORDS words, read on AHB master sms and written on dms */
static uint32_t copy(uint32_t src, uint32_t dst, unsigned sms, unsigned dms)
{
    for (unsigned i = 0; i < WORDS; i++) { R(src + 4 * i) = i + 1; R(dst + 4 * i) = 0; }
    R(0x60000000u) = src; R(0x60000008u) = dst;
    R(0x60000018u) = (2u << 1) | (2u << 4) | (dms << 23) | (sms << 25); R(0x6000001Cu) = WORDS;
    R(0x60000040u) = 0xC00; R(0x60000044u) = 0;
    uint32_t t = R(T1 + 8);
    R(0x600003A0u) = 0x101;
    while (R(0x600003A0u) & 1) { }
    t -= R(T1 + 8);
    for (unsigned i = 0; i < WORDS; i++) CHECK(R(dst + 4 * i) == i + 1);
    return t;
}

/* a is 3/2 of b, within 2 % */
static int three_to_two(uint32_t a, uint32_t b) { return 200 * a > 294 * b && 200 * a < 306 * b; }

int main(void)
{
    RESULT = 0;
    R(T1) = 0xFFFFFFFFu; R(T1 + 4) = 0; R(T1 + 0x10) = 1;
    R(0x60000398u) = 1;
    /* between two RAMs a read overlaps the write before it, if each has its own master */
    uint32_t two = copy(SRAM0, SRAM1, 0, 1), one = copy(SRAM0, SRAM1, 0, 0);
    CHECK(three_to_two(one, two));
    CHECK(three_to_two(copy(SRAM1, SRAM0, 1, 1), copy(SRAM1, SRAM0, 1, 0)));
    /* within one RAM it cannot, with either */
    CHECK(three_to_two(copy(SRAM1, SRAM1B, 0, 1), two));
    CHECK(three_to_two(copy(SRAM1, SRAM1B, 0, 0), two));
    RESULT = 1;
    for (;;) { }
}
