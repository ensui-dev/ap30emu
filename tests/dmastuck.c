/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Test firmware for the `dmac1 N stuck` script lines: channel 3 copies one word over and over (an item list that points
 * to itself). RESULT ends as 1 if all went well, else as the line. The script's times: see the test. */
#include <stdint.h>
#define R(a) (*(volatile uint32_t *)(a))
#define RESULT R(0x03080000u)
#define T1 0x400E0020u                           /* timer 1, counts down at 24 MHz */
#define CH 0x60000108u                           /* DMAC1 channel 3 */
#define CHEN R(0x600003A0u)
#define SRC 0x03060000u
#define DST 0x03070000u
#define LLI 0x03078000u
#define SUSP 0x100u
#define EMPTY 0x200u
#define CHECK(x) do { if (!(x)) { RESULT = __LINE__; for (;;) { } } } while (0)

static void until_ms(uint32_t ms) { while (0xFFFFFFFFu - R(T1 + 8) < ms * 24000u) { } }

static void start(void)
{
    R(0x60000398u) = 1;
    R(LLI) = SRC; R(LLI + 4) = DST; R(LLI + 8) = LLI; R(LLI + 12) = (2u << 1) | (2u << 4) | (3u << 27); R(LLI + 16) = 1;
    R(CH + 0x10) = LLI; R(CH + 0x18) = 3u << 27; R(CH + 0x1C) = 0;
    R(CH + 0x40) = 0xC00; R(CH + 0x44) = 0;
    CHEN = 0x808;
}

static int moving(void)
{
    uint32_t v = R(SRC) + 1, t = R(T1 + 8);
    R(SRC) = v;
    while (t - R(T1 + 8) < 24 * 50) { }
    return R(DST) == v;
}

int main(void)
{
    RESULT = 0;
    R(T1) = 0xFFFFFFFFu; R(T1 + 4) = 0; R(T1 + 0x10) = 1;
    R(SRC) = 0;
    /* no fault: suspend and disable work */
    start();
    CHECK(moving());
    R(CH + 0x40) = 0xC00 | SUSP;
    CHECK(R(CH + 0x40) & EMPTY);
    CHECK(!moving());
    CHEN = 0x800;
    CHECK(!(CHEN & 8));
    start();
    until_ms(6);                                 /* 5 ms: ignores suspend for 5 ms */
    R(CH + 0x40) = 0xC00 | SUSP;
    CHECK((R(CH + 0x40) & (SUSP | EMPTY)) == SUSP);
    CHECK(moving());
    until_ms(11);
    CHECK(R(CH + 0x40) & EMPTY);
    CHECK(!moving());
    R(CH + 0x40) = 0xC00;
    until_ms(16);                                /* 15 ms: ignores disable for 5 ms */
    CHEN = 0x800;
    CHECK(CHEN & 8);
    CHECK(moving());
    R(CH + 0x40) = 0xC00 | SUSP;                 /* it can still be suspended */
    CHECK(!moving());
    R(CH + 0x40) = 0xC00;
    until_ms(21);
    CHECK(!(CHEN & 8));                          /* now the disable has come through */
    CHECK(!moving());
    start();
    until_ms(26);                                /* 25 ms: both, for good */
    R(CH + 0x40) = 0xC00 | SUSP;
    CHEN = 0x800;
    CHECK((CHEN & 8) && !(R(CH + 0x40) & EMPTY) && moving());
    until_ms(40);
    CHECK((CHEN & 8) && moving());
    R(0x401800C4u) = 0x00010001u;                /* SOFTRST1 bit 0: only a reset of the controller helps */
    R(0x401800C4u) = 0x00010000u;
    CHECK(!(CHEN & 8) && !moving());
    start();
    CHECK(moving());
    CHEN = 0x800;
    CHECK(!(CHEN & 8) && !moving());
    RESULT = 1;
    for (;;) { }
}
