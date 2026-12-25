/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Test firmware for the clock gates (CRU CLKGATE0-9, TRM ch3): RESULT ends as 1 if all went well, else as the line. */
#include <stdint.h>
#define R(a) (*(volatile uint32_t *)(a))
#define RESULT R(0x03080000u)
#define SRC 0x03060000u
#define DST 0x03070000u
#define T0 0x400E0000u
#define NOW R(T0 + 0x28)                         /* timer 1, counts down at 24 MHz */
#define CHECK(x) do { if (!(x)) { RESULT = __LINE__; for (;;) { } } } while (0)

static void gate(unsigned id, unsigned off) { R(0x40180080u + 4 * (id >> 4)) = (1u << (16 + (id & 15))) | (off << (id & 15)); }
static void wait_us(unsigned us) { uint32_t t = NOW; while (t - NOW < us * 24) { } }

int main(void)
{
    RESULT = 0;
    R(T0 + 0x20) = 0xFFFFFFFFu; R(T0 + 0x24) = 0; R(T0 + 0x30) = 1;
    /* no bus clock: a store is lost, the block keeps what it had */
    R(0x400F0004u) = 99;                                                   /* PWM0 period */
    gate(0x90, 1); R(0x400F0004u) = 55; gate(0x90, 0);
    CHECK(R(0x400F0004u) == 99);
    R(0x400F0004u) = 55;
    CHECK(R(0x400F0004u) == 55);
    /* a timer stands still and goes on from there */
    R(T0) = 100000; R(T0 + 4) = 0; R(T0 + 0x10) = 3;
    wait_us(100);
    gate(0x0B, 1);
    uint32_t a = R(T0 + 8);
    wait_us(5000);                                                         /* longer than it had left */
    CHECK(R(T0 + 8) == a && !(R(T0 + 0x18) & 1) && a < 100000 - 2300 && a > 90000);
    gate(0x0B, 0);
    wait_us(100);
    uint32_t b = R(T0 + 8);
    CHECK(a - b > 2300 && a - b < 3500);
    wait_us(4200);
    CHECK((R(T0 + 0x18) & 1) && !R(T0 + 8));                               /* it ends */
    /* the watchdog likewise: 2^16 cycles of 24 MHz are 2.7 ms */
    R(0x40120004u) = 0; R(0x40120000u) = 1;
    gate(0x8F, 1);
    wait_us(10000);
    gate(0x8F, 0);
    R(0x4012000Cu) = 0x76;
    R(0x40120004u) = 15; R(0x4012000Cu) = 0x76;
    /* a DMA copy waits for its controller's clock */
    for (unsigned i = 0; i < 4000; i++) { R(SRC + 4 * i) = i + 1; R(DST + 4 * i) = 0; }
    R(0x60000398u) = 1;
    R(0x60000000u) = SRC; R(0x60000008u) = DST;
    R(0x60000018u) = (2u << 1) | (2u << 4); R(0x6000001Cu) = 4000;
    R(0x60000040u) = 0xC00; R(0x60000044u) = 0;
    R(0x600003A0u) = 0x101;
    while (!R(DST)) { }
    gate(0x7D, 1);
    wait_us(20);
    unsigned n = 0, m = 0;
    while (n < 4000 && R(DST + 4 * n)) n++;
    wait_us(1000);
    while (m < 4000 && R(DST + 4 * m)) m++;
    CHECK(n && n == m && n < 4000);
    gate(0x7D, 0);
    wait_us(1000);
    CHECK(R(DST + 4 * 3999) == 4000 && !(R(0x600003A0u) & 1));
    /* the ADC converts only with its clock */
    gate(0x0A, 1); R(0x400D0008u) = 0x39; wait_us(100);
    CHECK(!(R(0x400D0008u) & 0x40));
    gate(0x0A, 0); R(0x400D0008u) = 0x39; wait_us(100);
    CHECK(R(0x400D0008u) & 0x40);
    RESULT = 1;
    for (;;) { }
}
