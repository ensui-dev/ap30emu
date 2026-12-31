/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Test firmware for the figures of --report: I2S1 at 46875 Hz, fed by core A with two gaps in the sound, 3 and 5 ms, and
 * a longer one after silence. */
#include <stdint.h>
#define R(a) (*(volatile uint32_t *)(a))
#define T1 0x400E0020u                           /* timer 1, counts down at 24 MHz */
#define I2S1 0x40030000u

static void wait_us(uint32_t us) { uint32_t t = R(T1 + 8); while (t - R(T1 + 8) < us * 24u) { } }
static void feed(uint32_t v) { for (unsigned i = 0; i < 16; i++) R(I2S1 + 0x24) = v; }

int main(void)
{
    R(T1) = 0xFFFFFFFFu; R(T1 + 4) = 0; R(T1 + 0x10) = 1;
    R(0x40180020u) = 0xFFFF0200u;                /* I2S1 from the 12 MHz source, undivided */
    R(I2S1 + 0x00) = 31;                         /* 32-bit samples */
    R(I2S1 + 0x08) = (3u << 16) | 63;            /* MCLK / 4, 64 bits a frame */
    feed(0x10000000);
    R(I2S1 + 0x1C) = 1;
    wait_us(3000 + 171);                         /* 8 frames last 171 us */
    feed(0x10000000);
    wait_us(5000 + 171);
    feed(0);
    wait_us(9000);
    R(I2S1 + 0x1C) = 0;
    for (;;) { }
}
