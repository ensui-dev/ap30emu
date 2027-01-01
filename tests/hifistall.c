/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Test firmware for the script line `hifiacc stall`: four runs of 8 samples through the FLAC filter of order 0, which copies
 * them. Prints which runs never ended, bit 0 = the first; RESULT = 0x80000000 if the others were right. */
#include <stdint.h>
#define R(a) (*(volatile uint32_t *)(a))
#define RESULT R(0x03080000u)
#define HIFI 0x01060000u
#define UART0 0x400A0000u

static void put(const char *s) { while (*s) R(UART0) = (uint8_t)*s++; }

int main(void)
{
    uint32_t stalled = 0;
    for (uint32_t k = 0; k < 4; k++) {
        R(HIFI + 0x04) = 0x8000;
        R(HIFI + 0x2C) = 0;
        R(HIFI + 0x0C) = 5u << 29 | 8u << 15 | 3;
        for (uint32_t i = 0; i < 8; i++) R(HIFI + 0x40) = k * 100 + i;
        if (!(R(HIFI + 0x08) & 0x8000)) stalled |= 1u << k;
        else for (uint32_t i = 0; i < 8; i++) if (R(HIFI + 0xA0) != k * 100 + i) { RESULT = 1; for (;;) { } }
        R(HIFI + 0x0C) = 0;
    }
    put("stalled 0x");
    for (int s = 28; s >= 0; s -= 4) R(UART0) = (uint8_t)"0123456789abcdef"[(stalled >> s) & 15];
    put("\n");
    RESULT = 0x80000000u;
    for (;;) { }
}
