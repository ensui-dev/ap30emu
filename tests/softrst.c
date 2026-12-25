/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Test firmware for the blocks' software resets (CRU SOFTRST0-3, TRM ch3): RESULT ends as 1 if all went well, else as
 * 0x100 * line + case. */
#include <stdint.h>
#define R(a) (*(volatile uint32_t *)(a))
#define RESULT R(0x03080000u)
#define SOFTRST(n) R(0x401800C0u + 4u * (n))
#define SRC 0x03060000u
#define DST 0x03070000u

static void rst(unsigned id, unsigned on) { SOFTRST(id >> 4) = (1u << (16 + (id & 15))) | (on << (id & 15)); }
static void fail(unsigned line, unsigned i) { RESULT = line * 256u + i; for (;;) { } }

/* reset id, a plain register of the block, its reset value, a value it keeps */
static const struct { unsigned id; uint32_t reg, rst, val; } t[] = {
    { 0x03, 0x40020000u, 0x0F, 0x1F }, { 0x04, 0x40030000u, 0x0F, 0x1F },              /* I2S0 / 1 TXCR */
    { 0x05, 0x40070004u, 0, 0x55 }, { 0x08, 0x400B001Cu, 0, 0x5A },                    /* SPI0, UART1 SCR */
    { 0x10, 0x60000000u, 0, 0x03060000u },                                             /* DMAC1 SAR0 */
    { 0x14, 0x400E0000u, 0, 1234 }, { 0x15, 0x400E0020u, 0, 5678 },                    /* TIMER0 / 1 load */
    { 0x17, 0x400F0004u, 0, 99 }, { 0x18, 0x40100004u, 0, 98 },                        /* PWM0 / 1 period */
    { 0x1A, 0x40040004u, 0x00060006u, 0x00100010u }, { 0x1F, 0x40120004u, 0, 5 },      /* I2C0 CLKDIV, WDT TORR */
    { 0x29, 0x40170000u, 0, 3 }, { 0x02, 0x60080008u, 0, 1 }, { 0x00, 0x60080008u, 0, 1 }, /* GPIO1 DR, USB GAHBCFG */
};

int main(void)
{
    RESULT = 0;
    unsigned n = sizeof t / sizeof t[0];
    for (unsigned i = 0; i < n; i++) {
        R(t[i].reg) = t[i].val;
        if (R(t[i].reg) != t[i].val) fail(__LINE__, i);
        unsigned other = t[i].id == 0x14 ? 6 : t[i].id == 0x15 ? 5 : 0xFF;             /* the other timer channel */
        if (other != 0xFF) R(t[other].reg) = t[other].val;
        rst(t[i].id, 1);
        if (R(t[i].reg) != t[i].rst) fail(__LINE__, i);
        R(t[i].reg) = t[i].val;                                                        /* lost */
        if (R(t[i].reg) != t[i].rst) fail(__LINE__, i);
        if (other != 0xFF && R(t[other].reg) != t[other].val) fail(__LINE__, i);
        rst(t[i].id, 0);
        if (R(t[i].reg) != t[i].rst) fail(__LINE__, i);
        R(t[i].reg) = t[i].val;
        if (R(t[i].reg) != t[i].val) fail(__LINE__, i);
    }
    /* a DMA copy ends when the controller is reset, and nothing runs while it is held */
    for (unsigned hold = 0; hold < 2; hold++) {
        for (unsigned i = 0; i < 4000; i++) { R(SRC + 4 * i) = i + 1; R(DST + 4 * i) = 0; }
        for (unsigned pass = hold; pass < 2; pass++) {
            R(0x60000398u) = 1;
            R(0x60000000u) = SRC; R(0x60000008u) = DST;
            R(0x60000018u) = (2u << 1) | (2u << 4); R(0x6000001Cu) = 4000;
            R(0x60000040u) = 0xC00; R(0x60000044u) = 0;
            if (hold) rst(0x10, 1);
            R(0x600003A0u) = 0x101;
            if (pass) break;
            while (R(0x600003A0u) & 1) { }                                             /* first: the whole copy */
            if (R(DST + 4 * 3999) != 4000) fail(__LINE__, hold);
            for (unsigned i = 0; i < 4000; i++) R(DST + 4 * i) = 0;
        }
        if (!hold) { while (!R(DST)) { } rst(0x10, 1); }
        uint32_t at = 0;
        while (at < 4000 && R(DST + 4 * at)) at++;
        for (volatile unsigned w = 0; w < 20000; w++) { }
        uint32_t end = 0;
        while (end < 4000 && R(DST + 4 * end)) end++;
        if (R(0x600003A0u) & 1) fail(__LINE__, hold);
        if (hold ? end != 0 : (end < 1 || end >= 4000 || end != at)) fail(__LINE__, hold);
        rst(0x10, 0);
    }
    /* a channel on I2S1's transmit request (DMAC1 line 2) waits until DMACR.TDE is set; the block's reset clears TDE */
    R(0x40030010u) = 1u << 8;
    rst(0x04, 1);
    rst(0x04, 0);
    for (unsigned i = 0; i < 16; i++) R(SRC + 4 * i) = i + 1;
    R(0x60000398u) = 1;
    R(0x60000000u) = SRC; R(0x60000008u) = 0x40030024u; R(0x60000010u) = 0;
    R(0x60000018u) = (2u << 1) | (2u << 4) | (2u << 7) | (1u << 20); R(0x6000001Cu) = 16;
    R(0x60000040u) = 1u << 11; R(0x60000044u) = 2u << 11;
    R(0x600003A0u) = 0x101;
    for (volatile unsigned w = 0; w < 20000; w++) { }
    if (R(0x4003000Cu) || R(0x60000000u) != SRC || !(R(0x600003A0u) & 1)) fail(__LINE__, 0);
    R(0x40030010u) = 1u << 8;
    for (volatile unsigned w = 0; w < 20000; w++) { }
    if (R(0x4003000Cu) != 16 || (R(0x600003A0u) & 1)) fail(__LINE__, 0);
    RESULT = 1;
    for (;;) { }
}
