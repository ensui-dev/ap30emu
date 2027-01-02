/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Audio chain unit test, registers driven directly (no CPU program): ACODEC PLL
 * for the 44.1 kHz family -> CRU_CLKSEL3 -> I2S1 (64 fs), the CS43198 set up over
 * I2C1 (power, OUT_FS, volume, rate code), samples pushed into I2S1, frames and
 * levels checked at the audio sink; the RTC read over I2C0.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../src/soc/soc.h"
#include "../src/board/board.h"
#include "../src/board/cs43198.h"

static emu_t *e;
static soc_t *s;

#define CHECK(cond, name) do { if (!(cond)) { printf("FAIL %s (line %d)\n", name, __LINE__); exit(1); } \
                               printf("ok %s\n", name); } while (0)

static bool warned(const char *key)
{
    for (unsigned i = 0; i < e->nhwwarn; i++) if (!strcmp(e->hwwarn[i].key, key)) return true;
    return false;
}
static void wr(uint32_t a, uint32_t v) { cpu_write32(&e->core[0], a, v); }
static uint32_t rd(uint32_t a) { uint32_t v = 0; cpu_read32(&e->core[0], a, &v); return v; }
static void run_us(unsigned us) { emu_run(e, e->now + us * PS_PER_US); }

enum { I2C0 = 0x40040000u, I2C1 = 0x40050000u, I2S1 = 0x40030000u, ACODEC = 0x40090000u, GPIO2 = 0x50030000u,
       GPIO0 = 0x40160000u, GPIO1 = 0x40170000u };

static void i2c_wait(uint32_t base, uint32_t bit)
{
    for (int i = 0; i < 1000 && !(rd(base + 0x1C) & bit); i++) run_us(10);
    wr(base + 0x1C, bit);
}

static void i2c_tx(uint32_t base, const uint8_t *b, unsigned n, bool start, bool stop)
{
    wr(base + 0x00, 1);                          /* enabled, transmit mode */
    if (start) { wr(base + 0x00, 1 | 8); i2c_wait(base, 16); }
    for (unsigned i = 0; i < 8; i++) {
        uint32_t w = 0;
        for (unsigned k = 0; k < 4; k++) if (4 * i + k < n) w |= (uint32_t)b[4 * i + k] << (8 * k);
        wr(base + 0x100 + 4 * i, w);
    }
    wr(base + 0x10, n);
    i2c_wait(base, 4);
    if (stop) { wr(base + 0x00, 1 | 16); i2c_wait(base, 32); }
}

static void dac_write(uint32_t reg, uint8_t v)
{
    uint8_t b[6] = { 0x66, (uint8_t)(reg >> 16), (uint8_t)(reg >> 8), (uint8_t)reg, 0x01, v };
    i2c_tx(I2C1, b, 6, true, true);
}

static struct { double fs; float l, r; unsigned n, audible; } got;
static void sink(void *ctx, double fs, float l, float r)
{
    (void)ctx;
    got.fs = fs;
    got.n++;
    if (l != 0 || r != 0) { got.audible++; got.l = l; got.r = r; }
}

static struct { double fs; int32_t l, r; unsigned n; } sent;
static void i2s_sink(void *ctx, double fs, int32_t l, int32_t r)
{
    (void)ctx;
    sent.fs = fs;
    sent.n++;
    if (l || r) { sent.l = l; sent.r = r; }
}

/* INT_STATUS1 (0x0F0000) read over I2C1 (read clears) */
static unsigned int_status1(uint8_t rp[5])
{
    i2c_tx(I2C1, rp, 5, true, false);
    wr(I2C1 + 0x08, (1u << 24) | 0x66);
    wr(I2C1 + 0x00, 1 | (1 << 1) | 8);           /* mode 1 with a repeated START: sends MRXADDR (mode 2 does not, MUNIX T43) */
    i2c_wait(I2C1, 16);
    wr(I2C1 + 0x14, 1);
    i2c_wait(I2C1, 8);
    unsigned v = rd(I2C1 + 0x200) & 0xFF;
    wr(I2C1 + 0x00, 1 | 16);
    i2c_wait(I2C1, 32);
    return v;
}

/* how long the phase started by the last store takes until its IPD bit, in us */
static double phase_us(uint32_t base, uint32_t bit)
{
    emu_time_t t0 = e->now;
    while (!(rd(base + 0x1C) & bit) && e->now < t0 + PS_PER_S / 100) emu_run(e, e->now + PS_PER_US / 10);
    wr(base + 0x1C, bit);
    return (double)(e->now - t0) / (double)PS_PER_US;
}

/* the phases at 375 kHz against an AP30's (MUNIX T43's log): START and STOP 4.13 us, 5 bytes 131.08, a read of 2 bytes' time 55.00. They
 * include what T43 itself takes to start a phase and see its end: in ap30emu it reads 4.33 for a START of 2.6 */
#define T43_OWN 1.7
static void i2c_times(void)
{
    const uint32_t was = rd(I2C1 + 0x04), half = s->cru.pclk_hz / 6000000u - 1;   /* SCL = pclk / (16 * (half + 1)) */
    CHECK(s->cru.pclk_hz % 6000000u == 0, "I2C: the APB clock allows 375 kHz");
    wr(I2C1 + 0x04, half << 16 | half);
    wr(I2C1 + 0x00, 1);
    wr(I2C1 + 0x00, 1 | 8);
    double t = phase_us(I2C1, 16);
    CHECK(fabs(t - (4.13 - T43_OWN)) < 0.6, "I2C: a START takes an AP30's time");
    wr(I2C1 + 0x100, 0x0B000166);                /* the DAC with W, register 01000B, one byte */
    wr(I2C1 + 0x104, 0x00000001);
    wr(I2C1 + 0x10, 5);
    t = phase_us(I2C1, 4);
    CHECK(fabs(t - (131.08 - T43_OWN)) < 0.6, "I2C: 5 bytes take an AP30's time");
    wr(I2C1 + 0x00, 1 | 16);
    t = phase_us(I2C1, 32);
    CHECK(fabs(t - (4.13 - T43_OWN)) < 0.6, "I2C: a STOP takes an AP30's time");
    wr(I2C1 + 0x00, 1 | (1 << 1) | 8);           /* mode 1, no register byte valid */
    (void)phase_us(I2C1, 16);
    wr(I2C1 + 0x08, (1u << 24) | 0x66);
    wr(I2C1 + 0x0C, 0);
    wr(I2C1 + 0x14, 1);
    t = phase_us(I2C1, 8);
    CHECK(fabs(t - (55.0 - T43_OWN)) < 0.6, "I2C: a read without a register address takes 2 bytes' time");
    CHECK((rd(I2C1 + 0x200) & 0xFF) == 1, "I2C: and gives the register's value");
    wr(I2C1 + 0x00, 1 | 16);
    (void)phase_us(I2C1, 32);
    wr(I2C1 + 0x00, 1);
    wr(I2C1 + 0x04, was);
}

int main(void)
{
    e = emu_new();
    e->log_level = LOG_ERR;
    s = soc_new(e);
    board_set_rtc(s->board, 1795610096);         /* 2026-11-25 12:34:56 */
    soc_reset(s, true);
    e->stop = false;
    e->exit_code = 0;
    board_set_audio_sink(s->board, sink, 0);
    board_set_i2s_sink(s->board, i2s_sink, 0);

    /* RTC: pointer 0x02, then read 7 bytes */
    uint8_t p[2] = { 0xA2, 0x02 }, a[1] = { 0xA3 };
    i2c_tx(I2C0, p, 2, true, false);
    i2c_tx(I2C0, a, 1, true, false);
    wr(I2C0 + 0x00, 1 | (2 << 1));               /* receive mode */
    wr(I2C0 + 0x14, 7);
    i2c_wait(I2C0, 8);
    uint32_t w0 = rd(I2C0 + 0x200), w1 = rd(I2C0 + 0x204);
    wr(I2C0 + 0x00, 1 | 16);
    i2c_wait(I2C0, 32);
    CHECK((w0 & 0x7F) == 0x56 && ((w0 >> 8) & 0x7F) == 0x34 && ((w0 >> 16) & 0x3F) == 0x12 && (w0 >> 24) == 0x25,
          "RTC seconds / minutes / hours / day (BCD)");
    CHECK(((w1 >> 8) & 0x1F) == 0x11 && ((w1 >> 16) & 0xFF) == 0x26, "RTC month / year");

    /* ACODEC PLL: 24 MHz * 294 / 25 = 282.24 MHz VCO, code 3 (/5) -> 56.448 MHz */
    wr(ACODEC + 0x214, 5);                       /* power down, reset */
    wr(ACODEC + 0x204, 294 & 7);
    wr(ACODEC + 0x208, 294 >> 3);
    wr(ACODEC + 0x20C, 25);
    wr(ACODEC + 0x210, 0x35);
    wr(ACODEC + 0x214, 0);
    run_us(300);
    wr(ACODEC + 0x200, 0x14);                    /* 24 MHz input, output divider on */
    wr(0x40180000u + 0x20, 0xFFFF0000u | 0x8004u);   /* CLKSEL3: acodec PLL, /5 -> MCLK 11.2896 MHz */

    /* DAC supply off (GPIO2_2 input): the address NAKs, then the controller completes nothing until the CRU
     * block reset (MUNIX M7a R1 / R2) */
    wr(I2C1 + 0x00, 1 | 8);
    i2c_wait(I2C1, 16);
    wr(I2C1 + 0x100, 0x66);
    wr(I2C1 + 0x10, 1);
    run_us(300);
    CHECK(rd(I2C1 + 0x1C) & 64, "unpowered DAC: NAK");
    wr(I2C1 + 0x1C, 0x7F);
    wr(I2C1 + 0x00, 1 | 16);
    run_us(300);
    CHECK(!(rd(I2C1 + 0x1C) & 32), "after a NAK: the controller does not complete a STOP");
    wr(0x40180000u + 0xC4, (1u << 27) | (1u << 11));    /* SOFTRST1: I2C1 block reset */
    wr(0x40180000u + 0xC4, 1u << 27);
    CHECK(rd(I2C1 + 0x00) == 0 && rd(I2C1 + 0x1C) == 0, "block reset clears the controller");
    wr(GPIO2 + 0x04, rd(GPIO2 + 0x04) | 4);      /* GPIO2_2 output high: DAC supply on */
    wr(GPIO2 + 0x00, rd(GPIO2 + 0x00) | 4);

    /* DAC: rate code, full scale, volume -6 dB, then power up */
    dac_write(0x01000B, 1);
    dac_write(0x080000, 0x31);
    dac_write(0x090001, 12);
    dac_write(0x090002, 12);
    dac_write(0x020000, 0x00);
    i2c_times();
    wr(GPIO2 + 0x04, rd(GPIO2 + 0x04) | 2);      /* GPIO2_1 output, low = not muted */
    wr(GPIO2 + 0x00, rd(GPIO2 + 0x00) & ~2u);
    wr(GPIO1 + 0x04, rd(GPIO1 + 0x04) | 0x10);  /* GPIO1_4 output high: amp on (M7b) */
    wr(GPIO1 + 0x00, rd(GPIO1 + 0x00) | 0x10);
    wr(GPIO0 + 0x04, rd(GPIO0 + 0x04) | 0x1000);    /* GPIO0_12 output low: source = the CS43198 (M7b) */
    wr(GPIO0 + 0x00, rd(GPIO0 + 0x00) & ~0x1000u);

    /* I2S1: 32-bit, MDIV 3 (/4) -> SCLK 2.8224 MHz, 64 SCLK per frame -> 44.1 kHz */
    wr(I2S1 + 0x00, 0x1F);
    wr(I2S1 + 0x08, (3u << 16) | (63u << 8) | 63u);
    for (int i = 0; i < 16; i++) { wr(I2S1 + 0x24, 0x40000000u); wr(I2S1 + 0x24, 0xC0000000u); }
    wr(I2S1 + 0x1C, 1);
    for (int t = 0; t < 1200; t++) {             /* 100 ms with LRCK: the soft ramp from the reset volume (-60 dB)
                                                  * takes 35 + 59 ms; then 20 ms, topping the FIFO up */
        if (t == 1000) { got.n = got.audible = sent.n = 0; }
        run_us(100);
        unsigned lvl = rd(I2S1 + 0x0C) & 0x3F;
        for (; lvl + 2 <= 32; lvl += 2) { wr(I2S1 + 0x24, 0x40000000u); wr(I2S1 + 0x24, 0xC0000000u); }
    }
    CHECK(fabs(got.fs - 44100.0) < 0.5, "I2S1 frame rate 44.1 kHz from the ACODEC PLL");
    CHECK(got.n > 860 && got.n < 900, "about 882 frames in 20 ms");
    double g = pow(10.0, -6.0 / 20.0) * 0.5;
    if (fabs(got.l - g) >= 1e-3 || fabs(got.r + g) >= 1e-3) printf("level l %f r %f want %f\n", got.l, got.r, g);
    CHECK(fabs(got.l - g) < 1e-3 && fabs(got.r + g) < 1e-3, "DAC level: half scale at -6 dB, both channels");
    CHECK(got.audible > 800, "no underrun gaps while topped up");
    CHECK(sent.n == got.n && sent.fs == got.fs && sent.l == 0x40000000 && sent.r == (int32_t)0xC0000000u,
          "I2S1 samples before the DAC: as written, whatever the volume");

    /* the FIFO runs dry, 2 ms and part of a slot of silence (both parities of silent slots), then a left-only tone:
     * the device keeps frame alignment, the tone stays left (MUNIX T10) */
    {
        bool left = true;
        for (int k = 0; k < 8 && left; k++) {
            for (int t = 0; t < 100 && (rd(I2S1 + 0x0C) & 0x3F); t++) run_us(10);
            run_us(2000 + 6 * (unsigned)k);
            got.audible = 0;
            got.l = got.r = 0;
            for (int i = 0; i < 8; i++) { wr(I2S1 + 0x24, 0x40000000u); wr(I2S1 + 0x24, 0); }
            run_us(300);
            (void)rd(I2S1 + 0x0C);               /* the FIFO model catches up when read */
            if (!(got.audible && got.l > 0 && got.r == 0)) { left = false; printf("k %d: l %f r %f\n", k, got.l, got.r); }
        }
        CHECK(left, "after an underrun of an odd or even number of slots a left-only tone stays left");
    }

    /* ASP_SPRATE set to 48 kHz for ~5 ms while LRCK runs at 44.1 kHz, then back: one stretch, reported as ended */
    dac_write(0x01000B, 2);
    for (int t = 0; t < 50; t++) {
        run_us(100);
        unsigned lvl = rd(I2S1 + 0x0C) & 0x3F;
        for (; lvl + 2 <= 32; lvl += 2) { wr(I2S1 + 0x24, 0x40000000u); wr(I2S1 + 0x24, 0xC0000000u); }
    }
    dac_write(0x01000B, 1);
    for (int t = 0; t < 20; t++) {
        run_us(100);
        unsigned lvl = rd(I2S1 + 0x0C) & 0x3F;
        for (; lvl + 2 <= 32; lvl += 2) { wr(I2S1 + 0x24, 0x40000000u); wr(I2S1 + 0x24, 0xC0000000u); }
    }
    {
        const cs43198_t *dac = board_dac(s->board);
        double ms = (double)dac->rate_bad_longest / PS_PER_MS;
        printf("rate stretches %u, frames %llu, longest %.3f ms\n", dac->rate_bad_runs,
               (unsigned long long)dac->rate_bad_frames, ms);
        CHECK(dac->rate_bad_runs == 1 && !dac->rate_bad && ms > 4.5 && ms < 7.0 &&
              dac->rate_bad_frames > 44100 * 4.5 / 1000 && dac->rate_bad_frames < 44100 * 7.0 / 1000,
              "ASP_SPRATE / LRCK mismatch: one stretch of ~5 ms, ended");
    }

    /* MDIV 0 is MCLK undivided: 11.2896 MHz / 64 = 176.4 kHz; the DAC still at 44.1 kHz: a warning after 100 ms of sound */
    wr(I2S1 + 0x1C, 0);
    wr(I2S1 + 0x08, (63u << 8) | 63u);
    wr(I2S1 + 0x1C, 1);
    run_us(150000);
    (void)rd(I2S1 + 0x0C);
    CHECK(fabs(got.fs - 176400.0) < 2, "CKR.MDIV 0: LRCK 176.4 kHz");
    CHECK(!warned("dac-wrong-rate"), "no dac-wrong-rate in silence");
    for (int t = 0; t < 3000; t++) {
        run_us(40);
        for (unsigned lvl = rd(I2S1 + 0x0C) & 0x3F; lvl + 2 <= 32; lvl += 2) { wr(I2S1 + 0x24, 0x40000000u); wr(I2S1 + 0x24, 0xC0000000u); }
        if (t == 2000) CHECK(!warned("dac-wrong-rate"), "no dac-wrong-rate after 80 ms of sound");
    }
    (void)rd(I2S1 + 0x0C);
    CHECK(warned("dac-wrong-rate"), "dac-wrong-rate after 100 ms of sound");
    wr(I2S1 + 0x1C, 0);
    wr(I2S1 + 0x08, (3u << 16) | (63u << 8) | 63u);
    wr(I2S1 + 0x1C, 1);

    wr(GPIO2 + 0x00, rd(GPIO2 + 0x00) | 2);      /* mute line */
    got.audible = 0;
    for (int t = 0; t < 50; t++) {
        run_us(100);
        unsigned lvl = rd(I2S1 + 0x0C) & 0x3F;
        for (; lvl + 2 <= 32; lvl += 2) { wr(I2S1 + 0x24, 0x40000000u); wr(I2S1 + 0x24, 0xC0000000u); }
    }
    CHECK(got.audible == 0, "GPIO2_1 high mutes the output");
    wr(GPIO2 + 0x00, rd(GPIO2 + 0x00) & ~2u);
    wr(GPIO1 + 0x00, rd(GPIO1 + 0x00) & ~0x10u);    /* amp off */
    got.audible = 0;
    for (int t = 0; t < 50; t++) {
        run_us(100);
        unsigned lvl = rd(I2S1 + 0x0C) & 0x3F;
        for (; lvl + 2 <= 32; lvl += 2) { wr(I2S1 + 0x24, 0x40000000u); wr(I2S1 + 0x24, 0xC0000000u); }
    }
    CHECK(got.audible == 0, "GPIO1_4 low (amp off) silences the output");

    /* I2S1 interrupt (TRM table 2-1: int32, level): TX empty at TFT 15. From a full FIFO (32 words) the 17th
     * word leaves after ~193 us at 88.2 k words/s; the line must rise then, not at the next 1 ms drain tick */
    {
        unsigned lvl = rd(I2S1 + 0x0C) & 0x3F;
        for (; lvl + 2 <= 32; lvl += 2) { wr(I2S1 + 0x24, 0x40000000u); wr(I2S1 + 0x24, 0xC0000000u); }
    }
    wr(I2S1 + 0x14, (15u << 4) | 1);             /* TFT 15, TXEIE */
    run_us(150);
    CHECK(!(rd(0xE000E204) & 1), "I2S1 interrupt: not pending while the FIFO is above TFT");
    run_us(60);
    CHECK(rd(0xE000E204) & 1, "I2S1 interrupt pending on time when the FIFO drops to TFT");
    CHECK(rd(I2S1 + 0x18) & 1, "INTSR.TXEI set");
    for (unsigned lvl = rd(I2S1 + 0x0C) & 0x3F; lvl + 2 <= 32; lvl += 2) {
        wr(I2S1 + 0x24, 0x40000000u); wr(I2S1 + 0x24, 0xC0000000u);
    }
    CHECK(!(rd(I2S1 + 0x18) & 1), "refilled: INTSR.TXEI clear");
    wr(I2S1 + 0x14, 0);

    /* M7b R1's stop sequence: volume -40 dB, soft-ramped mute, 30 ms, PDN_HP: PDN_DONE (INT_STATUS1 bit 0) when the
     * ramp to mute ends, 95 ms after the mute at 44.1 kHz (an AP30: 95.4, MUNIX T22), so 65 after PDN_HP */
    dac_write(0x090001, 80);
    dac_write(0x090002, 80);
    run_us(100000);                              /* the volume ramp ends */
    dac_write(0x090003, 0xA8 | 3);               /* PCM_SZC soft ramp (reset value), mute A and B */
    run_us(30000);
    dac_write(0x020000, 0x10);
    run_us(60000);
    uint8_t rp[5] = { 0x66, 0x0F, 0x00, 0x00, 0x00 };
    i2c_tx(I2C1, rp, 5, true, false);
    wr(I2C1 + 0x08, (1u << 24) | 0x66);          /* MRXADDR: 0x66, valid */
    wr(I2C1 + 0x00, 1 | (1 << 1) | 8);           /* mode 1 with a repeated START: sends MRXADDR (mode 2 does not, MUNIX T43) */
    i2c_wait(I2C1, 16);
    wr(I2C1 + 0x14, 1);
    i2c_wait(I2C1, 8);
    unsigned before = rd(I2C1 + 0x200) & 0xFF;
    wr(I2C1 + 0x00, 1 | 16);
    i2c_wait(I2C1, 32);
    run_us(10000);
    unsigned after = int_status1(rp);
    CHECK(!(before & 1) && (after & 1), "PDN_DONE between 60 and 70 ms after PDN_HP, at the end of the mute ramp");

    /* M7c R1: muted 150 ms before PDN_HP, the ramp long over: PDN_DONE at once */
    dac_write(0x020000, 0x00);
    run_us(150000);
    (void)int_status1(rp);                       /* clears a stale PDN_DONE */
    dac_write(0x020000, 0x10);
    run_us(500);
    CHECK(int_status1(rp) & 1, "PDN_DONE at once when the mute ramp is already over");

    /* I2S TX stopped right after the mute: without LRCK the ramp stands still and PDN_DONE does not come (an AP30:
     * not within 100 ms at any rate change); it comes once TX runs again, 35 ms (T22)
     * and the 90 ms left of the ramp later */
    dac_write(0x020000, 0x00);
    dac_write(0x090003, 0xA8);                   /* unmute: ramp up to -40 dB */
    run_us(150000);
    (void)int_status1(rp);
    dac_write(0x090003, 0xA8 | 3);
    run_us(5000);
    wr(I2S1 + 0x1C, 0);
    dac_write(0x020000, 0x10);
    run_us(300000);
    CHECK(!(int_status1(rp) & 1), "no PDN_DONE while the serial clocks are stopped in the middle of the ramp");
    wr(I2S1 + 0x1C, 1);
    run_us(115000);
    before = int_status1(rp);
    run_us(20000);
    after = int_status1(rp);
    CHECK(!(before & 1) && (after & 1), "PDN_DONE after the rest of the ramp once TX runs again");

    /* a script's `dac pdn_done` and `dac xtal_ready`: late, never, and as usual again */
    for (int k = 0; k < 2; k++) {
        unsigned bit = k == DAC_PDN_DONE ? 1 : 0x10;
        uint8_t off = k == DAC_PDN_DONE ? 0x10 : 0x08;
        for (int how = 0; how < 3; how++) {
            dac_write(0x020000, k == DAC_PDN_DONE ? 0x00 : off);
            run_us(150000);
            (void)int_status1(rp);
            board_fault_dac(s->board, k, how == 0 ? 50 * PS_PER_MS : how == 1 ? DAC_NEVER : 0);
            dac_write(0x020000, k == DAC_PDN_DONE ? off : 0x00);
            run_us(40000);
            unsigned early = int_status1(rp) & bit;
            run_us(20000);
            unsigned then = int_status1(rp) & bit;
            char what[60];
            snprintf(what, sizeof what, "%s held back: %s", k == DAC_PDN_DONE ? "PDN_DONE" : "XTAL_READY",
                     how == 0 ? "50 ms late" : how == 1 ? "never" : "not any more");
            CHECK(!early == (how < 2) && !then == (how > 0), what);
        }
    }
    board_fault_dac(s->board, DAC_PDN_DONE, 50 * PS_PER_MS);
    dac_write(0x020000, 0x10);
    run_us(10000);
    dac_write(0x020000, 0x00);
    run_us(100000);
    CHECK(!(int_status1(rp) & 1), "powered up again before the late PDN_DONE: it doesn't come");
    printf("all audio checks passed\n");
    return 0;
}
