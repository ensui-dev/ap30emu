/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Panel scan-out unit test, bus cycles driven directly at exact times: a frame
 * appears only as the scan reaches each row; an update during the scan tears at
 * the scan position; full-frame updates paced near the scan period produce a
 * tear that drifts as measured on the device (M4N R2: +0.19 / -0.09 screen
 * widths per second at 16.66 / 16.70 ms, zero at 16.69 ms; 4.7 ms per full
 * frame from M4D). Also the backlight, through the registers a firmware uses.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "../src/emu_int.h"
#include "../src/board/panel.h"
#include "../src/board/board.h"
#include "../src/soc/soc.h"

#define CHECK(cond, name) do { if (!(cond)) { printf("FAIL %s (line %d)\n", name, __LINE__); exit(1); } \
                               printf("ok %s\n", name); } while (0)

#define PERIOD ((emu_time_t)16690 * PS_PER_US)  /* the model's scan period */
#define WRITE_TIME ((emu_time_t)4700 * PS_PER_US)

static panel_t *p;
static uint32_t rgb[SCREEN_W * SCREEN_H];

static void cmd(uint8_t c, emu_time_t t) { panel_bus(p, false, c, t); }
static void dat(uint8_t d, emu_time_t t) { panel_bus(p, true, d, t); }

/* the scan restarts at SLPOUT: returns that time */
static emu_time_t setup(uint8_t madctl)
{
    emu_time_t t = 0;
    panel_reset_pin(p, false, t);
    panel_reset_pin(p, true, t + PS_PER_US);
    t += 130 * PS_PER_MS;
    cmd(0x11, t);
    emu_time_t t0 = t;
    t += 130 * PS_PER_MS;
    cmd(0x3A, t); dat(0x55, t + 1);
    cmd(0x36, t + 2); dat(madctl, t + 3);
    cmd(0x29, t + 4);
    return t0;
}

/* snapshots taken at the end of each scan pass, interleaved with the bus traffic */
static emu_time_t next_snap;
static void (*on_snap)(emu_time_t t);

static void bus_at(bool rs, uint8_t b, emu_time_t t)
{
    while (on_snap && next_snap <= t) { on_snap(next_snap); next_snap += PERIOD; }
    panel_bus(p, rs, b, t);
}

/* full 240 x 320 window, one colour, spread evenly over dur */
static void fill(uint16_t v, emu_time_t start, emu_time_t dur)
{
    const unsigned n = 2 * PANEL_NATIVE_W * PANEL_NATIVE_H;
    emu_time_t t = start;
    static const uint8_t win[2][4] = { { 0, 0, 0, PANEL_NATIVE_W - 1 }, { 0, 0, (PANEL_NATIVE_H - 1) >> 8,
                                                                          (PANEL_NATIVE_H - 1) & 0xFF } };
    for (unsigned k = 0; k < 2; k++) {
        bus_at(false, 0x2A + k, t);
        for (unsigned i = 0; i < 4; i++) bus_at(true, win[k][i], t);
    }
    bus_at(false, 0x2C, t);
    for (unsigned i = 0; i < n; i++)
        bus_at(true, i & 1 ? v & 0xFF : v >> 8, start + dur * i / n);
}

static uint32_t px(unsigned x, unsigned y) { return rgb[y * SCREEN_W + x]; }

/* number of colour changes along the middle row, and the position of the last one
 * as a fraction of the width counted from the right edge (scan order) */
static unsigned transitions(double *pos)
{
    unsigned n = 0;
    for (unsigned x = 0; x + 1 < SCREEN_W; x++)
        if (px(x, SCREEN_H / 2) != px(x + 1, SCREEN_H / 2)) { n++; *pos = (SCREEN_W - 1 - x) / (double)SCREEN_W; }
    return n;
}

/* beat test: tear position tracked across scan passes */
static double last_pos, drift_sum, drift_time;
static int have_last;
static unsigned tear_passes, passes;

static void beat_snap(emu_time_t t)
{
    double pos;
    panel_render(p, t - PS_PER_US, rgb);
    passes++;
    if (transitions(&pos) != 1) { have_last = 0; return; }
    tear_passes++;
    if (have_last) {
        double d = pos - last_pos;
        if (fabs(d) < 0.25) { drift_sum += d; drift_time += (double)PERIOD / PS_PER_S; }
    }
    last_pos = pos;
    have_last = 1;
}

static double beat(double period_ms, double *tear_share)
{
    emu_time_t t0 = setup(0x00);                 /* native order: rows written with the scan */
    emu_time_t up = (emu_time_t)llround(period_ms * PS_PER_MS);
    on_snap = beat_snap;
    next_snap = t0 + 20 * PERIOD;
    last_pos = drift_sum = drift_time = 0;
    have_last = 0;
    tear_passes = passes = 0;
    emu_time_t t = t0 + 20 * PERIOD + PERIOD / 3;  /* a tear inside the visible part at the start */
    for (unsigned k = 0; k < 120; k++, t += up)
        fill(k & 1 ? 0x4208 : 0xC618, t, WRITE_TIME);
    on_snap = 0;
    *tear_share = passes ? (double)tear_passes / passes : 0;
    return drift_time > 0 ? drift_sum / drift_time : 0;
}

/* GPIO2_A4 as a GPIO and as pwm0_out; the mux is in GRF_GPIO2A_IOMUX (GRF + 0x40, TRM ch. 4). MUNIX M4 R10 on the device:
 * DUTY is the off time, lit from 1 % to 90 % DUTY, dark from 95 % */
static void backlight(void)
{
    enum { GRF = 0x50010000u, GPIO2 = 0x50030000u, PWM0 = 0x400F0000u };
    emu_t *e = emu_new();
    e->log_level = LOG_ERR;
    soc_t *s = soc_new(e);
    soc_reset(s, true);
    core_t *c = &e->core[0];
    cpu_write32(c, GRF + 0x40, 0x03000000);      /* GPIO */
    cpu_write32(c, GPIO2 + 0x04, 1u << 4);
    cpu_write32(c, GPIO2 + 0x00, 1u << 4);
    CHECK(board_backlight(s->board) == 1000, "backlight: the pin as a GPIO, high");
    const uint32_t per = (uint32_t)(s->cru.pclk_hz / 10000);   /* 100 us */
    cpu_write32(c, PWM0 + 0x04, per);
    cpu_write32(c, PWM0 + 0x08, per * 6 / 10);
    cpu_write32(c, PWM0 + 0x0C, 0x13);           /* on, continuous, inactive level high */
    cpu_write32(c, GRF + 0x00, 0x03000100);      /* GPIO0_A4's function: another pin */
    CHECK(board_backlight(s->board) == 1000, "backlight: another pin's function changes nothing");
    cpu_write32(c, GRF + 0x00, 0x03000000);
    cpu_write32(c, GRF + 0x40, 0x03000100);      /* pwm0_out */
    unsigned on = board_backlight(s->board);
    CHECK(on >= 395 && on <= 405, "backlight: PWM at 60 % off time is 40 % on");
    cpu_write32(c, GPIO2 + 0x00, 0);
    CHECK(board_backlight(s->board) == on, "backlight: the GPIO level doesn't matter then");
    cpu_write32(c, GRF + 0x40, 0x03000000);
    CHECK(board_backlight(s->board) == 0, "backlight: a GPIO again, low");
    cpu_write32(c, GRF + 0x64, 0x12345678);
    uint32_t v = 0;
    CHECK(cpu_read32(c, GRF + 0x64, &v) && v == 0x12345678, "GRF_PVTM_CON1: 32 bits, no write enables");
    cpu_write32(c, GRF + 0x60, 0x00000010);
    CHECK(cpu_read32(c, GRF + 0x60, &v) && v == 0, "GRF_PVTM_CON0: nothing without its write enables");
    emu_free(e);
}

int main(void)
{
    backlight();
    emu_t *e = emu_new();
    e->log_level = LOG_ERR;
    p = panel_new(e);

    /* a frame written at once shows up row by row */
    emu_time_t t0 = setup(0x00);
    emu_time_t t = t0 + 10 * PERIOD - 10 * PS_PER_US;   /* in the blanking, just before row 0 */
    fill(0xF800, t, PS_PER_US);
    panel_render(p, t + 20 * PS_PER_US, rgb);
    CHECK(px(SCREEN_W - 1, 0) == 0xFF0000, "the row under the scan shows the new frame");
    CHECK(px(0, 0) != 0xFF0000, "rows not yet scanned still show the old frame");
    panel_render(p, t + PERIOD - PS_PER_US, rgb);
    CHECK(px(0, 0) == 0xFF0000 && px(SCREEN_W / 2, SCREEN_H - 1) == 0xFF0000, "one scan period later: all new");

    /* an update when the scan is half-way: split at the scan position until the next pass */
    t = t0 + 20 * PERIOD + PERIOD * 9 / 10 / 2;  /* row 148 */
    fill(0x001F, t, PS_PER_US);
    panel_render(p, t0 + 21 * PERIOD - PS_PER_US, rgb);
    double pos = 0;
    CHECK(px(SCREEN_W - 10, 100) == 0xFF0000 && px(10, 100) == 0x0000FF && transitions(&pos) == 1 &&
          fabs(pos - 0.5) < 0.01, "mid-scan update tears at the scan position");
    panel_render(p, t0 + 22 * PERIOD - PS_PER_US, rgb);
    CHECK(transitions(&pos) == 0 && px(SCREEN_W - 10, 100) == 0x0000FF, "next pass: whole frame");

    /* without the scan model the glass shows memory at once */
    panel_set_scan_model(p, false);
    t = t0 + 30 * PERIOD;
    fill(0x07E0, t, PS_PER_US);
    panel_render(p, t + 2 * PS_PER_US, rgb);
    CHECK(px(0, 0) == 0x00FF00, "--no-tearing: memory shown directly");
    panel_set_scan_model(p, true);

    /* beat against the scan, native-order full frames in 4.7 ms (M4N R2) */
    double s66, s69, s70, d66 = beat(16.66, &s66), d69 = beat(16.69, &s69), d70 = beat(16.70, &s70);
    /* M4N gives no sign convention; here positive = in scan direction (right to left) */
    printf("   tear drift %.3f / %.3f / %.3f widths/s at 16.66 / 16.69 / 16.70 ms (device 0.19 / 0 / 0.09, "
           "opposite signs)\n", d66, d69, d70);
    (void)s66; (void)s69; (void)s70;
    CHECK(fabs(d69) < 0.01, "update period = scan period: the tear stands still");
    CHECK(d66 * d70 < 0, "faster and slower update periods drift in opposite directions");
    CHECK(fabs(d66) > 0.10 && fabs(d66) < 0.30 && fabs(d70) > 0.03 && fabs(d70) < 0.15,
          "drift rates within the device measurement range");

    panel_free(p);
    emu_free(e);
    puts("all panel checks passed");
    return 0;
}
