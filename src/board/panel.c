/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Panel controller model: MIPI DCS commands (SWRESET 01, SLPIN 10, SLPOUT 11,
 * NORON 13, INVOFF 20, INVON 21, DISPOFF 28, DISPON 29, CASET 2A, RASET 2B,
 * RAMWR 2C, VSCRDEF 33, TEOFF 34, TEON 35, MADCTL 36, VSCSAD 37, IDMOFF 38,
 * IDMON 39, COLMOD 3A, RAMWRC 3C, NOP 00); any other command takes its data
 * bytes as opaque parameters. A new command ends the previous one (so a stray
 * NOP ends CASET or RAMWR, as seen on the device).
 * Addressing (device M4N, all 8 MADCTL combinations): MV exchanges logical
 * columns and pages (logical columns 0..319 by pages 0..239 when MV = 1), then
 * MY reverses physical rows (0..319) and MX physical columns (0..239).
 * Glass: physical column = screen y (top to bottom), physical row 0 = screen
 * x 295 (right edge), rows 296..319 are off the glass.
 * Scan-out (device M4N): the panel repaints physical rows 0 -> 319 (screen
 * right to left) from GRAM with a free-running period of 16.69 ms (fit
 * 16.68 +/- 0.01 ms; beat drift zero at 16.69 ms); the visible 296 rows take
 * ~0.9 of the period (~15 ms). There is no TE pin. The glass shows a copy of
 * each row taken when the scan reaches it, so a GRAM update that crosses the
 * scan tears as on the device. Inversion, idle mode and scrolling are applied
 * when the picture is rendered (simplification). The timing generator
 * restarts at reset and SLPOUT (assumption).
 */
#include <stdlib.h>
#include <string.h>
#include "../emu_int.h"
#include "panel.h"
#include "../state.h"

struct panel {
    emu_t *e;
    uint16_t gram[PANEL_NATIVE_H][PANEL_NATIVE_W];
    uint8_t cmd;
    unsigned nparam;
    uint8_t param[16];
    bool in_ramwr;
    uint8_t hi;                                  /* first byte of a pixel */
    bool have_hi;
    unsigned cs, ce, ps, pe, c, p;               /* window and write position (logical) */
    uint8_t madctl, colmod;
    bool sleep, display, idle, invert, scroll_on;
    unsigned tfa, vsa, bfa, ssa;
    emu_time_t ready_at;                         /* after reset / SLPOUT */
    unsigned unknown_cmds;
    /* scan-out */
    bool scan_model;
    uint16_t shown[PANEL_NATIVE_H][PANEL_NATIVE_W];  /* rows as last scanned */
    emu_time_t scan_t0;                          /* start of a frame */
    unsigned scan_row;                           /* next row the scan copies */
    emu_time_t next_row_at;                      /* time the scan reaches scan_row */
};

#define SCAN_PERIOD ((emu_time_t)TM(p->e, SCAN))
#define SCAN_LINE   (SCAN_PERIOD * 9 / 10 / SCREEN_W)   /* ~50.7 us per physical row */

static void scan_restart(panel_t *p, emu_time_t t)
{
    p->scan_t0 = t;
    p->scan_row = 0;
    p->next_row_at = t;
}

/* bring the glass copy up to time t: every row the scan started before or at t */
static void scan_sync(panel_t *p, emu_time_t t)
{
    if (t < p->next_row_at) return;
    if (t - p->scan_t0 >= 2 * SCAN_PERIOD) {      /* a whole frame or more passed: everything is current */
        memcpy(p->shown, p->gram, sizeof p->shown);
        emu_time_t n = (t - p->scan_t0) / SCAN_PERIOD;
        p->scan_t0 += n * SCAN_PERIOD;
        p->scan_row = 0;
        p->next_row_at = p->scan_t0;
    }
    while (t >= p->next_row_at) {
        memcpy(p->shown[p->scan_row], p->gram[p->scan_row], sizeof p->shown[0]);
        if (++p->scan_row == PANEL_NATIVE_H) {
            p->scan_row = 0;
            p->scan_t0 += SCAN_PERIOD;
        }
        p->next_row_at = p->scan_t0 + p->scan_row * SCAN_LINE;
    }
}

static void defaults(panel_t *p)
{
    p->cmd = 0;
    p->nparam = 0;
    p->in_ramwr = false;
    p->have_hi = false;
    p->madctl = 0;
    p->colmod = 0x66;
    p->sleep = true;
    p->display = false;
    p->idle = false;
    p->invert = false;
    p->scroll_on = false;
    p->tfa = 0; p->vsa = PANEL_NATIVE_H; p->bfa = 0; p->ssa = 0;
    p->cs = 0; p->ce = PANEL_NATIVE_W - 1; p->ps = 0; p->pe = PANEL_NATIVE_H - 1;
}

void panel_power_on(panel_t *p, emu_time_t t)
{
    /* GRAM content at power-up is undefined: a pseudo-random pattern */
    uint32_t x = 0x2545F491u;
    for (unsigned y = 0; y < PANEL_NATIVE_H; y++)
        for (unsigned i = 0; i < PANEL_NATIVE_W; i++) { x ^= x << 13; x ^= x >> 17; x ^= x << 5; p->gram[y][i] = (uint16_t)x; }
    memcpy(p->shown, p->gram, sizeof p->shown);
    defaults(p);
    p->ready_at = 0;
    scan_restart(p, t);
}

panel_t *panel_new(emu_t *e)
{
    panel_t *p = calloc(1, sizeof *p);
    p->e = e;
    p->scan_model = true;
    panel_power_on(p, 0);
    return p;
}

void panel_free(panel_t *p) { free(p); }
void panel_set_scan_model(panel_t *p, bool on) { p->scan_model = on; }

emu_time_t panel_next_pass_end(panel_t *p, emu_time_t t)
{
    scan_sync(p, t);
    emu_time_t end = p->scan_t0 + PANEL_NATIVE_H * SCAN_LINE;   /* last row started; before the blanking ends */
    return end > t ? end : end + SCAN_PERIOD;
}

void panel_reset_pin(panel_t *p, bool level, emu_time_t t)
{
    if (!level) {
        defaults(p);
        p->ready_at = t + TM_USE(p->e, SLEEP_OUT);
        scan_restart(p, t);
    }
}

static unsigned max_c(const panel_t *p) { return (p->madctl & 0x20) ? PANEL_NATIVE_H - 1 : PANEL_NATIVE_W - 1; }
static unsigned max_p(const panel_t *p) { return (p->madctl & 0x20) ? PANEL_NATIVE_W - 1 : PANEL_NATIVE_H - 1; }

/* logical (column, page) -> native GRAM (x, y) for a MADCTL value */
static bool to_native(uint8_t madctl, unsigned c, unsigned pg, unsigned *nx, unsigned *ny)
{
    bool mv = madctl & 0x20;
    unsigned mc = mv ? PANEL_NATIVE_H - 1 : PANEL_NATIVE_W - 1, mp = mv ? PANEL_NATIVE_W - 1 : PANEL_NATIVE_H - 1;
    if (c > mc || pg > mp) return false;
    if (mv) { *nx = pg; *ny = c; } else { *nx = c; *ny = pg; }
    if (madctl & 0x40) *nx = PANEL_NATIVE_W - 1 - *nx;   /* MX: physical columns */
    if (madctl & 0x80) *ny = PANEL_NATIVE_H - 1 - *ny;   /* MY: physical rows */
    return true;
}

static void put_pixel(panel_t *p, uint16_t v, emu_time_t t)
{
    unsigned nx, ny;
    scan_sync(p, t);
    if (to_native(p->madctl, p->c, p->p, &nx, &ny))
        p->gram[ny][nx] = v;
    if (p->c < p->ce && p->c < max_c(p)) {
        p->c++;
    } else {
        p->c = p->cs;
        p->p = (p->p < p->pe && p->p < max_p(p)) ? p->p + 1 : p->ps;
    }
}

static void end_command(panel_t *p)
{
    unsigned n = p->nparam;
    const uint8_t *a = p->param;
    switch (p->cmd) {
    case 0x2A: if (n >= 4) { p->cs = (a[0] << 8) | a[1]; p->ce = (a[2] << 8) | a[3]; } break;
    case 0x2B: if (n >= 4) { p->ps = (a[0] << 8) | a[1]; p->pe = (a[2] << 8) | a[3]; } break;
    case 0x33: if (n >= 6) { p->tfa = (a[0] << 8) | a[1]; p->vsa = (a[2] << 8) | a[3]; p->bfa = (a[4] << 8) | a[5]; } break;
    case 0x36: if (n >= 1) p->madctl = a[0]; break;
    case 0x37: if (n >= 2) { p->ssa = (a[0] << 8) | a[1]; p->scroll_on = true; } break;
    case 0x3A: if (n >= 1) p->colmod = a[0]; break;
    default: break;
    }
    /* commands with a fixed parameter count end themselves when complete (cmd = 0);
     * reaching here with one of them means a new command cut it short */
    unsigned need = p->cmd == 0x2A || p->cmd == 0x2B ? 4 : p->cmd == 0x33 ? 6 : p->cmd == 0x37 ? 2 :
                    p->cmd == 0x36 || p->cmd == 0x3A ? 1 : 0;
    if (need && n < need)
        emu_hwwarn(p->e, "panel-short-command", "panel: command %02X cut short after %u of %u parameters", p->cmd, n,
                   need);
    p->in_ramwr = false;
}

void panel_bus(panel_t *p, bool rs, uint8_t b, emu_time_t t)
{
    if (!rs) {
        end_command(p);
        p->cmd = b;
        p->nparam = 0;
        if (t < p->ready_at && b != 0x00 && b != 0x01 && b != 0x11)
            emu_hwwarn(p->e, "panel-not-ready", "panel: command %02X less than 120 ms after reset / SLPOUT", b);
        switch (b) {
        case 0x01: defaults(p); p->ready_at = t + TM_USE(p->e, PANEL_RESET); scan_sync(p, t); scan_restart(p, t); break;
        case 0x10: p->sleep = true; break;
        case 0x11: p->sleep = false; p->ready_at = t + TM_USE(p->e, SLEEP_OUT); scan_sync(p, t); scan_restart(p, t); break;
        case 0x13: p->scroll_on = false; break;
        case 0x20: p->invert = false; break;
        case 0x21: p->invert = true; break;
        case 0x28: p->display = false; break;
        case 0x29: p->display = true; break;
        case 0x2C: p->in_ramwr = true; p->c = p->cs; p->p = p->ps; p->have_hi = false; break;
        case 0x3C: p->in_ramwr = true; p->have_hi = false; break;
        case 0x38: p->idle = false; break;
        case 0x39: p->idle = true; break;
        default: break;
        }
        return;
    }
    if (p->in_ramwr) {
        if ((p->colmod & 7) != 5) {
            emu_hwwarn(p->e, "panel-colmod", "panel: pixel data with COLMOD %02X (only 16 bpp is modelled)", p->colmod);
        }
        if (!p->have_hi) { p->hi = b; p->have_hi = true; return; }
        p->have_hi = false;
        put_pixel(p, (uint16_t)(p->hi << 8 | b), t);
        return;
    }
    if (p->nparam < sizeof p->param)
        p->param[p->nparam] = b;
    p->nparam++;
    if ((p->cmd == 0x2A || p->cmd == 0x2B) && p->nparam == 4) end_command(p), p->cmd = 0;
    else if (p->cmd == 0x33 && p->nparam == 6) end_command(p), p->cmd = 0;
    else if ((p->cmd == 0x36 || p->cmd == 0x3A) && p->nparam == 1) end_command(p), p->cmd = 0;
    else if (p->cmd == 0x37 && p->nparam == 2) end_command(p), p->cmd = 0;
}

bool panel_display_on(const panel_t *p) { return p->display && !p->sleep; }

static uint32_t to_rgb(uint16_t v, bool idle, bool invert)
{
    if (invert) v = (uint16_t)~v;
    unsigned r = (v >> 11) & 31, g = (v >> 5) & 63, b = v & 31;
    if (idle) { r = (r & 16) ? 31 : 0; g = (g & 32) ? 63 : 0; b = (b & 16) ? 31 : 0; }
    return ((r * 255 / 31) << 16) | ((g * 255 / 63) << 8) | (b * 255 / 31);
}

void panel_render(panel_t *p, emu_time_t t, uint32_t *rgb)
{
    const uint16_t (*src)[PANEL_NATIVE_W] = p->gram;
    if (p->scan_model) {
        scan_sync(p, t);
        src = p->shown;
    }
    if (!panel_display_on(p)) {
        memset(rgb, 0, SCREEN_W * SCREEN_H * sizeof *rgb);
        return;
    }
    for (unsigned y = 0; y < SCREEN_H; y++)
        for (unsigned x = 0; x < SCREEN_W; x++) {
            unsigned nx = y, ny = SCREEN_W - 1 - x;              /* physical row 0 at the right edge (M4N) */
            if (p->scroll_on && p->vsa && ny >= p->tfa && ny < p->tfa + p->vsa)
                ny = p->tfa + (ny - p->tfa + (p->ssa >= p->tfa ? p->ssa - p->tfa : 0)) % p->vsa;
            if (ny >= PANEL_NATIVE_H) ny %= PANEL_NATIVE_H;
            rgb[y * SCREEN_W + x] = to_rgb(src[ny][nx], p->idle, p->invert);
        }
}

void panel_state(st_t *st, panel_t *p)
{
    ST_STRUCT(st, "panel", p, ST_KEEP(struct panel, e));
}
