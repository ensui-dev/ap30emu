/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
#include <math.h>
#include "front.h"
#include "../board/board.h"
#include "../board/panel.h"

/* signed distance (px) of pixel (x, y)'s centre outside a rounded rectangle of corner radius r whose
 * straight edges lie half a pixel outside the outer pixels; < 0 inside */
static double outline_dist(int x, int y, double r)
{
    double qx = fmin(x, SCREEN_W - 1 - x) + 0.5, qy = fmin(y, SCREEN_H - 1 - y) + 0.5;
    if (qx < r && qy < r) return hypot(r - qx, r - qy) - r;
    return -fmin(qx, qy);
}

void front_compose(soc_t *s, emu_time_t t, uint32_t *rgb, unsigned overlays)
{
    board_render(s->board, t, rgb);
    unsigned bl = board_powered_off(s->board) ? 0 : board_backlight(s->board);
    for (unsigned i = 0; i < SCREEN_W * SCREEN_H; i++) {
        uint32_t v = rgb[i];
        uint32_t r = (v >> 16 & 255) * bl / 1000, g = (v >> 8 & 255) * bl / 1000, b = (v & 255) * bl / 1000;
        rgb[i] = r << 16 | g << 8 | b;
    }
    if (!overlays) return;
    for (int y = 0; y < SCREEN_H; y++)
        for (int x = 0; x < SCREEN_W; x++) {
            if (fmin(x, SCREEN_W - 1 - x) >= LAYOUT_SAFE_R + 2 && fmin(y, SCREEN_H - 1 - y) >= 2) continue;
            uint32_t *p = &rgb[y * SCREEN_W + x];
            if ((overlays & OVL_MASK) && outline_dist(x, y, GLASS_R) > 0.0) *p = 0;
            if (overlays & OVL_LINES) {
                if (fabs(outline_dist(x, y, LAYOUT_SAFE_R)) < 0.5) *p = 0xFFFF00;      /* layout safe circle */
                else if (fabs(outline_dist(x, y, GLASS_R)) < 0.5) *p = 0x00FFFF;  /* measured glass edge */
            }
        }
}
