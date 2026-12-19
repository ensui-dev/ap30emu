/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Animated GIF writer (GIF89a, looping). Each frame stores only the rectangle that changed since the previous one;
 * its palette holds the exact colours when there are 256 or fewer, otherwise a 6x7x6 colour cube.
 */
#ifndef AP30EMU_GIF_H
#define AP30EMU_GIF_H
#include <stdint.h>
#include <stdio.h>

typedef struct gif gif_t;

/* start a file of w x h frames; 0 on error */
gif_t *gif_open(const char *path, unsigned w, unsigned h);
/* append a frame (0x00RRGGBB pixels, row-major) shown for `cs` hundredths of a second; 0 on success */
int gif_frame(gif_t *g, const uint32_t *rgb, unsigned cs);
/* finish the file; 0 on success */
int gif_close(gif_t *g);
unsigned gif_frames(const gif_t *g);
#endif
