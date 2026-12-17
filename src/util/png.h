/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
#ifndef AP30EMU_PNG_H
#define AP30EMU_PNG_H

#include <stdint.h>

/* Write a 24-bit RGB PNG from 0xRRGGBB pixels (uncompressed deflate). 0 on success. */
int png_write(const char *path, const uint32_t *rgb, unsigned w, unsigned h);

#endif
