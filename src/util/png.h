/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
#ifndef AP30EMU_PNG_H
#define AP30EMU_PNG_H

#include <stdbool.h>
#include <stdint.h>

/* Write a 24-bit RGB PNG from 0xRRGGBB pixels (uncompressed deflate). 0 on success. */
int png_write(const char *path, const uint32_t *rgb, unsigned w, unsigned h);

/* Read a w x h picture as 0xAARRGGBB; 0, or what is wrong with the file. */
const char *png_read(const char *path, uint32_t *argb, unsigned w, unsigned h);

#endif
