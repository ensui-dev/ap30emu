/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Minimal PNG writer: IHDR, one IDAT with stored (uncompressed) deflate blocks, IEND. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "png.h"

static uint32_t crc_table[256];

static void crc_init(void)
{
    for (uint32_t n = 0; n < 256; n++) {
        uint32_t c = n;
        for (int k = 0; k < 8; k++) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
        crc_table[n] = c;
    }
}

static uint32_t crc(uint32_t c, const uint8_t *p, size_t n)
{
    c = ~c;
    while (n--) c = crc_table[(c ^ *p++) & 0xFF] ^ (c >> 8);
    return ~c;
}

static void be32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v; }

static int chunk(FILE *f, const char *type, const uint8_t *data, uint32_t len)
{
    uint8_t hdr[8];
    be32(hdr, len);
    memcpy(hdr + 4, type, 4);
    uint32_t c = crc(0, hdr + 4, 4);
    c = crc(c, data, len);
    uint8_t tail[4];
    be32(tail, c);
    return fwrite(hdr, 1, 8, f) == 8 && (!len || fwrite(data, 1, len, f) == len) && fwrite(tail, 1, 4, f) == 4 ? 0 : -1;
}

int png_write(const char *path, const uint32_t *rgb, unsigned w, unsigned h)
{
    if (!crc_table[1]) crc_init();
    size_t raw_len = (size_t)h * (1 + 3 * (size_t)w);
    uint8_t *raw = malloc(raw_len);
    for (unsigned y = 0; y < h; y++) {
        uint8_t *row = raw + (size_t)y * (1 + 3 * w);
        row[0] = 0;
        for (unsigned x = 0; x < w; x++) {
            uint32_t v = rgb[(size_t)y * w + x];
            row[1 + 3 * x] = (uint8_t)(v >> 16); row[2 + 3 * x] = (uint8_t)(v >> 8); row[3 + 3 * x] = (uint8_t)v;
        }
    }
    size_t nblk = (raw_len + 65534) / 65535;
    size_t zlen = 2 + nblk * 5 + raw_len + 4;
    uint8_t *z = malloc(zlen), *q = z;
    *q++ = 0x78; *q++ = 0x01;
    uint32_t a = 1, b = 0;
    for (size_t off = 0; off < raw_len; off += 65535) {
        size_t n = raw_len - off < 65535 ? raw_len - off : 65535;
        *q++ = off + n == raw_len ? 1 : 0;
        *q++ = (uint8_t)n; *q++ = (uint8_t)(n >> 8); *q++ = (uint8_t)~n; *q++ = (uint8_t)(~n >> 8);
        memcpy(q, raw + off, n);
        q += n;
    }
    for (size_t i = 0; i < raw_len; i++) { a = (a + raw[i]) % 65521; b = (b + a) % 65521; }
    be32(q, (b << 16) | a);
    q += 4;
    FILE *f = fopen(path, "wb");
    int rc = -1;
    if (f) {
        static const uint8_t sig[8] = { 0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n' };
        uint8_t ihdr[13];
        be32(ihdr, w); be32(ihdr + 4, h);
        ihdr[8] = 8; ihdr[9] = 2; ihdr[10] = 0; ihdr[11] = 0; ihdr[12] = 0;
        rc = (fwrite(sig, 1, 8, f) == 8 && !chunk(f, "IHDR", ihdr, 13) && !chunk(f, "IDAT", z, (uint32_t)(q - z)) &&
              !chunk(f, "IEND", 0, 0)) ? 0 : -1;
        if (fclose(f)) rc = -1;
    }
    free(raw);
    free(z);
    return rc;
}
