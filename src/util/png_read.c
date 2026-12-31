/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* PNG reader for reference pictures: 1 to 8 bits per sample, all colour types, not interlaced. Inflate after RFC 1951,
   the container after RFC 1950 and the PNG specification. Checksums aren't checked. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "png.h"

typedef struct { const uint8_t *in; size_t n, pos; uint32_t bits; int nbits; uint8_t *out; size_t cap, len; } inf_t;

static int bits(inf_t *z, int n)                 /* -1: no more input */
{
    while (z->nbits < n) {
        if (z->pos >= z->n) return -1;
        z->bits |= (uint32_t)z->in[z->pos++] << z->nbits;
        z->nbits += 8;
    }
    int v = (int)(z->bits & ((1u << n) - 1));
    z->bits >>= n;
    z->nbits -= n;
    return v;
}

typedef struct { uint16_t count[16], sym[288]; } huff_t;

static bool huff_make(huff_t *h, const uint8_t *len, int n)
{
    uint16_t at[16];
    memset(h, 0, sizeof *h);
    for (int i = 0; i < n; i++) h->count[len[i]]++;
    h->count[0] = 0;
    int left = 1;
    for (int l = 1; l < 16; l++) { left = 2 * left - h->count[l]; if (left < 0) return false; }    /* more codes than fit */
    at[1] = 0;
    for (int l = 1; l < 15; l++) at[l + 1] = (uint16_t)(at[l] + h->count[l]);
    for (int i = 0; i < n; i++) if (len[i]) h->sym[at[len[i]]++] = (uint16_t)i;
    return true;
}

static int huff_get(inf_t *z, const huff_t *h)
{
    int code = 0, first = 0, index = 0;
    for (int l = 1; l < 16; l++) {
        int b = bits(z, 1);
        if (b < 0) return -1;
        code |= b;
        if (code - first < h->count[l]) return h->sym[index + code - first];
        index += h->count[l];
        first = (first + h->count[l]) << 1;
        code <<= 1;
    }
    return -1;
}

static bool inflate_codes(inf_t *z, const huff_t *lit, const huff_t *dist)
{
    static const uint16_t lbase[29] = { 3,4,5,6,7,8,9,10,11,13,15,17,19,23,27,31,35,43,51,59,67,83,99,115,131,163,195,227,258 };
    static const uint8_t lext[29] = { 0,0,0,0,0,0,0,0,1,1,1,1,2,2,2,2,3,3,3,3,4,4,4,4,5,5,5,5,0 };
    static const uint16_t dbase[30] = { 1,2,3,4,5,7,9,13,17,25,33,49,65,97,129,193,257,385,513,769,1025,1537,2049,3073,4097,6145,
                                        8193,12289,16385,24577 };
    for (;;) {
        int s = huff_get(z, lit);
        if (s < 0) return false;
        if (s == 256) return true;
        if (s < 256) { if (z->len == z->cap) return false; z->out[z->len++] = (uint8_t)s; continue; }
        if (s > 285) return false;
        int x = bits(z, lext[s - 257]), d = huff_get(z, dist);
        if (x < 0 || d < 0 || d > 29) return false;
        int y = bits(z, d < 2 ? 0 : d / 2 - 1);
        size_t n = (size_t)(lbase[s - 257] + x), back = (size_t)dbase[d] + (size_t)y;
        if (y < 0 || back > z->len || n > z->cap - z->len) return false;
        for (; n; n--, z->len++) z->out[z->len] = z->out[z->len - back];
    }
}

static bool inflate(inf_t *z)
{
    for (int last = 0; !last; ) {
        last = bits(z, 1);
        int type = bits(z, 2);
        if (last < 0 || type < 0 || type == 3) return false;
        if (type == 0) {
            z->bits = 0; z->nbits = 0;           /* never a whole byte in hand: bits() takes them one at a time */
            if (z->n - z->pos < 4) return false;
            size_t n = z->in[z->pos] | (size_t)z->in[z->pos + 1] << 8;
            z->pos += 4;
            if (n > z->n - z->pos || n > z->cap - z->len) return false;
            memcpy(z->out + z->len, z->in + z->pos, n);
            z->pos += n;
            z->len += n;
            continue;
        }
        uint8_t len[320] = { 0 };
        int nl = 288, nd = 30;
        huff_t lit, dist;
        if (type == 1)
            for (int i = 0; i < 318; i++) len[i] = i < 144 ? 8 : i < 256 ? 9 : i < 280 ? 7 : i < 288 ? 8 : 5;
        else {
            static const uint8_t order[19] = { 16,17,18,0,8,7,9,6,10,5,11,4,12,3,13,2,14,1,15 };
            uint8_t cl[19] = { 0 };
            int a = bits(z, 5), b = bits(z, 5), c = bits(z, 4);
            if (a < 0 || b < 0 || c < 0 || a > 29 || b > 29) return false;
            nl = a + 257; nd = b + 1;
            for (int i = 0; i < c + 4; i++) { int v = bits(z, 3); if (v < 0) return false; cl[order[i]] = (uint8_t)v; }
            if (!huff_make(&lit, cl, 19)) return false;
            for (int i = 0; i < nl + nd; ) {
                int s = huff_get(z, &lit), v = 0, r;
                if (s < 0) return false;
                if (s < 16) { len[i++] = (uint8_t)s; continue; }
                if (s == 16) { if (!i) return false; v = len[i - 1]; r = bits(z, 2); r = r < 0 ? -1 : r + 3; }
                else if (s == 17) { r = bits(z, 3); r = r < 0 ? -1 : r + 3; }
                else { r = bits(z, 7); r = r < 0 ? -1 : r + 11; }
                if (r < 0 || i + r > nl + nd) return false;
                while (r--) len[i++] = (uint8_t)v;
            }
        }
        if (!huff_make(&lit, len, nl) || !huff_make(&dist, len + nl, nd) || !inflate_codes(z, &lit, &dist)) return false;
    }
    return true;
}

static uint32_t be(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }

static const char *decode(const uint8_t *d, size_t n, uint32_t *argb, unsigned w, unsigned h)
{
    static const uint8_t sig[8] = { 0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n' };
    static const uint8_t samples[7] = { 1, 0, 3, 1, 2, 0, 4 };
    if (n < 33 || memcmp(d, sig, 8) || memcmp(d + 12, "IHDR", 4)) return "not a PNG picture";
    unsigned depth = d[24], type = d[25];
    if (be(d + 16) != w || be(d + 20) != h) return "not 296x240 pixels, the size of the player's screen";
    if (type > 6 || !samples[type] || !depth || depth > 8 || depth & (depth - 1) || (depth < 8 && type != 0 && type != 3) || d[28])
        return "a kind of PNG that isn't supported here (16 bits per colour, or interlaced)";
    uint32_t pal[256];
    for (int i = 0; i < 256; i++) pal[i] = 0xFF000000u;
    int64_t key = -1;                            /* tRNS: the grey or colour that means transparent */
    uint8_t *z = malloc(n);
    if (!z) return "no memory";
    size_t zn = 0;
    for (size_t p = 8; n - p >= 12; ) {
        uint32_t len = be(d + p);
        const uint8_t *c = d + p + 8;
        if (len > n - p - 12) break;
        if (!memcmp(c - 4, "PLTE", 4))
            for (uint32_t i = 0; i < len / 3 && i < 256; i++)
                pal[i] = (pal[i] & 0xFF000000u) | (uint32_t)c[3 * i] << 16 | (uint32_t)c[3 * i + 1] << 8 | c[3 * i + 2];
        else if (!memcmp(c - 4, "tRNS", 4)) {
            if (type == 3) for (uint32_t i = 0; i < len && i < 256; i++) pal[i] = (pal[i] & 0xFFFFFFu) | (uint32_t)c[i] << 24;
            else if (type == 0 && len >= 2) key = c[1];
            else if (type == 2 && len >= 6) key = (int64_t)c[1] << 16 | (int64_t)c[3] << 8 | c[5];
        } else if (!memcmp(c - 4, "IDAT", 4)) { memcpy(z + zn, c, len); zn += len; }
        p += 12 + (size_t)len;
    }
    unsigned bpp = samples[type] * depth, step = bpp < 8 ? 1 : bpp / 8;
    size_t row = ((size_t)w * bpp + 7) / 8;
    inf_t s = { .in = z, .n = zn, .pos = 2, .cap = (row + 1) * h };
    s.out = calloc(1, s.cap);
    bool ok = s.out && zn > 6 && (z[0] & 15) == 8 && !(z[1] & 0x20) && inflate(&s) && s.len == s.cap;
    for (unsigned y = 0; ok && y < h; y++) {
        uint8_t *r = s.out + y * (row + 1) + 1, *up = y ? r - row - 1 : 0, f = r[-1];
        if (f > 4) ok = false;
        for (size_t i = 0; ok && i < row; i++) {
            int a = i >= step ? r[i - step] : 0, b = up ? up[i] : 0, c = up && i >= step ? up[i - step] : 0, v = 0;
            if (f == 1) v = a;
            else if (f == 2) v = b;
            else if (f == 3) v = (a + b) / 2;
            else if (f == 4) { int q = a + b - c, pa = abs(q - a), pb = abs(q - b), pc = abs(q - c); v = pa <= pb && pa <= pc ? a : pb <= pc ? b : c; }
            r[i] = (uint8_t)(r[i] + v);
        }
        for (unsigned x = 0; ok && x < w; x++) {
            uint32_t v;
            if (type == 0 || type == 3) {
                unsigned g = r[x * depth / 8] >> (8 - depth - x * depth % 8) & ((1u << depth) - 1);
                v = type == 3 ? pal[g] : (g == key ? 0 : 0xFF000000u) | (g * 255u / ((1u << depth) - 1)) * 0x10101u;
            } else if (type == 4) v = (uint32_t)r[2 * x + 1] << 24 | r[2 * x] * 0x10101u;
            else {
                const uint8_t *q = r + step * x;
                uint32_t c = (uint32_t)q[0] << 16 | (uint32_t)q[1] << 8 | q[2];
                v = c | (type == 6 ? (uint32_t)q[3] << 24 : (int64_t)c == key ? 0 : 0xFF000000u);
            }
            argb[(size_t)y * w + x] = v;
        }
    }
    free(s.out);
    free(z);
    return ok ? 0 : "damaged";
}

const char *png_read(const char *path, uint32_t *argb, unsigned w, unsigned h)
{
    FILE *f = fopen(path, "rb");
    if (!f) return "cannot open";
    enum { MAX = 4 << 20 };
    uint8_t *d = malloc(MAX);
    size_t n = d ? fread(d, 1, MAX, f) : 0;
    fclose(f);
    const char *e = decode(d, n, argb, w, h);
    free(d);
    return e;
}
