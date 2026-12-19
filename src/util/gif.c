/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* GIF89a: header, logical screen, NETSCAPE loop extension; per frame a graphic control extension (delay, keep the
 * previous frame), an image descriptor for the changed rectangle with a local colour table, LZW data (variable code
 * width 9..12 bits, clear code when the table fills). Written from the public GIF89a specification. */
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include "gif.h"

struct gif {
    FILE *f;
    unsigned w, h, nframes;
    uint32_t *prev;                              /* the last frame written */
    int err;
};

static void put8(gif_t *g, unsigned v) { if (fputc((int)(v & 0xFF), g->f) == EOF) g->err = 1; }
static void put16(gif_t *g, unsigned v) { put8(g, v); put8(g, v >> 8); }
static void putn(gif_t *g, const void *p, size_t n) { if (fwrite(p, 1, n, g->f) != n) g->err = 1; }

gif_t *gif_open(const char *path, unsigned w, unsigned h)
{
    gif_t *g = calloc(1, sizeof *g);
    if (!g) return 0;
    g->f = fopen(path, "wb");
    g->prev = calloc((size_t)w * h, sizeof *g->prev);
    if (!g->f || !g->prev) { if (g->f) fclose(g->f); free(g->prev); free(g); return 0; }
    g->w = w; g->h = h;
    putn(g, "GIF89a", 6);
    put16(g, w); put16(g, h);
    put8(g, 0x70);                               /* no global colour table, 8 bits of colour resolution */
    put8(g, 0); put8(g, 0);
    static const uint8_t loop[] = { 0x21, 0xFF, 11, 'N', 'E', 'T', 'S', 'C', 'A', 'P', 'E', '2', '.', '0', 3, 1, 0, 0, 0 };
    putn(g, loop, sizeof loop);                  /* loop forever */
    return g->err ? (gif_close(g), (gif_t *)0) : g;
}

/* ---- LZW ---------------------------------------------------------------------------------------------------- */
typedef struct {
    gif_t *g;
    uint8_t block[256];
    unsigned nblock;
    uint32_t bits, nbits;
} bitout_t;

static void flush_block(bitout_t *o)
{
    if (!o->nblock) return;
    put8(o->g, o->nblock);
    putn(o->g, o->block, o->nblock);
    o->nblock = 0;
}

static void put_code(bitout_t *o, unsigned code, unsigned width)
{
    o->bits |= (uint32_t)code << o->nbits;
    o->nbits += width;
    while (o->nbits >= 8) {
        o->block[o->nblock++] = (uint8_t)o->bits;
        o->bits >>= 8;
        o->nbits -= 8;
        if (o->nblock == 255) flush_block(o);
    }
}

#define HASH_SIZE 5003                           /* prime, larger than the 4096 codes */

static void lzw(gif_t *g, const uint8_t *idx, size_t n)
{
    const unsigned min = 8, clear = 1u << min, eoi = clear + 1;
    static int32_t key[HASH_SIZE];
    static uint16_t val[HASH_SIZE];
    bitout_t o = { .g = g };
    put8(g, min);
    unsigned width = min + 1, next = eoi + 1;
    memset(key, 0xFF, sizeof key);
    put_code(&o, clear, width);
    unsigned cur = idx[0];
    for (size_t i = 1; i < n; i++) {
        unsigned c = idx[i];
        int32_t k = (int32_t)(cur << 8 | c);
        unsigned h = (unsigned)k % HASH_SIZE;
        while (key[h] != -1 && key[h] != k) h = (h + 1) % HASH_SIZE;
        if (key[h] == k) { cur = val[h]; continue; }
        put_code(&o, cur, width);
        if (next < 4096) {
            key[h] = k;
            val[h] = (uint16_t)next;
            if (next == (1u << width) && width < 12) width++;
            next++;
        } else {                                 /* table full: start over */
            put_code(&o, clear, width);
            memset(key, 0xFF, sizeof key);
            width = min + 1;
            next = eoi + 1;
        }
        cur = c;
    }
    put_code(&o, cur, width);
    put_code(&o, eoi, width);
    if (o.nbits) { o.block[o.nblock++] = (uint8_t)o.bits; if (o.nblock == 255) flush_block(&o); }
    flush_block(&o);
    put8(g, 0);                                  /* block terminator */
}

/* ---- frames --------------------------------------------------------------------------------------------------- */
int gif_frame(gif_t *g, const uint32_t *rgb, unsigned cs)
{
    unsigned x0 = g->w, y0 = g->h, x1 = 0, y1 = 0;
    for (unsigned y = 0; y < g->h; y++)          /* the changed rectangle (the whole frame for the first one) */
        for (unsigned x = 0; x < g->w; x++)
            if (!g->nframes || ((rgb[y * g->w + x] ^ g->prev[y * g->w + x]) & 0xFFFFFF)) {
                if (x < x0) x0 = x;
                if (x > x1) x1 = x;
                if (y < y0) y0 = y;
                if (y > y1) y1 = y;
            }
    if (x0 > x1) { x0 = y0 = 0; x1 = y1 = 0; }   /* nothing changed: a 1-pixel frame carries the delay */
    unsigned rw = x1 - x0 + 1, rh = y1 - y0 + 1;
    uint8_t *idx = malloc((size_t)rw * rh);
    uint32_t pal[256];
    unsigned npal = 0;
    if (!idx) return -1;
    bool exact = true;
    for (unsigned y = 0; y < rh && exact; y++)   /* exact colours if they fit in 256 */
        for (unsigned x = 0; x < rw; x++) {
            uint32_t c = rgb[(y0 + y) * g->w + x0 + x] & 0xFFFFFF;
            unsigned k = 0;
            while (k < npal && pal[k] != c) k++;
            if (k == npal) {
                if (npal == 256) { exact = false; break; }
                pal[npal++] = c;
            }
            idx[y * rw + x] = (uint8_t)k;
        }
    if (!exact) {                                /* a 6x7x6 colour cube (252 colours) */
        npal = 252;
        for (unsigned r = 0; r < 6; r++)
            for (unsigned gr = 0; gr < 7; gr++)
                for (unsigned b = 0; b < 6; b++)
                    pal[r * 42 + gr * 6 + b] = (r * 51u) << 16 | (gr * 255u / 6) << 8 | b * 51u;
        for (unsigned y = 0; y < rh; y++)
            for (unsigned x = 0; x < rw; x++) {
                uint32_t c = rgb[(y0 + y) * g->w + x0 + x];
                unsigned r = (c >> 16) & 255, gr = (c >> 8) & 255, b = c & 255;
                idx[y * rw + x] = (uint8_t)((r * 5 + 127) / 255 * 42 + (gr * 6 + 127) / 255 * 6 + (b * 5 + 127) / 255);
            }
    }
    unsigned bits = 1;
    while ((1u << bits) < npal) bits++;
    static const uint8_t gce_head[] = { 0x21, 0xF9, 4, 0x04 };   /* disposal 1: keep the previous frame */
    putn(g, gce_head, sizeof gce_head);
    put16(g, cs ? cs : 1);
    put8(g, 0); put8(g, 0);
    put8(g, 0x2C);
    put16(g, x0); put16(g, y0); put16(g, rw); put16(g, rh);
    put8(g, 0x80 | (bits - 1));                  /* local colour table of 2^bits entries */
    for (unsigned k = 0; k < (1u << bits); k++) {
        uint32_t c = k < npal ? pal[k] : 0;
        put8(g, c >> 16); put8(g, c >> 8); put8(g, c);
    }
    lzw(g, idx, (size_t)rw * rh);
    free(idx);
    memcpy(g->prev, rgb, (size_t)g->w * g->h * sizeof *rgb);
    g->nframes++;
    return g->err ? -1 : 0;
}

unsigned gif_frames(const gif_t *g) { return g->nframes; }

int gif_close(gif_t *g)
{
    if (!g) return -1;
    put8(g, 0x3B);
    int err = g->err;
    if (fclose(g->f)) err = 1;
    free(g->prev);
    free(g);
    return err ? -1 : 0;
}
