/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * A small Monkey's Audio (.ape) encoder for the emulator's tests: 16- or 24-bit stereo or mono PCM from a WAV file,
 * file versions 3970 and 3990, compression levels 1000 to 5000 (the NN filters of levels 2000-5000 are what
 * core B's HIFIACC accelerates). It runs each decoder stage backwards, so its output decodes exactly with any
 * decoder of the format (check_official.py compares it with ffmpeg's first). Not a general-purpose encoder:
 * the compression is poor next to Monkey's Audio's own, and it keeps no peak level, MD5 or tag. Own code.
 *
 *   apeenc [-l LEVEL] [-v VERSION] [-b BLOCKS_PER_FRAME] in.wav out.ape
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SIGNOF(x) (((x) < 0) - ((x) > 0))        /* the format's sign: -1 for positive values */

static void die(const char *m) { fprintf(stderr, "apeenc: %s\n", m); exit(1); }

/* ---- output buffer ------------------------------------------------------------------------------ */
typedef struct { uint8_t *b; size_t n, cap; } buf_t;

static void put(buf_t *o, uint8_t c)
{
    if (o->n == o->cap) {
        o->cap = o->cap ? o->cap * 2 : 1 << 16;
        if (!(o->b = realloc(o->b, o->cap))) die("out of memory");
    }
    o->b[o->n++] = c;
}

/* ---- range coder: 31-bit window, the decoder reads one ignored byte and then the stream ---------- */
#define TOP (1u << 31)
#define BOTTOM (TOP >> 8)

typedef struct { uint32_t low, range, cache; unsigned pending; buf_t *out; } rc_t;

static void rc_shift(rc_t *r)
{
    if (r->low < (0xFFu << 23) || r->low >= TOP) {
        uint32_t carry = r->low >> 31;
        put(r->out, (uint8_t)(r->cache + carry));
        for (; r->pending; r->pending--) put(r->out, (uint8_t)(0xFF + carry));
        r->cache = (r->low >> 23) & 0xFF;
    } else
        r->pending++;
    r->low = (r->low & 0x7FFFFF) << 8;
}

static void rc_norm(rc_t *r)
{
    while (r->range <= BOTTOM) {
        rc_shift(r);
        r->range <<= 8;
    }
}

static void rc_shifted(rc_t *r, unsigned shift, uint32_t start, uint32_t width)
{
    rc_norm(r);
    uint32_t t = r->range >> shift;
    r->low += t * start;
    r->range = t * width;
}

static void rc_freq(rc_t *r, uint32_t total, uint32_t v)
{
    rc_norm(r);
    uint32_t t = r->range / total;
    r->low += t * v;
    r->range = t;
}

static void rc_finish(rc_t *r)
{
    rc_norm(r);
    for (int i = 0; i < 6; i++) rc_shift(r);     /* the whole of low, then the byte still cached */
}

/* ---- entropy coding ------------------------------------------------------------------------------- */
static const uint16_t counts_3970[22] = {
    0, 14824, 28224, 39348, 47855, 53994, 58171, 60926, 62682, 63786, 64463,
    64878, 65126, 65276, 65365, 65419, 65450, 65469, 65480, 65487, 65491, 65493 };
static const uint16_t counts_3980[22] = {
    0, 19578, 36160, 48417, 56323, 60899, 63265, 64435, 64971, 65232, 65351,
    65416, 65447, 65466, 65476, 65482, 65485, 65488, 65490, 65491, 65492, 65493 };

typedef struct { uint32_t k, ksum; } rice_t;

static void rice_update(rice_t *r, uint32_t x)
{
    uint32_t lim = r->k ? 1u << (r->k + 4) : 0;
    r->ksum += (x + 1) / 2 - ((r->ksum + 16) >> 5);
    if (r->ksum < lim) r->k--;
    else if (r->ksum >= (1u << (r->k + 5)) && r->k < 24) r->k++;
}

static void put_symbol(rc_t *r, const uint16_t *counts, uint32_t s)   /* 0..63; 63 = escape */
{
    if (s <= 20) rc_shifted(r, 16, counts[s], counts[s + 1] - counts[s]);
    else rc_shifted(r, 16, s + 65535 - 63, 1);
}

static void put_value(rc_t *r, rice_t *rice, int32_t v, int version)
{
    uint32_t x = v > 0 ? 2u * (uint32_t)v - 1 : (uint32_t)(-(int64_t)v) * 2u;
    if (version >= 3990) {
        uint32_t pivot = rice->ksum >> 5 ? rice->ksum >> 5 : 1, over = x / pivot, base = x % pivot;
        if (over >= 63) {
            put_symbol(r, counts_3980, 63);
            rc_shifted(r, 16, over >> 16, 1);
            rc_shifted(r, 16, over & 0xFFFF, 1);
        } else
            put_symbol(r, counts_3980, over);
        if (pivot < 0x10000)
            rc_freq(r, pivot, base);
        else {
            unsigned bbits = 0;
            while ((pivot >> bbits) & ~0xFFFFu) bbits++;
            rc_freq(r, (pivot >> bbits) + 1, base >> bbits);
            rc_freq(r, 1u << bbits, base & ((1u << bbits) - 1));
        }
    } else {                                     /* 3930..3989 */
        uint32_t k = rice->k < 1 ? 0 : rice->k - 1, over = x >> k;
        if (over >= 63) {
            put_symbol(r, counts_3970, 63);
            k = 0;
            while (k < 31 && (x >> k)) k++;
            rc_shifted(r, 5, k, 1);
        } else {
            put_symbol(r, counts_3970, over);
            x &= k >= 32 ? ~0u : (1u << k) - 1;
        }
        if (k <= 16)
            rc_shifted(r, k, x, 1);
        else {
            rc_shifted(r, 16, x & 0xFFFF, 1);
            rc_shifted(r, k - 16, x >> 16, 1);
        }
        x = v > 0 ? 2u * (uint32_t)v - 1 : (uint32_t)(-(int64_t)v) * 2u;
    }
    rice_update(rice, x);
}

/* ---- NN filters ----------------------------------------------------------------------------------- */
#define NN_SLACK 512

typedef struct {
    int order, shift;
    int16_t *coef, *delay, *adapt;               /* delay / adapt: windows of the last `order` values */
    int16_t *dbuf, *abuf;
    int pos;                                     /* the next value goes to [pos] of both buffers */
    int32_t avg;
} nn_t;

static void nn_init(nn_t *f, int order, int shift)
{
    f->order = order;
    f->shift = shift;
    f->coef = calloc(order, 2);
    f->dbuf = calloc(order + NN_SLACK, 2);
    f->abuf = calloc(order + NN_SLACK, 2);
    if (!f->coef || !f->dbuf || !f->abuf) die("out of memory");
}

static void nn_reset(nn_t *f)
{
    memset(f->coef, 0, f->order * 2);
    memset(f->dbuf, 0, (f->order + NN_SLACK) * 2);
    memset(f->abuf, 0, (f->order + NN_SLACK) * 2);
    f->pos = f->order;
    f->avg = 0;
}

/* output = input + rounded dot product; given the output, returns the input */
static int32_t nn_unfilter(nn_t *f, int32_t out, int version)
{
    const int16_t *d = f->dbuf + f->pos - f->order, *a = f->abuf + f->pos - f->order;
    uint32_t dot = 0;
    for (int k = 0; k < f->order; k++) dot += (uint32_t)(f->coef[k] * d[k]);
    int32_t pred = (int32_t)(((int64_t)(int32_t)dot + (1ll << (f->shift - 1))) >> f->shift);
    int32_t in = (int32_t)((uint32_t)out - (uint32_t)pred);
    int s = SIGNOF(in);
    for (int k = 0; k < f->order; k++) f->coef[k] = (int16_t)(f->coef[k] + s * a[k]);
    int16_t *ap = f->abuf + f->pos;
    f->dbuf[f->pos] = out > 32767 ? 32767 : out < -32768 ? -32768 : (int16_t)out;
    if (version >= 3980) {
        uint32_t m = out < 0 ? (uint32_t)-(int64_t)out : (uint32_t)out;
        *ap = m ? (int16_t)(SIGNOF(out) * (8 << ((m > f->avg * 3ll) + (m > (uint32_t)(f->avg + f->avg / 3))))) : 0;
        f->avg += (int32_t)(m - (uint32_t)f->avg) / 16;
        ap[-1] >>= 1; ap[-2] >>= 1; ap[-8] >>= 1;
    } else {
        *ap = out == 0 ? 0 : (int16_t)(((out >> 28) & 8) - 4);
        ap[-4] >>= 1; ap[-8] >>= 1;
    }
    if (++f->pos == f->order + NN_SLACK) {
        memmove(f->dbuf, f->dbuf + NN_SLACK, f->order * 2);
        memmove(f->abuf, f->abuf + NN_SLACK, f->order * 2);
        f->pos = f->order;
    }
    return in;
}

/* ---- predictor (3950 and later) --------------------------------------------------------------------- */
#define PRED_HIST 512
#define PRED_SIZE 50
#define YDELAYA 50
#define YDELAYB 42
#define XDELAYA 34
#define XDELAYB 26
#define YADAPTA 18
#define XADAPTA 14
#define YADAPTB 10
#define XADAPTB 5

typedef struct {
    int32_t hist[PRED_HIST + PRED_SIZE], *buf;
    int32_t lastA[2], filterA[2], filterB[2], cA[2][4], cB[2][5];
} pred_t;

static void pred_reset(pred_t *p)
{
    static const int32_t init_a[4] = { 360, 317, -109, 98 };
    memset(p, 0, sizeof *p);
    p->buf = p->hist;
    memcpy(p->cA[0], init_a, sizeof init_a);
    memcpy(p->cA[1], init_a, sizeof init_a);
}

static int32_t asr(int32_t v, int n) { return v >> n; }   /* arithmetic on every compiler we use */

/* given the predictor's output, returns its input (stereo channel f: 0 = Y, 1 = X) */
static int32_t pred_unstep(pred_t *p, int32_t out, int f, int dA, int dB, int aA, int aB)
{
    int32_t *b = p->buf;
    b[dA] = p->lastA[f];
    b[aA] = SIGNOF(b[dA]);
    b[dA - 1] = (int32_t)((uint32_t)b[dA] - (uint32_t)b[dA - 1]);
    b[aA - 1] = SIGNOF(b[dA - 1]);
    uint32_t pa = 0, pb = 0;
    for (int i = 0; i < 4; i++) pa += (uint32_t)b[dA - i] * (uint32_t)p->cA[f][i];
    b[dB] = (int32_t)((uint32_t)p->filterA[f ^ 1] - (uint32_t)asr((int32_t)((uint32_t)p->filterB[f] * 31u), 5));
    b[aB] = SIGNOF(b[dB]);
    b[dB - 1] = (int32_t)((uint32_t)b[dB] - (uint32_t)b[dB - 1]);
    b[aB - 1] = SIGNOF(b[dB - 1]);
    p->filterB[f] = p->filterA[f ^ 1];
    for (int i = 0; i < 5; i++) pb += (uint32_t)b[dB - i] * (uint32_t)p->cB[f][i];
    int32_t corr = asr((int32_t)(pa + (uint32_t)asr((int32_t)pb, 1)), 10);
    int32_t lastA = (int32_t)((uint32_t)out - (uint32_t)asr((int32_t)((uint32_t)p->filterA[f] * 31u), 5));
    int32_t in = (int32_t)((uint32_t)lastA - (uint32_t)corr);
    p->lastA[f] = lastA;
    p->filterA[f] = out;
    int s = SIGNOF(in);
    for (int i = 0; i < 4; i++) p->cA[f][i] += b[aA - i] * s;
    for (int i = 0; i < 5; i++) p->cB[f][i] += b[aB - i] * s;
    return in;
}

static void pred_next(pred_t *p)
{
    if (++p->buf == p->hist + PRED_HIST) {
        memmove(p->hist, p->buf, PRED_SIZE * sizeof *p->hist);
        p->buf = p->hist;
    }
}

/* mono: the A stage only */
static int32_t pred_unstep_mono(pred_t *p, int32_t out)
{
    int32_t *b = p->buf;
    b[YDELAYA] = p->lastA[0];
    b[YDELAYA - 1] = (int32_t)((uint32_t)b[YDELAYA] - (uint32_t)b[YDELAYA - 1]);
    uint32_t pa = 0;
    for (int i = 0; i < 4; i++) pa += (uint32_t)b[YDELAYA - i] * (uint32_t)p->cA[0][i];
    int32_t cur = (int32_t)((uint32_t)out - (uint32_t)asr((int32_t)((uint32_t)p->filterA[0] * 31u), 5));
    int32_t in = (int32_t)((uint32_t)cur - (uint32_t)asr((int32_t)pa, 10));
    b[YADAPTA] = SIGNOF(b[YDELAYA]);
    b[YADAPTA - 1] = SIGNOF(b[YDELAYA - 1]);
    int s = SIGNOF(in);
    for (int i = 0; i < 4; i++) p->cA[0][i] += b[YADAPTA - i] * s;
    p->lastA[0] = cur;
    p->filterA[0] = out;
    return in;
}

/* ---- CRC-32 (IEEE, as zlib) ------------------------------------------------------------------------ */
static uint32_t crc32_update(uint32_t c, const uint8_t *p, size_t n)
{
    static uint32_t t[256];
    if (!t[1])
        for (uint32_t i = 0; i < 256; i++) {
            uint32_t x = i;
            for (int k = 0; k < 8; k++) x = x & 1 ? 0xEDB88320u ^ (x >> 1) : x >> 1;
            t[i] = x;
        }
    while (n--) c = t[(c ^ *p++) & 0xFF] ^ (c >> 8);
    return c;
}

/* ---- WAV input ---------------------------------------------------------------------------------- */
static uint32_t rd32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }
static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }

static int32_t sample(const uint8_t *p, int bps)
{
    return bps == 2 ? (int16_t)rd16(p) : (int32_t)((uint32_t)(p[0] | p[1] << 8 | p[2] << 16) << 8) >> 8;
}

static void w16(buf_t *o, uint32_t v) { put(o, v & 0xFF); put(o, (v >> 8) & 0xFF); }
static void w32(buf_t *o, uint32_t v) { w16(o, v & 0xFFFF); w16(o, v >> 16); }

int main(int argc, char **argv)
{
    int level = 2000, version = 3990;
    long bpf = 0;
    int i = 1;
    for (; i + 1 < argc && argv[i][0] == '-'; i += 2) {
        if (!strcmp(argv[i], "-l")) level = atoi(argv[i + 1]);
        else if (!strcmp(argv[i], "-v")) version = atoi(argv[i + 1]);
        else if (!strcmp(argv[i], "-b")) bpf = atol(argv[i + 1]);
        else die("usage: apeenc [-l LEVEL] [-v 3970|3990] [-b BLOCKS_PER_FRAME] in.wav out.ape");
    }
    if (argc - i != 2) die("usage: apeenc [-l LEVEL] [-v 3970|3990] [-b BLOCKS_PER_FRAME] in.wav out.ape");
    if (level % 1000 || level < 1000 || level > 5000) die("level: 1000, 2000, 3000, 4000 or 5000");
    if (version != 3970 && version != 3990) die("version: 3970 or 3990");
    if (version < 3980 && level == 5000) die("level 5000 needs version 3990 here");
    if (!bpf) bpf = 73728 * 4;
    if (version < 3980 && bpf != 73728 * 4) die("-b: version 3970 has a fixed frame size");

    FILE *in = fopen(argv[i], "rb");
    if (!in) die("cannot open the input");
    fseek(in, 0, SEEK_END);
    long isz = ftell(in);
    fseek(in, 0, SEEK_SET);
    uint8_t *w = malloc(isz);
    if (!w || fread(w, 1, isz, in) != (size_t)isz) die("cannot read the input");
    fclose(in);
    if (isz < 12 || memcmp(w, "RIFF", 4) || memcmp(w + 8, "WAVE", 4)) die("not a WAV file");
    int ch = 0, bits = 0;
    uint32_t rate = 0;
    const uint8_t *pcm = NULL;
    uint32_t pcm_len = 0;
    for (long o = 12; o + 8 <= isz;) {
        uint32_t len = rd32(w + o + 4);
        if (!memcmp(w + o, "fmt ", 4) && len >= 16) {
            if (rd16(w + o + 8) != 1 && rd16(w + o + 8) != 0xFFFE) die("PCM WAV only");   /* or extensible */
            ch = rd16(w + o + 10);
            rate = rd32(w + o + 12);
            bits = rd16(w + o + 22);
        } else if (!memcmp(w + o, "data", 4)) {
            pcm = w + o + 8;
            pcm_len = len > (uint32_t)(isz - o - 8) ? (uint32_t)(isz - o - 8) : len;
        }
        o += 8 + len + (len & 1);
    }
    if (!pcm || (bits != 16 && bits != 24) || (ch != 1 && ch != 2)) die("16- or 24-bit mono or stereo PCM only");
    const int bps = bits / 8, fsz = bps * ch;     /* bytes per sample, per block (all channels) */
    uint32_t nblocks = pcm_len / fsz;
    if (!nblocks) die("no samples");
    uint32_t frames = (uint32_t)((nblocks + bpf - 1) / bpf), last = nblocks - (frames - 1) * (uint32_t)bpf;

    static const int orders[5][3] = { { 0 }, { 16 }, { 64 }, { 32, 256 }, { 16, 256, 1280 } };
    static const int shifts[5][3] = { { 0 }, { 11 }, { 11 }, { 10, 13 }, { 11, 13, 15 } };
    int fs = level / 1000 - 1, nf = 0;
    nn_t nn[2][3];
    for (int k = 0; k < 3 && orders[fs][k]; k++, nf++)
        for (int c = 0; c < 2; c++) nn_init(&nn[c][k], orders[fs][k], shifts[fs][k]);
    pred_t pred;
    int32_t *chan[2];
    for (int c = 0; c < 2; c++)
        if (!(chan[c] = malloc((size_t)bpf * 4))) die("out of memory");

    buf_t data = { 0 };
    uint32_t *fpos = calloc(frames, 4);
    for (uint32_t fr = 0; fr < frames; fr++) {
        uint32_t n = fr + 1 == frames ? last : (uint32_t)bpf;
        const uint8_t *src = pcm + (size_t)fr * bpf * fsz;
        fpos[fr] = (uint32_t)data.n;
        uint32_t crc = ~crc32_update(0xFFFFFFFFu, src, (size_t)n * fsz);
        for (uint32_t s = 0; s < n; s++) {       /* the decoder's last step (stereo: Y = R - L, X = L + Y / 2) */
            int32_t l = sample(src + (size_t)s * fsz, bps);
            if (ch == 1) { chan[0][s] = l; continue; }
            int32_t r = sample(src + (size_t)s * fsz + bps, bps), y = r - l;
            chan[0][s] = y;
            chan[1][s] = l + y / 2;
        }
        pred_reset(&pred);
        for (uint32_t s = 0; s < n; s++) {
            if (ch == 1) chan[0][s] = pred_unstep_mono(&pred, chan[0][s]);
            else {
                chan[0][s] = pred_unstep(&pred, chan[0][s], 0, YDELAYA, YDELAYB, YADAPTA, YADAPTB);
                chan[1][s] = pred_unstep(&pred, chan[1][s], 1, XDELAYA, XDELAYB, XADAPTA, XADAPTB);
            }
            pred_next(&pred);
        }
        for (int k = nf - 1; k >= 0; k--)        /* the decoder runs the smallest filter first */
            for (int c = 0; c < ch; c++) {
                nn_reset(&nn[c][k]);
                for (uint32_t s = 0; s < n; s++) chan[c][s] = nn_unfilter(&nn[c][k], chan[c][s], version);
            }
        buf_t fb = { 0 };
        uint32_t stored = crc >> 1;
        for (int k = 3; k >= 0; k--) put(&fb, (stored >> (8 * k)) & 0xFF);
        rc_t rc = { .low = 0, .range = TOP, .cache = 0, .pending = 0, .out = &fb };
        rice_t ry = { 10, 16 << 10 }, rx = { 10, 16 << 10 };
        for (uint32_t s = 0; s < n; s++) {
            put_value(&rc, &ry, chan[0][s], version);
            if (ch == 2) put_value(&rc, &rx, chan[1][s], version);
        }
        rc_finish(&rc);
        for (int k = 0; k < 4; k++) put(&fb, 0);
        while (fb.n & 3) put(&fb, 0);
        for (size_t o = 0; o < fb.n; o += 4)     /* stored as little-endian 32-bit words, read MSB first */
            for (int k = 3; k >= 0; k--) put(&data, fb.b[o + k]);
        free(fb.b);
    }

    buf_t out = { 0 };
    uint32_t wavhdr = 44, seek = frames * 4;
    uint32_t head = version >= 3980 ? 52 + 24 : 32, first = head + seek + wavhdr;
    put(&out, 'M'); put(&out, 'A'); put(&out, 'C'); put(&out, ' ');
    w16(&out, version);
    if (version >= 3980) {
        w16(&out, 0);
        w32(&out, 52); w32(&out, 24); w32(&out, seek); w32(&out, wavhdr);
        w32(&out, (uint32_t)data.n); w32(&out, 0); w32(&out, 0);
        for (int k = 0; k < 16; k++) put(&out, 0);
        w16(&out, level); w16(&out, 0); w32(&out, (uint32_t)bpf); w32(&out, last); w32(&out, frames);
        w16(&out, bits); w16(&out, ch); w32(&out, rate);
    } else {
        w16(&out, level); w16(&out, 2 /* CRC */ | (bits == 24 ? 8 /* 24-bit */ : 0)); w16(&out, ch); w32(&out, rate);
        w32(&out, wavhdr); w32(&out, 0); w32(&out, frames); w32(&out, last);
    }
    buf_t wh = { 0 };
    put(&wh, 'R'); put(&wh, 'I'); put(&wh, 'F'); put(&wh, 'F'); w32(&wh, 36 + nblocks * fsz);
    put(&wh, 'W'); put(&wh, 'A'); put(&wh, 'V'); put(&wh, 'E');
    put(&wh, 'f'); put(&wh, 'm'); put(&wh, 't'); put(&wh, ' '); w32(&wh, 16);
    w16(&wh, 1); w16(&wh, ch); w32(&wh, rate); w32(&wh, rate * fsz); w16(&wh, fsz); w16(&wh, bits);
    put(&wh, 'd'); put(&wh, 'a'); put(&wh, 't'); put(&wh, 'a'); w32(&wh, nblocks * fsz);
    if (version >= 3980) {                       /* descriptor, header, seek table, WAV header, frames */
        for (uint32_t fr = 0; fr < frames; fr++) w32(&out, first + fpos[fr]);
        for (size_t k = 0; k < wh.n; k++) put(&out, wh.b[k]);
    } else {                                     /* header, WAV header, seek table, frames */
        for (size_t k = 0; k < wh.n; k++) put(&out, wh.b[k]);
        for (uint32_t fr = 0; fr < frames; fr++) w32(&out, first + fpos[fr]);
    }
    for (size_t k = 0; k < data.n; k++) put(&out, data.b[k]);

    FILE *o = fopen(argv[i + 1], "wb");
    if (!o || fwrite(out.b, 1, out.n, o) != out.n || fclose(o)) die("cannot write the output");
    return 0;
}
