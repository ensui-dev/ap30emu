/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include "disk.h"
#include "../state.h"
#include "../util/compat.h"

#define CHUNK_SECT   128u                        /* 64 KiB */
#define CHUNK_BYTES  (CHUNK_SECT * SECTOR)
#define LEAF         1024u                       /* chunks per leaf table (64 MiB) */

typedef struct layer {
    uint8_t ***leaf;                             /* leaf[i][j] = chunk i*LEAF+j or NULL */
    uint64_t nleaf, nchunks;
} layer_t;

typedef struct extent {
    uint64_t start, n, file_off;
    int fd;
    char path[256];
} extent_t;

typedef struct erased { uint64_t start, n, fill; } erased_t;

struct disk {
    char name[32];
    uint64_t nsect;
    layer_t overlay, synth;
    extent_t *ext;
    unsigned next, ext_cap;
    erased_t *er;                                /* hides synth and extents; of two that overlap the later one counts */
    unsigned ner;
};

static void layer_init(layer_t *l, uint64_t nsect)
{
    uint64_t chunks = (nsect + CHUNK_SECT - 1) / CHUNK_SECT;
    l->nleaf = (chunks + LEAF - 1) / LEAF;
    l->leaf = calloc(l->nleaf ? l->nleaf : 1, sizeof *l->leaf);
    l->nchunks = 0;
}

static void layer_free(layer_t *l)
{
    for (uint64_t i = 0; i < l->nleaf; i++) {
        if (!l->leaf[i]) continue;
        for (unsigned j = 0; j < LEAF; j++) free(l->leaf[i][j]);
        free(l->leaf[i]);
    }
    free(l->leaf);
}

static uint8_t *layer_chunk(const layer_t *l, uint64_t chunk)
{
    uint8_t **lf = l->leaf[chunk / LEAF];
    return lf ? lf[chunk % LEAF] : 0;
}

static uint8_t **layer_slot(layer_t *l, uint64_t chunk)
{
    uint8_t ***lf = &l->leaf[chunk / LEAF];
    if (!*lf) *lf = calloc(LEAF, sizeof **lf);
    return &(*lf)[chunk % LEAF];
}

disk_t *disk_new(const char *name, uint64_t nsect)
{
    disk_t *d = calloc(1, sizeof *d);
    snprintf(d->name, sizeof d->name, "%s", name);
    d->nsect = nsect;
    layer_init(&d->overlay, nsect);
    layer_init(&d->synth, nsect);
    return d;
}

void disk_free(disk_t *d)
{
    if (!d) return;
    layer_free(&d->overlay);
    layer_free(&d->synth);
    for (unsigned i = 0; i < d->next; i++) compat_close(d->ext[i].fd);
    free(d->er);
    free(d->ext);
    free(d);
}

uint64_t disk_sectors(const disk_t *d) { return d->nsect; }
const char *disk_name(const disk_t *d) { return d->name; }

int disk_add_file(disk_t *d, uint64_t start, const char *path, uint64_t file_off, uint64_t nsect, char *err, int errlen)
{
    if (d->next == d->ext_cap) {
        d->ext_cap = d->ext_cap ? 2 * d->ext_cap : 8;
        d->ext = realloc(d->ext, d->ext_cap * sizeof *d->ext);
    }
    int fd = compat_open_read(path);
    if (fd < 0) { snprintf(err, (size_t)errlen, "%s: %s", path, strerror(errno)); return -1; }
    int64_t fsz = compat_file_size(fd);
    uint64_t size = fsz > 0 ? (uint64_t)fsz : 0;
    uint64_t avail = size > file_off ? (size - file_off + SECTOR - 1) / SECTOR : 0;
    if (nsect == 0 || nsect > avail) nsect = avail;
    if (start + nsect > d->nsect) nsect = start < d->nsect ? d->nsect - start : 0;
    extent_t *e = &d->ext[d->next++];
    e->start = start; e->n = nsect; e->file_off = file_off; e->fd = fd;
    snprintf(e->path, sizeof e->path, "%s", path);
    return 0;
}

/* synth chunks carry a 128-bit mask after the data: which sectors were generated (the others fall through
 * to the file extents, which may be added later) */
#define SYNTH_BYTES (CHUNK_BYTES + CHUNK_SECT / 8)
static bool synth_has(const uint8_t *c, unsigned s) { return (c[CHUNK_BYTES + s / 8] >> (s % 8)) & 1; }

static const erased_t *erased_at(const disk_t *d, uint64_t lba)
{
    for (unsigned i = d->ner; i-- > 0; )
        if (lba - d->er[i].start < d->er[i].n) return &d->er[i];
    return 0;
}

static void erased_add(disk_t *d, erased_t e)
{
    unsigned k = 0;
    for (unsigned i = 0; i < d->ner; i++)        /* those it covers go */
        if (d->er[i].start < e.start || d->er[i].start + d->er[i].n > e.start + e.n) d->er[k++] = d->er[i];
    d->ner = k;
    erased_t *l = k ? &d->er[k - 1] : 0;
    if (l && l->fill == e.fill && l->start + l->n == e.start) { l->n += e.n; return; }   /* a long stretch in pieces */
    erased_t *p = realloc(d->er, (k + 1) * sizeof *p);
    if (!p) abort();
    d->er = p;
    d->er[d->ner++] = e;
}

/* one sector from the layers below the overlay */
static void base_read(disk_t *d, uint64_t lba, uint8_t *buf)
{
    const erased_t *x = erased_at(d, lba);
    if (x) { memset(buf, (int)x->fill, SECTOR); return; }
    uint8_t *c = layer_chunk(&d->synth, lba / CHUNK_SECT);
    if (c && synth_has(c, (unsigned)(lba % CHUNK_SECT))) { memcpy(buf, c + (lba % CHUNK_SECT) * SECTOR, SECTOR); return; }
    for (int i = (int)d->next - 1; i >= 0; i--) {
        extent_t *e = &d->ext[i];
        if (lba < e->start || lba >= e->start + e->n) continue;
        int64_t r = compat_pread(e->fd, buf, SECTOR, e->file_off + (lba - e->start) * SECTOR);
        if (r < (int64_t)SECTOR) memset(buf + (r > 0 ? r : 0), 0, SECTOR - (size_t)(r > 0 ? r : 0));
        return;
    }
    memset(buf, 0, SECTOR);
}

static void fill_chunk(disk_t *d, uint8_t *c, uint64_t chunk, bool from_base)
{
    for (unsigned s = 0; s < CHUNK_SECT; s++) {
        uint64_t lba = chunk * CHUNK_SECT + s;
        if (lba >= d->nsect) { memset(c + s * SECTOR, 0, SECTOR); continue; }
        if (from_base) base_read(d, lba, c + s * SECTOR);
        else memset(c + s * SECTOR, 0, SECTOR);
    }
}

void disk_synth_write(disk_t *d, uint64_t lba, const void *buf, unsigned n)
{
    const uint8_t *p = buf;
    for (unsigned i = 0; i < n && lba + i < d->nsect; i++) {
        uint64_t s = lba + i;
        uint8_t **slot = layer_slot(&d->synth, s / CHUNK_SECT);
        if (!*slot) {
            *slot = calloc(1, SYNTH_BYTES);
            d->synth.nchunks++;
        }
        unsigned k = (unsigned)(s % CHUNK_SECT);
        memcpy(*slot + k * SECTOR, p + (size_t)i * SECTOR, SECTOR);
        (*slot)[CHUNK_BYTES + k / 8] |= (uint8_t)(1u << (k % 8));
    }
}

void disk_read(disk_t *d, uint64_t lba, void *buf, unsigned n)
{
    uint8_t *p = buf;
    for (unsigned i = 0; i < n; i++, p += SECTOR) {
        uint64_t s = lba + i;
        if (s >= d->nsect) { memset(p, 0, SECTOR); continue; }
        uint8_t *c = layer_chunk(&d->overlay, s / CHUNK_SECT);
        if (c) memcpy(p, c + (s % CHUNK_SECT) * SECTOR, SECTOR);
        else base_read(d, s, p);
    }
}

void disk_write(disk_t *d, uint64_t lba, const void *buf, unsigned n)
{
    const uint8_t *p = buf;
    for (unsigned i = 0; i < n; i++, p += SECTOR) {
        uint64_t s = lba + i;
        if (s >= d->nsect) continue;
        uint8_t **slot = layer_slot(&d->overlay, s / CHUNK_SECT);
        if (!*slot) {
            *slot = malloc(CHUNK_BYTES);
            fill_chunk(d, *slot, s / CHUNK_SECT, true);
            d->overlay.nchunks++;
        }
        memcpy(*slot + (s % CHUNK_SECT) * SECTOR, p, SECTOR);
    }
}

void disk_erase(disk_t *d, uint64_t lba, uint64_t n, uint8_t fill)
{
    if (lba >= d->nsect) return;
    if (n > d->nsect - lba) n = d->nsect - lba;
    if (!n) return;
    for (uint64_t c = lba / CHUNK_SECT; c <= (lba + n - 1) / CHUNK_SECT; c++) {
        uint8_t **lf = d->overlay.leaf[c / LEAF];
        if (!lf) { c |= LEAF - 1; continue; }    /* nothing written in all of these */
        uint8_t *k = lf[c % LEAF];
        if (!k) continue;
        uint64_t a = c * CHUNK_SECT, from = lba > a ? lba - a : 0, to = lba + n - a < CHUNK_SECT ? lba + n - a : CHUNK_SECT;
        if (!from && to == CHUNK_SECT) { free(k); lf[c % LEAF] = 0; d->overlay.nchunks--; }
        else memset(k + from * SECTOR, fill, (to - from) * SECTOR);
    }
    erased_add(d, (erased_t){ lba, n, fill });
}

bool disk_written(disk_t *d, uint64_t lba)
{
    if (lba >= d->nsect) return false;
    if (layer_chunk(&d->overlay, lba / CHUNK_SECT)) return true;
    if (erased_at(d, lba)) return false;
    uint8_t *c = layer_chunk(&d->synth, lba / CHUNK_SECT), buf[SECTOR];
    if (c && synth_has(c, (unsigned)(lba % CHUNK_SECT))) return true;
    for (int i = (int)d->next - 1; i >= 0; i--) {
        const extent_t *e = &d->ext[i];
        if (lba < e->start || lba >= e->start + e->n) continue;
        if (e->start) return true;               /* a file on the card, not an image of it */
        for (uint64_t s = lba & ~7ull; s < (lba | 7) + 1; s++) {
            disk_read(d, s, buf, 1);
            if ((buf[0] != 0 && buf[0] != 0xff) || memcmp(buf, buf + 1, SECTOR - 1)) return true;
        }
        return false;
    }
    return false;
}

static uint32_t le(const uint8_t *p, unsigned n) { return n ? p[0] | le(p + 1, n - 1) << 8 : 0; }

uint64_t disk_first_cluster(disk_t *d)
{
    uint8_t b[SECTOR];
    uint64_t vol = 0;
    for (int part = 0; part < 2; part++) {
        disk_read(d, vol, b, 1);
        if (b[510] != 0x55 || b[511] != 0xaa) return 0;
        if (!memcmp(b + 3, "EXFAT   ", 8)) return b[108] == 9 ? vol + le(b + 88, 4) : 0;
        if (le(b + 11, 2) == SECTOR && b[13] && !(b[13] & (b[13] - 1)) && le(b + 14, 2) && (b[16] == 1 || b[16] == 2)) {
            uint64_t fat = le(b + 22, 2) ? le(b + 22, 2) : le(b + 36, 4);
            return vol + le(b + 14, 2) + b[16] * fat + (le(b + 17, 2) * 32 + SECTOR - 1) / SECTOR;
        }
        vol = le(b + 454, 4);                    /* the first partition */
        if (!vol) return 0;
    }
    return 0;
}

uint64_t disk_overlay_bytes(const disk_t *d) { return d->overlay.nchunks * (uint64_t)CHUNK_BYTES; }

int disk_export(disk_t *d, const char *path, char *err, int errlen)
{
    int fd = compat_open_write(path);
    if (fd < 0) { snprintf(err, (size_t)errlen, "%s: %s", path, strerror(errno)); return -1; }
    uint8_t sec[SECTOR];
    for (uint64_t lba = 0; lba < d->nsect; lba++) {
        disk_read(d, lba, sec, 1);
        bool zero = true;
        for (unsigned i = 0; i < SECTOR && zero; i++) zero = !sec[i];
        if (!zero && compat_pwrite(fd, sec, SECTOR, lba * SECTOR) != (int64_t)SECTOR) {
            snprintf(err, (size_t)errlen, "%s: write failed", path);
            compat_close(fd);
            return -1;
        }
    }
    if (compat_truncate(fd, d->nsect * SECTOR)) {
        snprintf(err, (size_t)errlen, "%s: truncate failed", path);
        compat_close(fd);
        return -1;
    }
    compat_close(fd);
    return 0;
}

/* FNV-1a over the size, the extents' paths/sizes and the synthesized chunks */
static uint64_t fnv(uint64_t h, const void *p, size_t n)
{
    const uint8_t *b = p;
    for (size_t i = 0; i < n; i++) { h ^= b[i]; h *= 0x100000001b3ull; }
    return h;
}

uint64_t disk_base_id(disk_t *d)
{
    uint64_t h = fnv(0xcbf29ce484222325ull, &d->nsect, sizeof d->nsect);
    for (unsigned i = 0; i < d->next; i++) {
        uint64_t v[3] = { d->ext[i].start, d->ext[i].n, (uint64_t)compat_file_size(d->ext[i].fd) };
        h = fnv(h, v, sizeof v);
        uint8_t first[SECTOR];
        int64_t r = compat_pread(d->ext[i].fd, first, SECTOR, d->ext[i].file_off);
        if (r > 0) h = fnv(h, first, (size_t)r);
    }
    for (uint64_t c = 0; c < d->synth.nleaf * LEAF; c++) {
        uint8_t *k = layer_chunk(&d->synth, c);
        if (k) { h = fnv(h, &c, sizeof c); h = fnv(h, k, SYNTH_BYTES); }
    }
    return h;
}

#define COW_MAGIC  "AP30COW1"
#define COW_MAGIC2 "AP30COW2"                    /* the same, then the erased areas: their number, each start, n, fill */

int disk_load_overlay(disk_t *d, const char *path, char *err, int errlen)
{
    return disk_load_overlay_below(d, path, disk_base_id(d), d->nsect, err, errlen);
}

int disk_load_overlay_below(disk_t *d, const char *path, uint64_t base_id, uint64_t limit, char *err, int errlen)
{
    FILE *f = fopen(path, "rb");
    if (!f) return 0;
    char magic[8];
    uint64_t hdr[3];
    if (fread(magic, 1, 8, f) != 8 || (memcmp(magic, COW_MAGIC, 8) && memcmp(magic, COW_MAGIC2, 8)) || fread(hdr, sizeof hdr, 1, f) != 1) {
        snprintf(err, (size_t)errlen, "%s: not an ap30emu overlay file", path);
        fclose(f);
        return -1;
    }
    if (hdr[0] != d->nsect || hdr[1] != base_id) {
        snprintf(err, (size_t)errlen, "%s: saved for a different %s (other image, dump or size); move it away to start fresh",
                 path, d->name);
        fclose(f);
        return -1;
    }
    for (uint64_t i = 0; i < hdr[2]; i++) {
        uint64_t chunk;
        uint8_t *c = malloc(CHUNK_BYTES);
        if (fread(&chunk, sizeof chunk, 1, f) != 1 || fread(c, CHUNK_BYTES, 1, f) != 1 ||
            chunk >= d->overlay.nleaf * LEAF) {
            free(c);
            snprintf(err, (size_t)errlen, "%s: truncated or damaged", path);
            fclose(f);
            return -1;
        }
        if (chunk * CHUNK_SECT >= limit) { free(c); continue; }
        uint8_t **slot = layer_slot(&d->overlay, chunk);
        if (*slot) free(*slot); else d->overlay.nchunks++;
        *slot = c;
    }
    uint64_t ner = 0;
    bool ok = memcmp(magic, COW_MAGIC2, 8) || fread(&ner, sizeof ner, 1, f) == 1;
    for (uint64_t i = 0; i < ner && ok; i++) {
        erased_t x;
        ok = fread(&x, sizeof x, 1, f) == 1 && x.start < d->nsect && x.n <= d->nsect - x.start;
        if (!ok || x.start >= limit) continue;
        if (x.n > limit - x.start) x.n = limit - x.start;
        erased_add(d, x);
    }
    fclose(f);
    if (!ok) { snprintf(err, (size_t)errlen, "%s: truncated or damaged", path); return -1; }
    return 1;
}

int disk_save_overlay(disk_t *d, const char *path, char *err, int errlen)
{
    char tmp[600];
    snprintf(tmp, sizeof tmp, "%s.tmp", path);
    FILE *f = fopen(tmp, "wb");
    if (!f) { snprintf(err, (size_t)errlen, "%s: %s", tmp, strerror(errno)); return -1; }
    uint64_t hdr[3] = { d->nsect, disk_base_id(d), d->overlay.nchunks };
    fwrite(d->ner ? COW_MAGIC2 : COW_MAGIC, 1, 8, f);
    fwrite(hdr, sizeof hdr, 1, f);
    for (uint64_t c = 0; c < d->overlay.nleaf * LEAF; c++) {
        uint8_t *k = layer_chunk(&d->overlay, c);
        if (!k) continue;
        fwrite(&c, sizeof c, 1, f);
        fwrite(k, CHUNK_BYTES, 1, f);
    }
    if (d->ner) {
        uint64_t ner = d->ner;
        fwrite(&ner, sizeof ner, 1, f);
        fwrite(d->er, sizeof *d->er, d->ner, f);
    }
    if (fclose(f)) { snprintf(err, (size_t)errlen, "%s: write failed", tmp); return -1; }
    if (compat_rename_replace(tmp, path)) { snprintf(err, (size_t)errlen, "%s: %s", path, strerror(errno)); return -1; }
    return 0;
}

/* ---- save states: the overlay (what the firmware wrote); the base must be the same (image, dump, card folder) -- */
void disk_state(st_t *st, disk_t *d)
{
    uint64_t id = disk_base_id(d), n = d->overlay.nchunks;
    uint64_t gid = id;
    st_bytes(st, "disk base", &gid, sizeof gid);
    if (st->err) return;
    if (gid != id) {
        st_fail(st, "%s: saved with other contents (another image, dump or card folder)", d->name);
        return;
    }
    uint64_t ner = d->ner;
    st_bytes(st, "erased areas", &ner, sizeof ner);
    if (st->err) return;
    if (st->load) {
        if (ner > 1u << 24) { st_fail(st, "%s: bad erased areas", d->name); return; }
        free(d->er);
        d->er = ner ? calloc(ner, sizeof *d->er) : 0;
        d->ner = d->er ? (unsigned)ner : 0;
        if (d->ner != ner) { st_fail(st, "out of memory"); return; }
    }
    if (ner) st_bytes(st, "erased area", d->er, ner * sizeof *d->er);
    st_bytes(st, "disk chunks", &n, sizeof n);
    if (st->err) return;
    if (!st->load) {
        for (uint64_t c = 0; c < d->overlay.nleaf * LEAF && !st->err; c++) {
            uint8_t *k = layer_chunk(&d->overlay, c);
            if (!k) continue;
            st_bytes(st, "chunk index", &c, sizeof c);
            st_bytes(st, "chunk", k, CHUNK_BYTES);
        }
        return;
    }
    layer_free(&d->overlay);                     /* the state's writes replace this run's */
    layer_init(&d->overlay, d->nsect);
    for (uint64_t i = 0; i < n && !st->err; i++) {
        uint64_t c = 0;
        st_bytes(st, "chunk index", &c, sizeof c);
        if (st->err) return;
        if (c >= d->overlay.nleaf * LEAF) { st_fail(st, "%s: bad chunk", d->name); return; }
        uint8_t *k = malloc(CHUNK_BYTES);
        if (!k) { st_fail(st, "out of memory"); return; }
        st_bytes(st, "chunk", k, CHUNK_BYTES);
        uint8_t **slot = layer_slot(&d->overlay, c);
        if (*slot) free(*slot); else d->overlay.nchunks++;
        *slot = k;
    }
}
