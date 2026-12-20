/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * exFAT volumes the emulator generates, per Microsoft's public exFAT file system specification: an MBR with one
 * partition (type 0x07), the main and backup boot regions with their checksum, one FAT, the allocation bitmap, the
 * up-case table (exfat_upcase.h) and a root directory; optionally a copy of a host directory tree. Files and folders
 * are contiguous and marked NoFatChain (the FAT holds chains only for the bitmap, the up-case table and the root,
 * which have no stream entry to carry the flag), as a card written by a desktop system mostly is.
 */
#include <errno.h>
#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include "layout.h"
#include "exfat_upcase.h"

static void put16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) { put16(p, v); put16(p + 2, v >> 16); }
static void put64(uint8_t *p, uint64_t v) { put32(p, (uint32_t)v); put32(p + 4, (uint32_t)(v >> 32)); }

#define TS ((46u << 25) | (11u << 21) | (25u << 16))   /* 2026-11-25 00:00:00, as the FAT32 builder's entries */

typedef struct exb {
    disk_t *d;
    uint64_t vol;                                /* first sector of the volume */
    unsigned spc;                                /* sectors per cluster */
    uint32_t cbytes;                             /* bytes per cluster */
    uint32_t fat_off, fat_len, heap_off, clusters, next;
    uint32_t *fat;                               /* chains of the bitmap, up-case table and root; else 0 */
    uint8_t *bitmap;
    uint16_t up[65536];
    unsigned files, dirs;
    char *err;
    int errlen;
} exb_t;

static uint64_t clus_lba(exb_t *x, uint32_t c) { return x->vol + x->heap_off + (uint64_t)(c - 2) * x->spc; }

static int alloc(exb_t *x, uint32_t n, bool chain, uint32_t *first)
{
    if (!n) { *first = 0; return 0; }
    if (x->next + n > x->clusters + 2) { snprintf(x->err, (size_t)x->errlen, "card full"); return -1; }
    *first = x->next;
    for (uint32_t i = 0; i < n; i++) {
        uint32_t c = x->next + i;
        x->bitmap[(c - 2) / 8] |= (uint8_t)(1u << ((c - 2) % 8));
        if (chain) x->fat[c] = i + 1 < n ? c + 1 : 0xFFFFFFFFu;
    }
    x->next += n;
    return 0;
}

/* write a run of contiguous clusters from a buffer (zero-padded to whole clusters) */
static void write_clusters(exb_t *x, uint32_t first, const uint8_t *buf, size_t bytes)
{
    size_t n = (bytes + x->cbytes - 1) / x->cbytes;
    uint8_t *pad = calloc(1, x->cbytes);
    for (size_t i = 0; i < n; i++) {
        size_t off = i * x->cbytes, len = bytes - off < x->cbytes ? bytes - off : x->cbytes;
        memset(pad, 0, x->cbytes);
        memcpy(pad, buf + off, len);
        disk_synth_write(x->d, clus_lba(x, first + (uint32_t)i), pad, x->spc);
    }
    free(pad);
}

/* UTF-8 -> UTF-16 (the BMP; other characters become '_', as in the FAT32 builder); returns the length (<= 255) */
static unsigned utf16(const char *name, uint16_t *u)
{
    unsigned len = 0;
    for (const unsigned char *p = (const unsigned char *)name; *p && len < 255;) {
        unsigned c = *p++;
        if (c >= 0xC0 && c < 0xE0 && *p) c = ((c & 0x1F) << 6) | (*p++ & 0x3F);
        else if (c >= 0xE0 && c < 0xF0 && p[0] && p[1]) { c = ((c & 0x0F) << 12) | ((p[0] & 0x3F) << 6) | (p[1] & 0x3F); p += 2; }
        else if (c >= 0xF0) { while (*p >= 0x80 && *p < 0xC0) p++; c = '_'; }
        u[len++] = (uint16_t)c;
    }
    return len;
}

/* one file directory entry set (File, Stream Extension, File Name x n) at e; returns the entries used */
static unsigned put_set(exb_t *x, uint8_t *e, const char *name, bool dir, uint32_t first, uint64_t size, bool nofat)
{
    uint16_t u[256];
    unsigned len = utf16(name, u), nnames = (len + 14) / 15, count = 2 + nnames;
    memset(e, 0, 32 * count);
    e[0] = 0x85;                                 /* File */
    e[1] = (uint8_t)(count - 1);                 /* SecondaryCount */
    put16(e + 4, dir ? 0x10 : 0x20);
    put32(e + 8, TS); put32(e + 12, TS); put32(e + 16, TS);
    uint8_t *s = e + 32;
    s[0] = 0xC0;                                 /* Stream Extension */
    s[1] = (uint8_t)(1u | (nofat && first ? 2u : 0u));   /* AllocationPossible, NoFatChain */
    s[3] = (uint8_t)len;
    uint16_t hash = 0;                           /* NameHash over the up-cased name, low byte first */
    for (unsigned i = 0; i < len; i++) {
        uint16_t c = x->up[u[i]];
        hash = (uint16_t)(((hash & 1) ? 0x8000 : 0) + (hash >> 1) + (c & 0xFF));
        hash = (uint16_t)(((hash & 1) ? 0x8000 : 0) + (hash >> 1) + (c >> 8));
    }
    put16(s + 4, hash);
    put64(s + 8, size);                          /* ValidDataLength */
    put32(s + 20, first);
    put64(s + 24, size);                         /* DataLength */
    for (unsigned k = 0; k < nnames; k++) {
        uint8_t *f = e + 64 + 32 * k;
        f[0] = 0xC1;                             /* File Name */
        for (unsigned j = 0; j < 15 && 15 * k + j < len; j++) put16(f + 2 + 2 * j, u[15 * k + j]);
    }
    uint16_t sum = 0;                            /* SetChecksum over the set, the checksum field itself left out */
    for (unsigned i = 0; i < 32 * count; i++) {
        if (i == 2 || i == 3) continue;
        sum = (uint16_t)(((sum & 1) ? 0x8000 : 0) + (sum >> 1) + e[i]);
    }
    put16(e + 2, sum);
    return count;
}

static int cmp_str(const void *a, const void *b) { return strcmp(*(char *const *)a, *(char *const *)b); }

/* the root (root = true: label, bitmap and up-case entries first, a FAT chain) or a folder: its clusters, its entries
 * and, depth first, its children; *first / *size = where it went */
static int build_dir(exb_t *x, const char *path, bool root, int depth, const uint8_t *root_head, unsigned nhead,
                     uint32_t *first, uint64_t *size)
{
    char **names = 0;
    unsigned n = 0, cap = 0;
    if (path) {
        DIR *dh = opendir(path);
        if (!dh) { snprintf(x->err, (size_t)x->errlen, "%s: %s", path, strerror(errno)); return -1; }
        struct dirent *de;
        while ((de = readdir(dh))) {
            if (!strcmp(de->d_name, ".") || !strcmp(de->d_name, "..")) continue;
            if (n == cap) { cap = cap ? 2 * cap : 32; names = realloc(names, cap * sizeof *names); }
            size_t len = strlen(de->d_name) + 1;
            names[n] = malloc(len);
            memcpy(names[n++], de->d_name, len);
        }
        closedir(dh);
        qsort(names, n, sizeof *names, cmp_str);
    }
    unsigned slots = nhead;
    for (unsigned i = 0; i < n; i++) {
        uint16_t u[256];
        slots += 2 + (utf16(names[i], u) + 14) / 15;
    }
    uint64_t bytes = (uint64_t)slots * 32;
    uint32_t ncl = (uint32_t)((bytes + x->cbytes - 1) / x->cbytes);
    if (!ncl) ncl = 1;
    int rc = alloc(x, ncl, root, first);
    *size = (uint64_t)ncl * x->cbytes;
    uint8_t *buf = rc ? 0 : calloc(ncl, x->cbytes);
    unsigned k = 0;
    if (buf && nhead) { memcpy(buf, root_head, 32 * nhead); k = nhead; }
    for (unsigned i = 0; i < n && !rc; i++) {
        char full[4096];
        if (snprintf(full, sizeof full, "%s/%s", path, names[i]) >= (int)sizeof full) {
            fprintf(stderr, "ap30emu: microSD folder: skipped %s/%s: path longer than %zu bytes\n", path, names[i],
                    sizeof full - 1);
            continue;
        }
        struct stat st;
        if (stat(full, &st)) {
            fprintf(stderr, "ap30emu: microSD folder: skipped %s: %s\n", full, strerror(errno));
            continue;
        }
        if (S_ISDIR(st.st_mode)) {
            if (depth > 16) {
                fprintf(stderr, "ap30emu: microSD folder: skipped %s: more than 16 folder levels\n", full);
                continue;
            }
            uint32_t c;
            uint64_t sz;
            rc = build_dir(x, full, false, depth + 1, 0, 0, &c, &sz);
            if (!rc) k += put_set(x, buf + 32 * k, names[i], true, c, sz, true);
            x->dirs++;
        } else if (S_ISREG(st.st_mode)) {
            uint64_t sz = (uint64_t)st.st_size;
            uint32_t c, nc = (uint32_t)((sz + x->cbytes - 1) / x->cbytes);
            if (alloc(x, nc, false, &c)) { rc = -1; break; }
            if (nc && disk_add_file(x->d, clus_lba(x, c), full, 0, (sz + SECTOR - 1) / SECTOR, x->err, x->errlen)) {
                rc = -1;
                break;
            }
            k += put_set(x, buf + 32 * k, names[i], false, c, sz, true);
            x->files++;
        }
    }
    if (!rc) write_clusters(x, *first, buf, (size_t)ncl * x->cbytes);
    for (unsigned i = 0; i < n; i++) free(names[i]);
    free(names);
    free(buf);
    return rc;
}

static uint32_t boot_checksum(const uint8_t *sectors)   /* sectors 0-10 of a boot region */
{
    uint32_t sum = 0;
    for (unsigned i = 0; i < 11 * SECTOR; i++) {
        if (i == 106 || i == 107 || i == 112) continue;   /* VolumeFlags, PercentInUse */
        sum = ((sum & 1) ? 0x80000000u : 0) + (sum >> 1) + sectors[i];
    }
    return sum;
}

int exfat_make_volume_from_dir(disk_t *d, uint64_t start, uint64_t nsect, uint64_t part_off, const char *dir,
                               unsigned cluster_bytes, char *err, int errlen, unsigned *files)
{
    uint64_t vsect = nsect - part_off;
    if (!cluster_bytes)                          /* Microsoft's defaults by volume size */
        cluster_bytes = vsect <= (256ull << 20) / SECTOR ? 4096 : vsect <= (32ull << 30) / SECTOR ? 32768 : 131072;
    if (cluster_bytes < SECTOR || cluster_bytes > (32u << 20) || (cluster_bytes & (cluster_bytes - 1))) {
        snprintf(err, (size_t)errlen, "exFAT cluster size %u: a power of two from 512 bytes to 32 MiB", cluster_bytes);
        return -1;
    }
    exb_t *x = calloc(1, sizeof *x);
    x->d = d;
    x->vol = start + part_off;
    x->cbytes = cluster_bytes;
    x->spc = cluster_bytes / SECTOR;
    x->err = err;
    x->errlen = errlen;
    unsigned spc_shift = 0;
    while ((1u << spc_shift) < x->spc) spc_shift++;
    /* geometry: the FAT at 1 MiB, the cluster heap aligned to the cluster and to 1 MiB, the FAT covering the heap */
    uint32_t align = x->spc > 2048 ? x->spc : 2048;
    x->fat_off = vsect >= 65536 ? 2048 : 24;
    x->fat_len = 1;
    for (;;) {
        uint32_t heap = (uint32_t)(((uint64_t)x->fat_off + x->fat_len + align - 1) / align * align);
        uint32_t cl = (uint32_t)((vsect - heap) / x->spc);
        uint32_t need = (uint32_t)((((uint64_t)cl + 2) * 4 + SECTOR - 1) / SECTOR);
        if (need <= x->fat_len) { x->heap_off = heap; x->clusters = cl; break; }
        x->fat_len = need;
    }
    x->fat = calloc((size_t)x->clusters + 2, sizeof *x->fat);
    x->bitmap = calloc(1, (x->clusters + 7) / 8 + x->cbytes);
    x->fat[0] = 0xFFFFFFF8u;
    x->fat[1] = 0xFFFFFFFFu;
    x->next = 2;

    /* up-case table: expand for the name hashes, write it compressed */
    for (unsigned c = 0; c < 65536; c++) x->up[c] = (uint16_t)c;
    unsigned nup = (unsigned)(sizeof exfat_upcase / sizeof exfat_upcase[0]);
    for (unsigned i = 0, c = 0; i < nup && c < 65536; i++) {
        if (exfat_upcase[i] == 0xFFFF && i + 1 < nup) { c += exfat_upcase[++i]; continue; }
        x->up[c++] = exfat_upcase[i];
    }
    uint8_t upbytes[sizeof exfat_upcase];
    for (unsigned i = 0; i < nup; i++) put16(upbytes + 2 * i, exfat_upcase[i]);
    uint32_t upsum = 0;
    for (unsigned i = 0; i < sizeof upbytes; i++) upsum = ((upsum & 1) ? 0x80000000u : 0) + (upsum >> 1) + upbytes[i];

    uint32_t bm_bytes = (x->clusters + 7) / 8, bm_first = 0, up_first = 0, root_first = 0;
    int rc = alloc(x, (bm_bytes + x->cbytes - 1) / x->cbytes, true, &bm_first);
    if (!rc) rc = alloc(x, (uint32_t)((sizeof upbytes + x->cbytes - 1) / x->cbytes), true, &up_first);
    if (!rc) write_clusters(x, up_first, upbytes, sizeof upbytes);

    /* the root's own entries: volume label, allocation bitmap, up-case table */
    uint8_t head[3 * 32];
    memset(head, 0, sizeof head);
    static const char label[] = "AP30EMU SD";
    head[0] = 0x83;
    head[1] = (uint8_t)(sizeof label - 1);
    for (unsigned i = 0; i < sizeof label - 1; i++) put16(head + 2 + 2 * i, (uint8_t)label[i]);
    head[32] = 0x81;
    put32(head + 32 + 20, bm_first);
    put64(head + 32 + 24, bm_bytes);
    head[64] = 0x82;
    put32(head + 64 + 4, upsum);
    put32(head + 64 + 20, up_first);
    put64(head + 64 + 24, sizeof upbytes);
    uint64_t root_size;
    if (!rc) rc = build_dir(x, dir, true, 0, head, 3, &root_first, &root_size);
    if (!rc) {
        write_clusters(x, bm_first, x->bitmap, bm_bytes);
        /* FAT sectors that hold anything (the chained structures all lie at the start of the heap) */
        uint32_t per = SECTOR / 4, used = 0;
        for (uint32_t c = 0; c < x->clusters + 2; c++) if (x->fat[c]) used = c + 1;
        for (uint32_t s = 0; s * per < used; s++) {
            uint8_t sec[SECTOR];
            memset(sec, 0, sizeof sec);
            for (uint32_t i = 0; i < per && s * per + i < x->clusters + 2; i++) put32(sec + 4 * i, x->fat[s * per + i]);
            disk_synth_write(d, x->vol + x->fat_off + s, sec, 1);
        }
        /* boot regions: main (0-11) and backup (12-23) */
        uint8_t *b = calloc(12, SECTOR);
        memcpy(b, "\xEB\x76\x90" "EXFAT   ", 11);
        put64(b + 64, part_off);
        put64(b + 72, vsect);
        put32(b + 80, x->fat_off);
        put32(b + 84, x->fat_len);
        put32(b + 88, x->heap_off);
        put32(b + 92, x->clusters);
        put32(b + 96, root_first);
        put32(b + 100, 0x41503330u);             /* VolumeSerialNumber "AP30": the same card every run */
        put16(b + 104, 0x0100);                  /* FileSystemRevision 1.00 */
        b[108] = 9;                              /* BytesPerSectorShift */
        b[109] = (uint8_t)spc_shift;
        b[110] = 1;                              /* NumberOfFats */
        b[111] = 0x80;
        b[112] = (uint8_t)((uint64_t)(x->next - 2) * 100 / (x->clusters ? x->clusters : 1));
        b[510] = 0x55; b[511] = 0xAA;
        for (unsigned s = 1; s <= 8; s++) { b[s * SECTOR + 510] = 0x55; b[s * SECTOR + 511] = 0xAA; }   /* extended boot */
        uint32_t sum = boot_checksum(b);
        for (unsigned i = 0; i < SECTOR / 4; i++) put32(b + 11 * SECTOR + 4 * i, sum);
        disk_synth_write(d, x->vol, b, 12);
        disk_synth_write(d, x->vol + 12, b, 12);
        free(b);
        /* MBR */
        uint8_t s[SECTOR];
        memset(s, 0, sizeof s);
        uint8_t *pe = s + 446;
        pe[1] = 0xFE; pe[2] = 0xFF; pe[3] = 0xFF;
        pe[4] = 0x07;                            /* exFAT / NTFS */
        pe[5] = 0xFE; pe[6] = 0xFF; pe[7] = 0xFF;
        put32(pe + 8, (uint32_t)part_off);
        put32(pe + 12, (uint32_t)vsect);
        s[510] = 0x55; s[511] = 0xAA;
        disk_synth_write(d, start, s, 1);
        if (files) *files = x->files;
    }
    free(x->fat);
    free(x->bitmap);
    free(x);
    return rc;
}
