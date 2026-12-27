/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* FAT16 / FAT32 layout per the Microsoft FAT specification (public); the AP30 map per AP30 storage.md. */
#include <string.h>
#include "layout.h"

static void put16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) { put16(p, v); put16(p + 2, v >> 16); }

/* The FAT size and the cluster count depend on each other. Start from a 1-sector FAT (the most clusters) and stop once
 * the FAT holds every cluster: a fixed number of iterations could end one entry short, as FAT size F+1 leaves room for
 * F's clusters and the other way round (seen with a 1 GiB card: 260607 clusters, 260606 entries).
 * Readers tell FAT12 / 16 / 32 apart by the cluster count alone (FAT specification), so a count outside the type's range
 * is refused. */
int fat_geometry(uint64_t vsect, unsigned bits, unsigned cluster_bytes, struct fat_geom *g, char *err, int errlen)
{
    unsigned spc = cluster_bytes / SECTOR;
    if (!cluster_bytes)                          /* Microsoft's defaults by volume size (FAT16: 32 MiB .. 2 GiB) */
        spc = bits == 32 ? (vsect <= 532480 ? 1 : vsect <= 16777216 ? 8 : vsect <= 33554432 ? 16 : vsect <= 67108864 ? 32 : 64)
                         : (vsect <= 262144 ? 4 : vsect <= 524288 ? 8 : vsect <= 1048576 ? 16 : vsect <= 2097152 ? 32 : 64);
    else if (cluster_bytes < SECTOR || cluster_bytes > 65536 || (cluster_bytes & (cluster_bytes - 1))) {
        snprintf(err, (size_t)errlen, "FAT%u cluster size %u: a power of two from 512 bytes to 64 KiB", bits, cluster_bytes);
        return -1;
    }
    *g = (struct fat_geom){ .bits = bits, .spc = spc, .rsvd = bits == 32 ? 32 : 1, .rootsec = bits == 32 ? 0 : 32, .fatsz = 1 };
    for (;;) {
        uint64_t used = g->rsvd + g->rootsec + 2ull * g->fatsz;
        g->clusters = used < vsect ? (uint32_t)((vsect - used) / spc) : 0;
        uint32_t need = (uint32_t)((((uint64_t)g->clusters + 2) * (bits / 8) + SECTOR - 1) / SECTOR);
        if (need <= g->fatsz) break;
        g->fatsz = need;
    }
    uint32_t lo = bits == 32 ? 65525 : 4085, hi = bits == 32 ? 0x0FFFFFF5 : 65524;
    if (g->clusters < lo || g->clusters > hi) {
        snprintf(err, (size_t)errlen, "FAT%u with %u-byte clusters makes %u clusters of %llu MiB; FAT%u needs %u to %u",
                 bits, spc * SECTOR, g->clusters, (unsigned long long)(vsect >> 11), bits, lo, hi);
        return -1;
    }
    return 0;
}

int fat_make_volume(disk_t *d, uint64_t start, uint64_t nsect, uint64_t part_off, unsigned bits, unsigned cluster_bytes,
                    const char *label, char *err, int errlen)
{
    uint8_t s[SECTOR];
    uint32_t vsect = (uint32_t)(nsect - part_off);
    struct fat_geom g;
    if (fat_geometry(vsect, bits, cluster_bytes, &g, err, errlen)) return -1;
    /* MBR */
    memset(s, 0, sizeof s);
    uint8_t *pe = s + 446;
    pe[0] = 0x00;
    pe[1] = 0xFE; pe[2] = 0xFF; pe[3] = 0xFF;    /* CHS: use LBA */
    pe[4] = bits == 32 ? 0x0C : 0x0E;            /* FAT32 / FAT16 (LBA) */
    pe[5] = 0xFE; pe[6] = 0xFF; pe[7] = 0xFF;
    put32(pe + 8, (uint32_t)part_off);
    put32(pe + 12, vsect);
    s[510] = 0x55; s[511] = 0xAA;
    disk_synth_write(d, start, s, 1);

    uint64_t v = start + part_off;
    char lab[12];
    snprintf(lab, sizeof lab, "%-11.11s", label);

    /* boot sector (FAT32: and its backup at 6) */
    memset(s, 0, sizeof s);
    s[0] = 0xEB; s[1] = bits == 32 ? 0x58 : 0x3C; s[2] = 0x90;
    memcpy(s + 3, "AP30EMU ", 8);
    put16(s + 11, SECTOR);
    s[13] = (uint8_t)g.spc;
    put16(s + 14, g.rsvd);
    s[16] = 2;                                   /* FATs */
    put16(s + 17, g.rootsec * SECTOR / 32);      /* root directory entries (FAT16) */
    s[21] = 0xF8;
    put16(s + 24, 63); put16(s + 26, 255);
    put32(s + 28, (uint32_t)part_off);
    put32(s + 32, vsect);
    uint8_t *x = s + 36;                         /* the part both types have, at different places */
    if (bits == 32) {
        put32(s + 36, g.fatsz);
        put32(s + 44, 2);                        /* root directory cluster */
        put16(s + 48, 1);                        /* FSInfo */
        put16(s + 50, 6);                        /* backup boot sector */
        x = s + 64;
    } else {
        put16(s + 22, g.fatsz);
    }
    x[0] = 0x80; x[2] = 0x29;
    put32(x + 3, 0x41503330);                    /* volume serial */
    memcpy(x + 7, lab, 11);
    memcpy(x + 18, bits == 32 ? "FAT32   " : "FAT16   ", 8);
    s[510] = 0x55; s[511] = 0xAA;
    disk_synth_write(d, v, s, 1);
    if (bits == 32) {
        disk_synth_write(d, v + 6, s, 1);
        /* FSInfo (and backup at 7) */
        memset(s, 0, sizeof s);
        put32(s, 0x41615252);
        put32(s + 484, 0x61417272);
        put32(s + 488, g.clusters - 1);          /* free clusters (root uses one) */
        put32(s + 492, 3);                       /* next free hint */
        put32(s + 508, 0xAA550000);
        disk_synth_write(d, v + 1, s, 1);
        disk_synth_write(d, v + 7, s, 1);
    }

    /* FATs: media + EOC for cluster 1 (FAT32: + EOC for the root directory); the rest of each FAT reads as zero */
    memset(s, 0, sizeof s);
    if (bits == 32) {
        put32(s, 0x0FFFFFF8);
        put32(s + 4, 0x0FFFFFFF);
        put32(s + 8, 0x0FFFFFFF);
    } else {
        put32(s, 0xFFFFFFF8);
    }
    for (unsigned f = 0; f < 2; f++) disk_synth_write(d, v + g.rsvd + (uint64_t)f * g.fatsz, s, 1);

    /* root directory: volume label entry; zero-fill the whole of it (the synth layer starts from zeros) */
    uint64_t root = v + g.rsvd + 2ull * g.fatsz;
    memset(s, 0, sizeof s);
    memcpy(s, lab, 11);
    s[11] = 0x08;
    disk_synth_write(d, root, s, 1);
    memset(s, 0, sizeof s);
    for (unsigned k = 1; k < (bits == 32 ? g.spc : g.rootsec); k++) disk_synth_write(d, root + k, s, 1);
    return 0;
}

int ap30_flash_from_image(disk_t *d, const char *image_path, const char *fw2_path, const char *user_dir, unsigned user_bits, unsigned user_cluster,
                          char *err, int errlen, unsigned *files)
{
    /* both firmware slots hold the image, or fw2_path the second; 0x1E000 / 2 sectors each (system zone 60 MiB) */
    if (disk_add_file(d, AP30_FW1_LBA, image_path, 0, 0xF000, err, errlen)) return -1;
    if (disk_add_file(d, AP30_FW2_LBA, fw2_path ? fw2_path : image_path, 0, 0xF000, err, errlen)) return -1;
    uint8_t s[SECTOR];
    /* what the stock firmware checks at start-up (hidizs-ap30-docs formats/idb_and_flash_layout.md): sector 0 word 0 =
     * 0xFCDC8C3B (the IDB magic as stored), sector 1: +0x02 system zone MiB, +0x0A "NANO", +0x16 loader version,
     * +0x20 a word of unknown use (left 0) */
    for (unsigned copy = 0; copy < 5; copy++) {
        memset(s, 0, sizeof s);
        put32(s, 0xFCDC8C3Bu);
        disk_synth_write(d, 0x40 + 0x400u * copy, s, 1);
        memset(s, 0, sizeof s);
        put16(s + 0x02, 60);                     /* FW2 at half of it (loader LBA 0xF000) */
        memcpy(s + 0x0A, "NANO", 4);
        put16(s + 0x16, 0x0416);                 /* boot loader 4.16, as on the AP30 */
        disk_synth_write(d, 0x40 + 0x400u * copy + 1, s, 1);
    }
    const uint64_t n = AP30_FLASH_SECTORS - AP30_USER_LBA;
    if (user_dir) return fat_make_volume_from_dir(d, AP30_USER_LBA, n, AP30_USER_PART, user_bits, user_cluster, user_dir, "AP30",
                                                  "internal storage", err, errlen, files);
    return fat_make_volume(d, AP30_USER_LBA, n, AP30_USER_PART, user_bits, user_cluster, "AP30", err, errlen);
}

/* ---- FAT volume from a host directory -------------------------------------------------------------- */
#include <ctype.h>
#include <errno.h>
#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/stat.h>

typedef struct fatb {
    disk_t *d;
    uint64_t vol;                                /* first sector of the volume */
    struct fat_geom g;
    unsigned spc;                                /* = g.spc */
    uint32_t next;                               /* next free cluster */
    uint32_t *fat;
    uint64_t data;                               /* first sector of cluster 2 */
    unsigned files, dirs;
    const char *label, *what;                    /* volume label; what messages call the volume */
    char *err;
    int errlen;
} fatb_t;

static uint64_t clus_lba(fatb_t *f, uint32_t c) { return f->data + (uint64_t)(c - 2) * f->spc; }

static int alloc_chain(fatb_t *f, uint32_t n, uint32_t *first)
{
    if (!n) { *first = 0; return 0; }
    if (f->next + n > f->g.clusters + 2) { snprintf(f->err, (size_t)f->errlen, "volume full"); return -1; }
    *first = f->next;
    for (uint32_t i = 0; i < n; i++) f->fat[f->next + i] = (i + 1 < n) ? f->next + i + 1 : 0x0FFFFFFF;
    f->next += n;
    return 0;
}

unsigned name_utf16(const char *name, uint16_t u[255])
{
    static const uint32_t least[4] = { 0, 0x80, 0x800, 0x10000 };
    unsigned len = 0;
    for (const uint8_t *p = (const uint8_t *)name; *p;) {
        unsigned more = *p >= 0xF0 && *p < 0xF8 ? 3 : *p >= 0xE0 && *p < 0xF0 ? 2 : *p >= 0xC0 && *p < 0xE0 ? 1 : 0, i = 1;
        uint32_t c = more ? *p & (0x3Fu >> more) : *p;
        for (; i <= more && (p[i] & 0xC0) == 0x80; i++) c = c << 6 | (p[i] & 0x3F);
        if (i <= more || c < least[more] || c > 0x10FFFF || (more && c >= 0xD800 && c < 0xE000)) { c = *p; more = 0; }
        if (len + (c > 0xFFFF ? 2 : 1) > 255) break;
        if (c > 0xFFFF) {
            u[len++] = (uint16_t)(0xD800 + ((c - 0x10000) >> 10));
            c = 0xDC00 + ((c - 0x10000) & 0x3FF);
        }
        u[len++] = (uint16_t)c;
        p += more + 1;
    }
    return len;
}

static uint8_t lfn_sum(const uint8_t *sn)
{
    uint8_t s = 0;
    for (int i = 0; i < 11; i++) s = (uint8_t)(((s & 1) << 7) + (s >> 1) + sn[i]);
    return s;
}

static void short_name(const char *name, unsigned seq, uint8_t out[11])
{
    memset(out, ' ', 11);
    const char *dot = strrchr(name, '.');
    unsigned n = 0;
    for (const char *p = name; *p && p != dot && n < 6; p++)
        if (isalnum((unsigned char)*p)) out[n++] = (uint8_t)toupper((unsigned char)*p);
    if (!n) out[n++] = '_';
    char tail[16];
    snprintf(tail, sizeof tail, "~%u", seq);
    size_t tl = strlen(tail);
    if (n + tl > 8) n = (unsigned)(8 - tl);
    memcpy(out + n, tail, tl);
    if (dot) {
        unsigned e = 0;
        for (const char *p = dot + 1; *p && e < 3; p++)
            if (isalnum((unsigned char)*p)) out[8 + e++] = (uint8_t)toupper((unsigned char)*p);
    }
}

/* directory entries for one name: LFN entries (reverse order) + the 8.3 entry */
static unsigned put_entries(uint8_t *buf, const char *name, unsigned seq, uint8_t attr, uint32_t clus, uint32_t size)
{
    uint8_t sn[11];
    short_name(name, seq, sn);
    uint16_t u[255];
    unsigned len = name_utf16(name, u);
    unsigned nl = (len + 12) / 13, k = 0;
    uint8_t sum = lfn_sum(sn);
    for (unsigned i = nl; i >= 1; i--, k++) {
        uint8_t *e = buf + 32 * k;
        memset(e, 0, 32);
        e[0] = (uint8_t)(i | (i == nl ? 0x40 : 0));
        e[11] = 0x0F;
        e[13] = sum;
        static const int pos[13] = { 1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30 };
        for (int j = 0; j < 13; j++) {
            unsigned idx = (i - 1) * 13 + (unsigned)j;
            uint16_t ch = idx < len ? u[idx] : idx == len ? 0 : 0xFFFF;
            e[pos[j]] = (uint8_t)ch; e[pos[j] + 1] = (uint8_t)(ch >> 8);
        }
    }
    uint8_t *e = buf + 32 * k;
    memset(e, 0, 32);
    memcpy(e, sn, 11);
    e[11] = attr;
    put16(e + 16, (46 << 9) | (11 << 5) | 25);   /* 2026-11-25 */
    put16(e + 24, (46 << 9) | (11 << 5) | 25);
    put16(e + 20, clus >> 16);
    put16(e + 26, clus & 0xFFFF);
    put32(e + 28, size);
    return k + 1;
}

static int cmp_str(const void *a, const void *b) { return strcmp(*(char *const *)a, *(char *const *)b); }

/* build `path` as the directory whose first cluster is `self` (parent `parent`, 0 = root) */
static int build_dir(fatb_t *f, const char *path, uint32_t self, uint32_t parent, int depth, bool root)
{
    DIR *dh = opendir(path);
    if (!dh) { snprintf(f->err, (size_t)f->errlen, "%s: %s", path, strerror(errno)); return -1; }
    char **names = 0;
    unsigned n = 0, cap = 0;
    struct dirent *de;
    while ((de = readdir(dh))) {
        if (!strcmp(de->d_name, ".") || !strcmp(de->d_name, "..")) continue;   /* hidden names are ordinary files on a card */
        if (n == cap) { cap = cap ? 2 * cap : 32; names = realloc(names, cap * sizeof *names); }
        size_t len = strlen(de->d_name) + 1;     /* strdup is not in strict C11 on every host */
        names[n] = malloc(len);
        memcpy(names[n++], de->d_name, len);
    }
    closedir(dh);
    qsort(names, n, sizeof *names, cmp_str);
    /* entries: . and .. (not in root), plus LFN + short per child */
    unsigned slots = root ? 1 : 2;
    for (unsigned i = 0; i < n; i++) slots += 1 + (unsigned)(strlen(names[i]) + 12) / 13;
    uint32_t bytes_per_clus = f->spc * SECTOR, need = (slots * 32 + bytes_per_clus - 1) / bytes_per_clus;
    const bool fixed = root && f->g.rootsec;     /* FAT16: the root directory is an area of its own, of a fixed size */
    if (fixed && slots * 32 > f->g.rootsec * SECTOR) {
        snprintf(f->err, (size_t)f->errlen, "%s: %u directory entries, but a FAT16 volume's top folder holds %u (long names "
                 "take several); use folders or FAT32", path, slots, f->g.rootsec * SECTOR / 32);
        for (unsigned i = 0; i < n; i++) free(names[i]);
        free(names);
        return -1;
    }
    uint8_t *buf = fixed ? calloc(f->g.rootsec, SECTOR) : calloc(need, bytes_per_clus);
    /* the directory's own chain: the root already has cluster 2; extend it if needed */
    if (root && !fixed) {
        if (need > 1) {
            uint32_t more;
            if (alloc_chain(f, need - 1, &more)) { free(buf); return -1; }
            f->fat[2] = more;                    /* root chain: 2 -> more ... (more's chain ends with EOC) */
        }
    }
    unsigned k = 0;
    if (!root) {
        uint8_t *e = buf;
        memset(e, ' ', 11); e[0] = '.'; e[11] = 0x10; put16(e + 20, self >> 16); put16(e + 26, self & 0xFFFF);
        e = buf + 32;
        memset(e, ' ', 11); e[0] = '.'; e[1] = '.'; e[11] = 0x10; put16(e + 20, parent >> 16); put16(e + 26, parent & 0xFFFF);
        k = 2;
    } else {
        snprintf((char *)buf, 12, "%-11.11s", f->label);   /* volume label entry */
        buf[11] = 0x08;
        k = 1;
    }
    int rc = 0;
    for (unsigned i = 0; i < n && !rc; i++) {
        char full[4096];
        if (snprintf(full, sizeof full, "%s/%s", path, names[i]) >= (int)sizeof full) {   /* never silently */
            fprintf(stderr, "ap30emu: %s folder: skipped %s/%s: path longer than %zu bytes\n", f->what, path, names[i],
                    sizeof full - 1);
            continue;
        }
        struct stat st;
        if (stat(full, &st)) {
            fprintf(stderr, "ap30emu: %s folder: skipped %s: %s\n", f->what, full, strerror(errno));
            continue;
        }
        if (S_ISDIR(st.st_mode)) {
            if (depth > 16) {
                fprintf(stderr, "ap30emu: %s folder: skipped %s: more than 16 folder levels\n", f->what, full);
                continue;
            }
            uint32_t c;
            uint32_t entries = 2;
            (void)entries;
            if (alloc_chain(f, 1, &c)) { rc = -1; break; }
            k += put_entries(buf + 32 * k, names[i], i + 1, 0x10, c, 0);
            f->dirs++;
            rc = build_dir(f, full, c, root ? 0 : self, depth + 1, false);
        } else if (S_ISREG(st.st_mode)) {
            if ((uint64_t)st.st_size > 0xFFFFFFFFull) {
                fprintf(stderr, "ap30emu: %s folder: skipped %s: larger than FAT's 4 GiB limit\n", f->what, full);
                continue;
            }
            uint32_t ncl = (uint32_t)(((uint64_t)st.st_size + bytes_per_clus - 1) / bytes_per_clus), c;
            if (alloc_chain(f, ncl, &c)) { rc = -1; break; }
            if (ncl && disk_add_file(f->d, clus_lba(f, c), full, 0, (st.st_size + SECTOR - 1) / SECTOR, f->err, f->errlen)) { rc = -1; break; }
            k += put_entries(buf + 32 * k, names[i], i + 1, 0x20, c, (uint32_t)st.st_size);
            f->files++;
        }
    }
    if (!rc && fixed) {
        disk_synth_write(f->d, f->vol + f->g.rsvd + 2ull * f->g.fatsz, buf, f->g.rootsec);
    } else if (!rc) {
        /* write the directory's clusters (non-root dirs that grew beyond one cluster get a chain now) */
        uint32_t c = self;
        if (!root && need > 1) {
            uint32_t more;
            if (alloc_chain(f, need - 1, &more)) rc = -1;
            else f->fat[self] = more;
        }
        for (uint32_t i = 0; i < need && !rc; i++) {
            disk_synth_write(f->d, clus_lba(f, c), buf + (size_t)i * bytes_per_clus, f->spc);
            uint32_t nx = f->fat[c];
            c = nx >= 0x0FFFFFF8 ? 0 : nx;
        }
    }
    for (unsigned i = 0; i < n; i++) free(names[i]);
    free(names);
    free(buf);
    return rc;
}

static uint64_t tree_bytes(const char *path, int depth, uint64_t slack)
{
    DIR *dh = opendir(path);
    if (!dh) return 0;
    uint64_t total = 0;
    struct dirent *de;
    while ((de = readdir(dh))) {
        if (!strcmp(de->d_name, ".") || !strcmp(de->d_name, "..")) continue;   /* hidden names are ordinary files on a card */
        char full[4096];
        snprintf(full, sizeof full, "%s/%s", path, de->d_name);
        struct stat st;
        if (stat(full, &st)) continue;
        if (S_ISDIR(st.st_mode) && depth < 16) total += tree_bytes(full, depth + 1, slack) + 2 * slack;
        else if (S_ISREG(st.st_mode)) total += (uint64_t)st.st_size + slack;   /* the last cluster's unused part */
    }
    closedir(dh);
    return total;
}

uint64_t fat32_size_for_dir(const char *dir, unsigned cluster_bytes, bool fat32)
{
    /* each file and folder takes whole clusters: budget a cluster of slack each (at least 32 KiB, FAT32's
     * largest); an exFAT card without a given cluster size gets 128 KiB clusters above 32 GiB */
    uint64_t size = 1ull << 30;                  /* at least 1 GiB, then powers of two */
    for (;;) {
        uint64_t c = cluster_bytes ? cluster_bytes : size > (32ull << 30) ? 131072 : 32768;
        uint64_t need = (dir ? tree_bytes(dir, 0, c < 32768 ? 32768 : c) * 5 / 4 : 0) + (64ull << 20);
        if (fat32 && cluster_bytes && need < 65536ull * cluster_bytes + (16ull << 20))   /* fewer clusters are FAT16 */
            need = 65536ull * cluster_bytes + (16ull << 20);
        if (size >= need) break;
        size <<= 1;
    }
    return size / SECTOR;
}

int fat_make_volume_from_dir(disk_t *d, uint64_t start, uint64_t nsect, uint64_t part_off, unsigned bits,
                             unsigned cluster_bytes, const char *dir, const char *label, const char *what, char *err, int errlen,
                             unsigned *files)
{
    if (fat_make_volume(d, start, nsect, part_off, bits, cluster_bytes, label, err, errlen)) return -1;
    fatb_t f = { 0 };
    f.d = d;
    f.vol = start + part_off;
    if (fat_geometry((uint32_t)(nsect - part_off), bits, cluster_bytes, &f.g, err, errlen)) return -1;   /* the same */
    f.spc = f.g.spc;
    f.data = f.vol + f.g.rsvd + 2ull * f.g.fatsz + f.g.rootsec;
    f.fat = calloc(f.g.clusters + 2, sizeof *f.fat);
    f.fat[0] = 0x0FFFFFF8; f.fat[1] = 0x0FFFFFFF;
    f.next = 2;
    if (bits == 32) f.fat[f.next++] = 0x0FFFFFFF;   /* the root directory */
    f.label = label; f.what = what;
    f.err = err; f.errlen = errlen;
    int rc = build_dir(&f, dir, 2, 0, 0, true);
    if (!rc) {
        /* FAT sectors that hold anything (FAT16 entries are the low half: end marks 0xFFFF, media 0xFFF8) */
        const uint32_t size = bits / 8, per = SECTOR / size;
        for (uint32_t s = 0; s < f.g.fatsz; s++) {
            uint32_t first = s * per;
            if (first >= f.next) break;
            uint8_t sec[SECTOR];
            memset(sec, 0, sizeof sec);
            for (uint32_t i = 0; i < per && first + i < f.g.clusters + 2; i++) {
                if (size == 4) put32(sec + 4 * i, f.fat[first + i]);
                else put16(sec + 2 * i, f.fat[first + i] & 0xFFFF);
            }
            for (unsigned k = 0; k < 2; k++) disk_synth_write(d, f.vol + f.g.rsvd + (uint64_t)k * f.g.fatsz + s, sec, 1);
        }
        if (bits == 32) {
            uint8_t fs[SECTOR];
            disk_read(d, f.vol + 1, fs, 1);
            put32(fs + 488, f.g.clusters + 2 - f.next);
            put32(fs + 492, f.next);
            disk_synth_write(d, f.vol + 1, fs, 1);
            disk_synth_write(d, f.vol + 7, fs, 1);
        }
        if (files) *files = f.files;
    }
    free(f.fat);
    return rc;
}
