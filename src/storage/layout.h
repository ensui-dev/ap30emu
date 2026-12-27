/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Disk contents the emulator generates: FAT and exFAT volumes, the AP30 internal-flash layout. */
#ifndef AP30EMU_LAYOUT_H
#define AP30EMU_LAYOUT_H

#include <stdbool.h>
#include "disk.h"

/* Geometry of a FAT16 / FAT32 volume of vsect sectors (2 FATs): sectors per cluster, reserved and FAT16 root directory
 * sectors, FAT size in sectors, data clusters. cluster_bytes 0 = Microsoft's default for the size. The FAT always holds an
 * entry for every cluster (plus the two reserved ones). -1 with `err` when the clusters would make it another FAT type. */
struct fat_geom { unsigned bits, spc, rsvd, rootsec; uint32_t fatsz, clusters; };
int fat_geometry(uint64_t vsect, unsigned bits, unsigned cluster_bytes, struct fat_geom *g, char *err, int errlen);

/* A file name for a FAT / exFAT directory: UTF-8 -> UTF-16, characters above U+FFFF as surrogate pairs, at most 255 units (a
 * pair is not split). A byte that is not part of valid UTF-8 is taken as Latin-1. Returns the length. */
unsigned name_utf16(const char *name, uint16_t u[255]);

/* MBR with one FAT16 / FAT32 partition at `part_off` sectors, formatted, label `label` (<= 11 chars) */
int fat_make_volume(disk_t *d, uint64_t start, uint64_t nsect, uint64_t part_off, unsigned bits, unsigned cluster_bytes,
                    const char *label, char *err, int errlen);

/* a power-of-two card size (sectors, at least 1 GiB) that holds DIR (NULL: nothing) with clusters of CLUSTER_BYTES (0: the
 * default for its file system); fat32: also enough clusters for FAT32 */
uint64_t fat32_size_for_dir(const char *dir, unsigned cluster_bytes, bool fat32);
/* fat_make_volume + a copy of the host directory tree (long names; file data read from the host files); `what` names the
 * volume in messages */
int fat_make_volume_from_dir(disk_t *d, uint64_t start, uint64_t nsect, uint64_t part_off, unsigned bits,
                             unsigned cluster_bytes, const char *dir, const char *label, const char *what, char *err, int errlen,
                             unsigned *files);

/* MBR + exFAT (exfat.c) holding a copy of the host directory tree (dir NULL: empty); cluster_bytes 0 = Microsoft's
 * default for the size; files and folders contiguous with NoFatChain */
int exfat_make_volume_from_dir(disk_t *d, uint64_t start, uint64_t nsect, uint64_t part_off, const char *dir,
                               unsigned cluster_bytes, char *err, int errlen, unsigned *files);

/* AP30 internal flash (SD-NAND, 983 040 sectors), AP30 storage.md § Partition and flash map:
 *   physical 0x40 + 0x400*i  IDB copies 0..4: only sector 1 (tag "NANO" at +0x0a, system zone MiB at +0x02)
 *   physical 0x2000          FW1 = the image      physical 0x11000  FW2 = the same image
 *   physical 0x20000         part 1 (settings, library): empty -> the firmware starts from factory defaults
 *   physical 0x84000         part 2 = user volume: MBR, FAT32 at +0x40 */
#define AP30_FLASH_SECTORS   983040u
#define AP30_FW1_LBA         0x2000u
#define AP30_FW2_LBA         0x11000u
#define AP30_USER_LBA        0x84000u
#define AP30_USER_PART       0x40u
/* user_dir: a host directory for the user volume (NULL: empty), as FAT16 / FAT32 (user_bits, user_cluster: see fat_geometry) */
int ap30_flash_from_image(disk_t *d, const char *image_path, const char *fw2_path, const char *user_dir, unsigned user_bits, unsigned user_cluster,
                          char *err, int errlen, unsigned *files);

#endif
