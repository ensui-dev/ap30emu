/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Disk contents the emulator generates: FAT32 volumes, the AP30 internal-flash layout. */
#ifndef AP30EMU_LAYOUT_H
#define AP30EMU_LAYOUT_H

#include "disk.h"

/* MBR with one FAT32 partition at `part_off` sectors, formatted, label `label` (<= 11 chars) */
void fat32_make_volume(disk_t *d, uint64_t start, uint64_t nsect, uint64_t part_off, const char *label);

/* FAT32 geometry for a volume of vsect sectors (32 reserved sectors, 2 FATs): sectors per cluster, FAT size in
 * sectors, data clusters. The FAT always holds an entry for every cluster (plus the two reserved ones). */
void fat32_geometry(uint64_t vsect, unsigned *spc, uint32_t *fatsz, uint32_t *clusters);

/* card size (sectors) for the files under `dir`: at least 1 GiB, powers of two */
/* a power-of-two card size (sectors, at least 1 GiB) that holds DIR with clusters of CLUSTER_BYTES (0: the
 * default for its file system) */
uint64_t fat32_size_for_dir(const char *dir, unsigned cluster_bytes);
/* MBR + FAT32 holding a copy of the host directory tree (long names; file data read from the host files) */
int fat32_make_volume_from_dir(disk_t *d, uint64_t start, uint64_t nsect, uint64_t part_off, const char *dir,
                               char *err, int errlen, unsigned *files);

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
int ap30_flash_from_image(disk_t *d, const char *image_path, char *err, int errlen);

#endif
