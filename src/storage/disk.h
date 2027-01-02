/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * A block device of 512-byte sectors in three layers, read top-down:
 *   overlay  sectors the emulated firmware wrote (copy-on-write; optionally saved to a file)
 *   synth    sectors the emulator generated (IDB tag, partition table, file system)
 *   extents  read-only windows onto host files (the firmware image, a dump, a card image)
 * Anything else reads as zeros. Backing files are opened read-only and never written.
 */
#ifndef AP30EMU_DISK_H
#define AP30EMU_DISK_H

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#define SECTOR 512u

typedef struct disk disk_t;

disk_t *disk_new(const char *name, uint64_t nsect);
void disk_free(disk_t *d);
uint64_t disk_sectors(const disk_t *d);
const char *disk_name(const disk_t *d);

/* base content */
int disk_add_file(disk_t *d, uint64_t start, const char *path, uint64_t file_off, uint64_t nsect, char *err, int errlen);
void disk_synth_write(disk_t *d, uint64_t lba, const void *buf, unsigned n);   /* generated content */

/* the device's view */
void disk_read(disk_t *d, uint64_t lba, void *buf, unsigned n);
void disk_write(disk_t *d, uint64_t lba, const void *buf, unsigned n);
uint64_t disk_overlay_bytes(const disk_t *d);
/* n sectors from lba on lose their contents: they read as `fill` and count as never written until the next write */
void disk_erase(disk_t *d, uint64_t lba, uint64_t n, uint8_t fill);
/* has the sector ever been written? Known for what the firmware wrote (to the 64 KiB around it) and for generated content
 * and files; in an image of a whole disk a 4 KiB page of nothing but 00 or FF counts as never written */
bool disk_written(disk_t *d, uint64_t lba);
/* where the first volume's clusters begin, 0 = no FAT or exFAT volume found */
uint64_t disk_first_cluster(disk_t *d);
/* write the device's view as a sparse raw image (all-zero sectors become holes) */
int disk_export(disk_t *d, const char *path, char *err, int errlen);

/* overlay persistence: `base_id` identifies the base the overlay belongs to (a mismatch refuses the load) */
uint64_t disk_base_id(disk_t *d);
int disk_load_overlay(disk_t *d, const char *path, char *err, int errlen);   /* 1 = loaded, 0 = no file, -1 error */
/* only the part below sector `limit` of an overlay saved for the base `base_id` of the same size */
int disk_load_overlay_below(disk_t *d, const char *path, uint64_t base_id, uint64_t limit, char *err, int errlen);
int disk_save_overlay(disk_t *d, const char *path, char *err, int errlen);

#endif
