/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * The mask ROM's part of a start, after the public AP30 documentation (hidizs-ap30-docs, firmware/boot_loader.md): five
 * copies of the IDB, 0x400 sectors apart; the header sector and the code are scrambled with RC4 under Rockchip's published key,
 * every sector on its own; the header's table at +0x38 says where the main loader (stage C) is. It runs at 0x03000000.
 * The ROM leaves three words at 0x03050000 for the loader (hardware/soc_rknanod.md, "Boot ROM and boot sources").
 * Stage A, which the ROM calls first, only sets the PLL to 48 MHz and quiets the interrupts: done by the caller, not run.
 * Not modelled: the ROM's own time and its USB mode when no copy is good.
 */
#include <stdio.h>
#include <string.h>
#include "idb.h"
#include "../cpu/cpu.h"
#include "../soc/soc.h"
#include "../storage/disk.h"
#include "../storage/sdcard.h"


#define FIRST 0x40u
#define END 0x2000u
#define COPIES 5
#define COPY_STRIDE 0x400u
#define LOAD_AT 0x03000000u
#define LEFT_AT 0x03050000u
#define MAX_SECTORS 0x200u

static void rc4(uint8_t *b)
{
    static const uint8_t key[16] = { 124, 78, 3, 4, 85, 5, 9, 7, 45, 44, 123, 56, 23, 13, 23, 17 };
    uint8_t s[256], i = 0, j = 0, t;
    for (int k = 0; k < 256; k++) s[k] = (uint8_t)k;
    for (int k = 0; k < 256; k++) { j = (uint8_t)(j + s[k] + key[k & 15]); t = s[k]; s[k] = s[j]; s[j] = t; }
    j = 0;
    for (unsigned k = 0; k < SECTOR; k++) {
        i++;
        j = (uint8_t)(j + s[i]);
        t = s[i]; s[i] = s[j]; s[j] = t;
        b[k] ^= s[(uint8_t)(s[i] + s[j])];
    }
}

static uint32_t le32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }

static bool header(uint8_t *h, uint32_t *at, uint32_t *n)
{
    rc4(h);
    *at = le32(h + 0x38);
    *n = le32(h + 0x3C);
    return le32(h) == 0x0FF0AA55u && *at && *n && *n <= MAX_SECTORS && *at < COPY_STRIDE && *at + *n <= COPY_STRIDE;
}

/* code linked at 0x03000000, vector table first: five copies of a minimal IDB around it */
static bool install_code(disk_t *d, const uint8_t *code, size_t size)
{
    if (size < 8 || size > MAX_SECTORS * SECTOR) return false;
    uint32_t sp = le32(code), pc = le32(code + 4), n = (uint32_t)((size + SECTOR - 1) / SECTOR);
    if (sp <= LOAD_AT || sp > 0x03090000u || (sp & 3) || !(pc & 1) || pc < LOAD_AT + 8 || pc >= LOAD_AT + size) return false;
    for (unsigned k = 0; k < COPIES; k++) {
        uint32_t lba = FIRST + k * COPY_STRIDE;
        uint8_t b[SECTOR] = { 0x55, 0xAA, 0xF0, 0x0F };
        b[0x38] = 4;
        b[0x3C] = (uint8_t)n; b[0x3D] = (uint8_t)(n >> 8);
        rc4(b);
        disk_write(d, lba, b, 1);                /* sector 1, with the system zone's size, stays as it is */
        for (uint32_t i = 0; i < n; i++) {
            size_t at = (size_t)i * SECTOR;
            memset(b, 0, sizeof b);
            memcpy(b, code + at, size - at < SECTOR ? size - at : SECTOR);
            rc4(b);
            disk_write(d, lba + 4 + i, b, 1);
        }
    }
    return true;
}

bool idb_install(disk_t *d, const uint8_t *file, size_t size, char *err, size_t errlen)
{
    uint8_t h[SECTOR];
    uint32_t at, n;
    for (size_t skip = 0; skip <= FIRST; skip += FIRST) {
        if (size < (skip + 1) * SECTOR) break;
        memcpy(h, file + skip * SECTOR, SECTOR);
        if (!header(h, &at, &n)) continue;
        size_t have = size / SECTOR - skip;
        if (have > END - FIRST) have = END - FIRST;
        if (have < at + n) break;
        disk_write(d, FIRST, file + skip * SECTOR, (unsigned)have);
        return true;
    }
    if (install_code(d, file, size)) return true;
    snprintf(err, errlen, "no boot loader in it: neither a dump of the flash's loader area (from physical sector 0x40 or 0 on) nor "
             "code linked at 0x03000000 that starts with its vector table (256 KiB at most)");
    return false;
}

bool idb_start(soc_t *s)
{
    emu_t *e = s->emu;
    core_t *a = &e->core[0];
    disk_t *d = s->card[1]->disk;
    for (unsigned k = 0; k < COPIES; k++) {
        uint8_t b[SECTOR];
        uint32_t lba = FIRST + k * COPY_STRIDE, at, n, i;
        if (sdcard_unreadable(s->card[1], lba, 1)) continue;
        disk_read(d, lba, b, 1);
        if (!header(b, &at, &n) || sdcard_unreadable(s->card[1], lba + at, n)) continue;
        for (i = 0; i < n; i++) {
            disk_read(d, lba + at + i, b, 1);
            rc4(b);
            for (uint32_t o = 0; o < SECTOR; o += 4) cpu_write32(a, LOAD_AT + i * SECTOR + o, le32(b + o));
        }
        emu_log(e, LOG_INFO, "boot ROM: starts the loader in the internal flash, copy %u", k);
        cpu_write32(a, LEFT_AT, 48);             /* what the ROM leaves for the loader: the CPU clock in MHz, ... */
        cpu_write32(a, LEFT_AT + 4, 2);          /* the boot source (2 = internal flash) */
        cpu_write32(a, LEFT_AT + 8, lba);        /* and the sector the loader area was found at */
        cpu_reset(a, LOAD_AT);
        /* the ROM's own work isn't run: the core starts after the time it takes [fitted: a player needs 41 ms more from a reset to
         * the firmware's start than the loader's code alone] */
        a->time_base += TM_USE(e, BOOT_ROM);
        a->syst_base_time = a->time_base;
        return true;
    }
    return false;
}
