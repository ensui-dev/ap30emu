/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Per-core address map: 64 KiB pages, each pointing at a RAM region, a device,
 * a bit-band alias or nothing (bus error).
 */
#ifndef AP30EMU_BUS_H
#define AP30EMU_BUS_H

#include "emu.h"

typedef enum { REG_NONE, REG_RAM, REG_ROM, REG_DEV, REG_BITBAND } region_kind_t;

typedef struct ram {
    const char *name;
    uint32_t size;
    uint8_t *data;
    bool powered;                                /* false (power domain off): core A reads 0, its stores are lost */
    bool lost;                                   /* contents lost since power-down (reads give garbage) */
    uint8_t wait;                                /* extra cycles per access (SRAM response cycle, GRF_INTER_CON0) */
    bool unclocked;                              /* interface / bus clock gated: accesses hang */
    uint32_t gated_banks;                        /* bit per 32 KiB bank whose clock is gated: accesses hang */
    struct dc_entry *dc;                         /* decoded instructions, one per halfword (cpu/exec.c; lazy) */
    uint8_t *codepg;                             /* per 256-byte page: decoded entries exist */
    struct jit_block **jit;                      /* compiled blocks by start halfword (cpu/jit_x64.c; lazy) */
} ram_t;

typedef struct region {
    region_kind_t kind;
    uint32_t base, size;                         /* addresses covered by this mapping */
    ram_t *ram;                                  /* REG_RAM / REG_ROM */
    uint32_t ram_off;                            /* offset of `base` inside ram */
    device_t *dev;                               /* REG_DEV */
    uint32_t bb_target;                          /* REG_BITBAND: base of the aliased 1 MiB */
    bool exec;                                   /* instruction fetch allowed (XN otherwise) */
    uint8_t xload, xstore;                       /* extra cycles per load / store for this map's core: across the
                                                  * bridge between the two cores' clock domains (soc_cross_costs) */
} region_t;

#define BUS_PAGES   65536u                       /* 64 KiB pages over 4 GiB */
#define BUS_MAX_REGIONS 96

typedef struct bus_map {
    region_t regions[BUS_MAX_REGIONS];
    unsigned nregions;
    region_t *page[BUS_PAGES];
} bus_map_t;

bus_map_t *bus_new(void);
void bus_free(bus_map_t *m);
void bus_map_ram(bus_map_t *m, uint32_t base, ram_t *ram, uint32_t off, uint32_t size, bool rom, bool exec);
void bus_map_dev(bus_map_t *m, device_t *d);
void bus_map_bitband(bus_map_t *m, uint32_t alias_base, uint32_t alias_size, uint32_t target);

region_t *bus_lookup_slow(const bus_map_t *m, uint32_t addr);

/* can a bus master reach this RAM offset right now (power, clocks) */
static inline bool ram_reachable(const ram_t *r, uint32_t off)
{
    return r->powered && !r->unclocked && !((r->gated_banks >> (off >> 15)) & 1);
}

/* Fast path: the page's first region; pages shared by several small regions
 * (boot ROM, SCS) fall back to a scan. */
static inline region_t *bus_lookup(const bus_map_t *m, uint32_t addr)
{
    region_t *r = m->page[addr >> 16];
    if (r && addr - r->base < r->size)
        return r;
    return bus_lookup_slow(m, addr);
}

/* contents changed: drop decoded instructions that overlap [off, off + len) (cpu/exec.c) */
void jit_forget_ram(ram_t *r);                 /* cpu/jit_*.c: drop the RAM's compiled blocks */
/* blocks compiled so far and the host code bytes written (0 when there is no JIT on this host) */
void jit_stats(uint64_t *blocks, uint64_t *bytes);
void ram_code_invalidate(ram_t *r, uint32_t off, uint32_t len);
/* forget all decoded instructions, compiled blocks and their hotness counts (as at power-on) */
void ram_code_reset(ram_t *r);
static inline void ram_written(ram_t *r, uint32_t off, uint32_t len)
{
    if (r->codepg) {
        uint32_t lo = off >= 2 ? off - 2 : 0;    /* a 32-bit instruction starting 2 bytes earlier */
        if (len > 256 || r->codepg[lo >> 8] || r->codepg[(off + len - 1) >> 8])
            ram_code_invalidate(r, off, len);
    }
}

ram_t *ram_new(const char *name, uint32_t size);
void ram_free(ram_t *r);

#endif
