/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
#include <stdlib.h>
#include <string.h>
#include "bus.h"

bus_map_t *bus_new(void)
{
    return calloc(1, sizeof(bus_map_t));
}

void bus_free(bus_map_t *m)
{
    free(m);
}

static region_t *add(bus_map_t *m, region_kind_t kind, uint32_t base, uint32_t size)
{
    if (m->nregions >= BUS_MAX_REGIONS)
        abort();
    region_t *r = &m->regions[m->nregions++];
    memset(r, 0, sizeof *r);
    r->kind = kind;
    r->base = base;
    r->size = size;
    for (uint64_t a = base & ~0xFFFFull; a < (uint64_t)base + size; a += 0x10000)
        if (!m->page[a >> 16])
            m->page[a >> 16] = r;
    return r;
}

region_t *bus_lookup_slow(const bus_map_t *m, uint32_t addr)
{
    for (unsigned i = 0; i < m->nregions; i++) {
        const region_t *r = &m->regions[i];
        if (addr - r->base < r->size)
            return (region_t *)r;
    }
    return 0;
}

void bus_map_ram(bus_map_t *m, uint32_t base, ram_t *ram, uint32_t off, uint32_t size, bool rom, bool exec)
{
    region_t *r = add(m, rom ? REG_ROM : REG_RAM, base, size);
    r->ram = ram;
    r->ram_off = off;
    r->exec = exec;
}

void bus_map_dev(bus_map_t *m, device_t *d)
{
    region_t *r = add(m, REG_DEV, d->base, d->size);
    r->dev = d;
}

void bus_map_bitband(bus_map_t *m, uint32_t alias_base, uint32_t alias_size, uint32_t target)
{
    region_t *r = add(m, REG_BITBAND, alias_base, alias_size);
    r->bb_target = target;
}

ram_t *ram_new(const char *name, uint32_t size)
{
    ram_t *r = calloc(1, sizeof *r);
    r->name = name;
    r->size = size;
    r->data = calloc(1, size);
    r->powered = true;
    return r;
}

void ram_free(ram_t *r)
{
    if (r) {
        free(r->data);
        free(r->dc);
        free(r->codepg);
        jit_forget_ram(r);
        free(r->jit);
        free(r);
    }
}
