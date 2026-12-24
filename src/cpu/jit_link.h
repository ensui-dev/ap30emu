/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Direct jumps between compiled blocks, for jit_x64.c and jit_arm64.c (each includes it once and defines link_jump).
 *
 * A block's exit to a known target is a jump that goes to its own way out, back to the dispatcher, until the target
 * has a block for the same mapping; then it goes straight there. When that block is dropped (its code was written) or
 * replaced, the jump gets its way out back, so a dropped block is never entered. Every such jump is remembered by its
 * target until all code is flushed; those in blocks no longer used are patched along, which does no harm. */
#ifndef JIT_LINK_H
#define JIT_LINK_H

static void link_jump(uint8_t *field, const uint8_t *to);

static struct jlink { ram_t *r; uint32_t idx, map, next; uint8_t *field; const uint8_t *out; } *links;
static uint32_t nlinks, link_cap, link_head[1u << 14];           /* index 0: none */
/* what a block was compiled for besides its place in the RAM: with it, equal numbers mean the same guest PC and costs */
static struct { uint32_t fbase, fsz, off, fw; } maps[64];
static uint32_t nmaps;

static uint32_t *link_list(const ram_t *r, uint32_t idx)
{
    return &link_head[(idx ^ idx >> 14 ^ (uint32_t)((uintptr_t)r >> 4) * 0x9E5u) & (sizeof link_head / sizeof link_head[0] - 1)];
}

static void link_reset(void) { nlinks = nmaps = 0; memset(link_head, 0, sizeof link_head); }

/* the mapping's number, or -1: no more room (flush all code, which resets them) */
static int link_map(uint32_t fbase, uint32_t fsz, uint32_t off, uint32_t fw)
{
    for (uint32_t i = 0; i < nmaps; i++)
        if (maps[i].fbase == fbase && maps[i].fsz == fsz && maps[i].off == off && maps[i].fw == fw) return (int)i;
    if (nmaps == sizeof maps / sizeof maps[0]) return -1;
    maps[nmaps].fbase = fbase; maps[nmaps].fsz = fsz; maps[nmaps].off = off; maps[nmaps].fw = fw;
    return (int)nmaps++;
}

/* the jump at field, now to out, belongs to the block at r's halfword idx; to: that block's code if there is one */
static void link_add(ram_t *r, uint32_t idx, uint32_t map, uint8_t *field, const uint8_t *out, const uint8_t *to)
{
    if (nlinks + 1 >= link_cap) {
        uint32_t n = link_cap ? link_cap * 2 : 4096;
        struct jlink *p = realloc(links, n * sizeof *p);
        if (!p) return;                          /* this exit stays with the dispatcher */
        links = p; link_cap = n;
    }
    uint32_t *head = link_list(r, idx);
    links[++nlinks] = (struct jlink){ r, idx, map, *head, field, out };
    *head = nlinks;
    if (to) link_jump(field, to);
}

/* all jumps to that block: to its code, or (to = 0) back to their ways out */
static void link_set(const ram_t *r, uint32_t idx, uint32_t map, const uint8_t *to)
{
    for (uint32_t i = *link_list(r, idx); i; i = links[i].next)
        if (links[i].r == r && links[i].idx == idx && links[i].map == map) link_jump(links[i].field, to ? to : links[i].out);
}

#endif
