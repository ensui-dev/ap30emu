/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Breakpoints, watchpoints and steps for a debugger outside the machine (debug.h).
 *
 * A breakpoint replaces the decoded instruction at its address by one that stops and then carries out the real one
 * (exec.c, f_stop); compiled code ends before it. The firmware's memory isn't changed, and everything else runs at full
 * speed. Watchpoints keep the accesses to their region off the inline paths, as the core's own DWT unit does. Both are
 * found by RAM word, so an access through the other core's address for the same RAM counts as well.
 */
#include "debug.h"
#include "cpu_int.h"
#include "../soc/soc.h"

static void resolve(emu_t *e, dbg_point_t *p)
{
    for (int k = 0; k < 2; k++) {
        region_t *r = bus_lookup(e->map[k], p->addr);
        bool ram = r && (r->kind == REG_RAM || r->kind == REG_ROM);
        p->at[k].ram = ram ? r->ram : 0;
        p->at[k].off = ram ? r->ram_off + (p->addr - r->base) : 0;
    }
}

static void changed(emu_t *e, const dbg_point_t *p)
{
    for (int k = 0; k < 2; k++) {
        if (p->kind == DBG_CODE) {
            if (p->at[k].ram) ram_code_invalidate(p->at[k].ram, p->at[k].off, 2);    /* decode it again */
        } else {
            core_t *c = &e->core[k];
            c->data_size = c->data2_size = 0;    /* the inline paths look again */
            c->dbg_look = true;                  /* the fetch too, after the instruction under way: its cost needs the region */
        }
        e->core[k].arb = true;                   /* out of compiled code that may be gone or go past it */
    }
}

static dbg_point_t *list(emu_t *e, enum dbg_kind kind, unsigned **n)
{
    *n = kind == DBG_CODE ? &e->nbp : &e->nwp;
    return kind == DBG_CODE ? e->bp : e->wp;
}

bool dbg_add(emu_t *e, enum dbg_kind kind, uint32_t addr, uint32_t len)
{
    unsigned *n;
    dbg_point_t *l = list(e, kind, &n), p = { .addr = addr, .len = kind == DBG_CODE ? 2 : len, .kind = (uint8_t)kind };
    if (kind == DBG_CODE) p.addr &= ~1u;
    for (unsigned i = 0; i < *n; i++)
        if (l[i].addr == p.addr && l[i].len == p.len && l[i].kind == p.kind) return true;    /* GDB may repeat itself */
    if (*n >= DBG_POINTS || !p.len) return false;
    resolve(e, &p);
    if (kind == DBG_CODE && !p.at[0].ram && !p.at[1].ram) return false;
    l[(*n)++] = p;
    changed(e, &p);
    return true;
}

bool dbg_remove(emu_t *e, enum dbg_kind kind, uint32_t addr, uint32_t len)
{
    unsigned *n;
    dbg_point_t *l = list(e, kind, &n);
    if (kind == DBG_CODE) { addr &= ~1u; len = 2; }
    for (unsigned i = 0; i < *n; i++)
        if (l[i].addr == addr && l[i].len == len && l[i].kind == kind) {
            dbg_point_t p = l[i];
            l[i] = l[--*n];
            changed(e, &p);
            return true;
        }
    return false;
}

void dbg_clear(emu_t *e)
{
    while (e->nbp) dbg_remove(e, DBG_CODE, e->bp[0].addr, 2);
    while (e->nwp) dbg_remove(e, (enum dbg_kind)e->wp[0].kind, e->wp[0].addr, e->wp[0].len);
    for (int k = 0; k < 2; k++) e->core[k].dbg = 0;
}

void dbg_step(core_t *c, uint32_t lo, uint32_t hi)
{
    c->dbg_lo = lo;
    c->dbg_hi = hi;
    c->dbg_why = DBG_STEP;
    c->dbg = c->dbg_in ? DBG_HALT : DBG_ONE;     /* inside an instruction: that is the one */
    c->arb = true;
}

/* ---- stops --------------------------------------------------------------------------------------------------------- */
static void stop(core_t *c, enum dbg_why why)
{
    emu_t *e = c->emu;
    for (int k = 0; k < 2; k++) {                /* a step under way ends with any stop; a watchpoint waits its turn */
        core_t *o = &e->core[k];
        if (!(o->dbg & DBG_HALT) || o->dbg_why == DBG_STEP) o->dbg = 0;
    }
    c->arb = true;                               /* afterwards back to cpu_run, which looks at dbg */
    if (e->dbg_stop) e->dbg_stop(e->dbg_ctx, c, why);
}

bool dbg_code_in(const emu_t *e, const ram_t *r, uint32_t off)
{
    for (unsigned i = 0; i < e->nbp; i++)
        for (int k = 0; k < 2; k++)
            if (e->bp[i].at[k].ram == r && e->bp[i].at[k].off == off) return true;
    return false;
}

bool dbg_code_at(const emu_t *e, uint32_t pc)
{
    for (unsigned i = 0; i < e->nbp; i++) if (e->bp[i].addr == pc) return true;
    return false;
}

/* inside an instruction: its address is insn_pc, r[15] already the next one's */
static bool stop_inside(core_t *c, enum dbg_why why)
{
    uint32_t pc = c->insn_pc;
    c->dbg_in = true;
    stop(c, why);
    c->dbg_in = false;
    if (c->insn_pc == pc) return false;
    c->itstate = 0;
    cpu_branch(c, c->insn_pc);
    return true;
}

bool dbg_insn(core_t *c)
{
    if (c->dbg & DBG_SKIP || !dbg_code_at(c->emu, c->insn_pc)) return false;
    return stop_inside(c, DBG_BREAK);
}

/* as a debug probe does it: stop at the BKPT, go on after it */
bool dbg_bkpt(core_t *c)
{
    if (!c->emu->dbg_stop) return false;
    stop_inside(c, DBG_BKPT);
    return true;
}

void dbg_before(core_t *c)
{
    uint32_t pc = c->r[15];
    if (c->dbg_why == DBG_STEP && pc >= c->dbg_lo && pc < c->dbg_hi) { c->dbg = DBG_ONE; return; }
    c->dbg = 0;
    stop(c, (enum dbg_why)c->dbg_why);
    if (c->r[15] == pc) c->dbg |= DBG_SKIP;
}

/* ---- watchpoints ---------------------------------------------------------------------------------------------------- */
bool dbg_covers(const emu_t *e, const ram_t *r, uint32_t off, uint32_t size)
{
    for (unsigned i = 0; i < e->nwp; i++)
        for (int k = 0; k < 2; k++)
            if (e->wp[i].at[k].ram == r && e->wp[i].at[k].off <= off + (size - 1) && off <= e->wp[i].at[k].off + (e->wp[i].len - 1))
                return true;
    return false;
}

void dbg_access(emu_t *e, core_t *by, const ram_t *r, uint32_t off, uint32_t addr, int size, bool write)
{
    for (unsigned i = 0; i < e->nwp; i++) {
        const dbg_point_t *p = &e->wp[i];
        if (p->kind == (write ? DBG_READ : DBG_WRITE)) continue;
        bool hit = !r && addr <= p->addr + (p->len - 1) && p->addr <= addr + (unsigned)(size - 1);
        for (int k = 0; k < 2 && r; k++)
            hit |= p->at[k].ram == r && p->at[k].off <= off + (unsigned)(size - 1) && off <= p->at[k].off + (p->len - 1);
        if (!hit) continue;
        core_t *c = by ? by : e->core[0].state != CORE_RUN && e->core[1].state == CORE_RUN ? &e->core[1] : &e->core[0];
        if (c->dbg & DBG_HALT && c->dbg_why == DBG_WATCH) return;    /* the first one of an instruction */
        c->dbg = (c->dbg & DBG_SKIP) | DBG_HALT;
        c->dbg_why = DBG_WATCH;
        c->dbg_watch = p->addr;
        c->dbg_kind = p->kind;
        c->dbg_dma = !by;
        c->arb = true;
        return;
    }
}

/* ---- the core at a stop ----------------------------------------------------------------------------------------------- */
uint32_t dbg_pc(const core_t *c) { return c->dbg_in ? c->insn_pc : c->r[15]; }

void dbg_set_pc(core_t *c, uint32_t pc)
{
    pc &= ~1u;
    if (c->dbg_in) { c->insn_pc = pc; return; }
    if (c->r[15] == pc) return;
    c->r[15] = pc;
    c->itstate = 0;
    fetch_reset(c);
}

static uint32_t span(core_t *c, uint32_t addr, uint32_t n, region_t **r)
{
    *r = bus_lookup(c->map, addr);
    if (!*r || !n || (*r)->kind == REG_NONE) return 0;
    uint32_t left = (*r)->size - (addr - (*r)->base);
    return n < left ? n : left;
}

/* one access to a register, the core's own state kept out of it (a read can cost wait cycles, or hang the core) */
static bool reg_access(core_t *c, const region_t *r, uint32_t addr, int size, uint32_t *v, bool write)
{
    device_t *d = r->dev;
    core_state_t state = c->state;
    uint32_t stall = c->stall;
    uint64_t cycles = c->cycles;
    bool err = c->bus_err, ok;
    c->bus_err = false;
    if (write) { if (d->write) d->write(d->ctx, c, addr - d->base, *v, size); }
    else *v = d->read ? d->read(d->ctx, c, addr - d->base, size) : 0;
    ok = !c->bus_err;
    if (c->state == CORE_STALL && state != CORE_STALL) { c->state = state; ok = false; }
    c->bus_err = err;
    c->stall = stall;
    c->cycles = cycles;
    return ok;
}

static int reg_size(uint32_t addr, uint32_t n) { return !(addr & 3) && n >= 4 ? 4 : !(addr & 1) && n >= 2 ? 2 : 1; }

uint32_t dbg_read(core_t *c, uint32_t addr, uint8_t *out, uint32_t n)
{
    uint32_t done = 0;
    while (done < n) {
        region_t *r;
        uint32_t a = addr + done, k = span(c, a, n - done, &r);
        if (!k) break;
        if (r->kind == REG_RAM || r->kind == REG_ROM) memcpy(out + done, r->ram->data + r->ram_off + (a - r->base), k);
        else if (r->kind == REG_DEV) {
            uint32_t v;
            k = (uint32_t)reg_size(a, k);
            if (!reg_access(c, r, a, (int)k, &v, false)) break;
            for (uint32_t i = 0; i < k; i++) out[done + i] = (uint8_t)(v >> (8 * i));
        } else {                                 /* bit-band alias: a word a bit */
            uint32_t bit = (a - r->base) >> 2;
            uint8_t b;
            if (dbg_read(c, r->bb_target + (bit >> 3), &b, 1) != 1) break;
            out[done] = a & 3 ? 0 : b >> (bit & 7) & 1;
            k = 1;
        }
        done += k;
    }
    return done;
}

uint32_t dbg_write(core_t *c, uint32_t addr, const uint8_t *in, uint32_t n)
{
    uint32_t done = 0;
    while (done < n) {
        region_t *r;
        uint32_t a = addr + done, k = span(c, a, n - done, &r);
        if (!k) break;
        if (r->kind == REG_RAM) {
            uint32_t off = r->ram_off + (a - r->base);
            memcpy(r->ram->data + off, in + done, k);
            ram_written(r->ram, off, k);
            c->emu->core[0].arb = c->emu->core[1].arb = true;    /* the code under way may be gone */
        } else if (r->kind == REG_DEV) {
            uint32_t v = 0;
            k = (uint32_t)reg_size(a, k);
            for (uint32_t i = 0; i < k; i++) v |= (uint32_t)in[done + i] << (8 * i);
            if (!reg_access(c, r, a, (int)k, &v, true)) break;
        } else if (r->kind == REG_BITBAND) {
            uint32_t bit = (a - r->base) >> 2;
            uint8_t b;
            if (!(a & 3)) {
                if (dbg_read(c, r->bb_target + (bit >> 3), &b, 1) != 1) break;
                b = (uint8_t)((b & ~(1u << (bit & 7))) | (in[done] & 1u) << (bit & 7));
                if (dbg_write(c, r->bb_target + (bit >> 3), &b, 1) != 1) break;
            }
            k = 1;
        } else break;                            /* the boot ROM */
        done += k;
    }
    return done;
}
