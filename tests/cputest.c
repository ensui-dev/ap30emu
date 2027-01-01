/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Test API for the CPU core alone: one core on a flat 128 KiB RAM at address 0,
 * driven one instruction at a time from Python (ctypes). Used by the
 * instruction tests and the developer-only differential test.
 */
#include <stdlib.h>
#include <string.h>
#include "../src/emu_int.h"
#include "../src/cpu/cpu_int.h"

typedef struct ct {
    emu_t *e;
    ram_t *ram, *data;                           /* two banks: code (and data), data alone */
} ct_t;

ct_t *ct_new(void)
{
    ct_t *t = calloc(1, sizeof *t);
    t->e = emu_new();
    t->e->log_level = LOG_ERR;
    t->e->map[0] = bus_new();
    t->e->map[1] = bus_new();
    t->ram = ram_new("ram", 0x20000);
    bus_map_ram(t->e->map[0], 0, t->ram, 0, 0x20000, false, true);
    t->data = ram_new("data", 0x8000);
    bus_map_ram(t->e->map[0], 0x02000000u, t->data, 0, 0x8000, false, true);
    cpu_init(&t->e->core[0], t->e, 0, "core", t->e->map[0]);
    bus_map_dev(t->e->map[0], scs_device(&t->e->core[0]));
    core_t *c = &t->e->core[0];
    fetch_init();                                /* cpu_reset() does it on the way ct_boot() takes */
    c->state = CORE_RUN;
    c->tbit = true;
    c->ccr = 1u << 9;
    c->shcsr = 7u << 16;                         /* fault handlers enabled */
    return t;
}

void ct_free(ct_t *t)
{
    ram_free(t->ram);
    ram_free(t->data);
    bus_free(t->e->map[0]);
    bus_free(t->e->map[1]);
    free(t->e);
    free(t);
}

void ct_write(ct_t *t, uint32_t addr, const uint8_t *p, uint32_t n)
{
    memcpy(t->ram->data + addr, p, n);
    ram_code_invalidate(t->ram, addr, n);       /* like every other RAM writer */
}
void ct_read(ct_t *t, uint32_t addr, uint8_t *p, uint32_t n) { memcpy(p, t->ram->data + addr, n); }
void ct_set_reg(ct_t *t, unsigned i, uint32_t v) { t->e->core[0].r[i] = v; if (i == 13) t->e->core[0].msp = v; }
uint32_t ct_get_reg(ct_t *t, unsigned i) { return t->e->core[0].r[i]; }
void ct_set_apsr(ct_t *t, uint32_t v) { apsr_set(&t->e->core[0], v); }
uint32_t ct_get_apsr(ct_t *t) { return apsr_get(&t->e->core[0]); }
void ct_set_itstate(ct_t *t, uint32_t v) { t->e->core[0].itstate = (uint8_t)v; }
uint32_t ct_get_itstate(ct_t *t) { return t->e->core[0].itstate; }
/* Run whole programs: from the reset vector at `vtor`, until BKPT / lockup or max steps.
 * Returns the number of steps run; the core state tells why it stopped. */
uint32_t ct_boot(ct_t *t, uint32_t vtor)
{
    core_t *c = &t->e->core[0];
    cpu_reset(c, vtor);
    return c->state == CORE_RUN;
}

/* the production run loop (arbitration + exec_run), limited to about `max` instructions */
uint64_t ct_run(ct_t *t, uint64_t max)
{
    core_t *c = &t->e->core[0];
    uint64_t n0 = c->insn_count;
    while (c->insn_count - n0 < max && c->state == CORE_RUN) {
        if (c->arb || c->late) {
            c->cycles += cpu_step(c);            /* takes a pending exception or runs one instruction */
            continue;
        }
        uint64_t left = max - (c->insn_count - n0);
        exec_run(c, c->cycles + (left < 1000 ? left : 1000));
    }
    return c->insn_count - n0;
}

int ct_state(ct_t *t) { return (int)t->e->core[0].state; }
uint64_t ct_cycles(ct_t *t) { return t->e->core[0].cycles; }
uint64_t ct_insns(ct_t *t) { return t->e->core[0].insn_count; }
uint32_t ct_get_xreg(ct_t *t, unsigned which)
{
    core_t *c = &t->e->core[0];
    switch (which) {
    case 0: return c->msp;
    case 1: return c->psp;
    case 2: return c->control;
    case 3: return c->primask;
    case 4: return c->basepri;
    case 5: return c->hfsr;
    default: return 0;
    }
}
void ct_irq(ct_t *t, unsigned line, int level) { cpu_set_irq(&t->e->core[0], line, level != 0); }

uint32_t ct_get_ipsr(ct_t *t) { return t->e->core[0].ipsr; }
uint32_t ct_get_cfsr(ct_t *t) { return t->e->core[0].cfsr; }
void ct_set_vtor(ct_t *t, uint32_t v) { t->e->core[0].vtor = v; }

/* Run `n` instructions from r15 through the production run loop (ct_run: exec_run and its chained
 * fast paths), starting from the same state as ct_step. Returns the number of instructions run. */
uint64_t ct_run_seq(ct_t *t, uint64_t n)
{
    core_t *c = &t->e->core[0];
    c->state = CORE_RUN;
    c->ipsr = 0;
    c->control = 0;
    c->primask = c->faultmask = c->basepri = 0;
    memset(c->active, 0, sizeof c->active);
    memset(c->pending, 0, sizeof c->pending);
    c->cfsr = c->hfsr = 0;
    c->tbit = true;
    c->msp = c->r[13];
    c->arb = false;
    c->cycles += 100;                            /* nothing left over from the run before: the same cycles each time */
    fetch_reset(c);
    return ct_run(t, n);
}

/* JIT for ct_run / ct_run_seq: 0 off, 1 on (compile at the first arrival) */
void ct_set_jit(ct_t *t, int on)
{
    t->e->no_jit = !on;
    t->e->jit_hot = 1;
}

/* blocks compiled so far, by all machines; -1: no JIT on this host */
int64_t ct_jit_blocks(void)
{
#if defined(JIT_X64) || defined(JIT_ARM64)
    uint64_t n, bytes;
    jit_stats(&n, &bytes);
    return (int64_t)n;
#else
    return -1;
#endif
}

void ct_set_wait(ct_t *t, unsigned w) { t->ram->wait = (uint8_t)w; t->e->core[0].fetch_size = 0; t->e->core[0].data_size = t->e->core[0].data2_size = 0; }

/* Execute one instruction at r15. Returns 0 if it completed without taking an
 * exception, else the exception number taken (or 255 for halt / lockup). */
int ct_step(ct_t *t)
{
    core_t *c = &t->e->core[0];
    /* every case starts in thread mode with no exception active or pending */
    c->state = CORE_RUN;
    c->ipsr = 0;
    c->control = 0;
    c->primask = c->faultmask = c->basepri = 0;
    memset(c->active, 0, sizeof c->active);
    memset(c->pending, 0, sizeof c->pending);
    c->cfsr = c->hfsr = 0;
    c->tbit = true;
    c->msp = c->r[13];
    uint32_t ipsr0 = c->ipsr;
    exec_one(c);
    if (c->state != CORE_RUN) return 255;
    if (c->ipsr != ipsr0) return (int)c->ipsr;
    return 0;
}
