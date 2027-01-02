/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Cortex-M3 core: memory access, exception model (priorities, preemption,
 * stacking, EXC_RETURN, fault escalation, lockup), special registers, sleep,
 * SysTick, and the System Control Space (NVIC / SCB / SysTick registers).
 * Behaviour from the ARMv7-M Architecture Reference Manual and the Cortex-M3
 * Technical Reference Manual.
 */
#include <stdio.h>
#include <string.h>
#include "cpu_int.h"
#include "debug.h"
#include "../state.h"
#include "../emu_int.h"

#define CCR_UNALIGN_TRP (1u << 3)
#define CCR_DIV0_TRP    (1u << 4)
#define CCR_STKALIGN    (1u << 9)
#define SHCSR_MEMFAULTENA (1u << 16)
#define SHCSR_BUSFAULTENA (1u << 17)
#define SHCSR_USGFAULTENA (1u << 18)
#define SCR_SEVONPEND   (1u << 4)

static void arb_dirty(core_t *c);
static void late_deliver(core_t *c, uint64_t by);

/* ---- timing ----------------------------------------------------------------------------- */
/* fixed-point conversions: multiplications only, no 128-bit division on the hot path */
emu_time_t core_now(const core_t *c)
{
    unsigned __int128 d = (unsigned __int128)(c->cycles - c->cycles_base) * c->ps_per_cycle_fx;
    return c->time_base + (emu_time_t)(d >> 32);
}

static uint64_t cycles_at(const core_t *c, emu_time_t t)
{
    if (t <= c->time_base)
        return c->cycles_base;
    unsigned __int128 d = (unsigned __int128)(t - c->time_base) * c->cycles_per_ps_fx;
    return c->cycles_base + (uint64_t)(d >> 64);
}

static void set_rate(core_t *c, uint64_t hz)
{
    c->hz = hz;
    c->ps_per_cycle_fx = (uint64_t)(((unsigned __int128)PS_PER_S << 32) / hz);
    c->cycles_per_ps_fx = (uint64_t)(((unsigned __int128)hz << 64) / PS_PER_S);
}

static void systick_resched(core_t *c);

void cpu_set_hz(core_t *c, uint64_t hz)
{
    if (!hz || hz == c->hz)
        return;
    emu_time_t now = core_now(c);
    c->time_base = now;
    c->cycles_base = c->cycles;
    set_rate(c, hz);
    systick_resched(c);
}

/* ---- memory --------------------------------------------------------------------------------- */
static uint32_t ram_get(const uint8_t *p, int size)
{
    switch (size) {
    case 1: return p[0];
    case 2: { uint16_t v; memcpy(&v, p, 2); return v; }
    default: { uint32_t v; memcpy(&v, p, 4); return v; }
    }
}

static void ram_put(uint8_t *p, int size, uint32_t v)
{
    switch (size) {
    case 1: p[0] = (uint8_t)v; break;
    case 2: { uint16_t x = (uint16_t)v; memcpy(p, &x, 2); break; }
    default: memcpy(p, &v, 4); break;
    }
}

static void stall(core_t *c, uint32_t addr, const char *what)
{
    emu_hwwarn(c->emu, "unreachable-ram-access", "%s: %s 0x%08x while its power domain is off or its clocks are "
               "gated: the bus stalls (M3 device runs)", c->name, what, addr);
    c->state = CORE_STALL;
    if (c->emu->bus_hang == BUS_HANG_HOLD) c->emu->bus_hung = true;
}

static void data_vars(core_t *c)                 /* after a change of a cached region: core_t.data_var */
{
    c->data_var = (uint16_t)((c->data_wait + 2 * (c->data_base == c->fetch_base)) << 8);
    c->data2_var = (uint16_t)((c->data2_wait + 2 * (c->data2_base == c->fetch_base)) << 8);
}

typedef enum { BUS_OK, BUS_ERROR, BUS_STALL } bus_result_t;

/* a store to the boot ROM is lost; it is often one through a null pointer, so say it, once in a row per instruction */
static void rom_store(core_t *c, uint32_t addr, int size, uint32_t v)
{
    if (c->emu->rom_stop) {
        emu_log(c->emu, LOG_ERR, "%s: store of 0x%0*x to the boot ROM at 0x%08x (a null pointer?): stopped (--rom-write stop)",
                c->name, size * 2, size == 4 ? v : v & ((1u << (8 * size)) - 1), addr);
        cpu_dump(c, LOG_ERR);
        c->emu->stop = true;
        c->emu->exit_code = 3;
        return;
    }
    static uint32_t last_pc = 1;
    static unsigned said;
    if (c->insn_pc == last_pc || said > 20) return;
    last_pc = c->insn_pc;
    if (++said > 20) emu_log(c->emu, LOG_WARN, "%s: more stores to the boot ROM are not logged", c->name);
    else emu_log(c->emu, LOG_WARN, "%s: store of 0x%0*x to the boot ROM at 0x%08x is ignored (a null pointer? pc 0x%08x)", c->name,
                 size * 2, size == 4 ? v : v & ((1u << (8 * size)) - 1), addr, c->insn_pc);
}

static inline bool is_apb(uint32_t addr)
{
    return (addr >= 0x40000000u && addr < 0x40190000u) || (addr >= 0x50010000u && addr < 0x50040000u);
}

/* one access; a bus error raises nothing here, *bad is its address */
static bus_result_t bus_try(core_t *c, uint32_t addr, int size, uint32_t *v, bool write, uint32_t *bad)
{
    *bad = addr;
    region_t *r = bus_lookup(c->map, addr);
    if (!r || addr + (uint32_t)size - 1 - r->base >= r->size) {
        emu_log(c->emu, LOG_WARN, "%s: %s of unmapped 0x%08x (pc 0x%08x)", c->name, write ? "write" : "read",
                addr, c->insn_pc);
        return BUS_ERROR;
    }
    switch (r->kind) {
    case REG_RAM:
    case REG_ROM: {
        if (!ram_reachable(r->ram, r->ram_off + (addr - r->base)) && c->emu->ram_sync)
            c->emu->ram_sync(c->emu, core_now(c));
        if (!r->ram->powered && c->id == 0 && !c->emu->unpowered_hang) {   /* measured (MUNIX T35), clocks on or off */
            emu_hwwarn(c->emu, "highram-no-power", "%s: %s 0x%08x with PD_HIGH powered down (pc 0x%08x): %s", c->name,
                       write ? "write" : "read", addr, c->insn_pc, write ? "the store is lost" : "it gives 0");
            if (!write) *v = 0;
            return BUS_OK;
        }
        if (!ram_reachable(r->ram, r->ram_off + (addr - r->base))) {
            stall(c, addr, write ? "write" : "read");
            return BUS_STALL;
        }
        if (!write)                              /* stores go through the write buffer without waiting */
            { c->stall += r->ram->wait + r->xload; if (r->xload) c->far_at = c->cycles; }
        else
            c->stall += r->xstore;               /* across the bridge: the store waits for it */
        if (r->ram->gated_banks || c->nwatch) c->data_size = c->data2_size = 0;  /* bank gating / watchpoints */
        else if (r->xload | r->xstore | ((r->base | r->size) & 3)) {}   /* across the bridge: never on the inline paths */
        else if (c->emu->nwp && dbg_covers(c->emu, r->ram, r->ram_off, r->size)) {}    /* a debugger's */
        else if ((c->dwt_rd | c->dwt_wr) && dwt_covers(c, r->base, r->size, r->kind == REG_RAM)) {}   /* a watchpoint */
        else {
        if (c->data_base != r->base || !c->data_size) {   /* keep the previous region as the second entry */
            c->data2_ptr = c->data_ptr; c->data2_base = c->data_base; c->data2_size = c->data_size;
            c->data2_wait = c->data_wait; c->data2_writable = c->data_writable;
            c->data2_ram = c->data_ram; c->data2_ramoff = c->data_ramoff;
        }
        c->data_ram = r->ram;
        c->data_ramoff = r->ram_off;
        c->data_ptr = r->ram->data + r->ram_off;   /* remember the region for the inline fast path */
        c->data_base = r->base;
        c->data_size = r->size;
        c->data_wait = r->ram->wait;
        c->data_writable = r->kind == REG_RAM;
        data_vars(c);
        }
        uint8_t *p = r->ram->data + r->ram_off + (addr - r->base);
        if (c->emu->nwp) dbg_access(c->emu, c, r->ram, r->ram_off + (addr - r->base), addr, size, write);
        if (write) {
            if (r->kind == REG_ROM) {            /* nothing happens, as measured (MUNIX T31): no fault, ROM unchanged */
                if (c->emu->rom_fault) return BUS_ERROR;
                rom_store(c, addr, size, *v);
                return BUS_OK;
            }
            if (c->nwatch) {                     /* matched by RAM word, so a store through an alias counts */
                uint32_t so = r->ram_off + (addr - r->base);
                for (int i = cpu_watch_hit(c, r->ram, so, size, 0); i >= 0; i = cpu_watch_hit(c, r->ram, so, size, i + 1)) {
                    int j = c->watch_at[i][0].ram == r->ram && so <= c->watch_at[i][0].off + 3 &&
                            so + (uint32_t)size > c->watch_at[i][0].off ? 0 : 1;
                    uint8_t *wp = r->ram->data + c->watch_at[i][j].off;
                    uint32_t old = ram_get(wp, 4);
                    ram_put(p, size, *v);
                    ram_written(r->ram, so, (uint32_t)size);
                    uint32_t now = ram_get(wp, 4);
                    if (now == old) continue;
                    char via[32] = "";
                    if (addr < c->watch[i] || addr > c->watch[i] + 3)
                        snprintf(via, sizeof via, " (store at 0x%08x)", addr);
                    emu_log(c->emu, LOG_INFO, "%s: watch 0x%08x: 0x%08x -> 0x%08x by pc 0x%08x lr 0x%08x%s",
                            c->name, c->watch[i], old, now, c->insn_pc, c->r[14], via);
                }
            }
            ram_put(p, size, *v);
            ram_written(r->ram, r->ram_off + (addr - r->base), (uint32_t)size);
        } else {
            *v = ram_get(p, size);
        }
        return BUS_OK;
    }
    case REG_DEV: {
        device_t *d = r->dev;
        if (addr & (uint32_t)(size - 1)) {       /* registers see aligned accesses only: the core splits an unaligned one
                                                  * into bytes and halfwords (undefined for device memory in ARMv7-M) */
            uint32_t all = 0;
            for (int i = 0, n; i < size; i += n) {
                n = ((addr + (uint32_t)i) & 1) || size - i == 1 ? 1 : 2;
                uint32_t part = (*v >> (8 * i)) & (n == 1 ? 0xFFu : 0xFFFFu);
                bus_result_t res = bus_try(c, addr + (uint32_t)i, n, &part, write, bad);
                if (res != BUS_OK) return res;
                all |= (part & (n == 1 ? 0xFFu : 0xFFFFu)) << (8 * i);
            }
            if (!write) *v = all;
            return BUS_OK;
        }
        c->bus_err = false;
        c->stall += write ? r->xstore : r->xload;
        if (c->emu->nwp) dbg_access(c->emu, c, 0, 0, addr, size, write);
        uint32_t off = addr - d->base;
        bool lost = d->clock_off && emu_clock_off(c->emu, d, off, *v, write, c->insn_pc);
        if (write && c->emu->apb_until && is_apb(addr)) {   /* (cru_write) */
            emu_t *e = c->emu;
            bool i2c = !strncmp(d->name, "i2c", 3), grf = !strcmp(d->name, "grf");
            unsigned k = e->apb_next;
            bool hit = k == APB_I2C ? i2c : k == APB_ONE_GRF ? grf : k == APB_ONE_ALL_DSB ? !i2c : true;
            emu_time_t until = e->apb_until;
            e->apb_next = APB_I2C;
            if (core_now(c) >= until || k >= APB_ONE_GRF) e->apb_until = 0;    /* to 1: one store, lost or not */
            if (!d->in_reset && !lost && hit && core_now(c) < until) {
                lost = true;
                emu_hwwarn(e, "store-after-divider", "%s: the store of 0x%08x to +0x%03x is lost: the APB divider has just changed (CRU CLKSEL1 bits 9:8; "
                           "MUNIX T39, T45): wait 2 us (pc 0x%08x)", d->name, *v, off, c->insn_pc);
            }
        }
        if (write) {
            if (d->in_reset) emu_reset_store(c->emu, &d->lost_noted, d->name, off, *v, c->insn_pc);
            else if (d->write && !lost) d->write(d->ctx, c, off, *v, size);
            for (unsigned i = 0; i < c->nwatch; i++)   /* a register: every write (reading back could have effects) */
                if (addr <= c->watch[i] + 3 && addr + (uint32_t)size > c->watch[i])
                    emu_log(c->emu, LOG_INFO, "%s: watch 0x%08x: %s write%d of 0x%08x at 0x%08x by pc 0x%08x lr 0x%08x",
                            c->name, c->watch[i], d->name, size * 8, *v, addr, c->insn_pc, c->r[14]);
        } else {
            *v = d->read ? d->read(d->ctx, c, off, size) : 0;
        }
        if (c->emu->trace_mask >> (d->trace_id & 63) & 1)
            emu_log(c->emu, LOG_INFO, "trace %s %s%d +0x%03x %s 0x%08x (%s pc 0x%08x)", d->name, write ? "W" : "R",
                    size * 8, off, write ? "<-" : "->", *v, c->name, c->insn_pc);
        if (c->state == CORE_STALL) return BUS_STALL;
        if (c->bus_err) return BUS_ERROR;
        return BUS_OK;
    }
    case REG_BITBAND: {
        uint32_t n = (addr - r->base) >> 2;
        uint32_t byte = r->bb_target + (n >> 3), bit = n & 7, b;
        bus_result_t res = bus_try(c, byte, 1, &b, false, bad);
        if (res != BUS_OK) return res;
        if (write) {
            b = (*v & 1) ? (b | (1u << bit)) : (b & ~(1u << bit));
            return bus_try(c, byte, 1, &b, true, bad);
        }
        *v = (b >> bit) & 1;
        return BUS_OK;
    }
    default:
        return BUS_ERROR;
    }
}

/* a data access of an instruction: false after a fault or a stall */
static bool bus_access(core_t *c, uint32_t addr, int size, uint32_t *v, bool write)
{
    uint32_t bad;
    bus_result_t res = bus_try(c, addr, size, v, write, &bad);
    if (res == BUS_ERROR) {
        c->bfar = bad;
        cpu_fault(c, EXC_BUSFAULT, CFSR_PRECISERR | CFSR_BFARVALID);
    }
    return res == BUS_OK;
}

/* Exception timing, fitted to MUNIX T10 on the device (an SVC with a BX LR handler: 26 cycles in all at 0 wait
 * states, 29 at 1; a tail-chained second interrupt 9 / 11 more): entry 12 cycles (ARM DDI 0337 ch5) + the vector
 * read and the handler's refill, a wait each; return 11 + the refill of the code returned to; a tail-chain 7 + the
 * vector and the refill. Faults cost what an SVC does [inferred]. */
static unsigned exc_entry_cycles(const core_t *c) { return 12 + 2 * c->fetch_wait; }
/* An interrupt's is 2 less: pended by a store, entry and return with a BX LR take 23 / 26 cycles against an SVC's 26 / 29
 * with its own [measured: MUNIX T22 P1, P2, P5; that the 2 are saved on the way in is inferred] */
static unsigned exc_irq_cycles(const core_t *c) { return 10 + 2 * c->fetch_wait; }
static unsigned exc_tailchain_cycles(const core_t *c) { return 7 + 2 * c->fetch_wait; }
static unsigned exc_exit_cycles(const core_t *c) { return 11 + c->fetch_wait; }

/* APB peripherals (memory_map.md: 0x40000000-0x4018FFFF on pclk_logic; GRF / PMU / GPIO2 at 0x5001-0x5003) */

bool mem_read_slow(core_t *c, uint32_t addr, int size)
{
    uint32_t *v = &c->mv;
    if ((addr & (uint32_t)(size - 1)) && (c->ccr & CCR_UNALIGN_TRP)) {
        cpu_fault(c, EXC_USAGEFAULT, CFSR_UNALIGNED);
        return false;
    }
    if (is_apb(addr)) {                          /* the load waits for a store still on the bridge, then its own
                                                  * transfer */
        uint64_t t = c->cycles + c->stall;
        if (c->apb_busy > t) c->stall += (uint32_t)(c->apb_busy - t);
        if (c->apb_grid) {                       /* core B: over the bridge, to the next pclk edge, and one pclk more; the
                                                  * instruction's own cycle is in its cost already */
            uint64_t at = t * 100 + c->apb_cross, g = c->apb_grid;
            at = (at + g - 1) / g * g + g;
            c->stall += (uint32_t)((at + 99) / 100 - t - 1);
        } else c->stall += c->apb_rd_extra;
    }
    if (c->dwt_rd) dwt_data(c, addr, size, false);
    return bus_access(c, addr, size, v, false);
}

bool mem_write_slow(core_t *c, uint32_t addr, int size, uint32_t v)
{
    if ((addr & (uint32_t)(size - 1)) && (c->ccr & CCR_UNALIGN_TRP)) {
        cpu_fault(c, EXC_USAGEFAULT, CFSR_UNALIGNED);
        return false;
    }
    if (c->excl_valid && addr == c->excl_addr) {
        /* a store by this core to the monitored address does not clear the
         * local monitor on the M3; nothing to do */
    }
    if (c->apb_occ && is_apb(addr)) {           /* the write buffer takes a store at once, but the bridge carries
                                                  * one at a time: a store waits for the one before it [MUNIX T10 H8:
                                                  * back-to-back stores to a UART register, 2 x (clock / pclk) each] */
        uint64_t t = c->cycles + c->stall;
        if (c->apb_busy > t) { c->stall += (uint32_t)(c->apb_busy - t); t = c->apb_busy; }
        c->apb_busy = t + c->apb_occ;
    }
    if (c->dwt_wr) dwt_data(c, addr, size, true);
    if (TM(c->emu, BUS_FAULT_DELAY) != TM_OFF && !(c->actlr & ACTLR_DISDEFWBUF) && addr < 0xE0000000u &&
        !(c->emu->rom_fault && addr < 0x4000)) {  /* --rom-write fault names the store itself */
        /* out of the write buffer: the core is some instructions further when the bus answers with an error (MUNIX T31,
         * T32). The private peripheral bus is strongly ordered: no buffer */
        uint32_t bad;
        bus_result_t res = bus_try(c, addr, size, &v, true, &bad);
        if (res == BUS_ERROR) cpu_late(c, LATE_BUS, (unsigned)timing_use(c->emu, TM_BUS_FAULT_DELAY, TM(c->emu, BUS_FAULT_DELAY) * PS_PER_S / c->hz));
        return res != BUS_STALL;
    }
    return bus_access(c, addr, size, &v, true);
}

int32_t mem_fetch16_slow(core_t *c, uint32_t addr)
{
    uint16_t hwv = 0, *hw = &hwv;
    region_t *r = bus_lookup(c->map, addr);
    if (r && (r->kind == REG_RAM || r->kind == REG_ROM) && addr + 1 - r->base < r->size) {
        if (!r->exec) {
            c->mmfar = addr;
            cpu_fault(c, EXC_MEMMANAGE, CFSR_IACCVIOL);
            return -1;
        }
        if (!ram_reachable(r->ram, r->ram_off + (addr - r->base)) && c->emu->ram_sync)
            c->emu->ram_sync(c->emu, core_now(c));
        if (!ram_reachable(r->ram, r->ram_off + (addr - r->base))) { stall(c, addr, "instruction fetch from"); return -1; }
        uint16_t v;
        memcpy(&v, r->ram->data + r->ram_off + (addr - r->base), 2);
        *hw = v;
        c->fetch_base = r->base;
        c->fetch_size = r->size;
        c->fetch_ptr = r->ram->data + r->ram_off;
        if (c->fetch_wait != r->ram->wait) c->fs = (addr >> 1) & 1;   /* the states are per wait state */
        c->fetch_wait = r->ram->wait;
        c->fetch_ram = r->ram;
        c->fetch_plain = !(r->xload | r->ram->gated_banks | c->nwatch) && !(c->dwt_rd && dwt_covers(c, r->base, r->size, false)) &&
                         !(c->emu->nwp && dbg_covers(c->emu, r->ram, r->ram_off, r->size));
        data_vars(c);
        c->fetch_dc = dc_for_region(r->ram, r->ram_off);
        return hwv;
    }
    if (addr >= 0x40000000u && addr < 0x60000000u) {          /* XN in the default memory map */
        cpu_fault(c, EXC_MEMMANAGE, CFSR_IACCVIOL);
        return -1;
    }
    if (addr >= 0xE0000000u) {
        cpu_fault(c, EXC_MEMMANAGE, CFSR_IACCVIOL);
        return -1;
    }
    emu_log(c->emu, LOG_WARN, "%s: instruction fetch from unmapped 0x%08x", c->name, addr);
    cpu_fault(c, EXC_BUSFAULT, CFSR_IBUSERR);
    return -1;
}

bool cpu_read32(core_t *c, uint32_t addr, uint32_t *v) { return bus_access(c, addr, 4, v, false); }
bool cpu_write32(core_t *c, uint32_t addr, uint32_t v) { return bus_access(c, addr, 4, &v, true); }

/* ---- priorities ------------------------------------------------------------------------------ */
static int group_mask(const core_t *c)
{
    unsigned sub_bits = c->aircr_prigroup + 1;   /* PRIGROUP n: bits [n:0] are subpriority */
    return (int)(0xFFu << sub_bits) & 0xFF;
}

static int exc_group(const core_t *c, unsigned exc)
{
    if (exc == EXC_RESET) return -3;
    if (exc == EXC_NMI) return -2;
    if (exc == EXC_HARDFAULT) return -1;
    return c->pri[exc] & group_mask(c);
}

static int exec_priority(const core_t *c, bool ignore_primask)
{
    int ep = 256;
    for (unsigned e = 1; e < EXC_COUNT; e++)
        if (c->active[e]) {
            int g = exc_group(c, e);
            if (g < ep) ep = g;
        }
    if (c->basepri) {
        int b = (int)c->basepri & group_mask(c);
        if (b < ep) ep = b;
    }
    if (c->primask && !ignore_primask && ep > 0) ep = 0;
    if (c->faultmask) ep = -1;
    return ep;
}

static bool exc_enabled(const core_t *c, unsigned e)
{
    if (e >= EXC_IRQ0) return c->enabled[e];
    return true;
}

/* highest-priority pending exception, or 0 */
static unsigned pending_best(const core_t *c, int *grp)
{
    unsigned best = 0;
    int bg = 1000, bs = 1000;
    for (unsigned e = 2; e < EXC_COUNT; e++) {
        if (!c->pending[e] || !exc_enabled(c, e)) continue;
        int g = exc_group(c, e), s = e <= EXC_HARDFAULT ? 0 : (c->pri[e] & ~group_mask(c) & 0xFF);
        if (g < bg || (g == bg && s < bs)) { best = e; bg = g; bs = s; }
    }
    *grp = bg;
    return best;
}

static uint8_t pri_mask(const core_t *c)
{
    return (uint8_t)(0xFFu << (8 - c->prio_bits));
}

/* ---- stack pointer banking ----------------------------------------------------------------- */
static bool using_psp(const core_t *c) { return c->ipsr == 0 && (c->control & 2); }
static void sp_out(core_t *c) { if (using_psp(c)) c->psp = c->r[13]; else c->msp = c->r[13]; }
static void sp_in(core_t *c) { c->r[13] = using_psp(c) ? c->psp : c->msp; }

uint32_t cpu_xpsr(const core_t *c)
{
    uint32_t it = c->itstate;
    return apsr_get(c) | (c->ipsr & 0x1FF) | ((uint32_t)c->tbit << 24) | ((it & 3) << 25) |
           ((it >> 2) << 10);
}

/* ---- exception entry / return --------------------------------------------------------------------- */
static void lockup(core_t *c, const char *why)
{
    emu_log(c->emu, LOG_ERR, "%s: LOCKUP (%s) at pc 0x%08x", c->name, why, c->insn_pc);
    cpu_dump(c, LOG_ERR);
    c->state = CORE_LOCKUP;
}

/* A bus error while the registers of an exception are saved or restored is a BusFault of its own (ARMv7-M ARM B1.5.11-12,
 * derived exceptions; BFAR keeps its value): the exception it is taken as, given the priority of the interrupted code or
 * of the code returned to; 0: lockup. */
static unsigned derived_fault(core_t *c, uint32_t bit, int prio, const char *what)
{
    c->cfsr |= bit;
    emu_log(c->emu, LOG_WARN, "%s: %s: bus error at sp 0x%08x (pc 0x%08x)", c->name, what, using_psp(c) ? c->psp : c->msp,
            c->insn_pc);
    if (prio <= -1) { lockup(c, what); return 0; }
    if ((c->shcsr & SHCSR_BUSFAULTENA) && exc_group(c, EXC_BUSFAULT) < prio) return EXC_BUSFAULT;
    c->hfsr |= HFSR_FORCED;
    return EXC_HARDFAULT;
}

/* into the handler of exc, the registers saved */
static void exc_take(core_t *c, unsigned exc, uint32_t excret)
{
    uint32_t vec, bad;
    for (;;) {
        bus_result_t res = bus_try(c, (c->vtor & ~0x7Fu) + 4u * exc, 4, &vec, false, &bad);
        if (res == BUS_STALL) return;
        if (res == BUS_OK) break;
        c->hfsr |= HFSR_VECTTBL;                 /* always a HardFault, the exception stays pending */
        if (exc == EXC_HARDFAULT || exc == EXC_NMI) { lockup(c, "vector fetch failed"); return; }
        c->pending[exc] = true;
        exc = EXC_HARDFAULT;
    }
    c->ipsr = exc;
    c->control &= ~2u;                           /* handler mode always uses MSP */
    sp_in(c);
    c->r[14] = excret;
    c->r[15] = vec & ~1u;
    c->tbit = vec & 1;
    c->itstate = 0;
    c->pending[exc] = false;
    c->active[exc] = true;
    c->excl_valid = false;
    arb_dirty(c);
}

static void exc_entry(core_t *c, unsigned exc, uint32_t ret)
{
    sp_out(c);
    uint32_t sp = using_psp(c) ? c->psp : c->msp;
    bool align = (c->ccr & CCR_STKALIGN) && (sp & 4);
    uint32_t frame = (sp - 0x20) & ~(align ? 4u : 0u);
    uint32_t xp = cpu_xpsr(c) | (align ? (1u << 9) : 0), bad;
    uint32_t vals[8] = { c->r[0], c->r[1], c->r[2], c->r[3], c->r[12], c->r[14], ret, xp };
    bus_result_t res = BUS_OK;
    for (int i = 0; i < 8 && res == BUS_OK; i++) {
        if (c->dwt_wr) dwt_data(c, frame + 4u * (unsigned)i, 4, true);
        res = bus_try(c, frame + 4u * (unsigned)i, 4, &vals[i], true, &bad);
    }
    if (res == BUS_STALL) return;
    if (using_psp(c)) c->psp = frame; else c->msp = frame;   /* also after an error */
    uint32_t excret = c->ipsr ? 0xFFFFFFF1u : (using_psp(c) ? 0xFFFFFFFDu : 0xFFFFFFF9u);
    unsigned later = 0;
    if (res == BUS_ERROR) {                      /* the one with the higher priority first, the other stays pending */
        later = derived_fault(c, CFSR_STKERR, exec_priority(c, false), "saving the registers for an exception");
        if (!later) return;
        if (exc_group(c, later) < exc_group(c, exc)) { unsigned e = exc; exc = later; later = e; }
    }
    if (c->late) {                               /* late arrival (Cortex-M3 TRM 3.9.1, ARMv7-M ARM B1.5.11): an event that comes
                                                  * while the registers are saved goes first, with this frame; the exception
                                                  * under way stays pending. Not modelled for interrupts */
        int g;
        late_deliver(c, c->cycles + exc_entry_cycles(c));
        unsigned e = pending_best(c, &g);
        if (e && g < exc_group(c, exc)) { c->pending[exc] = true; exc = e; }
    }
    exc_take(c, exc, excret);
    if (later) c->pending[later] = true;
}

/* interrupt lines still asserted pend again after their handler */
static void repend_lines(core_t *c)
{
    for (unsigned i = 0; i < IRQ_LINES; i++)
        if (c->irq_level[i] && !c->active[EXC_IRQ0 + i])
            c->pending[EXC_IRQ0 + i] = true;
}

static void exc_return(core_t *c, uint32_t excret)
{
    unsigned low = excret & 0xF;
    unsigned exc = c->ipsr;
    if ((excret & 0x0FFFFFF0u) != 0x0FFFFFF0u || (low != 1 && low != 9 && low != 0xD) || !c->active[exc]) {
        c->r[15] = excret & ~1u;
        cpu_fault(c, EXC_USAGEFAULT, CFSR_INVPC);
        return;
    }
    c->active[exc] = false;
    if (exc != EXC_NMI)
        c->faultmask = 0;                        /* FAULTMASK clears on return from anything but NMI */
    sp_out(c);
    bool to_psp = low == 0xD;
    uint32_t frame = to_psp ? c->psp : c->msp;
    uint32_t v[8], bad;
    unsigned stall0 = c->stall;                  /* the pops' wait states are in exc_exit_cycles (T10) */
    for (int i = 0; i < 8; i++) {
        if (c->dwt_rd) dwt_data(c, frame + 4u * (unsigned)i, 4, false);
        bus_result_t res = bus_try(c, frame + 4u * (unsigned)i, 4, &v[i], false, &bad);
        if (res == BUS_STALL) return;
        if (res == BUS_ERROR) {                  /* its handler by tail-chaining, the stack pointer as it was */
            unsigned e = derived_fault(c, CFSR_UNSTKERR, exec_priority(c, false), "restoring the registers of an exception");
            if (!e) return;
            c->stall = stall0 + exc_tailchain_cycles(c);
            repend_lines(c);
            exc_take(c, e, excret);
            return;
        }
    }
    c->stall = stall0;
    frame += 0x20 + (((v[7] >> 9) & 1) && (c->ccr & CCR_STKALIGN) ? 4u : 0u);
    if (to_psp) c->psp = frame; else c->msp = frame;
    c->r[0] = v[0]; c->r[1] = v[1]; c->r[2] = v[2]; c->r[3] = v[3];
    c->r[12] = v[4]; c->r[14] = v[5]; c->r[15] = v[6] & ~1u;
    apsr_set(c, v[7]);
    c->tbit = (v[7] >> 24) & 1;
    c->itstate = (uint8_t)(((v[7] >> 25) & 3) | (((v[7] >> 10) & 0x3F) << 2));
    c->it_written = true;
    if (low == 1) {
        c->ipsr = v[7] & 0x1FF;
        if (!c->ipsr) { cpu_fault(c, EXC_USAGEFAULT, CFSR_INVPC); return; }
    } else {
        c->ipsr = 0;
        c->control = (c->control & ~2u) | (to_psp ? 2u : 0u);
    }
    sp_in(c);
    c->excl_valid = false;
    c->exit_pending = (uint8_t)exc_exit_cycles(c);   /* charged before the next instruction, or tail-chaining instead */
    fetch_reset(c);
    repend_lines(c);
    arb_dirty(c);
}

void cpu_bx_write_pc(core_t *c, uint32_t v)
{
    if (c->ipsr && (v & 0xF0000000u) == 0xF0000000u) {
        exc_return(c, v);
        return;
    }
    c->tbit = v & 1;
    c->r[15] = v & ~1u;
    c->fev = (uint8_t)(FE_TAKEN + ((v >> 1) & 1));
}

/* configurable faults escalate to HardFault when disabled or masked */
void cpu_fault(core_t *c, unsigned exc, uint32_t bits)
{
    c->last_fault_pc = c->insn_pc;
    if (exc == EXC_BUSFAULT || exc == EXC_MEMMANAGE || exc == EXC_USAGEFAULT)
        c->cfsr |= bits;
    uint32_t ena = exc == EXC_MEMMANAGE ? SHCSR_MEMFAULTENA : exc == EXC_BUSFAULT ? SHCSR_BUSFAULTENA :
                   exc == EXC_USAGEFAULT ? SHCSR_USGFAULTENA : 0;
    int ep = exec_priority(c, false);
    if (exc != EXC_HARDFAULT && (!(c->shcsr & ena) || exc_group(c, exc) >= ep)) {
        c->hfsr |= HFSR_FORCED;
        exc = EXC_HARDFAULT;
    }
    if (exc == EXC_HARDFAULT && ep <= -1) {
        lockup(c, "fault at priority -1 or above");
        return;
    }
    emu_log(c->emu, LOG_DEBUG, "%s: fault -> exception %u at pc 0x%08x (CFSR 0x%08x)", c->name, exc,
            c->insn_pc, c->cfsr);
    c->stall += exc_entry_cycles(c);
    exc_entry(c, exc, c->insn_pc);
}

void cpu_svc(core_t *c)
{
    int ep = exec_priority(c, false);
    if (exc_group(c, EXC_SVCALL) >= ep) {        /* SVC while masked: HardFault */
        c->hfsr |= HFSR_FORCED;
        if (ep <= -1) { lockup(c, "SVC at priority -1"); return; }
        c->stall += exc_entry_cycles(c);
        exc_entry(c, EXC_HARDFAULT, c->insn_pc);
        return;
    }
    /* SVC returns to the next instruction: the stacked ITSTATE is the one for that instruction */
    if (c->itstate & 0xF)
        c->itstate = (c->itstate & 7) ? (uint8_t)((c->itstate & 0xE0) | ((c->itstate << 1) & 0x1F)) : 0;
    c->stall += exc_entry_cycles(c);
    exc_entry(c, EXC_SVCALL, c->r[15]);
    c->it_written = true;
}

/* ---- events behind their instruction ---------------------------------------------------------------- */
void cpu_late(core_t *c, unsigned what, unsigned delay)
{
    if (c->late >> what & 0x11) return;          /* one on its way: the first counts */
    c->late |= (uint8_t)(0x10u << what);
    c->late_delay[what] = delay;
    arb_dirty(c);                                /* leaves the run loops behind this instruction */
}

/* between instructions: date what the last one caused, raise what is due by that cycle */
static void late_deliver(core_t *c, uint64_t by)
{
    for (int k = 0; k < 2; k++)
        if (c->late >> k & 0x10) {
            c->late ^= (uint8_t)(0x11u << k);
            c->late_due[k] = c->cycles + c->late_delay[k];
        }
    if ((c->late >> LATE_WATCH & 1) && c->late_due[LATE_WATCH] <= by) {
        c->late &= (uint8_t)~(1u << LATE_WATCH);
        /* without the monitor, or at a priority it can't interrupt, the event is lost, not kept (ARMv7-M ARM C1.5; T32
         * with PRIMASK) */
        if ((c->demcr & DEMCR_MON_EN) && exc_group(c, EXC_DEBUGMON) < exec_priority(c, false)) {
            c->dfsr |= DFSR_DWTTRAP;
            cpu_set_pending(c, EXC_DEBUGMON);
        } else
            emu_log(c->emu, LOG_DEBUG, "%s: a watchpoint's event is lost: %s", c->name,
                    c->demcr & DEMCR_MON_EN ? "the priority is too high for DebugMonitor" : "DebugMonitor is off");
    }
    if ((c->late >> LATE_BUS & 1) && c->late_due[LATE_BUS] <= by) {
        c->late &= (uint8_t)~(1u << LATE_BUS);
        c->cfsr |= CFSR_IMPRECISERR;             /* BFAR keeps its value; pended, so never a lockup (ARMv7-M ARM B1.5) */
        unsigned exc = EXC_BUSFAULT;
        if (!(c->shcsr & SHCSR_BUSFAULTENA)) { c->hfsr |= HFSR_FORCED; exc = EXC_HARDFAULT; }
        c->last_fault_pc = c->r[15];
        emu_log(c->emu, LOG_DEBUG, "%s: late bus fault -> exception %u before pc 0x%08x (CFSR 0x%08x)", c->name, exc, c->r[15],
                c->cfsr);
        cpu_set_pending(c, exc);
    }
}

void cpu_bkpt(core_t *c, unsigned imm)
{
    if (dbg_bkpt(c)) return;
    if ((c->demcr & DEMCR_MON_EN) && exc_group(c, EXC_DEBUGMON) < exec_priority(c, false)) {
        c->dfsr |= DFSR_BKPT;                    /* a monitor in the firmware takes it, back to the BKPT itself */
        c->stall += exc_entry_cycles(c);
        exc_entry(c, EXC_DEBUGMON, c->insn_pc);
        return;
    }
    emu_log(c->emu, LOG_INFO, "%s: BKPT #%u at 0x%08x: core halted", c->name, imm, c->insn_pc);
    c->r[15] = c->insn_pc;
    c->state = CORE_HELD;
}

/* ---- arbitration -------------------------------------------------------------------------------------- */
/* Arbitration runs only after something that can change its outcome: a new
 * pending exception, an enable or priority write, a mask change, an exception
 * entry or return. */
static void arb_dirty(core_t *c) { c->arb = true; }

/* take a pending exception if one preempts; returns true if taken */
static bool take_pending(core_t *c)
{
    int g;
    c->arb = false;
    unsigned e = pending_best(c, &g);
    if (!e || g >= exec_priority(c, false))
        return false;
    exc_entry(c, e, c->r[15]);
    return true;
}

static bool wake_condition(core_t *c)
{
    int g;
    unsigned e = pending_best(c, &g);
    if (e && g < exec_priority(c, true))
        return true;
    if (c->scr & SCR_SEVONPEND)
        for (unsigned i = EXC_IRQ0; i < EXC_COUNT; i++)
            if (c->pending[i]) return true;
    return false;
}

void cpu_check_wake(core_t *c)
{
    if (c->state == CORE_SLEEP && (wake_condition(c) || c->event_reg)) {
        if (c->event_reg) c->event_reg = false;
        c->state = CORE_RUN;
        if (c->emu) emu_core_woken(c->emu, c);
    }
}

void cpu_set_pending(core_t *c, unsigned exc)
{
    if (exc < EXC_COUNT) {
        c->pending[exc] = true;
        arb_dirty(c);
        cpu_check_wake(c);
    }
}

/* the next late interrupt of either core */
static void irq_late_sched(emu_t *e)
{
    emu_time_t next = 0;
    for (int k = 0; k < 2; k++)
        for (unsigned i = 0; i < IRQ_LINES; i++) {
            emu_time_t t = e->core[k].irq_due[i];
            if (t && (!next || t < next)) next = t;
        }
    if (next) event_schedule(e, &e->irq_event, next);
    else event_cancel(e, &e->irq_event);
}

/* it arrives even if the line has fallen since: an interrupt the NVIC has taken note of does, too */
static void irq_late_fire(emu_t *e, void *arg)
{
    (void)arg;
    emu_time_t now = e->irq_event.when;
    for (int k = 0; k < 2; k++)
        for (unsigned i = 0; i < IRQ_LINES; i++) {
            core_t *c = &e->core[k];
            if (!c->irq_due[i] || c->irq_due[i] > now) continue;
            c->irq_due[i] = 0;
            c->irq_level[i] = c->irq_in[i];
            emu_log(e, LOG_INFO, "%s: the late interrupt %u arrives%s", c->name, i, c->irq_in[i] ? "" : ", its cause is gone");
            if (!c->active[EXC_IRQ0 + i] || !c->irq_in[i]) cpu_set_pending(c, EXC_IRQ0 + i);
        }
    irq_late_sched(e);
}

void cpu_irq_init(emu_t *e) { event_init(&e->irq_event, irq_late_fire, 0); }

/* a late interrupt doesn't arrive any more: the firmware cleared what is pending, or a reset */
static void irq_late_drop(core_t *c, unsigned line)
{
    if (!c->irq_due[line]) return;
    c->irq_due[line] = 0;
    c->irq_level[line] = c->irq_in[line];
    irq_late_sched(c->emu);
}

void cpu_set_irq(core_t *c, unsigned line, bool level)
{
    if (line >= IRQ_LINES) return;
    if (c->irq_due[line]) { c->irq_in[line] = level; return; }
    if (!level) c->irq_lost[line] = false;
    else if (c->irq_lost[line]) return;
    else if (c->emu && !c->irq_level[line] && c->enabled[EXC_IRQ0 + line] && c->emu->core[0].irq_lose[line]) {
        c->emu->core[0].irq_lose[line]--;
        c->irq_lost[line] = true;
        emu_log(c->emu, LOG_INFO, "%s: interrupt %u lost, as the script asked", c->name, line);
        return;
    } else if (c->emu && !c->irq_level[line] && c->enabled[EXC_IRQ0 + line] && c->emu->core[0].irq_late[line]) {
        emu_t *e = c->emu;
        e->core[0].irq_late[line]--;
        c->irq_in[line] = true;
        c->irq_due[line] = (e->cur_core ? core_now(e->cur_core) : e->now) + e->core[0].irq_late_by[line];
        irq_late_sched(e);
        emu_log(e, LOG_INFO, "%s: interrupt %u arrives %.3f ms late, as the script asked", c->name, line,
                (double)e->core[0].irq_late_by[line] / (double)PS_PER_MS);
        return;
    }
    c->irq_level[line] = level;
    if (level && !c->active[EXC_IRQ0 + line])
        cpu_set_pending(c, EXC_IRQ0 + line);
}

void cpu_sev(core_t *c)
{
    c->event_reg = true;
    cpu_check_wake(c);
}

void cpu_wfi(core_t *c)
{
    if (c->late) late_deliver(c, UINT64_MAX);          /* it would arrive during the sleep */
    if (!wake_condition(c))
        c->state = CORE_SLEEP;
}

void cpu_wfe(core_t *c)
{
    if (c->late) late_deliver(c, UINT64_MAX);
    if (c->event_reg) { c->event_reg = false; return; }
    if (!wake_condition(c))
        c->state = CORE_SLEEP;
}

extern void emu_sev_others(emu_t *e, core_t *from);
void cpu_sev_all(core_t *c)
{
    emu_sev_others(c->emu, c);
}

/* ---- special registers ----------------------------------------------------------------------------------- */
bool cpu_privileged(const core_t *c) { return c->ipsr || !(c->control & 1); }

uint32_t cpu_mrs(core_t *c, unsigned sysm)
{
    switch (sysm) {
    case 0: return apsr_get(c);
    case 1: return apsr_get(c) | (c->ipsr & 0x1FF);
    case 2: return apsr_get(c);
    case 3: return apsr_get(c) | (c->ipsr & 0x1FF);
    case 5: return c->ipsr & 0x1FF;
    case 6: return 0;
    case 7: return c->ipsr & 0x1FF;
    case 8: sp_out(c); return cpu_privileged(c) ? c->msp : 0;
    case 9: sp_out(c); return cpu_privileged(c) ? c->psp : 0;
    case 16: return c->primask;
    case 17: case 18: return c->basepri;
    case 19: return c->faultmask;
    case 20: return c->control & 3;
    default: return 0;
    }
}

void cpu_msr(core_t *c, unsigned sysm, unsigned mask, uint32_t v)
{
    if (sysm <= 3) {
        if (mask & 2) apsr_set(c, v);
        return;
    }
    if (!cpu_privileged(c)) return;
    switch (sysm) {
    case 8: sp_out(c); c->msp = v & ~3u; sp_in(c); break;
    case 9: sp_out(c); c->psp = v & ~3u; sp_in(c); break;
    case 16: c->primask = v & 1; break;
    case 17: c->basepri = v & pri_mask(c); break;
    case 18: {
        uint32_t b = v & pri_mask(c);
        if (b && (!c->basepri || b < c->basepri)) c->basepri = b;
        break;
    }
    case 19: if (exec_priority(c, false) > -1) c->faultmask = v & 1; break;
    case 20:
        sp_out(c);
        c->control = (c->control & ~1u) | (v & 1);
        if (!c->ipsr) c->control = (c->control & ~2u) | (v & 2);
        sp_in(c);
        break;
    default: break;
    }
    arb_dirty(c);
}

void cpu_cps(core_t *c, bool disable, bool i, bool f)
{
    if (!cpu_privileged(c)) return;
    if (i) c->primask = disable;
    if (f) {
        if (!disable) c->faultmask = 0;
        else if (exec_priority(c, false) > -1) c->faultmask = 1;
    }
    arb_dirty(c);
    if (!disable) cpu_check_wake(c);
}

/* ---- SysTick --------------------------------------------------------------------------------------------- */
extern uint64_t emu_systick_ext_hz(emu_t *e, core_t *c);

static uint64_t systick_hz(core_t *c)
{
    return (c->syst_csr & 4) ? c->hz : emu_systick_ext_hz(c->emu, c);
}

/* ticks of the SysTick clock elapsed since syst_base_time (with the part of a tick already run then) */
static unsigned __int128 systick_pos(core_t *c, emu_time_t now)
{
    uint64_t hz = systick_hz(c);
    if (!hz) return 0;
    return (unsigned __int128)(now > c->syst_base_time ? now - c->syst_base_time : 0) * hz + c->syst_frac;
}
static uint64_t systick_ticks(core_t *c, emu_time_t now) { return (uint64_t)(systick_pos(c, now) / PS_PER_S); }

static uint32_t systick_value(core_t *c, emu_time_t now, uint64_t *zeros)
{
    uint64_t n = systick_ticks(c, now), v = c->syst_cvr, p = (uint64_t)c->syst_rvr + 1;
    *zeros = 0;
    if (!(c->syst_csr & 1)) return c->syst_cvr;
    uint64_t first = v ? v : p;
    if (v == 0 && c->syst_rvr == 0) return 0;
    if (n < first) return (uint32_t)(v ? v - n : c->syst_rvr - (n - 1));
    *zeros = 1 + (n - first) / p;
    uint64_t since = (n - first) % p;           /* ticks after the last zero */
    return since == 0 ? 0 : (uint32_t)(c->syst_rvr - (since - 1));
}

static void systick_event(emu_t *e, void *arg);

static void systick_rebase(core_t *c, emu_time_t now)
{
    uint64_t z;
    uint32_t v = systick_value(c, now, &z);
    if (z) c->syst_csr |= 1u << 16;              /* COUNTFLAG */
    c->syst_frac = (c->syst_csr & 1) ? (uint64_t)(systick_pos(c, now) % PS_PER_S) : 0;
    c->syst_cvr = v;
    c->syst_base_time = now;
}

static void systick_resched(core_t *c)
{
    emu_time_t now = core_now(c);
    systick_rebase(c, now);
    event_cancel(c->emu, &c->syst_event);
    if (!(c->syst_csr & 1)) return;
    uint64_t hz = systick_hz(c);
    if (!hz || (c->syst_cvr == 0 && c->syst_rvr == 0)) return;
    uint64_t first = c->syst_cvr ? c->syst_cvr : (uint64_t)c->syst_rvr + 1;
    emu_time_t dt = (emu_time_t)(((unsigned __int128)first * PS_PER_S - c->syst_frac + hz - 1) / hz);
    event_schedule(c->emu, &c->syst_event, now + dt);
}

static void systick_event(emu_t *e, void *arg)
{
    core_t *c = arg;
    (void)e;
    systick_rebase(c, c->syst_event.when);
    if (c->syst_csr & 2)
        cpu_set_pending(c, EXC_SYSTICK);
    /* next zero: one full period later */
    uint64_t hz = systick_hz(c), set = c->syst_set_hz;
    if ((c->syst_csr & 7) == 7 && c->syst_rvr && set && (hz > set ? hz - set : set - hz) * 50 > set) {
        if (c->syst_stale < 4 && ++c->syst_stale == 3)
            emu_hwwarn(c->emu, c->id ? "systick-old-reload-b" : "systick-old-reload-a", "core %c: SysTick runs on with the reload value "
                       "for another core clock (%.1f MHz, now %.1f MHz): its period is %.3f ms instead of %.3f ms", 'A' + c->id,
                       (double)set / 1e6, (double)hz / 1e6, (c->syst_rvr + 1.0) * 1e3 / (double)hz, (c->syst_rvr + 1.0) * 1e3 / (double)set);
    } else c->syst_stale = 0;
    if ((c->syst_csr & 1) && hz && c->syst_rvr) {
        emu_time_t dt = (emu_time_t)(((unsigned __int128)((uint64_t)c->syst_rvr + 1) * PS_PER_S - c->syst_frac + hz
                                      - 1) / hz);
        event_schedule(c->emu, &c->syst_event, c->syst_event.when + dt);
    }
}

/* ---- System Control Space ----------------------------------------------------------------------------------- */
static uint32_t shcsr_read(core_t *c)
{
    uint32_t v = c->shcsr & (SHCSR_MEMFAULTENA | SHCSR_BUSFAULTENA | SHCSR_USGFAULTENA);
    v |= c->active[EXC_MEMMANAGE] << 0 | c->active[EXC_BUSFAULT] << 1 | c->active[EXC_USAGEFAULT] << 3 |
         c->active[EXC_SVCALL] << 7 | c->active[EXC_DEBUGMON] << 8 | c->active[EXC_PENDSV] << 10 |
         c->active[EXC_SYSTICK] << 11 | c->pending[EXC_USAGEFAULT] << 12 | c->pending[EXC_MEMMANAGE] << 13 |
         c->pending[EXC_BUSFAULT] << 14 | c->pending[EXC_SVCALL] << 15;
    return v;
}

static uint32_t scs_read32(core_t *c, uint32_t off)
{
    if (off >= 0x100 && off < 0x140) {           /* ISER */
        unsigned base = (off - 0x100) * 8, v = 0;
        for (unsigned i = 0; i < 32 && base + i < IRQ_LINES; i++) v |= (unsigned)c->enabled[EXC_IRQ0 + base + i] << i;
        return v;
    }
    if (off >= 0x180 && off < 0x1C0) return scs_read32(c, off - 0x80);
    if (off >= 0x200 && off < 0x240) {           /* ISPR */
        unsigned base = (off - 0x200) * 8, v = 0;
        for (unsigned i = 0; i < 32 && base + i < IRQ_LINES; i++) v |= (unsigned)c->pending[EXC_IRQ0 + base + i] << i;
        return v;
    }
    if (off >= 0x280 && off < 0x2C0) return scs_read32(c, off - 0x80);
    if (off >= 0x300 && off < 0x340) {           /* IABR */
        unsigned base = (off - 0x300) * 8, v = 0;
        for (unsigned i = 0; i < 32 && base + i < IRQ_LINES; i++) v |= (unsigned)c->active[EXC_IRQ0 + base + i] << i;
        return v;
    }
    if (off >= 0x400 && off < 0x400 + IRQ_LINES) {
        uint32_t v = 0;
        for (unsigned i = 0; i < 4; i++) v |= (uint32_t)c->pri[EXC_IRQ0 + off - 0x400 + i] << (8 * i);
        return v;
    }
    if (off >= 0xD18 && off < 0xD24) {
        uint32_t v = 0;
        for (unsigned i = 0; i < 4; i++) v |= (uint32_t)c->pri[4 + off - 0xD18 + i] << (8 * i);
        return v;
    }
    switch (off) {
    case 0x004: return 7;                        /* ICTR: INTLINESNUM as read on the device (core B: 7) */
    case 0x008: return c->actlr;
    case 0x010: {
        uint64_t z;
        systick_value(c, core_now(c), &z);
        systick_rebase(c, core_now(c));
        uint32_t v = c->syst_csr;
        c->syst_csr &= ~(1u << 16);
        (void)z;
        return v;
    }
    case 0x014: return c->syst_rvr;
    case 0x018: { uint64_t z; return systick_value(c, core_now(c), &z); }
    case 0x01C: return 0;                        /* SYST_CALIB: not described for the RKNanoD */
    case 0xD00: return 0x412FC230u;              /* Cortex-M3 r2p0 */
    case 0xD04: {
        int g;
        unsigned best = pending_best(c, &g), rettobase = 1, isrpend = 0;
        unsigned nact = 0;
        for (unsigned e = 1; e < EXC_COUNT; e++) if (c->active[e]) nact++;
        if (nact > 1) rettobase = 0;
        for (unsigned i = EXC_IRQ0; i < EXC_COUNT; i++) if (c->pending[i]) isrpend = 1;
        return (c->ipsr & 0x1FF) | (rettobase << 11) | ((best & 0x1FF) << 12) | (isrpend << 22) |
               ((unsigned)c->pending[EXC_SYSTICK] << 26) | ((unsigned)c->pending[EXC_PENDSV] << 28) |
               ((unsigned)c->pending[EXC_NMI] << 31);
    }
    case 0xD08: return c->vtor;
    case 0xD0C: return 0xFA050000u | (c->aircr_prigroup << 8);
    case 0xD10: return c->scr;
    case 0xD14: return c->ccr;
    case 0xD24: return shcsr_read(c);
    case 0xD28: return c->cfsr;
    case 0xD2C: return c->hfsr;
    case 0xD30: return c->dfsr;
    case 0xD34: return c->mmfar;
    case 0xD38: return c->bfar;
    case 0xD3C: return 0;
    case 0xD40: return 0x00000030u;              /* ID_PFR0 */
    case 0xD44: return 0x00000200u;
    case 0xD48: return 0x00100000u;
    case 0xD4C: return 0;
    case 0xD50: return 0x00000030u;
    case 0xD54: case 0xD58: case 0xD5C: return 0;
    case 0xD60: return 0x01141110u;
    case 0xD64: return 0x02111000u;
    case 0xD68: return 0x21112231u;
    case 0xD6C: return 0x01111110u;
    case 0xD70: return 0x01310102u;
    case 0xD90: return 0;                        /* MPU_TYPE: no MPU on either core */
    case 0xDF0: {                                /* DHCSR: no debugger; right after a start 0x03010000 (T32) */
        uint32_t v = 1u << 24 | 1u << 16 | (uint32_t)c->dhcsr_reset << 25;
        c->dhcsr_reset = false;
        return v;
    }
    case 0xDFC: return c->demcr | (uint32_t)c->pending[EXC_DEBUGMON] << 17;
    default: return 0;
    }
}

static void bits_apply(core_t *c, bool *arr, uint32_t off0, uint32_t off, uint32_t v, bool set)
{
    unsigned base = (off - off0) * 8;
    for (unsigned i = 0; i < 32 && base + i < IRQ_LINES; i++)
        if (v & (1u << i)) arr[EXC_IRQ0 + base + i] = set;
    (void)c;
}

static void scs_write32(core_t *c, uint32_t off, uint32_t v)
{
    if (off >= 0x100 && off < 0x140) { bits_apply(c, c->enabled, 0x100, off, v, true); goto upd; }
    if (off >= 0x180 && off < 0x1C0) { bits_apply(c, c->enabled, 0x180, off, v, false); goto upd; }
    if (off >= 0x200 && off < 0x240) { bits_apply(c, c->pending, 0x200, off, v, true); goto upd; }
    if (off >= 0x280 && off < 0x2C0) {
        for (unsigned i = 0, base = (off - 0x280) * 8; i < 32 && base + i < IRQ_LINES; i++) if (v >> i & 1) irq_late_drop(c, base + i);
        bits_apply(c, c->pending, 0x280, off, v, false);
        repend_lines(c);                         /* a source that still asks: the state doesn't change (ARM DUI 0552A, 4.2.9) */
        goto upd;
    }
    if (off >= 0x400 && off < 0x400 + IRQ_LINES) {
        for (unsigned i = 0; i < 4; i++) c->pri[EXC_IRQ0 + off - 0x400 + i] = (uint8_t)(v >> (8 * i)) & pri_mask(c);
        goto upd;
    }
    if (off >= 0xD18 && off < 0xD24) {
        for (unsigned i = 0; i < 4; i++) c->pri[4 + off - 0xD18 + i] = (uint8_t)(v >> (8 * i)) & pri_mask(c);
        goto upd;
    }
    switch (off) {
    case 0x008: c->actlr = v & 7; return;
    case 0x010:
        systick_rebase(c, core_now(c));
        c->syst_csr = (c->syst_csr & (1u << 16)) | (v & 7);
        systick_resched(c);
        return;
    case 0x014: systick_rebase(c, core_now(c)); c->syst_rvr = v & 0xFFFFFF;
        c->syst_set_hz = c->hz;
        c->syst_stale = 0;
        systick_resched(c);
        return;
    case 0x018:
        c->syst_cvr = 0;
        c->syst_base_time = core_now(c);
        c->syst_frac = 0;
        c->syst_csr &= ~(1u << 16);
        systick_resched(c);
        return;
    case 0xD04:
        if (v & (1u << 31)) c->pending[EXC_NMI] = true;
        if (v & (1u << 28)) c->pending[EXC_PENDSV] = true;
        if (v & (1u << 27)) c->pending[EXC_PENDSV] = false;
        if (v & (1u << 26)) c->pending[EXC_SYSTICK] = true;
        if (v & (1u << 25)) c->pending[EXC_SYSTICK] = false;
        goto upd;
    case 0xD08: c->vtor = v & 0x3FFFFF80u; return;
    case 0xD0C:
        if ((v >> 16) != 0x05FA) return;
        c->aircr_prigroup = (v >> 8) & 7;
        if (v & 2)                               /* VECTCLRACTIVE */
            for (unsigned e = 0; e < EXC_COUNT; e++) c->active[e] = false;
        if (v & 4)
            emu_request_reset(c->emu, "AIRCR.SYSRESETREQ");
        if (v & 1)
            emu_request_reset(c->emu, "AIRCR.VECTRESET");
        goto upd;
    case 0xD10: c->scr = v & 0x16; return;
    case 0xD14: c->ccr = (v & 0x31B) | 0; c->unalign_trp = c->ccr & CCR_UNALIGN_TRP; return;
    case 0xD24:
        c->shcsr = v & (SHCSR_MEMFAULTENA | SHCSR_BUSFAULTENA | SHCSR_USGFAULTENA);
        c->active[EXC_MEMMANAGE] = v & 1; c->active[EXC_BUSFAULT] = v & 2; c->active[EXC_USAGEFAULT] = v & 8;
        c->active[EXC_SVCALL] = v & 0x80; c->active[EXC_DEBUGMON] = v & 0x100; c->active[EXC_PENDSV] = v & 0x400;
        c->active[EXC_SYSTICK] = v & 0x800;
        c->pending[EXC_USAGEFAULT] = v & 0x1000; c->pending[EXC_MEMMANAGE] = v & 0x2000;
        c->pending[EXC_BUSFAULT] = v & 0x4000; c->pending[EXC_SVCALL] = v & 0x8000;
        goto upd;
    case 0xD28: c->cfsr &= ~v; return;
    case 0xD2C: c->hfsr &= ~v; return;
    case 0xD30: c->dfsr &= ~v; return;
    case 0xDFC:                                  /* DEMCR; the vector catch bits only matter to a debugger */
        if (v & 1u << 18)
            emu_hwwarn(c->emu, "demcr-mon-step", "%s: DEMCR.MON_STEP (single steps by a monitor) is not modelled (pc 0x%08x)",
                       c->name, c->insn_pc);
        c->pending[EXC_DEBUGMON] = v >> 17 & 1;
        v &= c->emu->no_dwt ? 0x000D07F1u : 0x010D07F1u;   /* without a DWT, TRCENA doesn't stick */
        if ((v ^ c->demcr) >> 24 & 1) { c->demcr = v; dwt_update(c); }
        c->demcr = v;
        goto upd;
    case 0xD34: c->mmfar = v; return;
    case 0xD38: c->bfar = v; return;
    case 0xF00: if ((v & 0x1FF) < IRQ_LINES) c->pending[EXC_IRQ0 + (v & 0x1FF)] = true; goto upd;
    default: return;
    }
upd:
    arb_dirty(c);
    cpu_check_wake(c);
}

static uint32_t scs_read(void *ctx, core_t *acc, uint32_t off, int size)
{
    core_t *c = ctx;
    (void)acc;
    if (!cpu_privileged(c)) { c->bus_err = true; return 0; }
    uint32_t w = scs_read32(c, off & ~3u);
    unsigned sh = (off & 3) * 8;
    return size == 4 ? w : (w >> sh) & (size == 2 ? 0xFFFFu : 0xFFu);
}

static void scs_write(void *ctx, core_t *acc, uint32_t off, uint32_t v, int size)
{
    core_t *c = ctx;
    (void)acc;
    if (!cpu_privileged(c)) { c->bus_err = true; return; }
    if (size == 4) { scs_write32(c, off, v); return; }
    /* byte / halfword: priority bytes, CFSR sub-registers */
    uint32_t a = off & ~3u, sh = (off & 3) * 8, m = (size == 2 ? 0xFFFFu : 0xFFu) << sh;
    if ((a >= 0x400 && a < 0x400 + IRQ_LINES) || (a >= 0xD18 && a < 0xD24)) {
        uint8_t *p = a >= 0xD18 ? &c->pri[4 + a - 0xD18] : &c->pri[EXC_IRQ0 + a - 0x400];
        for (int i = 0; i < size; i++) p[(off & 3) + (unsigned)i] = (uint8_t)(v >> (8 * i)) & pri_mask(c);
        arb_dirty(c);
        return;
    }
    if (a == 0xD28) { c->cfsr &= ~((v << sh) & m); return; }
    uint32_t w = scs_read32(c, a);
    scs_write32(c, a, (w & ~m) | ((v << sh) & m));
}

device_t *scs_device(core_t *c)
{
    static device_t devs[2];
    device_t *d = &devs[c->id & 1];
    d->name = "scs";
    d->base = 0xE000E000u;
    d->size = 0x1000;
    d->ctx = c;
    d->read = scs_read;
    d->write = scs_write;
    return d;
}

/* ---- init / reset / run -------------------------------------------------------------------------------------- */
void cpu_init(core_t *c, emu_t *e, unsigned id, const char *name, bus_map_t *map)
{
    memset(c, 0, sizeof *c);
    c->emu = e;
    c->id = id;
    c->name = name;
    c->map = map;
    set_rate(c, 24000000u);
    c->prio_bits = 5;
    event_init(&c->syst_event, systick_event, c);
    c->state = CORE_HELD;
}

void cpu_hold(core_t *c)
{
    c->state = CORE_HELD;
    event_cancel(c->emu, &c->syst_event);
    c->syst_csr = 0;
}

void cpu_reset(core_t *c, uint32_t vtor)
{
    emu_time_t now = core_now(c);
    event_cancel(c->emu, &c->syst_event);
    for (unsigned i = 0; i < IRQ_LINES; i++) irq_late_drop(c, i);
    memset(c->r, 0, sizeof c->r);
    memset(c->pri, 0, sizeof c->pri);
    memset(c->pending, 0, sizeof c->pending);
    memset(c->active, 0, sizeof c->active);
    memset(c->enabled, 0, sizeof c->enabled);
    apsr_set(c, 0); c->ipsr = 0; c->itstate = 0;
    c->primask = c->faultmask = c->basepri = c->control = 0;
    c->vtor = vtor;
    c->aircr_prigroup = 0; c->scr = 0; c->ccr = CCR_STKALIGN; c->shcsr = 0;
    c->cfsr = c->hfsr = c->mmfar = c->bfar = c->actlr = 0;
    dwt_reset(c);
    fpb_reset(c);
    c->syst_csr = 0; c->syst_rvr = 0; c->syst_cvr = 0; c->syst_base_time = now; c->syst_frac = 0; c->syst_set_hz = 0; c->syst_stale = 0;
    c->ls_end = UINT64_MAX; c->ls_kind = LS_STORE; c->ls_rt = 0xFF; c->apb_busy = 0;
    c->excl_valid = false;
    c->event_reg = false;
    c->arb = true;
    c->time_base = now;
    c->cycles_base = c->cycles;
    c->fetch_size = 0;
    c->data_size = c->data2_size = 0;
    c->unalign_trp = false;
    for (unsigned i = 0; i < IRQ_LINES; i++) if (c->irq_level[i]) c->pending[EXC_IRQ0 + i] = true;   /* a source still asks */
    uint32_t sp = 0, pc = 0;
    c->state = CORE_RUN;
    if (!cpu_read32(c, vtor, &sp) || !cpu_read32(c, vtor + 4, &pc)) {
        emu_log(c->emu, LOG_ERR, "%s: cannot read the reset vector at 0x%08x", c->name, vtor);
        c->state = CORE_LOCKUP;
        return;
    }
    c->msp = sp & ~3u;
    c->psp = 0;
    c->r[13] = c->msp;
    c->r[14] = 0xFFFFFFFFu;
    c->r[15] = pc & ~1u;
    c->tbit = pc & 1;
    fetch_init();
    fetch_reset(c);
}

/* a breakpoint of the FPB: DebugMonitor comes before the instruction, which is then its return address. Without the monitor, or
 * at a priority it can't interrupt, the instruction is executed: the architecture leaves that to the chip, not measured */
static bool fpb_break(core_t *c, uint32_t pc)
{
    c->insn_pc = pc;
    if (!(c->demcr & DEMCR_MON_EN) || exc_group(c, EXC_DEBUGMON) >= exec_priority(c, false)) {
        emu_hwwarn(c->emu, "fpb-no-monitor", "%s: breakpoint at 0x%08x while DebugMonitor is off or can't interrupt: passed over here; "
                   "what the AP30 does isn't known", c->name, pc);
        return false;
    }
    c->dfsr |= DFSR_BKPT;
    c->stall += exc_entry_cycles(c);
    exc_entry(c, EXC_DEBUGMON, pc);
    return true;
}

/* one instruction, its cycles added */
static void single(core_t *c)
{
    uint32_t pc = c->r[15];
    c->stall = 0;
    if (c->fpb_on && fpb_hit(c, pc) && fpb_break(c, pc)) { c->cycles += c->stall; return; }
    unsigned n = exec_one(c);
    c->cycles += (n ? n : 1) + c->stall;
    if (c->dwt_pc) dwt_insn(c, pc);
}

unsigned cpu_step(core_t *c)
{
    if (c->late) late_deliver(c, c->cycles);
    if (c->arb && take_pending(c)) {
        unsigned k = c->exit_pending ? exc_tailchain_cycles(c) : exc_irq_cycles(c);
        c->exit_pending = 0;
        return k;
    }
    unsigned extra = c->exit_pending;
    c->exit_pending = 0;
    c->stall = 0;
    unsigned cyc = exec_one(c);
    return (cyc ? cyc : 1) + c->stall + extra;
}

void cpu_watch_resolve(core_t *c, bus_map_t *const maps[2])
{
    for (unsigned i = 0; i < c->nwatch; i++)
        for (int k = 0; k < 2; k++) {
            region_t *r = bus_lookup(maps[k], c->watch[i]);
            bool ram = r && (r->kind == REG_RAM || r->kind == REG_ROM) && c->watch[i] + 3 - r->base < r->size;
            c->watch_at[i][k].ram = ram ? r->ram : 0;
            c->watch_at[i][k].off = ram ? r->ram_off + (c->watch[i] - r->base) : 0;
        }
}

int cpu_watch_hit(const core_t *c, const ram_t *ram, uint32_t off, int size, int from)
{
    for (unsigned i = (unsigned)from; i < c->nwatch; i++)
        for (int k = 0; k < 2; k++)
            if (c->watch_at[i][k].ram == ram && off <= c->watch_at[i][k].off + 3 && off + (uint32_t)size > c->watch_at[i][k].off)
                return (int)i;
    return -1;
}

bool cpu_can_run(const core_t *c, emu_time_t until) { return cycles_at(c, until) > c->cycles; }

/* --profile: the core ran so many cycles; a sample when the period is over */
#define PROF_PERIOD 997u
static void prof_ran(core_t *c, uint64_t ran)
{
    uint64_t left = c->prof_left ? c->prof_left : PROF_PERIOD;
    if (ran < left) { c->prof_left = left - ran; return; }
    if (c->prof_n < c->prof_cap) c->prof_pc[c->prof_n++] = c->r[15];
    c->prof_left = 0;
}

void cpu_run(core_t *c, emu_time_t until)
{
    uint64_t target = cycles_at(c, until);
    while (c->cycles < target) {
        if (c->emu->step_until < until) {        /* the step was shortened while running */
            until = c->emu->step_until;
            target = cycles_at(c, until);
            if (c->cycles >= target) break;
        }
        if (c->state != CORE_RUN)
            return;                              /* asleep: the clock follows the step end (or a wake-up) */
        if (c->dbg_look) { c->dbg_look = false; c->fetch_size = 0; }
        if (c->dbg & DBG_HALT) { dbg_before(c); continue; }
        if (c->late) late_deliver(c, c->cycles);
        if (c->arb && take_pending(c)) {
            c->cycles += c->exit_pending ? exc_tailchain_cycles(c) : exc_irq_cycles(c);
            c->exit_pending = 0;
            if (c->dbg & DBG_ONE) c->dbg = DBG_HALT;
            continue;
        }
        c->arb = false;
        if (c->exit_pending) { c->cycles += c->exit_pending; c->exit_pending = 0; }
        if (c->dbg) {                            /* a debugger's step, or the first instruction after a stop */
            bool one = c->dbg & DBG_ONE;
            c->dbg |= DBG_SKIP;
            single(c);
            c->dbg &= (uint8_t)~(DBG_SKIP | DBG_ONE);
            if (one) c->dbg |= DBG_HALT;
            continue;
        }
        if (c->late | c->dwt_pc | c->fpb_on) { single(c); continue; }   /* an event on its way, a watched instruction address, a breakpoint */
        if (c->ntrace) {                         /* debugging: one instruction at a time, check the PC */
            uint64_t t2 = c->cycles + 64 < target ? c->cycles + 64 : target;
            while (c->cycles < t2 && c->state == CORE_RUN && !c->arb) {
                uint32_t pc = c->r[15] & ~1u;
                for (unsigned i = 0; i < c->ntrace; i++)
                    if (pc == c->trace_pc[i] && c->trace_hits < 2000000) {
                        c->trace_hits++;
                        emu_log(c->emu, LOG_INFO, "%s: at 0x%08x  r0 %08x r1 %08x r2 %08x r3 %08x lr %08x sp %08x "
                                "apsr %08x it %02x ipsr %u t %llu", c->name, pc, c->r[0], c->r[1], c->r[2], c->r[3],
                                c->r[14], c->r[13], apsr_get(c), c->itstate, c->ipsr,
                                (unsigned long long)core_now(c));
                    }
                uint64_t c0 = c->cycles;
                exec_run(c, c->cycles + 1);
                if (c->prof_pc) prof_ran(c, c->cycles - c0);
            }
            continue;
        }
        if (c->prof_pc) {                        /* profiling: sample the PC every 997 cycles of running */
            /* Only cycles spent running count towards the next sample, carried over between slices: a slice that
               ends early (another core's quantum, a step end, WFI) neither takes a sample of its own nor loses
               the cycles it ran. Sleep doesn't advance c->cycles inside exec_run, so it never counts. */
            uint64_t left = c->prof_left ? c->prof_left : PROF_PERIOD, c0 = c->cycles;
            uint64_t t2 = c->cycles + left < target ? c->cycles + left : target;
            exec_run(c, t2);
            prof_ran(c, c->cycles - c0);
            continue;
        }
        exec_run(c, target);
    }
}

const char *cpu_state_name(core_state_t s)
{
    static const char *n[] = { "run", "sleep", "held", "lockup", "stall" };
    return s <= CORE_STALL ? n[s] : "?";
}

void cpu_dump(core_t *c, int level)
{
    emu_log(c->emu, level, "%s: r0 %08x r1 %08x r2 %08x r3 %08x r4 %08x r5 %08x r6 %08x r7 %08x", c->name,
            c->r[0], c->r[1], c->r[2], c->r[3], c->r[4], c->r[5], c->r[6], c->r[7]);
    emu_log(c->emu, level, "%s: r8 %08x r9 %08x r10 %08x r11 %08x r12 %08x sp %08x lr %08x pc %08x", c->name,
            c->r[8], c->r[9], c->r[10], c->r[11], c->r[12], c->r[13], c->r[14], c->r[15]);
    emu_log(c->emu, level, "%s: xpsr %08x msp %08x psp %08x primask %u basepri %02x faultmask %u control %u "
            "CFSR %08x HFSR %08x BFAR %08x state %s", c->name, cpu_xpsr(c), c->msp, c->psp, c->primask, c->basepri,
            c->faultmask, c->control, c->cfsr, c->hfsr, c->bfar, cpu_state_name(c->state));
}

/* ---- save states: the architectural state, SysTick and the clock; caches and debugging options stay live ----- */
void cpu_state(st_t *st, core_t *c)
{
    ST_STRUCT(st, c->id ? "core B" : "core A", c,
              ST_KEEP(core_t, emu), ST_KEEP(core_t, name), ST_KEEP(core_t, map),
              ST_KEEP(core_t, syst_event.fn), ST_KEEP(core_t, syst_event.arg),
              ST_KEEP(core_t, fetch_ptr), ST_KEEP(core_t, fetch_dc), ST_KEEP(core_t, fetch_ram),
              ST_KEEP(core_t, data_ptr), ST_KEEP(core_t, data_ram), ST_KEEP(core_t, data2_ptr),
              ST_KEEP(core_t, data2_ram), ST_KEEP(core_t, ntrace), ST_KEEP(core_t, trace_pc),
              ST_KEEP(core_t, trace_hits), ST_KEEP(core_t, prof_pc), ST_KEEP(core_t, prof_n),
              ST_KEEP(core_t, prof_cap), ST_KEEP(core_t, prof_left), ST_KEEP(core_t, nwatch), ST_KEEP(core_t, watch),
              ST_KEEP(core_t, watch_at), ST_KEEP(core_t, dbg), ST_KEEP(core_t, dbg_why), ST_KEEP(core_t, dbg_kind),
              ST_KEEP(core_t, dbg_in), ST_KEEP(core_t, dbg_look), ST_KEEP(core_t, dbg_dma), ST_KEEP(core_t, dbg_lo), ST_KEEP(core_t, dbg_hi),
              ST_KEEP(core_t, dbg_watch));
    if (!st->err) {                              /* save and load: the code caches restart cold (state.c) */
        c->fetch_size = c->data_size = c->data2_size = 0;   /* fast paths refill on the next access */
        c->fetch_dc = 0;
        fetch_init();
        if (c->fs >= fetch_tab_of(c)->nstate) c->fs = 0;    /* a damaged file */
        c->arb = true;
    }
}
