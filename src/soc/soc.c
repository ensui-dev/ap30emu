/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * RKNanoD SoC assembly: memories (TRM fig 2-1, AP30 memory_map.md), the two
 * per-core address maps, peripheral placement, clocks, resets and the boot
 * loader's hand-off (AP30 platform.md § Boot handoff; hidizs-ap30-docs firmware/boot_loader.md).
 */
#include <stdlib.h>
#include <string.h>
#include "soc.h"
#include "../state.h"
#include "../loader/rkfw.h"
#include "../loader/idb.h"
#include "../board/board.h"
#include "../storage/layout.h"
#include "../storage/sdcard.h"

static device_t *new_dev(soc_t *s)
{
    if (s->ndevs >= sizeof s->devs / sizeof s->devs[0]) abort();
    device_t *d = &s->devs[s->ndevs++];
    memset(d, 0, sizeof *d);
    d->trace_id = s->ndevs;
    return d;
}

static void map_all(soc_t *s, device_t *d)
{
    for (int i = 0; i < 2; i++)
        bus_map_dev(s->emu->map[i], d);
}

void soc_trace(soc_t *s, const char *dev, bool write, uint32_t off, uint32_t val, int size)
{
    (void)size;
    emu_log(s->emu, LOG_DEBUG, "trace %-7s %s +0x%03x %s 0x%08x", dev, write ? "W" : "R", off, write ? "<-" : "->", val);
}

/* ---- generic register file -------------------------------------------------------------------- */
static uint32_t stub_read(void *ctx, core_t *c, uint32_t off, int size)
{
    stub_t *st = ctx;
    (void)c;
    if (!st->warned) {
        st->warned = true;
        emu_log(st->soc->emu, LOG_WARN, "%s: block not modelled yet (first access: read +0x%x by %s, pc 0x%08x)",
                st->name, off, c->name, c->insn_pc);
    }
    uint32_t w = off < sizeof st->reg ? st->reg[off >> 2] : 0;
    uint32_t r = size == 4 ? w : (w >> ((off & 3) * 8)) & (size == 2 ? 0xFFFFu : 0xFFu);
    if (st->soc->emu->log_level >= LOG_DEBUG)
        emu_log(st->soc->emu, LOG_DEBUG, "%s: read%d +0x%03x = 0x%x (pc 0x%08x)", st->name, size * 8, off, r, c->insn_pc);
    return r;
}

static void stub_write(void *ctx, core_t *c, uint32_t off, uint32_t v, int size)
{
    stub_t *st = ctx;
    if (!st->warned) {
        st->warned = true;
        emu_log(st->soc->emu, LOG_WARN, "%s: block not modelled yet (first access: write +0x%x = 0x%x by %s, pc 0x%08x)",
                st->name, off, v, c->name, c->insn_pc);
    }
    if (st->soc->emu->log_level >= LOG_DEBUG)
        emu_log(st->soc->emu, LOG_DEBUG, "%s: write%d +0x%03x = 0x%x (pc 0x%08x)", st->name, size * 8, off, v, c->insn_pc);
    if (off < sizeof st->reg && size == 4)
        st->reg[off >> 2] = v;
}

void stub_init(soc_t *s, device_t *d, const char *name, uint32_t base, uint32_t size)
{
    stub_t *st = &s->stubs[s->nstubs++];
    memset(st, 0, sizeof *st);
    st->name = name;
    st->soc = s;
    d->name = name;
    d->base = base;
    d->size = size;
    d->ctx = st;
    d->read = stub_read;
    d->write = stub_write;
}

/* ---- construction -------------------------------------------------------------------------------- */
soc_t *soc_new(emu_t *e)
{
    soc_t *s = calloc(1, sizeof *s);
    s->emu = e;
    e->soc = s;
    s->rom = ram_new("bootrom", 0x4000);
    s->highram0 = ram_new("highram0", 0x20000);
    s->highram1 = ram_new("highram1", 0x40000);
    s->sysram0 = ram_new("sysram0", 0x50000);
    s->sysram1 = ram_new("sysram1", 0x40000);
    s->pmusram = ram_new("pmusram", 0x10000);

    for (int i = 0; i < 2; i++) {
        bus_map_t *m = e->map[i] = bus_new();
        if (i == 0)
            bus_map_ram(m, 0x00000000u, s->rom, 0, 0x4000, true, true);
        else
            bus_map_ram(m, 0x00000000u, s->highram0, 0, 0x20000, false, true);   /* core B: HIGHRAM0 at 0 */
        bus_map_ram(m, 0x01000000u, s->highram0, 0, 0x20000, false, true);
        bus_map_ram(m, 0x01020000u, s->highram1, 0, 0x40000, false, true);
        bus_map_ram(m, 0x03000000u, s->sysram0, 0, 0x50000, false, true);
        bus_map_ram(m, 0x03050000u, s->sysram1, 0, 0x40000, false, true);
        bus_map_ram(m, 0x03090000u, s->pmusram, 0, 0x10000, false, true);
        bus_map_bitband(m, 0x42000000u, 0x2000000u, 0x40000000u);           /* peripheral bit-band only */
    }
    cpu_init(&e->core[0], e, 0, "coreA", e->map[0]);
    cpu_init(&e->core[1], e, 1, "coreB", e->map[1]);
    bus_map_dev(e->map[0], scs_device(&e->core[0]));
    bus_map_dev(e->map[1], scs_device(&e->core[1]));
    for (int i = 0; i < 2; i++) {
        bus_map_dev(e->map[i], dwt_device(&e->core[i]));
        bus_map_dev(e->map[i], fpb_device(&e->core[i]));
        bus_map_dev(e->map[i], romtable_device(&e->core[i]));
    }

    device_t *d;
    d = new_dev(s); cru_init(s, d); map_all(s, d);
    d = new_dev(s); grf_init(s, d); map_all(s, d);
    d = new_dev(s); pmu_init(s, d); map_all(s, d);
    d = new_dev(s); timer_init(s, d); map_all(s, d);
    d = new_dev(s); wdt_init(s, d); map_all(s, d);
    d = new_dev(s); gpio_init(s, d, 0, 0x40160000u, 38); map_all(s, d);
    d = new_dev(s); gpio_init(s, d, 1, 0x40170000u, 37); map_all(s, d);
    d = new_dev(s); gpio_init(s, d, 2, 0x50030000u, 36); map_all(s, d);
    static const uint32_t ubase[6] = { 0x400A0000u, 0x400B0000u, 0x400C0000u, 0x40130000u, 0x40140000u, 0x40150000u };
    for (unsigned i = 0; i < 6; i++) { d = new_dev(s); uart_init(s, d, i, ubase[i]); map_all(s, d); }
    d = new_dev(s); saradc_init(s, d); map_all(s, d);
    d = new_dev(s); pwm_init(s, d, 0, 0x400F0000u); map_all(s, d);
    d = new_dev(s); pwm_init(s, d, 1, 0x40100000u); map_all(s, d);
    d = new_dev(s); vop_init(s, d); map_all(s, d);
    d = new_dev(s); mailbox_init(s, d); map_all(s, d);
    d = new_dev(s); usbotg_init(s, d); map_all(s, d);
    d = new_dev(s); i2s_init(s, d); map_all(s, d);
    d = new_dev(s); i2s0_init(s, d); map_all(s, d);
    d = new_dev(s); sfc_init(s, d); map_all(s, d);
    d = new_dev(s); acodec_init(s, d); map_all(s, d);
    for (unsigned n = 0; n < 3; n++) { d = new_dev(s); i2c_init(s, d, n); map_all(s, d); }
    d = new_dev(s); mshc_init(s, d, 0); map_all(s, d);
    d = new_dev(s); mshc_init(s, d, 1); map_all(s, d);
    d = new_dev(s); dmac_init(s, d, 0); map_all(s, d);
    d = new_dev(s); dmac_init(s, d, 1); map_all(s, d);
    {
        device_t *im = new_dev(s), *sy = new_dev(s), *hf = new_dev(s);
        accel_init(s, im, sy, hf);
        map_all(s, im); map_all(s, sy); map_all(s, hf);
    }

    static const struct { const char *n; uint32_t base, size; } stubs[] = {
        { "spi0", 0x40070000u, 0x10000 },
        { "spi1", 0x40080000u, 0x10000 },
        { "ebc", 0x60040000u, 0x10000 },
    };
    for (unsigned i = 0; i < sizeof stubs / sizeof stubs[0]; i++) {
        d = new_dev(s);
        stub_init(s, d, stubs[i].n, stubs[i].base, stubs[i].size);
        map_all(s, d);
    }
    s->board = board_new(s);
    return s;
}

void soc_free(soc_t *s)
{
    if (!s) return;
    board_free(s->board);
    ram_free(s->rom); ram_free(s->highram0); ram_free(s->highram1);
    ram_free(s->sysram0); ram_free(s->sysram1); ram_free(s->pmusram);
    free(s->image);
    free(s);
}

/* ---- clocks ------------------------------------------------------------------------------------------ */
uint64_t soc_stclk_hz(soc_t *s, unsigned core)
{
    uint32_t sel0 = s->cru.clksel[0];
    if (core == 0) return s->cru.sys_hz / (((sel0 >> 4) & 7) + 1);
    return s->cru.coreb_hz / (((sel0 >> 8) & 7) + 1);
}

void soc_clocks_changed(soc_t *s)
{
    cru_t *r = &s->cru;
    uint32_t mode = r->mode_con, con0 = r->apll_con[0], con1 = r->apll_con[1], sel0 = r->clksel[0];
    uint64_t pll = 0;
    if (!(con1 & (1u << 14))) {
        uint32_t refdiv = con1 & 0x3F, pd2 = (con1 >> 6) & 7, pd1 = (con0 >> 12) & 7, fb = con0 & 0xFFF;
        if (con0 & (1u << 15)) pll = 24000000u;
        else if (refdiv && pd1 && pd2) {
            /* TRM ch3: integer mode (DSMPD = CON1 bit 12 set) or fractional: FBDIV + FRAC / 2^24 (CON2 23:0) */
            uint64_t num = (con1 & (1u << 12)) ? (uint64_t)fb << 24 : ((uint64_t)fb << 24) + (r->apll_con[2] & 0xFFFFFF);
            pll = (uint64_t)(((unsigned __int128)24000000u * num >> 24) / refdiv / pd1 / pd2);
        }
    }
    r->pll_hz = pll;
    uint64_t src = (mode & 1) ? pll : 24000000u / (((mode >> 8) & 0x3F) + 1);
    r->sys_hz = src / ((sel0 & 7) + 1);
    uint64_t bsrc = (sel0 & (1u << 15)) ? 480000000u : src;
    r->coreb_hz = bsrc / (((sel0 >> 12) & 7) + 1);
    r->pclk_hz = r->sys_hz >> ((r->clksel[1] >> 8) & 3);
    if (!r->sys_hz) r->sys_hz = 1;
    if (!r->coreb_hz) r->coreb_hz = 1;
    /* above ~150 MHz the SRAMs need one more response cycle (GRF_INTER_CON0 bits 12 / 13 / 6 for the system
     * side; stock sets them at >= 180 MHz before raising the clock): TRM ch12.3.1, AP30 memory_map.md */
    if (r->sys_hz > 150000000u && (s->grf.reg[0xC4 / 4] & 0x3000u) != 0x3000u)
        emu_hwwarn(s->emu, "sram-response-cycle", "system clock %llu MHz without the SRAM response-cycle bits "
                   "(GRF_INTER_CON0 12/13): SRAM accesses are unreliable on the device",
                   (unsigned long long)(r->sys_hz / 1000000u));
    /* HIGHRAM: the stock firmware sets bits 15:14 only at >= 300 MHz and plays fine at 200 MHz without them;
     * the Echo Mini saw imprecise bus faults at 200 MHz single-cycle when core A wrote HIGHRAM1 [EM 18.2]; the
     * TRM puts the limit at ~150 MHz. Hard warning above the stock threshold, a note in between. */
    if ((s->grf.reg[0xC4 / 4] & 0xC000u) != 0xC000u && s->emu->core[1].state != CORE_HELD) {
        if (r->coreb_hz >= 300000000u)
            emu_hwwarn(s->emu, "sram-response-cycle-b", "core B at %llu MHz without the HIGHRAM response-cycle bits "
                       "(GRF_INTER_CON0 14/15)", (unsigned long long)(r->coreb_hz / 1000000u));
        else if (r->coreb_hz > 150000000u && !s->noted_coreb_cycle) {
            s->noted_coreb_cycle = true;
            emu_log(s->emu, LOG_WARN, "core B at %llu MHz with single-cycle HIGHRAM: the stock firmware does this; "
                    "the TRM (~150 MHz) and an Echo Mini observation (bus faults at 200 MHz) say it is marginal",
                    (unsigned long long)(r->coreb_hz / 1000000u));
        }
    }
    if (r->sys_hz != s->emu->core[0].hz || r->coreb_hz != s->emu->core[1].hz)
        emu_log(s->emu, LOG_DEBUG, "clocks: core A %llu MHz, core B %llu MHz, PLL %llu MHz (APLL_CON0 0x%08x "
                "CON1 0x%08x CON2 0x%08x MODE 0x%08x CLKSEL0 0x%08x)",
                (unsigned long long)(r->sys_hz / 1000000u), (unsigned long long)(r->coreb_hz / 1000000u),
                (unsigned long long)(r->pll_hz / 1000000u), r->apll_con[0], r->apll_con[1], r->apll_con[2],
                r->mode_con, r->clksel[0]);
    cpu_set_hz(&s->emu->core[0], r->sys_hz);
    cpu_set_hz(&s->emu->core[1], r->coreb_hz);
    /* an APB read: the AHB address phase, then the bridge's APB setup and access phases, one pclk each (AMBA APB):
     * 1 + 2 x (core clock / pclk, rounded up) core cycles instead of a plain load's 2 */
    for (int k = 0; k < 2; k++) {
        uint64_t hz = k ? r->coreb_hz : r->sys_hz, pclk = r->pclk_hz ? r->pclk_hz : hz;
        uint64_t ratio = hz && pclk ? (hz + pclk - 1) / pclk : 1, extra = 2 * ratio - 1;
        s->emu->core[k].apb_rd_extra = (uint8_t)(extra > 255 ? 255 : extra);
        /* core B's reads end on a pclk edge [fitted: MUNIX T45, four clock settings, and T10 G3, two; all six within 0.4 cycles] */
        s->emu->core[k].apb_grid = k && r->sys_hz ? (uint32_t)(hz * 100 / pclk) : 0;
        s->emu->core[k].apb_cross = k && r->sys_hz ? (uint32_t)(350 + 600 * hz / r->sys_hz) : 0;
        s->emu->core[k].apb_occ = k ? 0 : (uint8_t)(2 * ratio > 255 ? 255 : 2 * ratio);
    }
    soc_cross_costs(s);
    wdt_clock_changed(s);
}

/* ---- crossing between the clock domains ------------------------------------------------------------- */
/* Cycles of the accessing core per access across the bridge between the system domain (core A, the system RAMs,
 * the peripherals) and core B's (HIGHRAM), back to back, as MUNIX T10 measured on the device at two clock settings
 * (rows F: core A to HIGHRAM0 / 1; G: core B to SYSRAM0, its APB loads and stores fit the same within ~2 cycles),
 * fitted as a + b x (the core's clock / the other side's clock), in hundredths of a cycle. What the access already
 * costs locally (2, + the RAM's response cycle for a load) is taken off. Such regions stay off the cores' inline
 * paths (bus_access). */
struct xfit { uint32_t a, b; };
static uint8_t xcost(struct xfit f, uint64_t self, uint64_t other, unsigned local)
{
    if (!self || !other) return 0;
    uint64_t c = (f.a + f.b * self / other + 50) / 100;
    if (c <= local) return 0;
    return (uint8_t)(c - local > 255 ? 255 : c - local);
}

/* T10's F / G rows: back-to-back accesses, so the local cost taken off is a pipelined load's 1 + wait and a store's 1
 * (exec.c ld_cost / st_cost) */
void soc_cross_costs(soc_t *s)
{
    static const struct xfit hr0_ld = { 424, 413 }, hr0_st = { 377, 399 }, hr1_ld = { 424, 513 }, hr1_st = { 374, 501 },
                             sys_ld = { 511, 430 }, sys_st = { 287, 578 };
    uint64_t a = s->cru.sys_hz, b = s->cru.coreb_hz;
    /* core B's single loads from the system RAMs, when they aren't pipelined or follow one that updates its base: 1 cycle
     * more, and one of core A's for the SRAM's response cycle [fitted: MUNIX T22 B13-B15, B17; T10 G1]. Not for registers
     * [T10 G3]; core A's loads from the high RAMs were only measured pipelined */
    s->emu->core[1].far_alone = (uint8_t)(1 + (a ? s->sysram1->wait * b / a : 0));
    for (int k = 0; k < 2; k++) {
        bus_map_t *m = s->emu->map[k];
        for (unsigned i = 0; i < m->nregions; i++) {
            region_t *r = &m->regions[i];
            bool hr = r->kind == REG_RAM && (r->ram == s->highram0 || r->ram == s->highram1);
            r->xload = r->xstore = 0;
            if (k == 0 && hr) {
                bool h0 = r->ram == s->highram0;
                r->xload = xcost(h0 ? hr0_ld : hr1_ld, a, b, 1 + r->ram->wait);
                r->xstore = xcost(h0 ? hr0_st : hr1_st, a, b, 1);
            } else if (k == 1 && ((r->kind == REG_RAM && !hr) || (r->kind == REG_DEV && r->dev->base < 0xE0000000u))) {
                /* (registers on the APB: cpu.c mem_read_slow) */
                bool apb = r->kind == REG_DEV && (r->dev->base < 0x40190000u || (r->dev->base >= 0x50010000u && r->dev->base < 0x50040000u));
                r->xload = apb && s->emu->core[1].apb_grid ? 0 : xcost(sys_ld, b, a, 1 + (r->kind == REG_RAM ? r->ram->wait : 0));
                r->xstore = xcost(sys_st, b, a, 1);
            }
        }
        s->emu->core[k].fetch_size = s->emu->core[k].data_size = s->emu->core[k].data2_size = 0;
    }
}

/* ---- HIGHRAM reachability ---------------------------------------------------------------------- */
/* HIGHRAM needs its interface gate, hclk_high, the high matrix, the async bridge and hclk_cal_core on and the
 * infrastructure resets released (AP30 dualcore.md § Behaviour 1; with hclk_cal_core gated every core-A access
 * hung in the M3 runs). Bank gates: hdram0-7 (ids 0x30-0x37) = HIGHRAM1 banks, hiram0-3 (0x40-0x43) = HIGHRAM0. */
static bool gated(const cru_t *r, unsigned id) { return (r->gate[id >> 4] >> (id & 15)) & 1; }
static bool held(const cru_t *r, unsigned id) { return (r->softrst[id >> 4] >> (id & 15)) & 1; }

void soc_highram_access(soc_t *s)
{
    const cru_t *r = &s->cru;
    bool infra = !gated(r, 0x02) && !gated(r, 0x49) && !gated(r, 0x4A) && !gated(r, 0x4C) &&
                 !held(r, 0x20) && !held(r, 0x36);
    s->highram0->unclocked = !infra || gated(r, 0x48) || held(r, 0x22);
    s->highram1->unclocked = !infra || gated(r, 0x38) || held(r, 0x21);
    s->highram0->gated_banks = (r->gate[4] & 0x0F);
    s->highram1->gated_banks = (r->gate[3] & 0xFF);
    for (int i = 0; i < 2; i++)
        s->emu->core[i].fetch_size = s->emu->core[i].data_size = s->emu->core[i].data2_size = 0;
}

/* ---- the blocks' software resets (CRU SOFTRST0-3, TRM ch3) ------------------------------------------- */
/* A block's registers go to their reset values when its bit is set. While the bit stays set the block stands still
 * and stores to it are lost [TRM: the block is reset; the official firmware stores to the VOP and the watchdog while
 * it holds them, at every start, so the bus takes such a store]; loads give the reset values [not measured]. Not here: core B (soc_coreb_reset), the high RAMs and their infrastructure
 * (soc_highram_access); not modelled: SRAM, boot ROM, bus matrix, SDIO, the PMU bridge and core A itself. */
static void rst_i2c(soc_t *s, unsigned n)   { emu_log(s->emu, LOG_DEBUG, "i2c%u: block reset (CRU SOFTRST1)", n); i2c_reset(s, n); }
static void rst_saradc(soc_t *s, unsigned n) { (void)n; saradc_reset(s); s->saradc.ctrl = 0; }
static void rst_usb(soc_t *s, unsigned n)   { usbotg_soft_reset(s, n != 1); }
static void rst_wdt(soc_t *s, unsigned n)   { (void)n; wdt_reset(s); }
static void rst_vop(soc_t *s, unsigned n)   { (void)n; vop_reset(s); }
static void rst_i2s1(soc_t *s, unsigned n)  { (void)n; i2s_reset(s); }
static void rst_i2s0(soc_t *s, unsigned n)  { (void)n; i2s0_reset(s); }
static void rst_mbox(soc_t *s, unsigned n)  { (void)n; mailbox_reset(s); }
static void rst_acodec(soc_t *s, unsigned n) { (void)n; acodec_reset(s); }
static void rst_sfc(soc_t *s, unsigned n)   { (void)n; sfc_reset(s); }
static void rst_stub(soc_t *s, unsigned n)
{
    static const char *const names[] = { "spi0", "spi1", "ebc" };
    for (unsigned i = 0; i < s->nstubs; i++)
        if (!strcmp(s->stubs[i].name, names[n])) memset(s->stubs[i].reg, 0, sizeof s->stubs[i].reg);
}

static const struct { uint8_t id; const char *dev; void (*fn)(soc_t *, unsigned); uint8_t arg; } soft_rst[] = {
    { 0x00, "usb", rst_usb, 0 }, { 0x01, 0, rst_usb, 1 }, { 0x02, "usb", rst_usb, 2 },   /* controller, PHY, both */
    { 0x03, "i2s0", rst_i2s0, 0 }, { 0x04, "i2s1", rst_i2s1, 0 },
    { 0x05, "spi0", rst_stub, 0 }, { 0x06, "spi1", rst_stub, 1 },
    { 0x07, "uart0", uart_reset, 0 }, { 0x08, "uart1", uart_reset, 1 }, { 0x09, "uart2", uart_reset, 2 },
    { 0x0D, "vop", rst_vop, 0 }, { 0x0E, "imdct", accel_block_reset, 0 }, { 0x0F, "synth", accel_block_reset, 1 },
    { 0x10, "dmac1", dmac_reset, 0 }, { 0x11, "sdmmc", mshc_reset, 0 },
    { 0x14, 0, timer_ch_reset, 0 }, { 0x15, 0, timer_ch_reset, 1 },   /* stores: timer.c, per channel */
    { 0x16, "saradc", rst_saradc, 0 }, { 0x17, "pwm0", pwm_block_reset, 0 }, { 0x18, "pwm1", pwm_block_reset, 1 },
    { 0x19, "sfc", rst_sfc, 0 },
    { 0x1A, "i2c0", rst_i2c, 0 }, { 0x1B, "i2c1", rst_i2c, 1 }, { 0x1C, "i2c2", rst_i2c, 2 },
    { 0x1D, "ebc", rst_stub, 2 }, { 0x1E, "mailbox", rst_mbox, 0 }, { 0x1F, "wdt", rst_wdt, 0 },
    { 0x23, "hifiacc", accel_block_reset, 2 },
    { 0x25, "uart3", uart_reset, 3 }, { 0x26, "uart4", uart_reset, 4 }, { 0x27, "uart5", uart_reset, 5 },
    { 0x28, "gpio0", gpio_soft_reset, 0 }, { 0x29, "gpio1", gpio_soft_reset, 1 },
    { 0x30, "acodec", rst_acodec, 0 }, { 0x37, "dmac2", dmac_reset, 1 },
};

/* which devices lose stores now, from the SOFTRST registers (also after a system reset or a loaded state) */
static void soft_reset_holds(soc_t *s)
{
    for (unsigned d = 0; d < s->ndevs; d++) {
        s->devs[d].in_reset = false;
        for (unsigned i = 0; i < sizeof soft_rst / sizeof soft_rst[0]; i++)
            if (soft_rst[i].dev && soc_in_reset(s, soft_rst[i].id) && !strcmp(s->devs[d].name, soft_rst[i].dev))
                s->devs[d].in_reset = true;
    }
}

/* ---- the blocks' clock gates (CRU CLKGATE0-9, TRM ch3) ---------------------------------------------- */
/* With its bus clock off a block takes no store, a load gives the register's old value, and the bus doesn't hang [measured
 * for I2C0: MUNIX T22; the other blocks inferred from it]. The clocks a block runs on: the timers
 * and the watchdog stand still, a DMA controller too, I2S1 and the card hosts have no output clock, the SAR-ADC does
 * not convert. Not here: the high RAMs (soc_highram_access), core B's hclk (mailbox.c); not modelled: the gates of
 * whole branches (hclk_logic, pclk_logic, the bus matrix and bridges), of the RAM banks in PD_LOGIC, of core A, and the
 * VOP, USB and accelerators standing still in the middle of something. */
static const struct { uint8_t id; const char *dev; } bus_clk[] = {
    { 0x39, "hifiacc" }, { 0x4B, "dmac2" }, { 0x50, "pmu" }, { 0x53, "grf" }, { 0x54, "gpio2" }, { 0x6A, "usb" }, { 0x6B, "sdmmc" },
    { 0x6C, "emmc" }, { 0x6D, "ebc" }, { 0x6E, "synth" }, { 0x6F, "sfc" }, { 0x7D, "dmac1" }, { 0x7E, "imdct" },
    { 0x7F, "vop" }, { 0x81, "i2s0" }, { 0x82, "i2s1" }, { 0x83, "i2c0" }, { 0x84, "i2c1" }, { 0x85, "i2c2" },
    { 0x86, "spi0" }, { 0x87, "spi1" }, { 0x88, "uart0" }, { 0x89, "uart1" }, { 0x8A, "uart2" }, { 0x8B, "uart3" },
    { 0x8C, "uart4" }, { 0x8D, "uart5" }, { 0x8E, "timer" }, { 0x8F, "wdt" }, { 0x90, "pwm0" }, { 0x91, "pwm1" },
    { 0x92, "mailbox" }, { 0x93, "saradc" }, { 0x94, "gpio0" }, { 0x95, "gpio1" }, { 0x96, "acodec" },
};

static void bus_clocks(soc_t *s)
{
    for (unsigned d = 0; d < s->ndevs; d++)
        for (unsigned i = 0; i < sizeof bus_clk / sizeof bus_clk[0]; i++)
            if (!strcmp(s->devs[d].name, bus_clk[i].dev)) {
                s->devs[d].clock_off = soc_gated(s, bus_clk[i].id);
                s->devs[d].clock_gate = bus_clk[i].id;
            }
}

void soc_clock_gates(soc_t *s, unsigned reg, uint32_t old, uint32_t now, emu_time_t t)
{
    uint32_t ch = old ^ now;
    bus_clocks(s);
    if (reg == 0)
        for (unsigned n = 0; n < 2; n++)
            if (ch & (1u << (11 + n))) timer_clock_gate(s, n, now & (1u << (11 + n)), t);
    if (reg == 1 && (ch & 9)) soc_audio_clock_changed(s);
    if (reg == 8 && (ch & (1u << 15))) wdt_clock_gate(s, now & (1u << 15), t);
}

void soc_soft_resets(soc_t *s, unsigned reg, uint32_t old, uint32_t now)
{
    if (old == now) return;
    soft_reset_holds(s);
    for (unsigned d = 0; d < s->ndevs; d++)
        if (!s->devs[d].in_reset) s->devs[d].lost_noted = false;
    for (unsigned i = 0; i < sizeof soft_rst / sizeof soft_rst[0]; i++) {
        if (soft_rst[i].id >> 4 != reg) continue;
        uint32_t bit = 1u << (soft_rst[i].id & 15);
        if (now & ~old & bit) soft_rst[i].fn(s, soft_rst[i].arg);
        else if ((old & ~now & bit) && soft_rst[i].fn == rst_usb) usbotg_soft_reset(s, false);
    }
}

/* ---- core B ------------------------------------------------------------------------------------------- */
void soc_coreb_reset(soc_t *s, bool hold)
{
    core_t *b = &s->emu->core[1];
    if (hold) {
        if (b->state != CORE_HELD)
            emu_log(s->emu, LOG_INFO, "coreB: held in reset");
        cpu_hold(b);
        return;
    }
    if (b->state != CORE_HELD) return;
    emu_log(s->emu, LOG_INFO, "coreB: released from reset");
    cpu_reset(b, 0);
    /* core B starts at the time of the write that released it: a held core's clock stands at the step start,
     * and core A may be up to a step (1 ms with one core running) ahead of it, so core B would otherwise run
     * part of its start-up before its release (MUNIX T10: its timer read before core A's release stamp). Two
     * cores run from now on: interleave at the quantum from this point. */
    emu_core_woken(s->emu, b);
}

/* ---- reset and boot -------------------------------------------------------------------------------------- */
enum { KEEP_CRU = 1, KEEP_GRF = 2, KEEP_GPIO = 4, KEEP_TIMER = 8, KEEP_WDT = 16, KEEP_BLOCKS = 32 };

/* What a reset leaves as it was. SYSRESETREQ: the CRU and the GRF [measured on an AP30: MUNIX M13a's reboot found the USB as the
 * firmware had left it; T39 a spare field of the GRF], the timers [T39, T40: TIMER1 goes on counting; TIMER0 taken to do the same], the watchdog, which
 * runs on and can reset the next start [T40: WDT_CR as written before, the counter running], the GPIOs
 * [inferred from those]. VECTRESET resets no more than the core. The CRU's global soft reset and the watchdog's:
 * GRF and GPIO, not the timers [measured: MUNIX T39, T40; that the watchdog's resets the CRU is inferred from the timers]. The other blocks keep their registers over
 * a SYSRESETREQ too, and core B and the DMA go on running [measured: MUNIX T39 on I2C0, UART0, SPI0, PWM1, the mailbox, the VOP, DMAC1 and the USB; the others inferred]. */
static unsigned kept(const emu_t *e)
{
    unsigned k = strstr(e->reset_why, "SYSRESETREQ") || strstr(e->reset_why, "VECTRESET") ? KEEP_CRU | KEEP_GRF | KEEP_GPIO | KEEP_TIMER | KEEP_WDT | KEEP_BLOCKS :
                 strstr(e->reset_why, "CRU global") || strstr(e->reset_why, "watchdog") ? KEEP_GRF | KEEP_GPIO : 0;
    return e->warm_reset == WARM_CLEAN ? 0 : e->warm_reset == WARM_NO_GPIO ? k & ~(unsigned)KEEP_GPIO : k;
}

static void field(uint32_t *reg, uint32_t mask, uint32_t v) { *reg = (*reg & ~mask) | v; }

/* what the boot loader sets on every boot, whatever was there before: the PLL for 48 MHz, the clocks of UART1 (24 MHz) and the
 * SAR-ADC (/ 24), the pins of the internal flash, UART1's TX and POWERHOLD (its level: board_reset), the SAR-ADC's reference. No other pin
 * or clock. Its UART1 settings and its time are not modelled. Core B stays as it is after a SYSRESETREQ [measured: MUNIX T39]. */
static void loader_handoff(soc_t *s, bool coreb_runs)
{
    cru_t *r = &s->cru;
    uint32_t *g = s->grf.reg;
    /* the PLL at 48 MHz: with the real loader, stage A's work (loader/idb.c); it does the rest itself */
    r->apll_con[0] = 0x4020; r->apll_con[1] = 0x1101; r->apll_con[2] = 0x1;
    r->mode_con = 0x1;
    r->lock_at = 0;
    if (s->run_loader) {
        /* the boot ROM has just tried the SPI flash and read the loader from the internal flash: both controllers run [inferred] */
        r->gate[6] &= ~(1u << 0xC | 1u << 0xF);
        r->softrst[1] &= ~(1u << 9);
        return;
    }
    r->clksel[7] |= 0x8000;                      /* eMMC from the crystal [measured: MUNIX M6a]; the real loader does both */
    r->clksel[10] |= 0x8000;
    if (!coreb_runs) r->softrst[3] |= 0x4;
    field(&r->clksel[9], 0xFF, 0x40);
    field(&r->clksel[6], 0xFF, 23);
    field(&g[0x00 / 4], 0xFFFF, 0x5555);         /* GPIO0A, 0B, 1B3: eMMC */
    field(&g[0x04 / 4], 0x3F, 0x15);
    field(&g[0x24 / 4], 0xC0, 0x40);
    field(&g[0x40 / 4], 0x3000, 0);              /* GPIO2A6: GPIO */
    field(&g[0x48 / 4], 0x3, 1);                 /* GPIO2C0: UART1A TX */
    g[0xCC / 4] = 0x57;                          /* GRF_VREF_CON */
}
static void reset_devices(soc_t *s, bool power_on)
{
    emu_t *e = s->emu;
    if (power_on) {
        /* SRAM comes up with arbitrary contents (--ram-init random; seeded, so runs repeat) or zero; after a power
         * cut (--power-cut) nothing of the last run's RAM is left */
        ram_t *rams[] = { s->sysram0, s->sysram1, s->pmusram, s->highram0, s->highram1 };
        for (unsigned k = 0; k < sizeof rams / sizeof rams[0]; k++) {
            if (e->ram_random) {
                uint32_t x = e->ram_seed * 2654435761u + k * 40503u + 1u;
                for (uint32_t i = 0; i < rams[k]->size; i++) {
                    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
                    rams[k]->data[i] = (uint8_t)x;
                }
            } else {
                memset(rams[k]->data, 0, rams[k]->size);
            }
            ram_code_invalidate(rams[k], 0, rams[k]->size);
        }
    }
    /* RAM keeps its contents across a system reset; the loader reloads the image. What else a reset keeps: see kept() */
    unsigned keep = power_on ? 0 : kept(e);
    {
        const cru_t *r = &s->cru;
        const uint32_t *g = s->grf.reg;
        /* a reboot to the loader with the USB off (the warning is in soc_boot). TRM: clock gates 0x07 usbphy, 0x6A hclk_usbc; soft
         * resets 0x00-0x02 OTG, PHY, global. GRF_UOC_CON1 bit 0 USB_CTRL_SEL (the controller takes its UTMI suspend / opmode signals
         * from the GRF, as a driver leaves them after suspending the PHY), GRF_UOC_CON2 bit 0 usbphy_commonon, GRF_USBPHY_CON6 bit 2
         * turn_off_diff_receiver (reset 1) [TRM ch4] */
        bool sysreset = !power_on && strstr(e->reset_why, "SYSRESETREQ");
        s->usb_off_at_reset = 0;
        if (sysreset && (gated(r, 0x07) || gated(r, 0x6A) || held(r, 0x00) || held(r, 0x01) || held(r, 0x02)))
            s->usb_off_at_reset |= 1;
        if (!power_on && !(g[0xB8 / 4] & 8)) s->usb_off_at_reset |= 4;
        if (!power_on && ((g[0xB4 / 4] & 1) || (g[0xB8 / 4] & 1) || !(g[0x98 / 4] & 4)))
            s->usb_off_at_reset |= 2;
    }
    if (!(keep & KEEP_CRU)) cru_reset(s);
    if (!(keep & KEEP_GRF)) grf_reset(s);
    loader_handoff(s, keep & KEEP_BLOCKS);
    bus_clocks(s);
    soft_reset_holds(s);
    soc_highram_access(s);
    pmu_reset(s, power_on);
    if (!(keep & KEEP_TIMER)) timer_reset(s);
    if (!(keep & KEEP_WDT)) wdt_reset(s);
    for (int i = 0; i < 3; i++) if (!(keep & KEEP_GPIO)) gpio_reset(&s->gpio[i]);
    if (keep)
        emu_log(e, LOG_INFO, "this reset leaves as they were:%s%s%s%s%s%s (--warm-reset)", keep & KEEP_CRU ? " CRU" : "", keep & KEEP_GRF ? " GRF" : "",
                keep & KEEP_GPIO ? " GPIO" : "", keep & KEEP_TIMER ? " timers" : "", keep & KEEP_WDT ? " watchdog" : "",
                keep & KEEP_BLOCKS ? " blocks coreB" : "");
    if (!(keep & KEEP_BLOCKS)) for (unsigned n = 0; n < 6; n++) uart_reset(s, n);
    else if (!s->run_loader) uart_reset(s, 1);
    if (!s->run_loader) uart_loader(s, TM_USE(e, LOADER_UART));
    if (!(keep & KEEP_BLOCKS)) {
    saradc_reset(s);
    pwm_reset(s);
    vop_reset(s);
    mailbox_reset(s);
    usbotg_reset(s);
    i2s_reset(s);
    i2s0_reset(s);
    sfc_reset(s);
    acodec_reset(s);
    for (unsigned n = 0; n < 3; n++) i2c_reset(s, n);
    mshc_reset(s, 0);
    mshc_reset(s, 1);
    dmac_reset(s, 0);
    dmac_reset(s, 1);
    accel_reset(s);
    for (unsigned i = 0; i < s->nstubs; i++) memset(s->stubs[i].reg, 0, sizeof s->stubs[i].reg);
    cpu_hold(&e->core[1]);
    }
    board_reset(s->board);
    if (power_on) board_supply_lost(s->board);
    soc_clocks_changed(s);
}

void soc_reset(soc_t *s, bool power_on)
{
    reset_devices(s, power_on);
    soc_boot(s);
}

void soc_power_off(soc_t *s)
{
    reset_devices(s, true);
    for (int i = 0; i < 2; i++) cpu_hold(&s->emu->core[i]);
    board_stay_off(s->board);
}

/* The loader's choice of a firmware slot, from the public AP30 documentation (firmware/boot_loader.md: "Boot markers in
 * PMU_SYS_REG3", "Choosing FW1 or FW2, and the sticky fallback", "What the loader checks and loads"). Its own time, about
 * 1.5 s there, is not modelled. That a watchdog reset keeps the marker as SYSRESETREQ does is an assumption. */
static void set_marker(soc_t *s, uint32_t v) { s->pmu.reg[0x4C / 4] = (s->pmu.reg[0x4C / 4] & 0xFFFF0000u) | v; }

/* an image on the internal flash, up to the end of its header copy (malloc); NULL: no header, a copy that differs, or either unreadable */
static uint8_t *slot_read(const sdcard_t *c, uint64_t lba, size_t *size)
{
    disk_t *d = c->disk;
    uint8_t h[SECTOR];
    if (lba >= disk_sectors(d) || sdcard_unreadable(c, lba, 1)) return 0;
    disk_read(d, lba, h, 1);
    if (memcmp(h + 0x1F8, "RKnanoFW", 8)) return 0;
    uint32_t hs = (uint32_t)h[0x1F4] | (uint32_t)h[0x1F5] << 8 | (uint32_t)h[0x1F6] << 16 | (uint32_t)h[0x1F7] << 24;
    uint64_t n = ((uint64_t)hs + 2 * SECTOR - 1) / SECTOR;
    if (n > disk_sectors(d) - lba || sdcard_unreadable(c, lba + hs / SECTOR, hs % SECTOR ? 2 : 1)) return 0;
    uint8_t *p = malloc(n * SECTOR);
    if (!p) return 0;
    for (uint64_t k = 0; k < n; k += 2048) disk_read(d, lba + k, p + k * SECTOR, (unsigned)(n - k < 2048 ? n - k : 2048));
    if (memcmp(p, p + hs, SECTOR)) { free(p); return 0; }
    *size = (size_t)hs + SECTOR;
    return p;
}

/* Where FW2 is, 0 = not found. Behind a valid FW1: 16 places 1 MiB apart, from the first one its header.size leaves free
 * (the updater's rounding, update_process.md; the page gives the consequence, no FW2 with header.size < 0xDFC000).
 * Without one: at half the system zone's size, from the IDB [that nothing else is tried then: assumption]. */
static uint64_t fw2_find(const sdcard_t *c, const uint8_t *fw1)
{
    disk_t *d = c->disk;
    uint8_t b[SECTOR];
    unsigned mib, tries = 1;
    if (fw1) {
        uint32_t hs = (uint32_t)fw1[0x1F4] | (uint32_t)fw1[0x1F5] << 8 | (uint32_t)fw1[0x1F6] << 16 | (uint32_t)fw1[0x1F7] << 24;
        mib = (unsigned)(((uint64_t)hs + 0x104000) >> 20);
        tries = 16;
    } else {
        disk_read(d, 0x41, b, 1);
        mib = (unsigned)(b[2] | b[3] << 8) / 2;
    }
    for (; tries--; mib++) {
        uint64_t lba = AP30_FW1_LBA + (uint64_t)mib * 2048;
        if (!mib || lba >= disk_sectors(d) || sdcard_unreadable(c, lba, 1)) continue;
        disk_read(d, lba, b, 1);
        if (!memcmp(b + 0x1F8, "RKnanoFW", 8)) return lba;
    }
    return 0;
}

/* one "try": false = the image fails a check, or what the loader reads of it (at lba of c, NULL: from a file) is unreadable */
static bool try_image(soc_t *s, const uint8_t *image, size_t size, const sdcard_t *c, uint64_t lba, unsigned slot,
                      uint32_t marker)
{
    emu_t *e = s->emu;
    rkfw_t f;
    char err[160];
    set_marker(s, marker);
    if (!image) { emu_log(e, LOG_WARN, "loader: no valid image in FW%u (header or its copy)", slot); return false; }
    if (rkfw_parse(&f, image, size, err, sizeof err)) { emu_log(e, LOG_ERR, "loader: %s", err); return false; }
    if (c && sdcard_unreadable(c, lba + f.stage3_off / SECTOR, 1)) { emu_log(e, LOG_ERR, "loader: FW%u: read error", slot); return false; }
    core_t *a = &e->core[0];
    unsigned nload = f.nsections < 3 ? f.nsections : 3;     /* the loader copies sections 0..2 */
    for (unsigned i = 0; i < nload; i++) {
        rkfw_section_t sec;
        rkfw_section(&f, i, &sec);
        const uint8_t *code = rkfw_va(&f, sec.code_va, sec.code_sz), *data = rkfw_va(&f, sec.data_va, sec.data_sz);
        if ((sec.code_sz && !code) || (sec.data_sz && !data)) {
            emu_log(e, LOG_ERR, "loader: section %u lies outside the code stage", i);
            return false;
        }
        for (int half = 0; c && half < 2; half++) {
            const uint8_t *p = half ? data : code;
            uint32_t len = half ? sec.data_sz : sec.code_sz;
            uint64_t off = len ? (uint64_t)(p - image) : 0;
            if (len && sdcard_unreadable(c, lba + off / SECTOR, (off % SECTOR + len + SECTOR - 1) / SECTOR)) {
                emu_log(e, LOG_ERR, "loader: FW%u: read error in section %u", slot, i);
                return false;
            }
        }
        for (uint32_t k = 0; k < sec.code_sz; k += 4) {
            uint32_t w = 0;
            memcpy(&w, code + k, sec.code_sz - k < 4 ? sec.code_sz - k : 4);
            cpu_write32(a, sec.code_pa + k, w);
        }
        for (uint32_t k = 0; k < sec.data_sz; k += 4) {
            uint32_t w = 0;
            memcpy(&w, data + k, sec.data_sz - k < 4 ? sec.data_sz - k : 4);
            cpu_write32(a, sec.data_pa + k, w);
        }
        for (uint32_t k = 0; k < sec.bss_sz; k += 4)
            cpu_write32(a, sec.bss_pa + k, 0);
    }
    rkfw_section_t s0;
    rkfw_section(&f, 0, &s0);
    emu_log(e, LOG_INFO, "loader: %s %s %u.%u.%u (%04u-%02u-%02u), %u sections, vector table 0x%08x, booting FW%u",
            f.vendor, f.model, f.major, f.minor, f.rev, f.year, f.month, f.day, f.nsections, s0.data_pa, slot);
    s->boot_slot = slot;
    cpu_reset(a, s0.data_pa);
    return true;
}

static bool boot_from_flash(soc_t *s, uint32_t mark)
{
    const sdcard_t *c = s->card[1];
    size_t n1 = 0, n2 = 0;
    uint8_t *fw1 = slot_read(c, AP30_FW1_LBA, &n1), *fw2 = 0;
    bool force = s->fw2_first, ok = false, again = force || mark == 0x18CF;
    s->fw2_first = false;
    uint64_t at = force ? AP30_FW2_LBA : fw2_find(c, fw1);
    if (at) fw2 = slot_read(c, at, &n2);
    if (again) {
        if (at) ok = try_image(s, fw2, n2, c, at, 2, 0x18CF);
        else emu_log(s->emu, LOG_WARN, "loader: FW2 asked for (PMU_SYS_REG3 0x18cf) but not found%s",
                     fw1 ? ": the search starts behind FW1 and ends after 16 MiB, so FW1's header.size must be 0xdfc000 or more" : "");
        if (!ok) ok = try_image(s, fw1, n1, c, AP30_FW1_LBA, 1, 0x18EF);
        if (ok && s->boot_slot == 1)
            emu_log(s->emu, LOG_WARN, "loader: PMU_SYS_REG3 is left at 0x18ef: the next soft reset ends in loader USB mode");
    } else {
        ok = try_image(s, fw1, n1, c, AP30_FW1_LBA, 1, 0x18DF);
        if (!ok && at) ok = try_image(s, fw2, n2, c, at, 2, 0x18CF);
    }
    free(fw1);
    free(fw2);
    return ok;
}

bool soc_boot(soc_t *s)
{
    emu_t *e = s->emu;
    if (!s->image) { emu_log(e, LOG_ERR, "no image to boot"); e->stop = true; return false; }
    /* loader marker in PMU_SYS_REG3 (low half): 0x18AF = stay in loader USB mode: the loader serves USB while VBUS
     * is present and powers down when the cable is pulled; the panel keeps its last picture unless the backlight
     * was switched off first [measured: MUNIX M13a]. 0x18EF = one more start in that mode. */
    uint32_t mark = s->pmu.reg[0x4C / 4] & 0xFFFF;
    if (mark == 0x18AF && (s->usb_off_at_reset & 4))
        emu_hwwarn(e, "loader-usb-role", "reboot to the loader with GRF_UOC_CON2 bit 3 (utmi_idpullup) at 0: every reset but a "
                   "power cut keeps it and the loader doesn't set it, so its USB runs as a host and no computer sees it");
    if (mark == 0x18AF && (s->usb_off_at_reset & 3))
        emu_hwwarn(e, "loader-usb-off", "reboot to the loader with the USB off:%s%s its USB stays dead [inferred]",
                   (s->usb_off_at_reset & 1) ? " clocks gated or blocks held in reset (a SYSRESETREQ keeps the CRU);" : "",
                   (s->usb_off_at_reset & 2) ? " the PHY suspended from the GRF (UOC_CON1 bit 0 or UOC_CON2 bit 0 set, or "
                   "USBPHY_CON6 bit 2 clear), which every reset but a power cut keeps;" : "");
    if (s->run_loader && mark != 0x18BF) {
        if (s->fw2_first) { s->pmu.reg[0x4C / 4] = 0x18CF; s->fw2_first = false; }
        if (idb_start(s)) return e->core[0].state == CORE_RUN;
        emu_log(e, LOG_ERR, "boot ROM: no good copy of the loader on the internal flash: a player goes into MaskROM USB mode here");
        e->stop = true;
        e->exit_code = 2;
        return false;
    }
    if (mark == 0x18AF || mark == 0x18EF || mark == 0x18BF) {
        emu_log(e, LOG_INFO, "loader: reboot-to-%s requested (PMU_SYS_REG3 0x%04x): stopping (USB modes not emulated)",
                mark == 0x18BF ? "MaskROM" : "loader", mark);
        e->stop = true;
        return false;
    }
    bool ok = s->boot_flash ? boot_from_flash(s, mark)
                            : try_image(s, s->image, s->image_size, 0, 0, s->boot_slot == 2 ? 2 : 1, s->boot_slot == 2 ? 0x18CF : 0x18DF);
    if (!ok) {
        emu_log(e, LOG_ERR, "loader: nothing to start: a player hangs here with a dark screen, loader USB mode (Right held, "
                "USB power) still works");
        e->stop = true;
        e->exit_code = 2;
        return false;
    }
    return e->core[0].state == CORE_RUN;
}

/* ---- save states: the devices held in soc_t (the others serialize themselves) ------------------------------- */
void soc_state(st_t *st, soc_t *s)
{
    ST_STRUCT(st, "cru", &s->cru, { 0, 0 });
    ST_STRUCT(st, "grf", &s->grf, { 0, 0 });
    ST_STRUCT(st, "pmu", &s->pmu, ST_KEEP(pmu_t, pd_event.fn), ST_KEEP(pmu_t, pd_event.arg));
    for (int k = 0; k < 2; k++)
        ST_STRUCT(st, "timer", &s->timer[k], ST_KEEP(timer_ch_t, ev.fn), ST_KEEP(timer_ch_t, ev.arg),
                  ST_KEEP(timer_ch_t, soc));
    ST_STRUCT(st, "wdt", &s->wdt, ST_KEEP(wdt_t, ev.fn), ST_KEEP(wdt_t, ev.arg), ST_KEEP(wdt_t, soc));
    for (int k = 0; k < 3; k++) ST_STRUCT(st, "gpio", &s->gpio[k], ST_KEEP(gpio_t, soc));
    for (int k = 0; k < 6; k++)
        ST_STRUCT(st, "uart", &s->uart[k], ST_KEEP(uart_t, soc), ST_KEEP(uart_t, tx_ev.fn), ST_KEEP(uart_t, tx_ev.arg),
                  ST_KEEP(uart_t, rx_ev.fn), ST_KEEP(uart_t, rx_ev.arg));
    ST_STRUCT(st, "saradc", &s->saradc, ST_KEEP(saradc_t, ev.fn), ST_KEEP(saradc_t, ev.arg), ST_KEEP(saradc_t, soc));
    ST_STRUCT(st, "acodec", &s->acodec, { 0, 0 });
    for (int k = 0; k < 2; k++) ST_STRUCT(st, "pwm", &s->pwm[k], ST_KEEP(pwm_t, soc));
    unsigned ns = s->nstubs;
    st_bytes(st, "stubs", &ns, sizeof ns);
    if (ns != s->nstubs) { st_fail(st, "a different set of devices"); return; }
    for (unsigned k = 0; k < ns; k++) ST_STRUCT(st, "stub", &s->stubs[k], ST_KEEP(stub_t, name), ST_KEEP(stub_t, soc));
    st_bytes(st, "card present", s->card_present, sizeof s->card_present);
    st_bytes(st, "coreb noted", &s->noted_coreb_cycle, sizeof s->noted_coreb_cycle);
    st_bytes(st, "boot slot", &s->boot_slot, sizeof s->boot_slot);
    st_bytes(st, "loader", &s->run_loader, sizeof s->run_loader);
    if (st->load) { soft_reset_holds(s); bus_clocks(s); }
    if (st->load) soc_cross_costs(s);            /* the regions' costs follow the restored clocks and wait states */
}
