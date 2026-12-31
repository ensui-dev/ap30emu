/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * DMAC1 (0x60000000, 6 channels, IRQ 6) and DMAC2 (0x01070000, 2 channels,
 * IRQ 40): DesignWare AHB DMAC layout (RKNanoD TRM V1.0 ch8.3; AP30 platform.md
 * § DMA controllers, display_input.md § DMAC1).
 *  - channel block stride 0x58: SAR +0, DAR +8, LLP +0x10, CTL +0x18/+0x1C,
 *    CFG +0x40/+0x44; interrupt groups from +0x2C0 (raw, status, mask with write
 *    enables in 15:8, clear); DmaCfgReg +0x398 bit 0; ChEnReg +0x3A0 (7:0 enable,
 *    15:8 write enables);
 *  - CTL: INT_EN 0, DST_TR_WIDTH 3:1, SRC_TR_WIDTH 6:4, DINC 8:7, SINC 10:9,
 *    TT_FC 22:20, LLP_DST_EN 27, LLP_SRC_EN 28; CTL_HI: BLOCK_TS 11:0, DONE 12;
 *  - CFG: CH_SUSP 8, FIFO_EMPTY 9; CFG_HI: DEST_PER 14:11, SRC_PER 10:7;
 *  - with LLP_SRC_EN or LLP_DST_EN set at enable the channel first loads the item
 *    at LLP (SAR, DAR, LLP, CTL_LO, CTL_HI); a block whose LLP is 0 ends the
 *    transfer (the stock driver relies on that with the enables still set).
 * Timing: an item costs 2 hclk cycles on the bus while its read and the write of the item before overlap, 3 when they
 * cannot: both on one AHB master (CTL_LO SMS 26:25 = DMS 24:23) or both in one RAM [measured: MUNIX M3b R2, 1024 words
 * at 48 MHz with the polling: SYSRAM0 <-> PMU-SRAM 47-49 us with two masters, 63-67 us with one; within SYSRAM0 66-73 us
 * with either]; plus each access's crossing of the bridge to the other clock
 * domain as the cores pay it (soc_cross_costs: DMAC1 sits with core A, so HIGHRAM costs it what it costs core A)
 * [measured: MUNIX M3b R1, 1024 words SYSRAM0 <-> HIGHRAM1 at 48 / 48 MHz, 225 / 226 us with the polling, about
 * 10.5 hclk per word; emulated 2 + 8 = 10]; the transfer ends, with its interrupt, when the last item has been
 * moved. Transfer types 0-3 (DMAC flow control) are modelled.
 * Hardware handshaking (CFG_LO HS_SEL_SRC 11 / HS_SEL_DST 10 = 0, interface number in CFG_HI SRC_PER / DEST_PER):
 * a peripheral connected with dmac_hs_connect is asked before each transaction; a burst request moves
 * SRC_MSIZE / DEST_MSIZE items (CTL_LO 16:14 / 13:11: 1, 4, 8, ... 256), or what is left of the block, a single
 * request one item; without a request the channel waits for dmac_hs_request. On interfaces nobody connected a
 * peripheral that is not ready (FIFO full on a write, empty on a read) makes the channel wait (bus_wait).
 * Arbitration: a controller has one master bus, so its channels take turns, a transaction at a time (a burst for a
 * handshaking peripheral; for memory, SRC_MSIZE items when another channel is active, else up to 64); the highest
 * CFG_LO.CH_PRIOR wins (7:5, 7 highest; reset value = the channel number) [TRM ch8], equal priorities go to the
 * lower channel number [inferred: MUNIX M3b R1, every channel at priority 0: a 4 KiB memory copy on ch2 cost one
 * I2S underrun on ch5 per run].
 */
#include <string.h>
#include "../cpu/debug.h"
#include "soc.h"
#include "../state.h"

#define MAXCH 6

typedef struct dmach {
    uint32_t sar, dar, llp, ctl_lo, ctl_hi, cfg_lo, cfg_hi;
    uint32_t cur_src, cur_dst, left;             /* current block */
    bool active;
    bool waiting;                                /* parked until its handshake interface requests */
    bool ending;                                 /* the last items are on their way: done at the event */
    uint8_t stuck;                               /* a fault from a script: DMAC_NO_SUSPEND, DMAC_NO_DISABLE, DMAC_STALL */
    bool off_asked;                              /* disabled meanwhile: stops when the fault is over */
    emu_time_t stuck_until;                      /* UINT64_MAX: until the controller is reset */
    bool contend;                                /* the transaction shares a RAM with core B's code */
    uint64_t insns;                              /* core B's instruction count at that transaction's start */
    unsigned line;
    event_t ev;
    struct dmac *d;
    unsigned n;
} dmach_t;

typedef struct dmac {
    soc_t *soc;
    const char *name;
    uint32_t base;
    unsigned nch, irq;
    dmach_t ch[MAXCH];
    uint32_t raw[5], mask[5];                    /* tfr, block, srctran, dsttran, err */
    uint32_t cfg, chen;
    emu_time_t bus_free;                         /* the master bus is busy with a transaction until then */
    unsigned xc;                                 /* bridge-crossing cycles of the current item's accesses */
    core_t master;                               /* bus-master context for device accesses */
} dmac_t;

static dmac_t g_dmac[2];
static struct { dma_req_fn fn; void *ctx; } g_hs[2][16];

void dmac_hs_connect(unsigned which, unsigned line, dma_req_fn fn, void *ctx)
{
    g_hs[which][line & 15].fn = fn;
    g_hs[which][line & 15].ctx = ctx;
}

void dmac_hs_request(soc_t *s, unsigned which, unsigned line, emu_time_t now)
{
    dmac_t *d = &g_dmac[which];
    for (unsigned n = 0; n < d->nch; n++) {
        dmach_t *c = &d->ch[n];
        if (c->active && c->waiting && c->line == line) {
            c->waiting = false;
            event_schedule(s->emu, &c->ev, now);
        }
    }
}

enum { I_TFR, I_BLOCK, I_SRC, I_DST, I_ERR };

static void update_irq(dmac_t *d)
{
    uint32_t any = 0;
    for (int i = 0; i < 5; i++) any |= d->raw[i] & d->mask[i];
    irq_set(d->soc->emu, d->irq, any != 0);
}

/* ---- bus access as a master ---------------------------------------------------------- */
static void master_at(dmac_t *d, emu_time_t t)
{
    core_t *m = &d->master;
    m->time_base = t;
    m->cycles_base = m->cycles;
    uint64_t hz = d->soc->cru.sys_hz ? d->soc->cru.sys_hz : 24000000u;
    if (hz != m->hz) cpu_set_hz(m, hz);
    m->time_base = t;
    m->cycles_base = m->cycles;
}

static bool dma_access(dmac_t *d, uint32_t addr, int size, uint32_t *v, bool write)
{
    core_t *m = &d->master;
    region_t *r = bus_lookup(d->master.map, addr);
    if (!r || addr + (uint32_t)size - 1 - r->base >= r->size) return false;
    if (r->kind == REG_RAM || r->kind == REG_ROM) {
        if (!ram_reachable(r->ram, r->ram_off + (addr - r->base))) pmu_sync(d->soc, core_now(m));
        if (!ram_reachable(r->ram, r->ram_off + (addr - r->base))) {
            emu_hwwarn(d->soc->emu, "dma-unreachable-ram", "%s: access to 0x%08x while its power domain is off or "
                       "its clocks are gated", d->name, addr);
            return false;
        }
        uint8_t *p = r->ram->data + r->ram_off + (addr - r->base);
        d->xc += write ? r->xstore : r->xload;
        if (d->soc->emu->nwp) dbg_access(d->soc->emu, 0, r->ram, r->ram_off + (addr - r->base), addr, size, write);
        if (write) {
            if (r->kind == REG_ROM) return false;
            const core_t *k = &d->soc->emu->core[0];
            uint32_t so = r->ram_off + (addr - r->base);
            for (int i = cpu_watch_hit(k, r->ram, so, size, 0); i >= 0; i = cpu_watch_hit(k, r->ram, so, size, i + 1))
                emu_log(d->soc->emu, LOG_INFO, "%s: watch 0x%08x: DMA write of 0x%08x at 0x%08x", d->name,
                        k->watch[i], *v, addr);
            memcpy(p, v, (size_t)size);
            ram_written(r->ram, r->ram_off + (addr - r->base), (uint32_t)size);
        }
        else { *v = 0; memcpy(v, p, (size_t)size); }
        return true;
    }
    if (r->kind == REG_DEV) {
        d->xc += write ? r->xstore : r->xload;
        m->bus_err = false;
        m->insn_pc = 0;
        bool lost = r->dev->clock_off && emu_clock_off(d->soc->emu, r->dev, addr - r->dev->base, *v, write, 0);
        if (write && r->dev->in_reset) emu_reset_store(d->soc->emu, &r->dev->lost_noted, r->dev->name, addr - r->dev->base, *v, 0);
        else if (write) { if (r->dev->write && !lost) r->dev->write(r->dev->ctx, m, addr - r->dev->base, *v, size); }
        else *v = r->dev->read ? r->dev->read(r->dev->ctx, m, addr - r->dev->base, size) : 0;
        return !m->bus_err;
    }
    return false;
}

/* two addresses in one RAM, which serves one access at a time */
static bool same_ram(dmac_t *d, uint32_t a, uint32_t b)
{
    const region_t *x = bus_lookup(d->master.map, a), *y = bus_lookup(d->master.map, b);
    return x && y && x->kind == REG_RAM && y->kind == REG_RAM && x->ram == y->ram;
}

/* Core B's code in one of a memory copy's RAMs: each of its instructions holds the copy up by 0.6 of its cycles, paid
 * after the transaction. Measured: MUNIX M3b R2, 4 KiB SYSRAM0 <-> HIGHRAM0 while core B loops there at 48 MHz, 6
 * instructions in 10.5 cycles: 66-82 us more, 3.6 cycles a word. Not modelled: its data accesses (HIGHRAM1 there,
 * 2 in 10.5 cycles: 18-29 us more). Core A's own code is in the fitted item costs. */
static const core_t *codes_ram(dmac_t *d, const dmach_t *c)
{
    const core_t *b = &d->soc->emu->core[1];
    if (b->state != CORE_RUN || !b->fetch_ram) return 0;
    const region_t *x = bus_lookup(d->master.map, c->cur_src), *y = bus_lookup(d->master.map, c->cur_dst);
    return (x && x->kind == REG_RAM && x->ram == b->fetch_ram) || (y && y->kind == REG_RAM && y->ram == b->fetch_ram) ? b : 0;
}

/* ---- transfers ---------------------------------------------------------------------------- */
static unsigned width(uint32_t ctl, int shift) { return 1u << ((ctl >> shift) & 7); }

static int incr(uint32_t ctl, int shift, unsigned w)
{
    unsigned m = (ctl >> shift) & 3;
    return m == 0 ? (int)w : m == 1 ? -(int)w : 0;
}

static bool load_lli(dmach_t *c, uint32_t addr)
{
    uint32_t w[5];
    for (int i = 0; i < 5; i++)
        if (!dma_access(c->d, (addr & ~3u) + 4u * (unsigned)i, 4, &w[i], false)) return false;
    c->sar = w[0]; c->dar = w[1]; c->llp = w[2]; c->ctl_lo = w[3]; c->ctl_hi = w[4];
    return true;
}

static void start_block(dmach_t *c)
{
    c->cur_src = c->sar;
    c->cur_dst = c->dar;
    c->left = c->ctl_hi & 0xFFF;
}

static void finish(dmach_t *c, bool error)
{
    dmac_t *d = c->d;
    c->active = false;
    d->chen &= ~(1u << c->n);
    c->off_asked = false;
    if (error) d->raw[I_ERR] |= 1u << c->n;
    else if (c->ctl_lo & 1) d->raw[I_TFR] |= 1u << c->n;
    update_irq(d);
}

static void stop(dmach_t *c)
{
    c->active = c->off_asked = false;
    c->d->chen &= ~(1u << c->n);
    event_cancel(c->d->soc->emu, &c->ev);
}

/* is this fault on now? Its end also carries out a disable asked for meanwhile */
static bool stuck(dmach_t *c, unsigned what, emu_time_t now)
{
    if (!c->stuck) return false;
    if (now < c->stuck_until) return c->stuck & what;
    c->stuck = 0;
    emu_log(c->d->soc->emu, LOG_INFO, "%s ch%u: works as usual again", c->d->name, c->n);
    if (c->off_asked) stop(c);
    return false;
}

bool dmac_stick(soc_t *s, unsigned which, unsigned ch, unsigned what, emu_time_t dur)
{
    dmac_t *d = &g_dmac[which];
    if (ch >= d->nch) return false;
    d->ch[ch].stuck = (uint8_t)what;
    d->ch[ch].stuck_until = dur ? emu_now(s->emu) + dur : UINT64_MAX;
    return true;
}

static bool outranks(const dmach_t *a, const dmach_t *b)
{
    unsigned pa = (a->cfg_lo >> 5) & 7, pb = (b->cfg_lo >> 5) & 7;
    return pa != pb ? pa > pb : a->n < b->n;
}

static void step(emu_t *e, void *arg)
{
    dmach_t *c = arg;
    dmac_t *d = c->d;
    emu_time_t t = c->ev.when;
    (void)e;
    bool runs_on = stuck(c, DMAC_NO_SUSPEND, t), stalled = stuck(c, DMAC_STALL, t);
    if (!c->active) return;
    if (c->contend) {
        const core_t *b = &d->soc->emu->core[1];
        emu_time_t held = (emu_time_t)((b->insn_count - c->insns) * 3u * PS_PER_S / (5u * (b->hz ? b->hz : 24000000u)));
        c->contend = false;
        if (held) {
            if (d->bus_free < t + held) d->bus_free = t + held;
            event_schedule(e, &c->ev, t + held);
            return;
        }
    }
    if (c->ending) { c->ending = false; finish(c, false); return; }
    if (stalled || ((c->cfg_lo & (1u << 8)) && !runs_on) || soc_gated(d->soc, d == &g_dmac[0] ? 0x7D : 0x4B)) {   /* suspended or no clock: later */
        event_schedule(d->soc->emu, &c->ev, t + 10 * PS_PER_US);
        return;
    }
    if (t < d->bus_free) { event_schedule(e, &c->ev, d->bus_free); return; }
    bool shared = false;
    for (unsigned i = 0; i < d->nch; i++) {
        dmach_t *x = &d->ch[i];
        if (x == c || !x->active) continue;
        shared = true;
        if (!x->waiting && event_queued(&x->ev) && x->ev.when <= t && outranks(x, c)) {
            event_schedule(e, &c->ev, t + 1);     /* after x's transaction: then t < bus_free */
            return;
        }
    }
    uint64_t hz = d->soc->cru.sys_hz ? d->soc->cru.sys_hz : 24000000u;
    emu_time_t item_ps = (emu_time_t)(2 * PS_PER_S / hz);
    unsigned sw = width(c->ctl_lo, 4), dw = width(c->ctl_lo, 1);
    if (sw != dw) {
        emu_hwwarn(d->soc->emu, "dma-width-mismatch", "%s ch%u: source width %u != destination width %u (not modelled)",
                   d->name, c->n, sw, dw);
        finish(c, true);
        return;
    }
    int si = incr(c->ctl_lo, 9, sw), di = incr(c->ctl_lo, 7, dw);
    unsigned tt = (c->ctl_lo >> 20) & 7, budget = 64, line = 16, mshift = 0;
    if ((tt == 2 || tt == 3) && !(c->cfg_lo & (1u << 11))) { line = (c->cfg_hi >> 7) & 15; mshift = 14; }
    else if (tt == 1 && !(c->cfg_lo & (1u << 10))) { line = (c->cfg_hi >> 11) & 15; mshift = 11; }
    int r = DMA_REQ_PACED;
    if (line < 16 && g_hs[d - g_dmac][line].fn) r = g_hs[d - g_dmac][line].fn(g_hs[d - g_dmac][line].ctx);
    if (r == DMA_REQ_NONE) {
        c->waiting = true;
        c->line = line;
        return;
    }
    if (r != DMA_REQ_PACED) {
        unsigned ms = (c->ctl_lo >> mshift) & 7;
        budget = r == DMA_REQ_SINGLE ? 1 : ms ? 2u << ms : 1;
    } else if (shared) {
        unsigned ms = (c->ctl_lo >> 14) & 7;
        budget = ms ? 2u << ms : 1;
    }
    unsigned alone = ((c->ctl_lo >> 25) & 3) == ((c->ctl_lo >> 23) & 3) || same_ram(d, c->cur_src, c->cur_dst);
    const core_t *b = tt == 0 && line == 16 ? codes_ram(d, c) : 0;
    c->contend = b != 0;
    c->insns = b ? b->insn_count : 0;
    emu_time_t tb = t;                           /* the bus's share: the items, not a peripheral's stall (the VOP's FIFO
                                                  * full: on the device its handshake stops requesting meanwhile) */
    for (unsigned k = 0; k < budget && c->left; k++) {
        uint32_t v;
        master_at(d, t);
        d->xc = 0;
        bool ok = dma_access(d, c->cur_src, (int)sw, &v, false);
        if (ok && !d->master.bus_wait)           /* a source that is not ready (empty FIFO) is not written on */
            ok = dma_access(d, c->cur_dst, (int)dw, &v, true);
        if (!ok) {
            emu_log(d->soc->emu, LOG_WARN, "%s ch%u: bus error at 0x%08x -> 0x%08x", d->name, c->n, c->cur_src,
                    c->cur_dst);
            finish(c, true);
            return;
        }
        if (d->master.bus_wait) {                     /* peripheral not requesting: retry this item later */
            d->master.bus_wait = false;
            d->bus_free = tb;
            event_schedule(d->soc->emu, &c->ev, t + 20 * PS_PER_US);
            return;
        }
        emu_time_t after = core_now(&d->master);      /* includes a VOP FIFO-full wait */
        emu_time_t ips = item_ps + (emu_time_t)((uint64_t)(d->xc + alone) * PS_PER_S / hz);
        t = (after > t ? after : t) + ips;
        tb += ips;
        c->cur_src += (uint32_t)si;
        c->cur_dst += (uint32_t)di;
        c->left--;
    }
    d->bus_free = tb;
    if (c->left) {
        event_schedule(d->soc->emu, &c->ev, t);
        return;
    }
    d->raw[I_BLOCK] |= (c->ctl_lo & 1) ? 1u << c->n : 0;
    bool chained = (c->ctl_lo & ((1u << 27) | (1u << 28))) && (c->llp & ~3u);
    if (chained) {
        if (!load_lli(c, c->llp)) { finish(c, true); return; }
        start_block(c);
        update_irq(d);
        event_schedule(d->soc->emu, &c->ev, t + 5 * item_ps);
        return;
    }
    c->ending = true;
    event_schedule(d->soc->emu, &c->ev, t);
}

static void enable(dmac_t *d, unsigned n, emu_time_t now)
{
    dmach_t *c = &d->ch[n];
    if (!(d->cfg & 1)) {
        emu_hwwarn(d->soc->emu, "dma-disabled", "%s: channel %u enabled while DmaCfgReg.DMA_EN = 0", d->name, n);
        return;
    }
    c->active = true;
    c->waiting = c->ending = c->contend = false;
    master_at(d, now);
    if ((c->ctl_lo & ((1u << 27) | (1u << 28))) && (c->llp & ~3u)) {
        if (!load_lli(c, c->llp)) { finish(c, true); return; }
    }
    start_block(c);
    emu_log(d->soc->emu, LOG_DEBUG, "%s ch%u: start 0x%08x -> 0x%08x, %u items of %u bytes, ctl 0x%08x cfg_hi 0x%08x llp 0x%08x",
            d->name, n, c->sar, c->dar, c->left, width(c->ctl_lo, 4), c->ctl_lo, c->cfg_hi, c->llp);
    unsigned tt = (c->ctl_lo >> 20) & 7;
    if (tt > 3)                                  /* 0-3: DMAC flow control (M2M, M2P, P2M, P2P) */
        emu_hwwarn(d->soc->emu, "dma-transfer-type", "%s ch%u: transfer type %u (peripheral flow control is not "
                   "modelled)", d->name, n, tt);
    event_schedule(d->soc->emu, &c->ev, now + 10 * PS_PER_S / (d->soc->cru.sys_hz ? d->soc->cru.sys_hz : 24000000u));
}

/* ---- registers --------------------------------------------------------------------------------- */
static uint32_t dmac_read(void *ctx, core_t *cpu, uint32_t off, int size)
{
    dmac_t *d = ctx;
    (void)size;
    off &= ~3u;
    for (unsigned n = 0; n < d->nch; n++) stuck(&d->ch[n], 0, core_now(cpu));
    if (off < 0x58u * d->nch) {
        dmach_t *c = &d->ch[off / 0x58];
        switch (off % 0x58) {
        case 0x00: return c->active ? c->cur_src : c->sar;
        case 0x08: return c->active ? c->cur_dst : c->dar;
        case 0x10: return c->llp;
        case 0x18: return c->ctl_lo;
        case 0x1C: return (c->ctl_hi & 0xFFF) | (c->active ? 0 : (1u << 12));
        case 0x40:                /* FIFO_EMPTY: the model has no channel FIFO; one that doesn't suspend has data on the way */
            return c->cfg_lo | (c->active && (c->cfg_lo & (1u << 8)) && stuck(c, DMAC_NO_SUSPEND, core_now(cpu)) ? 0 : 1u << 9);
        case 0x44: return c->cfg_hi;
        default: return 0;
        }
    }
    if (off >= 0x2C0 && off < 0x2E8) return d->raw[(off - 0x2C0) / 8];
    if (off >= 0x2E8 && off < 0x310) { unsigned i = (off - 0x2E8) / 8; return d->raw[i] & d->mask[i]; }
    if (off >= 0x310 && off < 0x338) return d->mask[(off - 0x310) / 8];
    if (off == 0x360) {
        uint32_t s = 0;
        for (int i = 0; i < 5; i++) if (d->raw[i] & d->mask[i]) s |= 1u << i;
        return s;
    }
    if (off == 0x398) return d->cfg;
    if (off == 0x3A0) return d->chen;
    if (off == 0x3F8) return 0x3230322Au;        /* component version: not checked by known software */
    return 0;
}

static void dmac_write(void *ctx, core_t *cpu, uint32_t off, uint32_t v, int size)
{
    dmac_t *d = ctx;
    (void)size;
    off &= ~3u;
    emu_time_t now = core_now(cpu);
    for (unsigned n = 0; n < d->nch; n++) stuck(&d->ch[n], 0, now);
    if (off < 0x58u * d->nch) {
        dmach_t *c = &d->ch[off / 0x58];
        if (c->active && (off % 0x58) != 0x40)
            emu_hwwarn(d->soc->emu, "dma-reg-while-active", "%s ch%u: register +0x%02x written while the channel "
                       "is enabled", d->name, c->n, off % 0x58);
        switch (off % 0x58) {
        case 0x00: c->sar = v; break;
        case 0x08: c->dar = v; break;
        case 0x10: c->llp = v; break;
        case 0x18: c->ctl_lo = v; break;
        case 0x1C: c->ctl_hi = v; break;
        case 0x40: c->cfg_lo = v & ~(1u << 9); break;
        case 0x44: c->cfg_hi = v; break;
        default: break;
        }
        return;
    }
    if (off >= 0x310 && off < 0x338) {           /* masks with write enables */
        uint32_t *m = &d->mask[(off - 0x310) / 8], we = (v >> 8) & 0xFF;
        *m = (*m & ~we) | (v & we);
        update_irq(d);
        return;
    }
    if (off >= 0x338 && off < 0x360) { d->raw[(off - 0x338) / 8] &= ~(v & 0xFF); update_irq(d); return; }
    if (off == 0x398) { d->cfg = v & 1; return; }
    if (off == 0x3A0) {
        uint32_t we = (v >> 8) & ((1u << d->nch) - 1);
        for (unsigned n = 0; n < d->nch; n++) {
            if (!(we & (1u << n))) continue;
            bool on = v & (1u << n);
            if (on && !(d->chen & (1u << n))) { d->chen |= 1u << n; enable(d, n, now); }
            else if (!on && (d->chen & (1u << n))) {
                if (d->ch[n].active && stuck(&d->ch[n], DMAC_NO_DISABLE, now)) {
                    if (!d->ch[n].off_asked) emu_log(d->soc->emu, LOG_INFO, "%s ch%u: disabled, but it is stuck and runs on", d->name, n);
                    d->ch[n].off_asked = true;
                } else stop(&d->ch[n]);
            }
        }
        return;
    }
}

void dmac_init(soc_t *s, device_t *dev, unsigned which)
{
    dmac_t *d = &g_dmac[which];
    memset(d, 0, sizeof *d);
    d->soc = s;
    d->name = which ? "dmac2" : "dmac1";
    d->base = which ? 0x01070000u : 0x60000000u;
    d->nch = which ? 2 : 6;
    d->irq = which ? 40 : 6;
    /* DMAC2 masters through core B's address map. The stock FLAC module hands it HIGHRAM addresses at 0x0100xxxx-
     * 0x0105xxxx (stream buffer 0x01038948; AP30 dualcore.md § DMA transfer), which both maps hold; core B's
     * HIGHRAM0 alias at 0 is accepted too [inferred: unknown whether DMAC2 decodes it] */
    cpu_init(&d->master, s->emu, 2 + which, d->name, s->emu->map[which]);
    d->master.state = CORE_RUN;
    for (unsigned n = 0; n < MAXCH; n++) {
        d->ch[n].d = d;
        d->ch[n].n = n;
        event_init(&d->ch[n].ev, step, &d->ch[n]);
    }
    dev->name = d->name; dev->base = d->base; dev->size = 0x10000; dev->ctx = d;
    dev->read = dmac_read; dev->write = dmac_write;
}

void dmac_reset(soc_t *s, unsigned which)
{
    dmac_t *d = &g_dmac[which];
    for (unsigned n = 0; n < MAXCH; n++) {
        event_cancel(s->emu, &d->ch[n].ev);
        dmach_t *c = &d->ch[n];
        c->sar = c->dar = c->llp = c->ctl_lo = c->cfg_hi = 0;
        c->ctl_hi = 0; c->active = c->off_asked = false;
        c->stuck = 0;
        c->cfg_lo = (3u << 10) | (n << 5);       /* 0xE00 | n << 5 with FIFO_EMPTY (read as 1): software handshaking,
                                                  * CH_PRIOR = the channel number [TRM ch8 CFGx] */
    }
    d->bus_free = 0;
    memset(d->raw, 0, sizeof d->raw);
    memset(d->mask, 0, sizeof d->mask);
    d->cfg = 0;
    d->chen = 0;
    irq_set(s->emu, d->irq, false);
}

void dmac_state(st_t *st)
{
    for (int k = 0; k < 2; k++) {
        dmac_t *d = &g_dmac[k];
        dmach_t live[MAXCH];
        memcpy(live, d->ch, sizeof live);
        ST_STRUCT(st, "dmac", d, ST_KEEP(dmac_t, soc), ST_KEEP(dmac_t, name), ST_KEEP(dmac_t, master));
        if (st->load && !st->err)
            for (int n = 0; n < MAXCH; n++) {    /* back-pointer and callback stay this process's */
                d->ch[n].d = live[n].d;
                d->ch[n].ev.fn = live[n].ev.fn;
                d->ch[n].ev.arg = live[n].ev.arg;
            }
        cpu_state(st, &d->master);               /* the bus master's clock and wait state */
    }
}
