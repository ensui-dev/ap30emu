/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * VOP / MCU-LCD controller (0x60070000): command / data path to the panel on an
 * 8-bit i8080 bus. Registers: RKNanoD TRM V1.0 ch15.4. Behaviour measured on an
 * AP30 (MUNIX M4 runs R1-R11, AP30 display_input.md § Window, § Bus timing):
 *  - every CMD / DATA store is one FIFO entry, sent as bus cycles:
 *      byte mode (CON bit 11, write-data bypass): DATA low byte, one cycle;
 *      two-phase split (CON 2:1 = 1): DATA high byte, then low byte;
 *      four-phase split (2:1 = 3): DATA upper half-word first (bytes 31..0),
 *        with the half-word swap bit (CON 4) the lower half-word first;
 *      a CMD store in a split mode sends its command byte, then one more command
 *        cycle per extra phase (0x00, a NOP that ends the previous command)
 *  - a byte takes csrw + rwpw + rwcs + 3 hclk cycles (0 counts as 1), plus 2 cycles
 *    per FIFO entry: fitted to the M4 frame times at four timings in two- and
 *    four-phase mode (2-phase 1/1/1: 14 cycles per pixel, 4-phase: 26 per two);
 *  - the STATUS busy bit never reads 1; in four-phase mode the line field moves
 *    while the FIFO drains;
 *  - a CON write while entries are still waiting in the FIFO corrupts the transfer
 *    (warned, the waiting bytes dropped; M4 R5: bursts still queued). The entry already
 *    on the bus (its first cycle started) and the one queued right behind it finish as
 *    stored: RAMWR, one data byte, then CON = two-phase sends both [measured: MUNIX T10
 *    Q18 at timing 15/63/31]; entries further back are dropped (M4 R5; how deep the
 *    output stage is beyond one entry is not measured); so does a register read straight after a command
 *    store when the software then stores again before the FIFO is empty (R3).
 *    Polling STATUS until the FIFO is empty is fine (the M4 driver's drain).
 * FIFO: 32 entries besides the one being sent. It reports "almost full", which makes a store wait, with 2 free (more
 * by the watermark register's bits 4:0; TRM 15.4: below 2 the real value is 2), so 30 wait at most [measured: MUNIX
 * M4 R4, after a four-phase burst at 2/8/2 STATUS's line field still moved on by 60 pixels, 30 words, in 44 us;
 * where in a word the first reading fell isn't known: 30 or 29]. The
 * depth itself is inferred from that 30 and the 5-bit watermarks.
 * DMA: request 14 is raised when no more entries wait than the "almost empty" watermark (bits 12:8, reset 0) says, and
 * the DMAC answers with a burst; about one burst is left to send when a transfer ends [measured: MUNIX M4D, nine frame
 * times at two clocks].
 */
#include <string.h>
#include "soc.h"
#include "../state.h"
#include "../board/board.h"

#define FIFO_DEPTH 32
#define FIFO_RING  (FIFO_DEPTH + 1)               /* and the entry being sent */
#define DMA_LINE   14                             /* DMAC1 handshake interface */
#define CON_BYPASS (1u << 11)
#define CON_BSWAP  (1u << 5)
#define CON_HWSWAP (1u << 4)

typedef struct vop {
    soc_t *soc;
    uint32_t con, timing, lcd_size, fifo_wm, int_en, int_raw, start;
    emu_time_t done[FIFO_RING];                 /* completion time of each queued entry (ring) */
    emu_time_t bus_start[FIFO_RING];             /* time its first bus cycle starts */
    unsigned head, count;
    emu_time_t busy_until;
    uint64_t bytes_sent;
    bool last_was_cmd;
    bool fast_noted;                             /* bus faster than verified on the device: noted once */
    bool suspect_read;                           /* read right after a command with the FIFO not empty */
    uint32_t suspect_pc;
    event_t req_ev;                              /* the FIFO drained to the watermark while a DMA channel waits */
} vop_t;

static vop_t g_vop;

static uint64_t hclk(vop_t *v) { return v->soc->cru.sys_hz ? v->soc->cru.sys_hz : 24000000u; }

static emu_time_t byte_ps(vop_t *v)
{
    uint32_t t = v->timing;
    uint32_t csrw = (t >> 12) & 15, rwpw = (t >> 5) & 63, rwcs = t & 31;
    uint64_t cyc = (csrw ? csrw : 1) + (rwpw ? rwpw : 1) + (rwcs ? rwcs : 1) + 3;
    return (emu_time_t)(cyc * PS_PER_S / hclk(v));
}

static emu_time_t entry_ps(vop_t *v) { return (emu_time_t)(2 * PS_PER_S / hclk(v)); }

/* entries still queued at time `now` */
static unsigned pending(vop_t *v, emu_time_t now)
{
    while (v->count && v->done[v->head] <= now) {
        v->head = (v->head + 1) % FIFO_RING;
        v->count--;
    }
    return v->count;
}

/* entries waiting behind the one being sent */
static unsigned waiting(vop_t *v, emu_time_t now)
{
    unsigned n = pending(v, now);
    return n && v->bus_start[v->head] <= now ? n - 1 : n;
}

static unsigned almost_empty(const vop_t *v) { return (v->fifo_wm >> 8) & 31; }
static unsigned store_limit(const vop_t *v)      /* a store waits while this many entries do */
{
    unsigned af = v->fifo_wm & 31;
    return FIFO_DEPTH - (af < 2 ? 2 : af);
}

static int dma_req(void *ctx)
{
    vop_t *v = ctx;
    emu_time_t now = emu_now(v->soc->emu);
    unsigned n = waiting(v, now), wm = almost_empty(v);
    if (n <= wm) return DMA_REQ_BURST;
    /* the wait ends when the entry that leaves `wm` behind it starts on the bus */
    event_schedule(v->soc->emu, &v->req_ev, v->bus_start[(v->head + v->count - 1 - wm) % FIFO_RING]);
    return DMA_REQ_NONE;
}

static void req_event(emu_t *e, void *ctx)
{
    vop_t *v = ctx;
    dmac_hs_request(v->soc, 0, DMA_LINE, e->now);
}

static void check_suspect(vop_t *v, emu_time_t now)
{
    if (v->suspect_read && pending(v, now))
        emu_hwwarn(v->soc->emu, "vop-read-after-cmd-while-busy",
                   "VOP: register read right after a command (pc 0x%08x) with the FIFO not empty, then a new store "
                   "before it drained: corrupts the transfer on the device", v->suspect_pc);
    v->suspect_read = false;
}

static void push(vop_t *v, core_t *c, bool rs, const uint8_t *b, unsigned n)
{
    emu_time_t now = core_now(c);
    check_suspect(v, now);
    if (waiting(v, now) >= store_limit(v)) {     /* almost full: the store waits until the next entry is on the bus */
        emu_time_t t = v->bus_start[(v->head + v->count - store_limit(v)) % FIFO_RING];
        uint64_t extra = (uint64_t)((unsigned __int128)(t - now) * c->hz / PS_PER_S) + 1;
        c->cycles += extra;
        now = core_now(c);
        pending(v, now);
    }
    emu_time_t start = (v->busy_until > now ? v->busy_until : now) + entry_ps(v);
    emu_time_t bp = byte_ps(v);
    if (bp < 29000 && !v->fast_noted) {          /* 1/1/1 at 200 MHz = 6 hclk = 30 ns worked on the device (M4D) */
        v->fast_noted = true;
        emu_log(v->soc->emu, LOG_WARN, "VOP: %.0f ns per bus byte is faster than the fastest verified on the device "
                "(30 ns); the emulator does not know the panel's limit", (double)bp / 1000.0);
    }
    board_t *bd = v->soc->board;
    for (unsigned i = 0; i < n; i++)
        board_lcd_bus(bd, rs, b[i], start + bp * (i + 1));
    v->busy_until = start + bp * n;
    v->bus_start[(v->head + v->count) % FIFO_RING] = start;
    v->done[(v->head + v->count) % FIFO_RING] = v->busy_until;
    v->count++;
    v->bytes_sent += n;
}

static unsigned phases(const vop_t *v)
{
    if (v->con & CON_BYPASS) return 1;
    static const unsigned ph[4] = { 1, 2, 3, 4 };
    return ph[(v->con >> 1) & 3];
}

static void data_store(vop_t *v, core_t *c, uint32_t val)
{
    uint8_t b[4];
    unsigned n = phases(v);
    switch (n) {
    case 1: b[0] = (uint8_t)val; break;
    case 2: b[0] = (uint8_t)(val >> 8); b[1] = (uint8_t)val; break;
    case 3: b[0] = (uint8_t)(val >> 16); b[1] = (uint8_t)(val >> 8); b[2] = (uint8_t)val; break;
    default:
        if (v->con & CON_HWSWAP) { b[0] = (uint8_t)(val >> 8); b[1] = (uint8_t)val; b[2] = (uint8_t)(val >> 24); b[3] = (uint8_t)(val >> 16); }
        else { b[0] = (uint8_t)(val >> 24); b[1] = (uint8_t)(val >> 16); b[2] = (uint8_t)(val >> 8); b[3] = (uint8_t)val; }
        break;
    }
    if ((v->con & CON_BSWAP) && n >= 2) {
        for (unsigned i = 0; i + 1 < n; i += 2) { uint8_t t = b[i]; b[i] = b[i + 1]; b[i + 1] = t; }
    }
    push(v, c, true, b, n);
    v->last_was_cmd = false;
}

static void cmd_store(vop_t *v, core_t *c, uint32_t val)
{
    uint8_t b[4] = { (uint8_t)val, 0, 0, 0 };
    unsigned n = phases(v);
    if (n > 1)
        emu_hwwarn(v->soc->emu, "vop-cmd-in-split-mode",
                   "VOP: command %02X written in a %u-phase mode: %u extra command cycle(s) (NOP) follow it",
                   val & 0xFF, n, n - 1);
    push(v, c, false, b, n);
    v->last_was_cmd = true;
}

static uint32_t vop_read(void *ctx, core_t *c, uint32_t off, int size)
{
    vop_t *v = ctx;
    (void)size;
    emu_time_t now = core_now(c);
    if (v->last_was_cmd && pending(v, now) && !v->suspect_read) {
        v->suspect_read = true;
        v->suspect_pc = c->insn_pc;
    }
    switch (off & ~3u) {
    case 0x00: return v->con;
    case 0x04: return 0x01022220u;               /* VOP_MCU_VERSION as read on the device */
    case 0x08: return v->timing;
    case 0x0C: return v->lcd_size;
    case 0x10: return v->fifo_wm;
    case 0x18: return v->int_en;
    case 0x20: {
        /* raw bits 5:3 = FIFO full, FIFO empty, frame done (idle reads 0x38 on the device), masked 2:0 */
        uint32_t raw = pending(v, now) ? 0x28u : 0x38u;
        return raw | ((raw >> 3) & v->int_en);
    }
    case 0x24: {                                 /* busy bit never reads 1 (measured) */
        uint32_t line = 0;
        if (((v->con >> 1) & 3) == 3 && !(v->con & CON_BYPASS)) {
            /* pixels sent so far; a "line" is one pixel here, as nobody sets VOP_MCU_LCD_SIZE [inferred: M4 R4, 60
             * steps in 44 us at 2/8/2] */
            uint64_t left = 4u * waiting(v, now);
            if (left < 4u * v->count) {          /* the entry being sent */
                emu_time_t bp = byte_ps(v), r = v->done[v->head] - now;
                left += r >= 4 * bp ? 4 : (r + bp - 1) / bp;
            }
            line = (uint32_t)((v->bytes_sent - left) >> 1) & 0x1FF;
        }
        return line << 16;
    }
    case 0x30: return v->start;
    default: return 0;
    }
}

static void vop_write(void *ctx, core_t *c, uint32_t off, uint32_t val, int size)
{
    vop_t *v = ctx;
    (void)size;
    emu_time_t now = core_now(c);
    switch (off & ~3u) {
    case 0x00:
        check_suspect(v, now);
        if (pending(v, now) && val != v->con) {
            /* the head entry may already be on the bus: it and the entry behind it finish as stored */
            bool on_bus = v->bus_start[v->head] <= now;
            unsigned kept = on_bus ? (v->count >= 2 ? 2 : v->count) : 0;
            unsigned lost = v->count - kept;
            emu_time_t keep = kept ? v->done[(v->head + kept - 1) % FIFO_RING] : now;
            if (lost) {
                emu_hwwarn(v->soc->emu, "vop-con-write-while-busy",
                           "VOP: CON changed (0x%03x -> 0x%03x) with %u FIFO entries waiting (pc 0x%08x): the "
                           "queued transfer is corrupted on the device; dropping it", v->con, val, lost,
                           c->insn_pc);
                board_lcd_drop_after(v->soc->board, keep);
                v->count -= lost;
                v->busy_until = keep;
            }
        }
        v->con = val & 0xFFFF;
        break;
    case 0x08: v->timing = val; break;
    case 0x0C: v->lcd_size = val; break;
    case 0x10: v->fifo_wm = val; break;
    case 0x14: if (val & 1) { v->count = 0; v->busy_until = now; } break;     /* soft reset */
    case 0x18: v->int_en = val & 7; break;
    case 0x1C: v->int_raw &= ~(val & 7); break;
    case 0x28: cmd_store(v, c, val); break;
    case 0x2C: data_store(v, c, val); break;
    case 0x30: v->start = val; break;
    default: break;
    }
}

void vop_init(soc_t *s, device_t *d)
{
    vop_t *v = &g_vop;
    memset(v, 0, sizeof *v);
    v->soc = s;
    d->name = "vop"; d->base = 0x60070000u; d->size = 0x10000; d->ctx = v;
    d->read = vop_read; d->write = vop_write;
    event_init(&v->req_ev, req_event, v);
    dmac_hs_connect(0, DMA_LINE, dma_req, v);
}

void vop_reset(soc_t *s)
{
    vop_t *v = &g_vop;
    v->con = 0; v->timing = 0; v->lcd_size = 0; v->fifo_wm = 0; v->int_en = 0; v->int_raw = 0; v->start = 0;
    v->count = 0; v->head = 0; v->busy_until = 0;
    event_cancel(s->emu, &v->req_ev);
    (void)s;
}

void vop_state(st_t *st)
{
    ST_STRUCT(st, "vop", &g_vop, ST_KEEP(vop_t, soc), ST_KEEP(vop_t, req_ev.fn), ST_KEEP(vop_t, req_ev.arg));
}
