/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * SD/MMC host controllers (DesignWare MSHC layout, RKNanoD TRM ch. 10 / 11):
 * SDMMC 0x60020000 (IRQ 4, microSD slot) and EMMC 0x60030000 (IRQ 3, the AP30's
 * internal SD-NAND). Commands and data run on the card clock
 * (CRU_CLKSEL7 source / divider, then CLKDIV); data moves through a 32-word
 * FIFO by PIO, as the stock firmware does (no DMA use), or with CTRL bit 5
 * (dma_enable) through DMAC1's hardware handshake, request 12 (SDMMC) / 13
 * (EMMC) (TRM ch. 10 FIFOTH): a burst request while the FIFO holds more than
 * RX_WMark words on reads or at most TX_WMark on writes, single requests at
 * the end of a read until the FIFO is empty, and only then data transfer over;
 * no RXDR / TXDR interrupts in DMA mode. The card clock stops while the FIFO
 * is full on reads or empty on writes, as the TRM describes, so there is no
 * overrun.
 *
 * Hardware warnings: card clock above what the card's mode allows, a command
 * without use_hold_reg (TRM ch. 10.5.1), a command while the previous data
 * transfer is still running, FIFO under/overrun by the host, a bus-width
 * mismatch between host and card, commands with the card unpowered / clock off.
 */
#include <string.h>
#include "soc.h"
#include "../state.h"
#include "../storage/sdcard.h"

#define FIFO_WORDS 32

enum { R_CD = 1u << 2, R_DTO = 1u << 3, R_TXDR = 1u << 4, R_RXDR = 1u << 5, R_DCRC = 1u << 7, R_RTO = 1u << 8,
       R_DRTO = 1u << 9, R_FRUN = 1u << 11, R_HLE = 1u << 12, R_SBE = 1u << 13, R_ACD = 1u << 14,
       R_EBE = 1u << 15 };

typedef struct mshc {
    soc_t *soc;
    unsigned which, irq;                         /* 0 = SDMMC, 1 = EMMC */
    const char *name;
    uint32_t ctrl, pwren, clkdiv, clksrc, clkena, tmout, ctype, blksiz, bytcnt, intmask, cmdarg, cmd;
    uint32_t resp[4], rintsts, fifoth, debnce, rst_n, tcbcnt, tbbcnt;
    uint32_t fifo[FIFO_WORDS];
    unsigned fhead, fcount;
    /* command / data state */
    bool cmd_busy, data_active, data_busy;
    int data_dir;
    uint32_t data_left;                          /* bytes the card side still moves */
    uint32_t word, word_bytes;                   /* partial word on the card side */
    bool auto_stop, first_block;
    bool dto_wait;                               /* DMA read: the card is done, the DMAC still drains the FIFO */
    bool bad_block;                              /* the block being received is damaged (sdcard_t.bad_crc) */
    bool drto_wait;                              /* the card sends nothing (unreadable sector): data read timeout due */
    unsigned cmd_index;
    event_t cmd_ev, data_ev, busy_ev;
    bool identified;                             /* the card left identification (CMD3 done) */
    bool warned[8];
} mshc_t;

static mshc_t g_mshc[2];

static sdcard_t *card(mshc_t *m) { return soc_card(m->soc, m->which); }

static void log_unreadable(mshc_t *m, const sdcard_t *c)
{
    if (!c->hung) emu_log(m->soc->emu, LOG_INFO, "%s: sector %llu can't be read: no data (a torn sector, or as the script asked)", m->name, (unsigned long long)c->lba);
}

static void update_irq(mshc_t *m)
{
    bool on = (m->ctrl & (1u << 4)) && (m->rintsts & m->intmask);
    irq_set(m->soc->emu, m->irq, on);
}

/* --report: how long something was under way */
static void count_active(mshc_t *m, emu_time_t t)
{
    figures_t *g = &m->soc->emu->fig;
    bool on = m->cmd_busy || m->data_active || m->data_busy, was = g->store[m->which].on;
    if (on && !was) g->store[m->which].since = t;
    if (!on && was && t > g->store[m->which].since) g->store[m->which].active += t - g->store[m->which].since;
    g->store[m->which].on = on;
}

static void warn_once(mshc_t *m, unsigned slot, const char *key, const char *msg)
{
    if (m->warned[slot]) return;
    m->warned[slot] = true;
    emu_hwwarn(m->soc->emu, key, "%s: %s", m->name, msg);
}

/* card clock in Hz; 0 = stopped */
static uint64_t card_hz(mshc_t *m)
{
    if (!(m->clkena & 1) || soc_gated(m->soc, m->which ? 0x19 : 0x18)) return 0;
    const cru_t *r = &m->soc->cru;
    uint32_t sel = r->clksel[7];
    unsigned div = m->which ? (sel >> 8) & 31 : sel & 31;
    bool osc = m->which ? (sel >> 15) & 1 : (sel >> 7) & 1;
    uint64_t in = (osc ? 24000000ull : r->pll_hz) / (div + 1);
    unsigned cd = m->clkdiv & 0xFF;
    return cd ? in / (2 * cd) : in;
}

static unsigned bus_width(mshc_t *m)
{
    return (m->ctype >> 16) & 1 ? 8 : (m->ctype & 1) ? 4 : 1;
}

static emu_time_t cycles_ps(mshc_t *m, uint64_t n)
{
    uint64_t hz = card_hz(m);
    if (!hz) hz = 400000;
    return (emu_time_t)(n * PS_PER_S / hz);
}

static void check_speed(mshc_t *m)
{
    sdcard_t *c = card(m);
    uint64_t hz = card_hz(m);
    if (!c || !hz || c->restarted) return;       /* a stop command after a timeout still goes out at the old clock */
    if (!m->identified && hz > 404000)
        warn_once(m, 0, "sd-ident-clock", "identification above 400 kHz (SD spec: 100-400 kHz until CMD3)");
    if (hz > (c->hs ? 50500000ull : 25250000ull))
        warn_once(m, 1, "sd-clock-too-fast", c->hs ? "card clock above 50 MHz: SD 2.0 high speed allows 50 MHz"
                                                   : "card clock above 25 MHz before the CMD6 switch to high speed");
}

/* ---- DMA handshake ------------------------------------------------------------------------------ */
static bool dma_mode(const mshc_t *m) { return m->ctrl & (1u << 5); }

static int dma_req(void *ctx)
{
    mshc_t *m = ctx;
    unsigned rxw = (m->fifoth >> 16) & 0xFFF, txw = m->fifoth & 0xFFF;
    if (!dma_mode(m) || !m->data_active) return DMA_REQ_NONE;
    if (m->data_dir == DATA_READ) {
        if (m->fcount > rxw) return DMA_REQ_BURST;
        if (m->fcount && !m->data_left) return DMA_REQ_SINGLE;   /* end of packet: flush what is left */
    } else if (m->data_dir == DATA_WRITE && m->tbbcnt < m->bytcnt && m->fcount <= txw) {
        return DMA_REQ_BURST;
    }
    return DMA_REQ_NONE;
}

static void dma_kick(mshc_t *m, emu_time_t now)
{
    if (dma_req(m) != DMA_REQ_NONE) dmac_hs_request(m->soc, 0, m->which ? 13 : 12, now);
}

/* ---- FIFO ------------------------------------------------------------------------------------ */
static void fifo_flags(mshc_t *m)
{
    unsigned rxw = (m->fifoth >> 16) & 0xFFF, txw = m->fifoth & 0xFFF;
    if (dma_mode(m)) return;                     /* DMA requests instead of RXDR / TXDR */
    if (m->data_active && m->data_dir == DATA_READ && m->fcount > rxw) m->rintsts |= R_RXDR;
    if (m->data_active && m->data_dir == DATA_WRITE && m->fcount <= txw && m->tbbcnt < m->bytcnt) m->rintsts |= R_TXDR;
}

static void data_schedule(mshc_t *m, emu_time_t when);
static void data_done(mshc_t *m);

static uint32_t fifo_pop(mshc_t *m, core_t *c)
{
    if (!m->fcount) {
        m->rintsts |= R_FRUN;
        warn_once(m, 2, "sd-fifo-underrun", "FIFO read while empty (data lost)");
        update_irq(m);
        return 0;
    }
    uint32_t v = m->fifo[m->fhead];
    m->fhead = (m->fhead + 1) % FIFO_WORDS;
    m->fcount--;
    if (m->data_dir == DATA_READ) m->tbbcnt += 4;
    if (m->data_active && m->data_dir == DATA_READ && m->data_left && !event_queued(&m->data_ev))
        data_schedule(m, core_now(c));           /* the card clock restarts */
    if (m->dto_wait && !m->fcount) {
        m->dto_wait = false;
        data_done(m);
    }
    fifo_flags(m);
    update_irq(m);
    return v;
}

static void fifo_push(mshc_t *m, core_t *c, uint32_t v)
{
    if (m->fcount == FIFO_WORDS) {
        m->rintsts |= R_FRUN;
        warn_once(m, 3, "sd-fifo-overrun", "FIFO write while full (data lost)");
        update_irq(m);
        return;
    }
    m->fifo[(m->fhead + m->fcount) % FIFO_WORDS] = v;
    m->fcount++;
    m->tbbcnt += 4;                              /* host-side bytes, also before the command (pre-fill) */
    if (m->data_active && m->data_dir == DATA_WRITE && !event_queued(&m->data_ev))
        data_schedule(m, core_now(c));
    m->rintsts &= ~R_TXDR;
    fifo_flags(m);
    update_irq(m);
}

/* ---- data path ---------------------------------------------------------------------------------- */
static void data_done(mshc_t *m)
{
    m->data_active = false;
    sdcard_t *c = card(m);
    if (c) c->last_use = m->soc->emu->now;
    if (m->auto_stop && c) {
        uint32_t r[4];
        bool busy;
        int dd;
        if (sdcard_cmd(c, 12, 0, r, &busy, &dd) == RESP_SHORT) m->resp[1] = r[0];
        m->rintsts |= R_ACD;
    } else if (c && c->data_dir != DATA_NONE && !c->multi) {
        sdcard_data_end(c);
    }
    m->rintsts |= R_DTO;
    fifo_flags(m);
    update_irq(m);
}

static void data_schedule(mshc_t *m, emu_time_t when)
{
    event_schedule(m->soc->emu, &m->data_ev, when);
}

static void busy_end(emu_t *e, void *arg)
{
    mshc_t *m = arg;
    figures_t *g = &e->fig;
    m->data_busy = false;
    if (g->store[m->which].prog && e->now > g->store[m->which].prog_since && e->now - g->store[m->which].prog_since > g->store[m->which].slowest_prog)
        g->store[m->which].slowest_prog = e->now - g->store[m->which].prog_since;
    g->store[m->which].prog = false;
    if (m->data_dir == DATA_WRITE && m->data_left == 0 && m->data_active) data_done(m);
    sdcard_t *c = card(m);
    if (c) sdcard_prog_done(c);                  /* DAT0 high: the card is back in tran */
}

/* move up to 8 words between card and FIFO per event at the bus rate */
static void data_tick(emu_t *e, void *arg)
{
    mshc_t *m = arg;
    sdcard_t *c = card(m);
    if (!m->data_active) return;
    if (!c || !card_hz(m)) return;               /* card gone or clock stopped: transfer stalls */
    unsigned width = bus_width(m);
    if ((width == 4) != c->width4 && width != 8) {
        m->rintsts |= R_DCRC;
        warn_once(m, 4, "sd-bus-width-mismatch", "host bus width differs from the card's (data CRC errors)");
    }
    unsigned words = 0;
    uint64_t bits = 0;
    emu_time_t gap = 0;
    if (m->data_dir == DATA_READ && m->drto_wait) {   /* the data timeout ran out: DRTO, then data transfer over */
        m->drto_wait = false;
        m->rintsts |= R_DRTO;
        m->data_left = 0;
        if (c->data_dir == DATA_READ && !c->multi) sdcard_data_end(c);
        data_done(m);
        dma_kick(m, e->now);
        return;
    }
    if (m->data_dir == DATA_READ && (c->ecc_fail || c->hung)) {
        /* an unreadable block (--power-cut-torn ecc) or a card that stopped answering: no start bit on DAT, the controller's data timeout runs:
         * TMOUT[31:8] card clocks (TRM ch. 10 TMOUT) */
        m->drto_wait = true;
        log_unreadable(m, c);
        data_schedule(m, e->now + cycles_ps(m, m->tmout >> 8));
        return;
    }
    if (m->data_dir == DATA_READ) {
        while (words < 8 && m->data_left && m->fcount < FIFO_WORDS) {
            uint32_t w = 0;
            bool block = m->data_left % m->blksiz == 0;
            if (block && c->no_start) {
                /* TRM ch. 10, RINTSTS bit 13: no start bit received. The block never arrives, the transfer ends here
                 * [assumption: at once, with data transfer over; not measured] */
                c->no_start--;
                emu_log(e, LOG_INFO, "%s: script: a block without a start bit, %u bytes missing", m->name, m->data_left);
                m->rintsts |= R_SBE;
                m->data_left = 0;
                data_done(m);
                dma_kick(m, e->now);
                return;
            }
            if (block && c->bad_crc) {           /* bit 7: the data arrives with an error in it, the rest follows */
                c->bad_crc--;
                m->bad_block = true;
            }
            unsigned n = m->data_left < 4 ? m->data_left : 4;
            for (unsigned i = 0; i < n; i++) {
                uint8_t b = 0xFF;
                if (!sdcard_read_byte(c, &b)) {
                    if (c->ecc_fail || c->hung) {   /* the next block of a CMD18 is unreadable: wait for the timeout */
                        m->drto_wait = true;
                        log_unreadable(m, c);
                        data_schedule(m, e->now + cycles_ps(m, m->tmout >> 8));
                        fifo_flags(m);
                        update_irq(m);
                        dma_kick(m, e->now);
                        return;
                    }
                    m->rintsts |= R_DRTO;
                    warn_once(m, 5, "sd-data-timeout", "the card sent no data (read past a single block or after stop)");
                    m->data_left = n;
                }
                w |= (uint32_t)b << (8 * i);
            }
            if (block && m->bad_block) w ^= 1;
            m->fifo[(m->fhead + m->fcount) % FIFO_WORDS] = w;
            m->fcount++;
            m->data_left -= n;
            m->tcbcnt += n;
            words++;
            bits += 8u * n;
            if (m->data_left % m->blksiz == 0) {
                bits += 17 * width + 2;          /* CRC16 per line + start/end */
                if (m->bad_block) {
                    m->bad_block = false;
                    m->rintsts |= R_DCRC;
                    emu_log(e, LOG_INFO, "%s: script: a block with a CRC error", m->name);
                }
                if (m->data_left) gap += (emu_time_t)timing_use(e, m->which ? TM_INT_GAP : TM_SD_GAP, c->block_gap_ps);   /* the card's pause before the next block */
            }
        }
    } else {
        if (m->which == 1 && c->lba < 0x2000) {
            static bool once;
            if (!once) emu_hwwarn(e, "boot-area-write", "%s: write to physical sector 0x%llx: the boot area (IDB, boot "
                                  "loader, recovery path) would be overwritten on the device", m->name,
                                  (unsigned long long)c->lba);
            once = true;
        }
        uint64_t lost = c->lost;
        while (words < 8 && m->data_left && m->fcount) {
            uint32_t w = m->fifo[m->fhead];
            m->fhead = (m->fhead + 1) % FIFO_WORDS;
            m->fcount--;
            unsigned n = m->data_left < 4 ? m->data_left : 4;
            for (unsigned i = 0; i < n; i++) sdcard_write_byte(c, (uint8_t)(w >> (8 * i)));
            m->data_left -= n;
            m->tcbcnt += n;
            words++;
            bits += 8u * n;
            if (m->data_left % m->blksiz == 0) bits += 17 * width + 2 + 8;   /* + CRC status */
        }
        if (c->lost != lost)
            emu_log(e, LOG_INFO, "%s: the write to sector %llu is lost, %s", m->name, (unsigned long long)c->lost_lba,
                    c->read_only ? "the card is read-only, as the script asked" : "as the script asked");
    }
    emu_time_t dt = cycles_ps(m, (bits + width - 1) / width) + gap;
    if (m->data_left == 0) {
        if (m->data_dir == DATA_WRITE && c->hung) {
            m->rintsts |= R_EBE;                 /* no CRC status from the card (TRM RINTSTS bit 15) */
            data_done(m);
            return;
        }
        if (m->data_dir == DATA_WRITE) {
            m->data_busy = true;                 /* programming: DAT0 low */
            int how;
            emu_time_t prog = sdcard_prog_ps(c, &how);
            event_schedule(e, &m->busy_ev, e->now + dt + prog);
            c->prog_lba = c->lba - c->blocks_done;
            c->prog_n = c->blocks_done;
            c->prog_end = e->now + dt + prog;
            if (how != 2) {                      /* 2: a pause a script asked for */
                bool in = m->which;
                timing_use(e, in ? TM_INT_PAUSE_EVERY : TM_SD_PAUSE_EVERY, 0);   /* decided whether this one pauses */
                if (in && c->tidy_after) timing_use(e, TM_INT_TIDY_AFTER, 0);
                if (how == 3) timing_use(e, prog > c->tidy_ps ? TM_INT_TIDY : TM_INT_TIDY_REST, prog);
                else if (how) timing_use(e, in ? TM_INT_PAUSE : TM_SD_PAUSE, prog);
                else {
                    timing_use(e, in ? TM_INT_WRITE : TM_SD_WRITE, c->busy_ps);
                    timing_use(e, in ? TM_INT_WRITE_SECTOR : TM_SD_WRITE_SECTOR, prog - c->busy_ps);
                }
            }
            e->fig.store[m->which].prog = true;
            e->fig.store[m->which].prog_since = e->now + dt;
        } else if (dma_mode(m) && m->fcount) {
            m->dto_wait = true;                  /* DMA mode: data transfer over once the DMAC emptied the FIFO */
        } else {
            /* reads finish when the last word reached the FIFO */
            data_done(m);
            return;
        }
    } else if ((m->data_dir == DATA_READ && m->fcount < FIFO_WORDS) || (m->data_dir == DATA_WRITE && m->fcount)) {
        data_schedule(m, e->now + dt);
    }
    fifo_flags(m);
    update_irq(m);
    dma_kick(m, e->now);
}

static void start_data(mshc_t *m, int dir, emu_time_t now)
{
    m->data_active = true;
    m->data_dir = dir;
    m->data_left = m->bytcnt;
    m->tcbcnt = 0;
    m->dto_wait = m->drto_wait = m->bad_block = false;
    if (dir == DATA_READ) {
        m->tbbcnt = 0;
        sdcard_t *c = card(m);                   /* read access time of the first block (set in main.c) */
        emu_time_t acc = !c ? 100 * PS_PER_US : c->buffer_hit ? (emu_time_t)c->buffer_ps
                                              : (emu_time_t)c->access_ps[c->hs] + cycles_ps(m, c->access_clk);
        if (c && c->buffer_hit) timing_use(m->soc->emu, TM_SD_READ_PAGE, c->buffer_ps);
        else if (c) {
            timing_use(m->soc->emu, m->which ? TM_INT_READ : c->hs ? TM_SD_READ_HS : TM_SD_READ, c->access_ps[c->hs]);
            if (!m->which) timing_use(m->soc->emu, TM_SD_READ_CLOCKS, cycles_ps(m, c->access_clk));
        }
        if (c && !m->which) {
            bool region, wake;
            if (now - c->last_use < c->again_ps) timing_use(m->soc->emu, TM_SD_READ_AGAIN, c->again_ps - (now - c->last_use));
            acc += sdcard_read_more_ps(c, now, &region, &wake);
            if (c->place_ps) timing_use(m->soc->emu, TM_SD_READ_PLACE, c->place_ps);
            bool written, low;
            if (!c->buffer_hit) {
                acc += sdcard_written_ps(c, &written, &low);
                if (written) timing_use(m->soc->emu, TM_SD_READ_WRITTEN, c->written_ps);
                if (low) timing_use(m->soc->emu, TM_SD_READ_LOW, c->low_ps);
            }
            if (region) timing_use(m->soc->emu, TM_SD_READ_REGION, c->region_ps);
            timing_use(m->soc->emu, TM_SD_WAKE_AFTER, 0);
            if (wake) timing_use(m->soc->emu, TM_SD_READ_WAKE, c->wake_ps);
        }
        data_schedule(m, now + acc);
    } else {
        m->tbbcnt = m->fcount * 4;               /* the host may fill the FIFO before the command */
        if (m->fcount) data_schedule(m, now + cycles_ps(m, 8));   /* N_WR */
    }
    fifo_flags(m);
    update_irq(m);
    dma_kick(m, now);
}

/* ---- commands ---------------------------------------------------------------------------------- */
/* CMD0 and a power-off end the programming in progress; the sectors may be destroyed (SD Physical Layer Simplified
 * Specification, section 4.3). By default we say so and keep them: whether a given card loses them isn't known. */
static void prog_abort(mshc_t *m, sdcard_t *c, const char *what)
{
    emu_t *e = m->soc->emu;
    uint64_t n = c->prog_n;
    if (!n || e->now >= c->prog_end || c->hung) return;
    c->prog_n = 0;
    emu_hwwarn(e, "sd-write-abort", "%s: %s while the card still programs sectors %llu to %llu (%llu us left): this may destroy them%s", m->name,
               what, (unsigned long long)c->prog_lba, (unsigned long long)(c->prog_lba + n - 1),
               (unsigned long long)((c->prog_end - e->now) / PS_PER_US), c->abort_lose ? "" : " (kept here; --sd-write-abort lose)");
    if (!c->abort_lose) return;
    bool all = sdcard_spoil(c, c->prog_lba, c->prog_lba + n - 1);
    emu_log(e, LOG_INFO, "%s: sectors %llu to %llu can't be read until they are written again%s", m->name, (unsigned long long)c->prog_lba,
            (unsigned long long)(c->prog_lba + n - 1), all ? "" : " (only the first of them: too many unreadable sectors)");
}

static void cmd_done(emu_t *e, void *arg)
{
    mshc_t *m = arg;
    uint32_t cmd = m->cmd;
    sdcard_t *c = card(m);
    unsigned idx = cmd & 63;
    bool want_resp = cmd & (1u << 6), long_resp = cmd & (1u << 7), data = cmd & (1u << 9);
    uint32_t r[4] = { 0 };
    bool busy = false;
    int dd = DATA_NONE, rt = RESP_NONE;
    if (c && (m->pwren & 1)) {
        if (idx == 0 && !c->hung) {
            prog_abort(m, c, "CMD0");
            if (event_queued(&m->busy_ev)) event_schedule(e, &m->busy_ev, e->now);   /* it releases DAT0 */
        }
        rt = sdcard_cmd(c, idx, m->cmdarg, r, &busy, &dd);
    }
    m->cmd &= ~(1u << 31);
    m->cmd_busy = false;
    m->rintsts |= R_CD;
    if (want_resp) {
        if (rt == RESP_NONE) m->rintsts |= R_RTO;
        else if (long_resp) memcpy(m->resp, r, sizeof r);
        else m->resp[0] = r[0];
    }
    emu_log(e, LOG_DEBUG, "%s: CMD%u arg 0x%08x -> %s 0x%08x, %u bytes, clock %llu Hz, width %u", m->name, idx,
            m->cmdarg, rt == RESP_NONE ? "no response" : rt == RESP_LONG ? "R2" : "resp",
            r[0], data ? m->bytcnt : 0, (unsigned long long)card_hz(m), bus_width(m));
    if (idx == 3 && rt != RESP_NONE) m->identified = true;
    if (idx == 0) m->identified = false;
    if (busy && idx == 38) emu_log(e, LOG_INFO, "%s: sectors %llu to %llu erased", c->name, (unsigned long long)c->erase_from, (unsigned long long)c->erase_to);
    if (busy) {
        m->data_busy = true;
        emu_time_t end = e->now + 20 * PS_PER_US;    /* a stop doesn't shorten the programming still running */
        if (!event_queued(&m->busy_ev) || m->busy_ev.when < end) event_schedule(e, &m->busy_ev, end);
    }
    if (data && rt != RESP_NONE && dd != DATA_NONE && ((cmd >> 10) & 1) != (dd == DATA_WRITE)) {
        /* CMD bit 10 read_write sets the direction the controller moves data in (TRM ch. 10 CMD): a read command
         * sent as a write waits for a CRC status the card never sends, a write sent as a read for data the card
         * never sends; no data moves, the card stays in its data state until a stop */
        emu_hwwarn(e, "sd-cmd-direction", "%s: CMD%u with CMD bit 10 (read_write) = %u, but the card %s: no data "
                   "moves, the transfer ends with %s", m->name, idx, (cmd >> 10) & 1,
                   dd == DATA_WRITE ? "waits for write data" : "sends read data",
                   dd == DATA_WRITE ? "a data read timeout" : "a data CRC error");
        m->rintsts |= (dd == DATA_WRITE ? R_DRTO : R_DCRC) | R_DTO;
    } else if (data && rt != RESP_NONE && dd != DATA_NONE) start_data(m, dd, e->now);
    else if (data && !(m->rintsts & R_RTO)) {
        m->rintsts |= R_DRTO;                    /* data expected but the card started none */
        m->rintsts |= R_DTO;
    }
    update_irq(m);
}

static void start_cmd(mshc_t *m, core_t *core)
{
    uint32_t cmd = m->cmd;
    emu_t *e = m->soc->emu;
    if (cmd & (1u << 21)) {                      /* update clock registers only */
        m->cmd &= ~(1u << 31);
        check_speed(m);
        return;
    }
    if (!(cmd & (1u << 29)))
        warn_once(m, 6, "sd-no-hold-reg", "command without use_hold_reg (TRM ch. 10.5.1 requires it in SDR12/SDR25)");
    if (m->cmd_busy) {
        m->rintsts |= R_HLE;
        update_irq(m);
        return;
    }
    bool stop = cmd & (1u << 14);
    if (m->data_active && !stop && !(cmd & (1u << 13)))
        warn_once(m, 7, "sd-cmd-during-data", "command while a data transfer runs, without wait_prvdata_complete");
    if (stop && m->data_active) {                /* stop/abort ends the data phase */
        m->data_active = false;
        m->dto_wait = false;
        event_cancel(e, &m->data_ev);
        m->rintsts |= R_DTO;
    }
    if (!(m->pwren & 1))
        emu_log(e, LOG_DEBUG, "%s: CMD%u with card power off", m->name, cmd & 63);
    m->cmd_busy = true;
    e->fig.store[m->which].commands++;
    m->cmd_index = cmd & 63;
    check_speed(m);
    if (!card_hz(m)) {
        emu_hwwarn(e, "sd-cmd-clock-off", "%s: CMD%u with the card clock off (pc 0x%08x): the command never "
                   "completes", m->name, cmd & 63, core->insn_pc);
        return;
    }
    unsigned bits = 48 + 8 + ((cmd & (1u << 6)) ? ((cmd & (1u << 7)) ? 136 : 48) : 64) + ((cmd & (1u << 15)) ? 80 : 0);
    event_schedule(e, &m->cmd_ev, core_now(core) + cycles_ps(m, bits));
}

/* ---- registers ------------------------------------------------------------------------------------- */
static uint32_t mshc_read(void *ctx, core_t *c, uint32_t off, int size)
{
    mshc_t *m = ctx;
    (void)size;
    if (off >= 0x200) return fifo_pop(m, c);
    switch (off & ~3u) {
    case 0x00: return m->ctrl;
    case 0x04: return m->pwren;
    case 0x08: return m->clkdiv;
    case 0x0C: return m->clksrc;
    case 0x10: return m->clkena;
    case 0x14: return m->tmout;
    case 0x18: return m->ctype;
    case 0x1C: return m->blksiz;
    case 0x20: return m->bytcnt;
    case 0x24: return m->intmask;
    case 0x28: return m->cmdarg;
    case 0x2C: return m->cmd;
    case 0x30: case 0x34: case 0x38: case 0x3C: return m->resp[(off - 0x30) / 4];
    case 0x40: return m->rintsts & m->intmask;
    case 0x44: return m->rintsts;
    case 0x48: {
        unsigned rxw = (m->fifoth >> 16) & 0xFFF, txw = m->fifoth & 0xFFF;
        sdcard_t *k = card(m);
        return (dma_req(m) != DMA_REQ_NONE ? 1u << 31 : 0) | (uint32_t)m->fcount << 17 | (uint32_t)m->cmd_index << 11 |
               ((m->data_active || m->data_busy) ? 1u << 10 : 0) | (m->data_busy ? 1u << 9 : 0) |
               (k ? 1u << 8 : 0) | (m->cmd_busy ? 1u << 4 : 0) | (m->fcount == FIFO_WORDS ? 8u : 0) |
               (m->fcount == 0 ? 4u : 0) | (m->fcount <= txw ? 2u : 0) | (m->fcount > rxw ? 1u : 0);
    }
    case 0x4C: return m->fifoth;
    case 0x50: return card(m) ? 0 : 1;           /* not routed on the AP30; reflects presence */
    case 0x5C: return m->tcbcnt;
    case 0x60: return m->tbbcnt;
    case 0x64: return m->debnce;
    case 0x78: return m->rst_n;
    default: return 0;
    }
}

/* the card lost power: it releases DAT0 */
static void busy_cancel(mshc_t *m)
{
    event_cancel(m->soc->emu, &m->busy_ev);
    m->data_busy = false;
    m->soc->emu->fig.store[m->which].prog = false;
}

/* the controller's state machines; a card that is programming goes on and holds DAT0 low */
static void mshc_reset_state(mshc_t *m)
{
    event_cancel(m->soc->emu, &m->cmd_ev);
    event_cancel(m->soc->emu, &m->data_ev);
    m->cmd_busy = m->data_active = m->dto_wait = m->drto_wait = false;
    m->fhead = m->fcount = 0;
    m->cmd &= ~(1u << 31);
}

static void mshc_write(void *ctx, core_t *c, uint32_t off, uint32_t v, int size)
{
    mshc_t *m = ctx;
    (void)size;
    if (off >= 0x200) { fifo_push(m, c, v); return; }
    switch (off & ~3u) {
    case 0x00:
        if (v & 1) mshc_reset_state(m);          /* controller reset */
        if (v & 2) { m->fhead = m->fcount = 0; m->tbbcnt = 0; }  /* FIFO reset */
        m->ctrl = v & ~7u;                       /* reset bits clear at once */
        fifo_flags(m);
        dma_kick(m, core_now(c));
        break;
    case 0x04: {
        bool was = m->pwren & 1;
        m->pwren = v;
        sdcard_t *k = card(m);
        if (was && !(v & 1) && k) { prog_abort(m, k, "power off"); sdcard_power_cycle(k); busy_cancel(m); m->identified = false; }
        break;
    }
    case 0x08: m->clkdiv = v; break;
    case 0x0C: m->clksrc = v; break;
    case 0x10: m->clkena = v; break;
    case 0x14: m->tmout = v; break;
    case 0x18: m->ctype = v; break;
    case 0x1C: m->blksiz = v & 0xFFFF; if (!m->blksiz) m->blksiz = 0x10000; break;
    case 0x20: m->bytcnt = v; break;
    case 0x24: m->intmask = v; break;
    case 0x28: m->cmdarg = v; break;
    case 0x2C:
        m->cmd = v;
        if (v & (1u << 31)) {
            m->auto_stop = v & (1u << 12);
            start_cmd(m, c);
        }
        break;
    case 0x44: m->rintsts &= ~v; fifo_flags(m); break;
    case 0x4C: m->fifoth = v; fifo_flags(m); dma_kick(m, core_now(c)); break;
    case 0x64: m->debnce = v; break;
    case 0x78: m->rst_n = v; break;
    default: break;
    }
    update_irq(m);
    count_active(m, core_now(c));
}

static void cmd_event(emu_t *e, void *arg) { cmd_done(e, arg); count_active(arg, e->now); }
static void data_event(emu_t *e, void *arg) { data_tick(e, arg); count_active(arg, e->now); }
static void busy_event(emu_t *e, void *arg) { if (card(arg)) card(arg)->last_use = e->now; busy_end(e, arg); count_active(arg, e->now); }

void mshc_init(soc_t *s, device_t *d, unsigned which)
{
    mshc_t *m = &g_mshc[which];
    memset(m, 0, sizeof *m);
    m->soc = s;
    m->which = which;
    m->irq = which ? 3 : 4;
    m->name = which ? "emmc" : "sdmmc";
    event_init(&m->cmd_ev, cmd_event, m);
    event_init(&m->data_ev, data_event, m);
    event_init(&m->busy_ev, busy_event, m);
    d->name = m->name; d->base = which ? 0x60030000u : 0x60020000u; d->size = 0x10000; d->ctx = m;
    d->read = mshc_read; d->write = mshc_write;
    dmac_hs_connect(0, which ? 13 : 12, dma_req, m);   /* DMAC1 hardware handshake interfaces (TRM ch. 8) */
}

void mshc_reset(soc_t *s, unsigned which)
{
    mshc_t *m = &g_mshc[which];
    mshc_reset_state(m);
    busy_cancel(m);
    m->ctrl = m->pwren = m->clkdiv = m->clksrc = m->clkena = m->ctype = m->intmask = m->cmdarg = m->cmd = 0;
    m->tmout = 0xFFFFFF40u;
    m->blksiz = m->bytcnt = 0x200;
    m->rintsts = m->fifoth = 0;
    memset(m->resp, 0, sizeof m->resp);
    m->debnce = 0xFFFFFF;
    m->rst_n = 1;
    m->identified = false;
    sdcard_t *k = soc_card(s, which);
    if (k) sdcard_power_cycle(k);
    update_irq(m);
    count_active(m, emu_now(s->emu));
}

void mshc_state(st_t *st)
{
    for (int k = 0; k < 2; k++)
        ST_STRUCT(st, "mshc", &g_mshc[k], ST_KEEP(mshc_t, soc), ST_KEEP(mshc_t, name),
                  ST_KEEP(mshc_t, cmd_ev.fn), ST_KEEP(mshc_t, cmd_ev.arg), ST_KEEP(mshc_t, data_ev.fn),
                  ST_KEEP(mshc_t, data_ev.arg), ST_KEEP(mshc_t, busy_ev.fn), ST_KEEP(mshc_t, busy_ev.arg));
}
