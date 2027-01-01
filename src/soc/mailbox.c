/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Mailbox (0x40110000): 4 channels per direction, one command word, one data
 * word and one status bit each; A->B status raises core B's IRQ 9 + ch (when
 * A2B_INTEN bit ch is set), B->A status core A's IRQ 9 + ch. Layout: AP30
 * dualcore.md § Mailbox (the TRM has no register chapter).
 *  - the DAT write raises the status bit (Echo Mini study; unverified on the AP30);
 *  - with core B held in reset no write raises a status bit, in either
 *    direction (M3 device run); CMD / DAT keep their values; status is write-1-clear;
 *  - with hclk_cal_core gated no status bit rises (M3 device run);
 *  - with PD_HIGH powered down a read gives 0 and the bus doesn't hang, clocks on or off [measured for core A's
 *    read of A2B_STATUS: MUNIX T35]; a write is lost [inferred from the HIGHRAM's, same test].
 * Each channel holds one message: a second write before the reader takes the first overwrites it. A B->A
 * doorbell ends core B's time slice at the write, so core A reacts at once as an interrupt would on the
 * device (an A->B doorbell needs nothing: core B runs after core A in each step and sees it on catching up).
 */
#include <string.h>
#include "soc.h"
#include "../state.h"

typedef struct mbox {
    soc_t *soc;
    uint32_t a2b_inten, a2b_status, a2b_cmd[4], a2b_dat[4];
    uint32_t b2a_inten, b2a_status, b2a_cmd[4], b2a_dat[4];
    bool warned_gate, warned_held;
} mbox_t;

static mbox_t g_mbox;

static void update(mbox_t *m)
{
    for (unsigned ch = 0; ch < 4; ch++) {
        irq_set_core(m->soc->emu, 1, 9 + ch, (m->a2b_status & m->a2b_inten) >> ch & 1);
        irq_set_core(m->soc->emu, 0, 9 + ch, (m->b2a_status & m->b2a_inten) >> ch & 1);
    }
}

static bool pd_high_on(soc_t *s) { return !(s->pmu.reg[0x10 / 4] & 2); }

static bool no_power(mbox_t *m, core_t *c, uint32_t off, bool write)
{
    pmu_sync(m->soc, core_now(c));
    if (pd_high_on(m->soc)) return false;
    emu_hwwarn(m->soc->emu, "mailbox-pd-high-off", "%s: mailbox %s +0x%02x with PD_HIGH powered down (pc 0x%08x): "
               "%s", c->name, write ? "write" : "read", off, c->insn_pc,
               m->soc->emu->unpowered_hang ? "the bus hangs (--no-power)" : write ? "the store is lost" : "it gives 0");
    if (!m->soc->emu->unpowered_hang) return true;
    c->state = CORE_STALL;
    if (m->soc->emu->bus_hang == BUS_HANG_HOLD) m->soc->emu->bus_hung = true;
    return true;
}

static uint32_t mbox_read(void *ctx, core_t *c, uint32_t off, int size)
{
    mbox_t *m = ctx;
    (void)size;
    if (no_power(m, c, off, false)) return 0;
    off &= ~3u;
    if (off == 0x00) return m->a2b_inten;
    if (off == 0x04) return m->a2b_status;
    if (off >= 0x08 && off < 0x28) return ((off - 0x08) & 4) ? m->a2b_dat[(off - 0x08) / 8] : m->a2b_cmd[(off - 0x08) / 8];
    if (off == 0x28) return m->b2a_inten;
    if (off == 0x2C) return m->b2a_status;
    if (off >= 0x30 && off < 0x50) return ((off - 0x30) & 4) ? m->b2a_dat[(off - 0x30) / 8] : m->b2a_cmd[(off - 0x30) / 8];
    return 0;
}

static bool can_raise(mbox_t *m)
{
    soc_t *s = m->soc;
    if (s->emu->core[1].state == CORE_HELD) {
        if (!m->warned_held)
            emu_log(s->emu, LOG_DEBUG, "mailbox: status not raised while core B is held in reset (as on the device)");
        m->warned_held = true;
        return false;
    }
    if (s->cru.gate[0] & (1u << 2)) {            /* hclk_cal_core (gate id 0x02) */
        if (!m->warned_gate)
            emu_hwwarn(s->emu, "mailbox-cal-core-gated", "mailbox doorbell with hclk_cal_core gated: no status bit "
                       "rises on the device");
        m->warned_gate = true;
        return false;
    }
    return true;
}

static void mbox_write(void *ctx, core_t *c, uint32_t off, uint32_t v, int size)
{
    mbox_t *m = ctx;
    (void)size;
    if (no_power(m, c, off, true)) return;
    off &= ~3u;
    if (off == 0x00) m->a2b_inten = v & 15;
    else if (off == 0x04) m->a2b_status &= ~(v & 15);
    else if (off >= 0x08 && off < 0x28) {
        unsigned ch = (off - 0x08) / 8;
        if ((off - 0x08) & 4) {
            m->a2b_dat[ch] = v;
            emu_log(m->soc->emu, LOG_DEBUG, "mailbox A->B ch%u: cmd 0x%x dat 0x%x", ch, m->a2b_cmd[ch], v);
            if (can_raise(m)) m->a2b_status |= 1u << ch;
        }
        else m->a2b_cmd[ch] = v;
    } else if (off == 0x28) m->b2a_inten = v & 15;
    else if (off == 0x2C) m->b2a_status &= ~(v & 15);
    else if (off >= 0x30 && off < 0x50) {
        unsigned ch = (off - 0x30) / 8;
        if ((off - 0x30) & 4) {
            m->b2a_dat[ch] = v;
            emu_log(m->soc->emu, LOG_DEBUG, "mailbox B->A ch%u: cmd 0x%x dat 0x%x", ch, m->b2a_cmd[ch], v);
            if (ch == 3 && m->b2a_cmd[3] == 5) {   /* core-B debug print request: text at dat (AP30 dualcore.md) */
                char text[160];
                unsigned n = 0;
                for (; n < sizeof text - 1; n++) {
                    uint32_t b;
                    if (!cpu_read32(&m->soc->emu->core[0], (v + n) & ~3u, &b)) break;
                    char ch8 = (char)(b >> (8 * ((v + n) & 3)));
                    if (!ch8) break;
                    text[n] = (ch8 == '\n' || ch8 == '\r') ? ' ' : ch8;
                }
                text[n] = 0;
                emu_log(m->soc->emu, LOG_INFO, "coreB print: %s", text);
            }
            if (can_raise(m)) {
                m->b2a_status |= 1u << ch;
                /* core B stops here, so core A (which runs first in every step) takes the interrupt before
                 * core B goes on: the stock core B sends 0x66 then 0x6b on ch2 without waiting (confirmed in its code;
                 * about 190 core-B cycles apart in V1.8.3's WAV start) */
                emu_shrink_step(m->soc->emu, core_now(c));
            }
        }
        else m->b2a_cmd[ch] = v;
    }
    update(m);
}

void mailbox_init(soc_t *s, device_t *d)
{
    mbox_t *m = &g_mbox;
    memset(m, 0, sizeof *m);
    m->soc = s;
    d->name = "mailbox"; d->base = 0x40110000u; d->size = 0x10000; d->ctx = m;
    d->read = mbox_read; d->write = mbox_write;
}

void mailbox_reset(soc_t *s)
{
    mbox_t *m = &g_mbox;
    soc_t *keep = m->soc;
    memset(m, 0, sizeof *m);
    m->soc = keep;
    update(m);
    (void)s;
}

void mailbox_state(st_t *st)
{
    ST_STRUCT(st, "mailbox", &g_mbox, ST_KEEP(mbox_t, soc));
}
