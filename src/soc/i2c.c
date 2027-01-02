/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * I2C controllers I2C0/1/2 (0x40040000 / 0x40050000 / 0x40060000, IRQs 31 / 30 /
 * 29), Rockchip layout from the RKNanoD TRM ch. 22: CON (enable, mode, start,
 * stop, ack, act2nak), CLKDIV (SCL high / low = (n + 1) * 8 pclk), MRXADDR /
 * MRXRADDR (address bytes with valid bits for the receive modes), MTXCNT /
 * MRXCNT (writing starts the phase), IEN / IPD (write 1 to clear), FCNT,
 * TXDATA0-7, RXDATA0-7 (32 bytes each way, little-endian bytes in words).
 * Transmit mode sends TXDATA bytes as they are, so the first byte after a START
 * is the address byte. A transfer takes 9 SCL periods per byte and what phase_ps() adds.
 * The receive modes with a register address (1, 3) send only the address with R when
 * no register byte is valid [inferred: MUNIX T22's read takes 2 bytes' time, not the
 * 3 the TRM's text means: 204.0 us computed, 204 measured].
 * Slaves (board devices) attach per bus with a 7-bit address.
 * After a NAK the controller completes no further phase (START, STOP, transmit,
 * receive: no IPD bit, so the driver times out; a hardware warning except for the
 * STOP) until the block is reset through
 * CRU SOFTRST1 bits 10-12 [measured, MUNIX M7a R1 / R2: a transfer after a NAK timed
 * out; after the block reset the next one worked]. Whether toggling CON enable also
 * clears it is not known [?]: modelled as not.
 */
#include <string.h>
#include "soc.h"
#include "../state.h"

enum { IPD_BTF = 1, IPD_BRF = 2, IPD_MBTF = 4, IPD_MBRF = 8, IPD_START = 16, IPD_STOP = 32, IPD_NAK = 64 };

typedef struct i2c {
    soc_t *soc;
    unsigned n, irq;
    uint32_t con, clkdiv, mrxaddr, mrxraddr, mtxcnt, mrxcnt, ien, ipd, fcnt;
    uint8_t tx[32], rx[32];
    i2c_slave_t *slaves[4];
    unsigned nslaves;
    i2c_slave_t *cur;                            /* addressed slave, until STOP */
    bool cur_read, addressed;
    uint32_t deaf;                               /* a script's fault: so many chips addressed don't answer */
    bool stuck, warned_stuck;                    /* after a NAK, until the block reset */
    uint32_t pending_ipd;                        /* raised when the phase event fires */
    event_t ev;
} i2c_t;

static i2c_t g_i2c[3];

static void update_irq(i2c_t *b) { irq_set(b->soc->emu, b->irq, (b->ipd & b->ien & 0x7F) != 0); }

/* The controller works in steps of CLKDIV + 1 APB clocks, 8 for each half of a bit. What each phase takes [fitted: MUNIX T43 at 375 and 100 kHz]:
 * START 6 steps, a repeated one within a read 22, STOP 11, a run of bytes 10 besides its bits, and a fixed time whatever the clock. SCL is looked at
 * a step after its release: a slower rise holds the bit up, which a byte shows at 375 kHz and not at 100 [inferred] */
enum { PH_START, PH_BYTES, PH_STOP, PH_AGAIN };
static emu_time_t phase_ps(i2c_t *b, unsigned bytes, int ph)
{
    static const struct { uint8_t steps; uint16_t ns; } cost[] = { { 6, 1600 }, { 10, 1300 }, { 11, 600 }, { 22, 900 } };
    uint64_t pclk = b->soc->cru.pclk_hz ? b->soc->cru.pclk_hz : 24000000u;
    uint64_t lo = (b->clkdiv & 0xFFFF) + 1, hi = (b->clkdiv >> 16) + 1;
    uint64_t clocks = (bytes * 9ull * 16 + cost[ph].steps) * (lo + hi) / 2;
    emu_time_t step = (emu_time_t)(hi * PS_PER_S / pclk), rise = TM_USE(b->soc->emu, I2C_RISE);
    return (emu_time_t)(clocks * PS_PER_S / pclk) + cost[ph].ns * (PS_PER_US / 1000) + (rise > step ? bytes * 9 * (rise - step) : 0);
}

static void phase_done(emu_t *e, void *arg)
{
    i2c_t *b = arg;
    (void)e;
    b->ipd |= b->pending_ipd;
    b->pending_ipd = 0;
    if (b->ipd & IPD_START) b->con &= ~(1u << 3);
    if (b->ipd & IPD_STOP) b->con &= ~(1u << 4);
    update_irq(b);
}

static void finish_in2(i2c_t *b, core_t *c, uint32_t ipd, unsigned bytes, bool again)
{
    if (b->stuck) {
        if (!b->warned_stuck) {
            b->warned_stuck = true;
            emu_hwwarn(b->soc->emu, "i2c-after-nak", "I2C%u: transfer after a NAK without a block reset (CRU SOFTRST1 "
                       "bit %u): the controller does not complete it (MUNIX M7a R1)", b->n, 10 + b->n);
        }
        return;
    }
    if (ipd & IPD_NAK) {
        b->stuck = true;
        emu_log(b->soc->emu, LOG_DEBUG, "i2c%u: NAK (fcnt %u)", b->n, b->fcnt);
    }
    b->pending_ipd |= ipd;
    emu_time_t t = core_now(c) + phase_ps(b, bytes, bytes ? PH_BYTES : ipd & IPD_STOP ? PH_STOP : PH_START) + (again ? phase_ps(b, 0, PH_AGAIN) : 0);
    if (!event_queued(&b->ev) || b->ev.when < t) event_schedule(b->soc->emu, &b->ev, t);
}

static void finish_in(i2c_t *b, core_t *c, uint32_t ipd, unsigned bytes) { finish_in2(b, c, ipd, bytes, false); }

/* an address byte on the bus: find the slave, ask for ACK */
static bool address(i2c_t *b, uint8_t byte)
{
    b->cur = 0;
    for (unsigned i = 0; i < b->nslaves; i++)
        if (b->slaves[i]->addr7 == byte >> 1) b->cur = b->slaves[i];
    b->cur_read = byte & 1;
    b->addressed = true;
    if (b->deaf) {
        b->deaf--;
        b->cur = 0;
        emu_log(b->soc->emu, LOG_INFO, "i2c%u: address 0x%02x gets no answer, as the script asked", b->n, byte >> 1);
    }
    if (!b->cur) return false;
    return b->cur->start ? b->cur->start(b->cur->ctx, b->cur_read) : true;
}

static bool send(i2c_t *b, uint8_t byte, bool first)
{
    if (first || !b->addressed) return address(b, byte);
    if (!b->cur || b->cur_read) return false;
    return b->cur->write ? b->cur->write(b->cur->ctx, byte) : true;
}

static uint8_t recv(i2c_t *b)
{
    if (!b->cur || !b->cur_read || !b->cur->read) return 0xFF;
    return b->cur->read(b->cur->ctx);
}

static void do_stop(i2c_t *b)
{
    if (b->cur && b->cur->stop) b->cur->stop(b->cur->ctx);
    b->cur = 0;
    b->addressed = false;
}

static void transmit(i2c_t *b, core_t *c)
{
    unsigned n = b->mtxcnt & 0x3F;
    if (n > 32) n = 32;
    unsigned sent = 0;
    for (; sent < n; sent++) {
        bool ack = send(b, b->tx[sent], false);
        if (!ack) {
            sent++;
            b->fcnt = sent;
            if (b->con & (1u << 6)) do_stop(b);
            finish_in(b, c, IPD_NAK, sent);
            return;
        }
    }
    b->fcnt = sent;
    finish_in(b, c, IPD_MBTF | IPD_BTF, sent);
}

static void receive(i2c_t *b, core_t *c)
{
    unsigned mode = (b->con >> 1) & 3, n = b->mrxcnt & 0x3F, wire = 0;
    bool again = false;
    if (n > 32) n = 32;
    if ((mode == 1 || mode == 3) && !(b->mrxraddr & (7u << 24))) {
        if (!address(b, (uint8_t)(b->mrxaddr | 1))) { finish_in(b, c, IPD_NAK, 1); return; }
        wire++;
    } else if (mode == 1 || mode == 3) {                /* device address (write), register address, restart, read */
        uint8_t sa = (uint8_t)(b->mrxaddr & 0xFE);
        if (!address(b, mode == 3 ? (uint8_t)(sa | 1) : sa)) { finish_in(b, c, IPD_NAK, 1); return; }
        wire++;
        for (int k = 0; k < 3; k++)
            if (b->mrxraddr & (1u << (24 + k))) {
                if (!send(b, (uint8_t)(b->mrxraddr >> (8 * k)), false)) { finish_in(b, c, IPD_NAK, wire + 1); return; }
                wire++;
            }
        again = true;
        if (!address(b, (uint8_t)(sa | 1))) { finish_in2(b, c, IPD_NAK, wire + 1, again); return; }
        wire++;
    }                                            /* (mode 2 sends no address, whatever MRXADDR says [measured: MUNIX T43]) */
    for (unsigned i = 0; i < n; i++) b->rx[i] = recv(b);
    b->fcnt = n;
    finish_in2(b, c, IPD_MBRF | IPD_BRF, wire + n, again);
}

static uint32_t i2c_read(void *ctx, core_t *c, uint32_t off, int size)
{
    i2c_t *b = ctx;
    (void)size; (void)c;
    off &= ~3u;
    switch (off) {
    case 0x00: return b->con;
    case 0x04: return b->clkdiv;
    case 0x08: return b->mrxaddr;
    case 0x0C: return b->mrxraddr;
    case 0x10: return b->mtxcnt;
    case 0x14: return b->mrxcnt;
    case 0x18: return b->ien;
    case 0x1C: return b->ipd;
    case 0x20: return b->fcnt;
    default: break;
    }
    if (off >= 0x100 && off < 0x120) { const uint8_t *p = b->tx + (off - 0x100); return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }
    if (off >= 0x200 && off < 0x220) { const uint8_t *p = b->rx + (off - 0x200); return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }
    return 0;
}

static void i2c_write(void *ctx, core_t *c, uint32_t off, uint32_t v, int size)
{
    i2c_t *b = ctx;
    (void)size;
    off &= ~3u;
    switch (off) {
    case 0x00: {
        b->con = v & 0x7F;
        if (!(v & 1)) { b->cur = 0; b->addressed = false; break; }
        if (v & (1u << 3)) {                     /* START (or repeated start) */
            b->addressed = false;
            finish_in(b, c, IPD_START, 0);
        }
        if (v & (1u << 4)) {                     /* STOP */
            do_stop(b);
            if (!b->stuck) finish_in(b, c, IPD_STOP, 0);   /* stuck: no STOP either, but no warning: drivers
                                                             * end a failed transfer with one */
        }
        break;
    }
    case 0x04: b->clkdiv = v; break;
    case 0x08: b->mrxaddr = v & 0x07FFFFFF; break;
    case 0x0C: b->mrxraddr = v & 0x07FFFFFF; break;
    case 0x10:
        b->mtxcnt = v & 0x3F;
        if ((b->con & 1) && ((b->con >> 1) & 3) == 0 && b->mtxcnt) transmit(b, c);
        break;
    case 0x14:
        b->mrxcnt = v & 0x3F;
        if ((b->con & 1) && ((b->con >> 1) & 3) != 0 && b->mrxcnt) receive(b, c);
        break;
    case 0x18: b->ien = v & 0x7F; break;
    case 0x1C: b->ipd &= ~v; break;
    case 0x20: b->fcnt = v & 0x3F; break;
    default:
        if (off >= 0x100 && off < 0x120) {
            uint8_t *p = b->tx + (off - 0x100);
            p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
        }
        break;
    }
    update_irq(b);
}

void i2c_init(soc_t *s, device_t *d, unsigned n)
{
    i2c_t *b = &g_i2c[n];
    i2c_slave_t *keep[4];
    unsigned nk = b->nslaves;
    memcpy(keep, b->slaves, sizeof keep);
    memset(b, 0, sizeof *b);
    memcpy(b->slaves, keep, sizeof keep);
    b->nslaves = nk;
    b->soc = s;
    b->n = n;
    b->irq = 31 - n;
    event_init(&b->ev, phase_done, b);
    static const char *names[3] = { "i2c0", "i2c1", "i2c2" };
    d->name = names[n]; d->base = 0x40040000u + 0x10000u * n; d->size = 0x10000; d->ctx = b;
    d->read = i2c_read; d->write = i2c_write;
}

void i2c_reset(soc_t *s, unsigned n)
{
    i2c_t *b = &g_i2c[n];
    event_cancel(s->emu, &b->ev);
    b->con = b->mrxaddr = b->mrxraddr = b->mtxcnt = b->mrxcnt = b->ien = b->ipd = b->fcnt = b->pending_ipd = 0;
    b->clkdiv = 0x00060006;
    b->cur = 0;
    b->addressed = false;
    b->stuck = b->warned_stuck = false;
    update_irq(b);
}

void i2c_deaf(unsigned n, uint32_t count) { g_i2c[n].deaf = count; }
uint32_t i2c_deaf_left(unsigned n) { return g_i2c[n].deaf; }

void i2c_attach(soc_t *s, unsigned n, i2c_slave_t *sl)
{
    (void)s;
    i2c_t *b = &g_i2c[n];
    if (b->nslaves < 4) b->slaves[b->nslaves++] = sl;
}

void i2c_state(st_t *st)
{
    for (int k = 0; k < 3; k++) {
        i2c_t *b = &g_i2c[k];
        int cur = -1;                            /* the addressed slave, by its index */
        for (int j = 0; j < 4; j++) if (b->cur && b->cur == b->slaves[j]) cur = j;
        ST_STRUCT(st, "i2c", b, ST_KEEP(i2c_t, soc), ST_KEEP(i2c_t, slaves), ST_KEEP(i2c_t, cur),
                  ST_KEEP(i2c_t, ev.fn), ST_KEEP(i2c_t, ev.arg));
        st_bytes(st, "i2c cur", &cur, sizeof cur);
        if (st->load && !st->err) b->cur = cur >= 0 && cur < 4 ? b->slaves[cur] : 0;
    }
}
