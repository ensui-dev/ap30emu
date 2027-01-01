/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Cirrus Logic CS43198 DAC on I2C1 at 7-bit 0x33 (8-bit 0x66): register-level
 * model of what the AP30 uses (CS43198 data sheet DS1156F2, public; AP30 audio.md
 * § CS43198 DAC). Unwritten registers read their DS ch. 6 reset values, with the
 * AP30 unit's where the device differs: revision A1, subrevision 06 ("x" in the DS),
 * PCM filter 0x090000 = 0x0A (DS 0x02) [measured, MUNIX M7a R2 / R3].
 * Supply: the board switches it (GPIO2_2 on the AP30); unpowered, the DAC NAKs its
 * address and powering it up again starts from the reset values [measured, M7a R2].
 * Control port: three MAP bytes (register address high / mid /
 * low), a control byte (bit 0 auto-increment), then data; a read is that header
 * followed by a repeated START and reads.
 * Output: 24 bits from each 32-bit slot, PCM_VOLUME_A/B (0.5 dB steps, 0xFF mute), PCM_MUTE_A / _B
 * (0x090003 bits 1 / 0, DS 7.5.5; the DS text names bit 0 "Channel A mute" too, a typo: the table says B), immediate
 * (the ramp PCM_SZC selects is not modelled; neither is PCM_AMUTE),
 * full scale from OUT_FS (2 Vrms with +1 dB, 1.41 Vrms otherwise), silent while
 * the headphone amp, the serial port or the crystal is powered down. Filters,
 * Class H and the soft ramp are not modelled.
 * Headphone detect (DS 4.4.1, 7.5.11-12, 7.6.1): the HP_DETECT pin is pulled up
 * inside (high = no plug, low = plug); with HPDETECT_CTRL = 11 the level (after
 * HPDETECT_INV) is debounced, rising by bits 4:3, falling by bits 2:1 (0 / 250 /
 * 500 / 1000 ms), into HPDETECT_PLUG_DBC / UNPLUG_DBC (0x0D0001 bits 6 / 5).
 * Events (0x0F0000, measured on the AP30 with the pin high, M7a R2 / R3):
 * enabling sets HPDETECT_PLUG_INT (bit 6) once, sticky until read;
 * HPDETECT_UNPLUG_INT (bit 5) reads 1 on every read while UNPLUG_DBC is set (a
 * level, not a sticky event). A plug after enable sets bit 6 (DS; not observable on
 * the AP30). CTRL = 00 clears both status and events. On the AP30 the pin sees
 * neither jack (HP_STATUS stayed 0x20 with either plug in, under load) [measured,
 * M7a R3]: board setting dac_hp_detect, default none.
 * Volume and mute ramp (DS 7.4.3, 7.5.5): with PCM_SZC = 2 (soft ramp, the reset value) or 3 a change moves in
 * 1/8 dB steps at about 1 dB/ms (DS). Measured (MUNIX T22): 1.00 dB/ms from -40, -20 and -14 dB at 48 kHz, the same at
 * 88.2, 96 and 192 kHz, 48 / 44.1 as long at 44.1 kHz; 176.4 kHz took three times as long, unexplained and not modelled. PCM_SZC = 0 / 1: at once. Mute and volume 0xFF ramp to -127.5 dB, then silence.
 * PDN_DONE (0x0F0000 bit 0) when PDN_HP is set and a ramp in progress has ended, at once otherwise [inferred: M7b
 * R1 muted 30 ms before PDN_HP and saw PDN_DONE 50 ms after it, M7c R1 muted 150 ms before and saw it at once; an
 * unmuted output at PDN_HP is not measured]. With PDN_HP set the output is off.
 * The ramp steps with the serial clock: while LRCK stands still a ramp stays where it is, and a PDN_DONE waiting for
 * its end does not come [inferred from two device observations: with I2S TX stopped right after the mute, an AP30
 * running Aerogel saw no PDN_DONE within 100 ms at any rate change, and with TX left running 25 and 43 ms after
 * PDN_HP; M7b / M7c, TX running, 0-50 ms], and it goes on 35 ms after the clock is back [T22, one run]. With no ramp in progress PDN_DONE comes at once, clocks or not [?: not measured without the clocks].
 * Data-sheet rules as warnings: OUT_FS changed while the amp is powered (DS
 * 7.5.1), reserved OUT_FS value, sample-rate code that does not match LRCK (a hardware warning after 100 ms of sound).
 */
#include <math.h>
#include <string.h>
#include "cs43198.h"

enum {
    R_DEVID_A = 0x010000, R_MCLK_CTL = 0x010006, R_ASP_SPRATE = 0x01000B, R_PWR = 0x020000, R_HP_CTL = 0x080000,
    R_VOL_B = 0x090001, R_VOL_A = 0x090002, R_PCM_PATH1 = 0x090003, R_HPDET = 0x0D0000, R_HP_STATUS = 0x0D0001, R_INT_STATUS = 0x0F0000,
};

/* DS1156F2 ch. 6: every register whose reset value is not 0 (0x010004/05, 0x090000: the AP30 unit's) */
static const struct { uint32_t reg; uint8_t val; } defaults[] = {
    { 0x010000, 0x43 }, { 0x010001, 0x19 }, { 0x010002, 0x80 }, { 0x010004, 0xA1 }, { 0x010005, 0x06 }, { 0x010006, 0x06 }, { 0x01000B, 0x01 },
    { 0x01000C, 0x05 }, { 0x01000D, 0x03 }, { 0x020000, 0xFE }, { 0x020052, 0x04 },
    { 0x030005, 0x40 }, { 0x030008, 0x10 }, { 0x03000A, 0x80 }, { 0x03001B, 0x03 },
    { 0x040002, 0x02 }, { 0x040010, 0x01 }, { 0x040012, 0x08 }, { 0x040014, 0x1F }, { 0x040016, 0x3F },
    { 0x040018, 0x0C }, { 0x040019, 0x0A }, { 0x040020, 0x01 }, { 0x040022, 0x02 }, { 0x040024, 0x1F },
    { 0x040026, 0x3F }, { 0x040028, 0x0C }, { 0x040029, 0x0A },
    { 0x05000A, 0x06 }, { 0x05000B, 0x0E }, { 0x06000A, 0x06 }, { 0x06000B, 0x0E },
    { 0x070000, 0x78 }, { 0x070001, 0x78 }, { 0x070002, 0xA8 }, { 0x070004, 0x02 }, { 0x070006, 0x40 },
    { 0x070007, 0x14 }, { 0x080000, 0x30 }, { 0x090000, 0x0A }, { 0x090001, 0x78 }, { 0x090002, 0x78 },
    { 0x090003, 0xA8 }, { 0x09000D, 0x80 }, { 0x09001C, 0x80 }, { 0x09002B, 0x80 }, { 0x09003A, 0x80 },
    { 0x0B0000, 0x1E }, { 0x0D0000, 0x04 }, { 0x0F0010, 0xFF }, { 0x0F0011, 0xF8 }, { 0x0F0012, 0xFF },
    { 0x0F0014, 0xFF }, { 0x100000, 0x2A }, { 0x100001, 0x2A },
};

static uint8_t reset_value(uint32_t reg)
{
    for (unsigned i = 0; i < sizeof defaults / sizeof defaults[0]; i++)
        if (defaults[i].reg == reg) return defaults[i].val;
    return 0;
}

/* read-only: device / revision IDs, HP status, interrupt status */
static bool read_only(uint32_t reg)
{
    return (reg >= 0x010000 && reg <= 0x010005) || reg == R_HP_STATUS || (reg >= R_INT_STATUS && reg <= 0x0F0004);
}
#define PDN_HP   0x10
#define PDN_ASP  0x40
#define PDN_XTAL 0x08
#define MUTE_DB 127.5

static double ramp_db_per_ps(const cs43198_t *d)
{
    double slow = cs43198_get(d, R_ASP_SPRATE) == 1 ? 48.0 / 44.1 : 1;   /* 44.1 kHz */
    return 1 / (slow * (double)TM_USE(d->soc->emu, DAC_RAMP));
}

/* attenuation of channel ch at time t */
static double att_at(const cs43198_t *d, int ch, emu_time_t t)
{
    double a0 = d->att0[ch], a1 = d->att_target[ch];
    if (!d->lrck && d->ramp_soft[ch]) return a0; /* no LRCK: the ramp stands still */
    if (!d->ramp_soft[ch] || t <= d->ramp_t0[ch]) return t <= d->ramp_t0[ch] && d->ramp_soft[ch] ? a0 : a1;
    double step = (double)(t - d->ramp_t0[ch]) * ramp_db_per_ps(d);
    return a0 < a1 ? fmin(a1, a0 + step) : fmax(a1, a0 - step);
}

/* when channel ch reaches its target */
static emu_time_t ramp_end(const cs43198_t *d, int ch)
{
    if (!d->ramp_soft[ch]) return d->ramp_t0[ch];
    return d->ramp_t0[ch] + (emu_time_t)(fabs(d->att_target[ch] - d->att0[ch]) / ramp_db_per_ps(d));
}

/* PDN_DONE once a ramp in progress has ended; a ramp standing still without LRCK holds it back */
static void pdn_schedule(cs43198_t *d, emu_time_t now)
{
    emu_t *e = d->soc->emu;
    event_cancel(e, &d->pdn_ev);
    if (!d->pdn_wait) return;
    emu_time_t done = now;
    for (int ch = 0; ch < 2; ch++) {
        if (!d->lrck && d->ramp_soft[ch] && d->att0[ch] != d->att_target[ch]) return;
        if (d->lrck && ramp_end(d, ch) > done) done = ramp_end(d, ch);
    }
    event_schedule(e, &d->pdn_ev, done > now ? done : now + 1);
}

void cs43198_lrck(cs43198_t *d, bool on, emu_time_t t)
{
    if (on == d->lrck) return;
    for (int ch = 0; ch < 2; ch++) {
        if (!on) d->att0[ch] = att_at(d, ch, t); /* freeze here ... */
        d->ramp_t0[ch] = t;                      /* ... and go on from here, a moment after the clock is back */
        if (on && d->ramp_soft[ch] && d->att0[ch] != d->att_target[ch]) d->ramp_t0[ch] += TM_USE(d->soc->emu, DAC_RESUME);
    }
    d->lrck = on;
    pdn_schedule(d, t);
}

/* the two bits firmware waits for; a script can hold them back (cs43198_hold) */
static const struct { uint8_t bit; const char *name; } ready[2] = { { 0x01, "PDN_DONE" }, { 0x10, "XTAL_READY" } };

static void set_ready(cs43198_t *d, int which)
{
    emu_t *e = d->soc->emu;
    if (!d->powered) return;
    if (!d->hold[which]) {
        emu_log(e, LOG_DEBUG, "cs43198: %s", ready[which].name);
        d->int_status |= ready[which].bit;
        return;
    }
    d->hold_used[which] = true;
    if (d->hold[which] == DAC_NEVER) emu_log(e, LOG_INFO, "CS43198: %s doesn't come, as the script asked", ready[which].name);
    else {
        emu_log(e, LOG_INFO, "CS43198: %s comes %.3f ms late, as the script asked", ready[which].name, (double)d->hold[which] / PS_PER_MS);
        event_schedule(e, &d->late_ev[which], emu_now(e) + d->hold[which]);
    }
}

static void late_pdn_done(emu_t *e, void *arg) { (void)e; ((cs43198_t *)arg)->int_status |= ready[DAC_PDN_DONE].bit; }
static void late_xtal_ready(emu_t *e, void *arg) { (void)e; ((cs43198_t *)arg)->int_status |= ready[DAC_XTAL_READY].bit; }

void cs43198_hold(cs43198_t *d, int which, emu_time_t later)
{
    d->hold[which] = later;
    d->hold_used[which] = false;
}

static void pdn_done(emu_t *e, void *arg)
{
    cs43198_t *d = arg;
    (void)e;
    d->pdn_wait = false;
    set_ready(d, DAC_PDN_DONE);
}

static int find(const cs43198_t *d, uint32_t reg)
{
    for (unsigned i = 0; i < d->nregs; i++) if (d->addr[i] == reg) return (int)i;
    return -1;
}

uint8_t cs43198_get(const cs43198_t *d, uint32_t reg)
{
    int i = find(d, reg);
    return i >= 0 ? d->val[i] : reset_value(reg);
}

static void set(cs43198_t *d, uint32_t reg, uint8_t v)
{
    int i = find(d, reg);
    if (i < 0) {
        if (d->nregs == DAC_REGS) return;
        i = (int)d->nregs++;
        d->addr[i] = reg;
    }
    d->val[i] = v;
}

/* ---- headphone detect ---------------------------------------------------------------------- */
static const unsigned dbc_ms[4] = { 0, 250, 500, 1000 };

static bool hp_enabled(const cs43198_t *d) { return (cs43198_get(d, R_HPDET) >> 6) == 3; }

/* the level after HPDETECT_INV changed or detection was enabled: debounce towards it */
static void hp_track(cs43198_t *d)
{
    emu_t *e = d->soc->emu;
    event_cancel(e, &d->hp_ev);
    if (!hp_enabled(d)) return;
    uint8_t ctl = cs43198_get(d, R_HPDET);
    bool high = d->hp_pin ^ ((ctl >> 5) & 1);
    uint8_t want = high ? 0x20 : 0x40;           /* high = unplug, low = plug */
    if (d->hp_status == want) return;
    unsigned ms = dbc_ms[high ? (ctl >> 3) & 3 : (ctl >> 1) & 3];
    event_schedule(e, &d->hp_ev, emu_now(e) + (emu_time_t)ms * PS_PER_MS);
}

static void hp_settled(emu_t *e, void *arg)
{
    cs43198_t *d = arg;
    (void)e;
    if (!hp_enabled(d)) return;
    bool high = d->hp_pin ^ ((cs43198_get(d, R_HPDET) >> 5) & 1);
    uint8_t want = high ? 0x20 : 0x40;
    if (d->hp_status == want) return;
    d->hp_status = want;
    if (want == 0x40) d->int_status |= 0x40;     /* HPDETECT_PLUG_INT; UNPLUG_INT is a level (reg_read) */
}

void cs43198_hp_pin(cs43198_t *d, bool high)
{
    if (d->hp_pin == high) return;
    d->hp_pin = high;
    hp_track(d);
}

/* new ramp targets from the registers (volume, mute, PDN_HP) at time t */
static void retarget(cs43198_t *d, emu_time_t t)
{
    uint8_t path1 = cs43198_get(d, R_PCM_PATH1), szc = (path1 >> 4) & 3;
    uint8_t vol[2] = { cs43198_get(d, R_VOL_A), cs43198_get(d, R_VOL_B) };
    bool mute[2] = { (path1 & 2) != 0, (path1 & 1) != 0 };    /* PCM_MUTE_A bit 1, PCM_MUTE_B bit 0 */
    for (int ch = 0; ch < 2; ch++) {
        double target = (mute[ch] || vol[ch] == 0xFF) ? MUTE_DB : 0.5 * vol[ch];
        if (target == d->att_target[ch] && d->ramp_soft[ch] == (szc >= 2)) continue;
        d->att0[ch] = att_at(d, ch, t);
        d->att_target[ch] = target;
        d->ramp_t0[ch] = t;
        d->ramp_soft[ch] = szc >= 2;
        if (!d->ramp_soft[ch]) d->att0[ch] = target;
    }
}

static void reg_write(cs43198_t *d, uint32_t reg, uint8_t v)
{
    emu_t *e = d->soc->emu;
    uint8_t old = cs43198_get(d, reg);
    emu_log(e, LOG_DEBUG, "cs43198: 0x%06x <- 0x%02x (was 0x%02x)", reg, v, old);
    if (reg == R_HP_CTL) {
        if (!(cs43198_get(d, R_PWR) & PDN_HP) && ((v ^ old) & 0x30) && !d->warned_outfs) {   /* OUT_FS, bits 5:4 */
            d->warned_outfs = true;
            emu_hwwarn(e, "dac-outfs-while-on", "CS43198: HP control 0x080000 changed 0x%02x -> 0x%02x (OUT_FS %u%u -> "
                       "%u%u) with the amp powered (DS 7.5.1: OUT_FS only while PDN_HP = 1; pops or undefined output)",
                       old, v, (old >> 5) & 1, (old >> 4) & 1, (v >> 5) & 1, (v >> 4) & 1);
        }
        if (((v >> 4) & 3) == 1 && !d->warned_reserved) {
            d->warned_reserved = true;
            emu_log(e, LOG_WARN, "CS43198: OUT_FS = 01 is reserved in the data sheet (written 0x%02x); modelled as "
                    "1.41 Vrms", v);
        }
    }
    if (reg == R_PWR && (old & PDN_HP) && !(v & PDN_HP)) {
        d->pdn_wait = false;
        event_cancel(e, &d->pdn_ev);
        event_cancel(e, &d->late_ev[DAC_PDN_DONE]);
    }
    if (reg == R_PWR && (old & PDN_XTAL) && !(v & PDN_XTAL)) {
        d->xtal_on_at = emu_now(e);
        set_ready(d, DAC_XTAL_READY);            /* (assumed at once) */
    }
    if (reg == R_PWR && (v & PDN_XTAL)) event_cancel(e, &d->late_ev[DAC_XTAL_READY]);
    if (read_only(reg)) return;
    set(d, reg, v);
    if (reg == R_VOL_A || reg == R_VOL_B || reg == R_PCM_PATH1 || reg == R_PWR) {   /* (R_PWR: PDN_DONE below) */
        emu_time_t now = emu_now(e);
        if (reg == R_PWR && !(old & PDN_HP) && (v & PDN_HP)) d->pdn_wait = true;
        retarget(d, now);
        pdn_schedule(d, now);
    }
    if (reg == R_HPDET) {
        if (!hp_enabled(d)) {                    /* disabled: no status, events cleared (DS 7.5.11) */
            d->hp_status = 0;
            d->int_status &= ~0x60;
        } else if (!((old >> 6) == 3)) {
            d->int_status |= 0x40;               /* one PLUG_INT at enable [measured, M7a R2 / R3] */
            emu_log(e, LOG_DEBUG, "cs43198: headphone detect on (0x%02x)", v);
        }
        hp_track(d);
    }
}

static uint8_t reg_read(cs43198_t *d, uint32_t reg)
{
    if (reg == R_INT_STATUS) {
        uint8_t v = d->int_status | (d->hp_status & 0x20);   /* UNPLUG_INT re-sets while unplugged */
        d->int_status = 0;
        return v;
    }
    if (reg == R_HP_STATUS) return d->hp_status;
    return cs43198_get(d, reg);
}

static bool s_start(void *ctx, bool read)
{
    cs43198_t *d = ctx;
    if (!d->powered) return false;               /* unpowered: NAK */
    if (!read) d->nhdr = 0;
    return true;
}

static bool s_write(void *ctx, uint8_t b)
{
    cs43198_t *d = ctx;
    if (d->nhdr < 4) {
        d->hdr[d->nhdr++] = b;
        if (d->nhdr == 4) {
            d->ptr = (uint32_t)d->hdr[0] << 16 | (uint32_t)d->hdr[1] << 8 | d->hdr[2];
            d->autoinc = d->hdr[3] & 1;
        }
        return true;
    }
    reg_write(d, d->ptr, b);
    if (d->autoinc) d->ptr++;
    return true;
}

static uint8_t s_read(void *ctx)
{
    cs43198_t *d = ctx;
    uint8_t v = reg_read(d, d->ptr);
    if (d->autoinc) d->ptr++;
    return v;
}

static void s_stop(void *ctx) { (void)ctx; }

void cs43198_power(cs43198_t *d, bool on)
{
    if (d->powered == on) return;
    d->powered = on;
    emu_log(d->soc->emu, LOG_DEBUG, "cs43198: supply %s", on ? "on" : "off");
    cs43198_reset(d);                            /* back at the reset values when the supply returns */
}

void cs43198_init(cs43198_t *d, soc_t *s)
{
    memset(d, 0, sizeof *d);
    d->soc = s;
    d->slave = (i2c_slave_t){ 0x33, d, s_start, s_write, s_read, s_stop };
    d->hp_pin = true;                            /* internal pull-up: no plug */
    event_init(&d->hp_ev, hp_settled, d);
    event_init(&d->pdn_ev, pdn_done, d);
    event_init(&d->late_ev[DAC_PDN_DONE], late_pdn_done, d);
    event_init(&d->late_ev[DAC_XTAL_READY], late_xtal_ready, d);
    cs43198_reset(d);
}

void cs43198_reset(cs43198_t *d)
{
    d->nregs = 0;
    d->nhdr = 0;
    d->int_status = 0;
    d->hp_status = 0;
    event_cancel(d->soc->emu, &d->hp_ev);
    d->pdn_wait = false;
    for (int i = 0; i < 2; i++) event_cancel(d->soc->emu, &d->late_ev[i]);
    event_cancel(d->soc->emu, &d->pdn_ev);        /* registers: DS reset values (cs43198_get) */
    for (int ch = 0; ch < 2; ch++) {            /* no ramp in progress: at the reset targets */
        d->ramp_soft[ch] = false;
        d->att_target[ch] = -1;                  /* forces retarget to set it */
    }
    retarget(d, d->soc->emu ? emu_now(d->soc->emu) : 0);
    for (int ch = 0; ch < 2; ch++) d->ramp_soft[ch] = false, d->att0[ch] = d->att_target[ch];
}

static const int rate_codes[] = { 32000, 44100, 48000, 88200, 96000, 176400, 192000 };

bool cs43198_output(cs43198_t *d, emu_time_t t, double fs, int32_t l, int32_t r, float *ol, float *or_)
{
    uint8_t pwr = cs43198_get(d, R_PWR);
    if (!d->powered) return false;
    if (pwr & (PDN_HP | PDN_ASP | PDN_XTAL)) return false;
    double att[2] = { att_at(d, 0, t), att_at(d, 1, t) };
    unsigned code = cs43198_get(d, R_ASP_SPRATE);
    bool bad = code < 7 && fs > 0 && fabs(fs - rate_codes[code]) > rate_codes[code] * 0.01;
    if (bad) {
        if (!d->rate_bad) {                      /* a stretch starts: the first three are logged as they come */
            d->rate_bad = true;
            d->rate_bad_t0 = t;
            d->rate_bad_loud = 0;
            if (++d->rate_bad_runs <= 3)
                emu_log(d->soc->emu, LOG_WARN, "CS43198: ASP_SPRATE says %d Hz but LRCK runs at %.0f Hz (DS: the code "
                        "must match; the DS lists 32-384 kHz only)", rate_codes[code], fs);
        }
        d->rate_bad_t1 = t;
        d->rate_bad_frames++;
    } else if (d->rate_bad && fs > 0) {          /* a stretch ends */
        d->rate_bad = false;
        emu_time_t len = d->rate_bad_t1 - d->rate_bad_t0;
        if (len > d->rate_bad_longest) d->rate_bad_longest = len;
        if (d->rate_bad_runs <= 3)
            emu_log(d->soc->emu, LOG_INFO, "CS43198: ASP_SPRATE and LRCK agree again (%.0f Hz) after %.3f ms", fs,
                    (double)len / PS_PER_MS);
    }
    uint8_t va = cs43198_get(d, R_VOL_A), vb = cs43198_get(d, R_VOL_B), hp = cs43198_get(d, R_HP_CTL);
    double fullscale = (((hp >> 4) & 3) == 3) ? 1.0 : 0.705;     /* 2 Vrms (+1 dB) vs 1.41 Vrms */
    (void)va; (void)vb;
    double ga = att[0] >= MUTE_DB ? 0 : pow(10.0, -att[0] / 20.0) * fullscale;
    double gb = att[1] >= MUTE_DB ? 0 : pow(10.0, -att[1] / 20.0) * fullscale;
    /* 24 bits from the slot */
    double sl = (double)(l >> 8) / 8388608.0, sr = (double)(r >> 8) / 8388608.0;
    *ol = (float)(sl * ga);
    *or_ = (float)(sr * gb);
    /* the official firmware has the two apart for 0.2 s at a song's start, in silence: only sound counts */
    if (bad && (*ol != 0 || *or_ != 0) && ++d->rate_bad_loud == (unsigned)(fs / 10))
        emu_hwwarn(d->soc->emu, "dac-wrong-rate", "CS43198: 100 ms of sound with ASP_SPRATE at %d Hz and LRCK at %.0f Hz "
                   "(DS: the code must match; it plays at the wrong speed if LRCK is the wrong one)", rate_codes[code], fs);
    return true;
}

void cs43198_report(cs43198_t *d)
{
    if (!d->rate_bad_runs) return;
    emu_time_t longest = d->rate_bad_longest;
    if (d->rate_bad && d->rate_bad_t1 - d->rate_bad_t0 > longest) longest = d->rate_bad_t1 - d->rate_bad_t0;
    emu_log(d->soc->emu, LOG_INFO, "CS43198: ASP_SPRATE and LRCK disagreed in %u stretch(es), %llu frames, the "
            "longest %.3f ms; %s", d->rate_bad_runs, (unsigned long long)d->rate_bad_frames, (double)longest / PS_PER_MS,
            d->rate_bad ? "still disagreeing at the end" : "agreeing at the end");
}
