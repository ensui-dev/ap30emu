/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * RTC: AnalogTek AT85163S, PCF8563-compatible (NXP PCF8563 data sheet, public;
 * AP30 peripherals.md § 4), I2C0 at 7-bit 0x51. Registers 0x00-0x0F with a
 * pointer that auto-increments; time fields BCD. The clock starts at the host's
 * local time (or --rtc) and runs with emulated time; writes to 0x02-0x08 set it.
 */
#include <string.h>
#include <time.h>
#include "rtc.h"
#include "../util/compat.h"

static int bcd(int v) { return (v / 10) << 4 | (v % 10); }
static int unbcd(int v) { return (v >> 4) * 10 + (v & 15); }

static time_t now_secs(rtc_t *r)
{
    return r->base + (time_t)((emu_now(r->soc->emu) - r->base_emu) / PS_PER_S);
}

static uint8_t get(rtc_t *r, unsigned reg)
{
    if (reg < 2 || reg > 8) return r->reg[reg & 15];
    time_t t = now_secs(r);
    struct tm tm;
    compat_gmtime(t, &tm);
    switch (reg) {
    case 2: return (uint8_t)bcd(tm.tm_sec);
    case 3: return (uint8_t)bcd(tm.tm_min);
    case 4: return (uint8_t)bcd(tm.tm_hour);
    case 5: return (uint8_t)bcd(tm.tm_mday);
    case 6: return (uint8_t)tm.tm_wday;
    case 7: return (uint8_t)(bcd(tm.tm_mon + 1) | (tm.tm_year >= 200 ? 0x80 : 0));
    default: return (uint8_t)bcd(tm.tm_year % 100);
    }
}

static void put(rtc_t *r, unsigned reg, uint8_t v)
{
    if (reg < 2 || reg > 8) { r->reg[reg & 15] = v; return; }
    time_t t = now_secs(r);
    struct tm tm;
    compat_gmtime(t, &tm);
    switch (reg) {
    case 2: tm.tm_sec = unbcd(v & 0x7F); break;
    case 3: tm.tm_min = unbcd(v & 0x7F); break;
    case 4: tm.tm_hour = unbcd(v & 0x3F); break;
    case 5: tm.tm_mday = unbcd(v & 0x3F); break;
    case 6: break;
    case 7: tm.tm_mon = unbcd(v & 0x1F) - 1; break;
    default: tm.tm_year = 100 + unbcd(v); break;
    }
    r->base = compat_timegm(&tm);
    r->base_emu = emu_now(r->soc->emu);
}

static bool s_start(void *ctx, bool read) { rtc_t *r = ctx; r->first = !read; return true; }
static bool s_write(void *ctx, uint8_t b)
{
    rtc_t *r = ctx;
    if (r->first) { r->ptr = b & 15; r->first = false; return true; }
    put(r, r->ptr, b);
    r->ptr = (r->ptr + 1) & 15;
    return true;
}
static uint8_t s_read(void *ctx)
{
    rtc_t *r = ctx;
    uint8_t v = get(r, r->ptr);
    r->ptr = (r->ptr + 1) & 15;
    return v;
}

void rtc_init(rtc_t *r, soc_t *s, long long start)
{
    memset(r, 0, sizeof *r);
    r->soc = s;
    r->slave = (i2c_slave_t){ 0x51, r, s_start, s_write, s_read, 0 };
    if (start < 0) {                             /* host local time, kept as "wall clock" fields */
        time_t t = time(0);
        struct tm lt;
        compat_localtime(t, &lt);
        r->base = compat_timegm(&lt);
    } else {
        r->base = (time_t)start;
    }
    r->base_emu = 0;
}
