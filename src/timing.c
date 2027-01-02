/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* The table of the player's timings; see timing.h. */
#include "timing.h"

#include <stdlib.h>
#include <string.h>

#include "emu_int.h"
#include "soc/soc.h"
#include "storage/sdcard.h"

#define US 1000000ull                            /* in ps */
#define MS (1000 * US)
#define LONGEST (1000000 * MS)                   /* 1000 s */

/* How well a value is known:
 *   measured    read off a device
 *   fitted      chosen so that the emulator gives what a device measured; may stand for something else
 *   documented  a data sheet or manual
 *   guessed     nothing better is known */
typedef struct {
    const char *name;
    char unit;                                   /* 't' time, 'c' cycles or clocks, 'n' a number (not scaled with a group) */
    uint64_t def, min, max;
    bool off;                                    /* may be "off" */
    const char *known, *source, *what;
} def_t;

static const def_t D[TM_COUNT] = {
    [TM_WATCH_DELAY] = { "cpu.watch_delay", 'c', 2, 0, 100000, false, "fitted", "MUNIX T32",
        "core cycles from a buffered store to its watchpoint's exception" },
    [TM_BUS_FAULT_DELAY] = { "cpu.bus_fault_delay", 'c', 5, 0, 100000, true, "fitted", "MUNIX T31, T32",
        "core cycles from a buffered store to its bus fault; off = at once, with its address" },
    [TM_PLL_LOCK] = { "clock.pll_lock", 'c', 328, 0, 1000000000, false, "measured", "an early AP30 measurement, no public record",
        "reference cycles until the main PLL has locked" },
    [TM_APB_SETTLE] = { "clock.apb_settle", 't', 2 * US, 0, LONGEST, false, "fitted", "MUNIX T39: lost at once, never after another 1 us",
        "stores to the I2C controllers are lost for so long after the APB divider changed; 0 = none, in no block" },
    [TM_AUDIO_PLL_LOCK] = { "clock.audio_pll_lock", 't', 200 * US, 0, LONGEST, false, "documented", "RKNanoD TRM",
        "until the audio PLL has locked" },
    [TM_PD_HIGH_DOWN] = { "power.core_b_down", 't', 1400000, 0, LONGEST, false, "measured", "MUNIX M3",
        "core B's power domain (PD_HIGH) switching off" },
    [TM_PD_HIGH_UP] = { "power.core_b_up", 't', 5 * US, 0, LONGEST, false, "measured", "MUNIX M3",
        "core B's power domain switching on" },
    [TM_INT_READ] = { "storage.internal.read", 't', 100 * US, 0, LONGEST, false, "fitted", "MUNIX M6a, T11",
        "internal flash: before a read command's first block" },
    [TM_INT_GAP] = { "storage.internal.block_gap", 't', 3150000, 0, LONGEST, false, "fitted", "MUNIX T11",
        "between two blocks of a read" },
    [TM_INT_WRITE] = { "storage.internal.write", 't', 395 * US, 0, LONGEST, false, "fitted", "MUNIX T28",
        "busy after a write command's last block" },
    [TM_INT_WRITE_SECTOR] = { "storage.internal.write_sector", 't', 36 * US, 0, LONGEST, false, "fitted", "MUNIX T28",
        "added to that for each sector written" },
    [TM_INT_PAUSE] = { "storage.internal.write_pause", 't', 94600 * US, 0, LONGEST, false, "fitted", "MUNIX M12b",
        "busy instead of that when the flash pauses" },
    [TM_INT_PAUSE_EVERY] = { "storage.internal.write_pause_every", 'n', 0, 0, 1000000000, false, "guessed", "T28: depends on the places written, not on a count",
        "every how manyth write command pauses; 0 = none" },
    [TM_INT_PAUSE_SEED] = { "storage.internal.write_pause_seed", 'n', 0, 0, UINT32_MAX, false, "guessed", "not measured",
        "not 0: at random, once in that many on average; the same seed repeats" },
    [TM_INT_TIDY_AFTER] = { "storage.internal.tidy_after", 'n', 34, 0, 1000000, false, "fitted", "MUNIX T28",
        "the flash tidies a block of 256 KiB up after so many sectors written there out of order; 0 = never; off with write_pause_every" },
    [TM_INT_TIDY] = { "storage.internal.tidy", 't', 125 * MS, 0, LONGEST, false, "fitted", "MUNIX T28",
        "the write that sets it off is busy for so much longer" },
    [TM_INT_TIDY_REST] = { "storage.internal.tidy_rest", 't', 52 * MS, 0, LONGEST, false, "fitted", "MUNIX T28",
        "and the next write in that block for so much" },
    [TM_SD_READ] = { "storage.microsd.read", 't', 226 * US, 0, LONGEST, false, "inferred", "MUNIX T38, and the difference between the speeds in M6a",
        "microSD: before a read command's first block, default speed" },
    [TM_SD_READ_HS] = { "storage.microsd.read_hs", 't', 71 * US, 0, LONGEST, false, "fitted", "MUNIX T38 and T42, one card",
        "the same in high-speed mode" },
    [TM_SD_READ_CLOCKS] = { "storage.microsd.read_clocks", 'c', 198, 0, 1000000000, false, "fitted", "MUNIX M6a",
        "card clocks added to both" },
    [TM_SD_READ_REGION] = { "storage.microsd.read_region", 't', 255 * US, 0, LONGEST, false, "fitted", "MUNIX T38, one card",
        "added when the read starts in a 2 MiB part of the card that it hasn't read lately" },
    [TM_SD_READ_WAKE] = { "storage.microsd.read_wake", 't', 386 * US, 0, LONGEST, false, "fitted", "MUNIX T38 and T42, one card",
        "added when the card has been idle" },
    [TM_SD_WAKE_AFTER] = { "storage.microsd.read_wake_after", 't', 4500 * US, 0, LONGEST, false, "measured", "MUNIX T42: between 4 and 5 ms",
        "for so long" },
    [TM_SD_READ_AGAIN] = { "storage.microsd.read_again", 't', 34 * US, 0, LONGEST, false, "fitted", "MUNIX T38 and T42, one card",
        "a read command that comes sooner after the last data waits for the rest of it" },
    [TM_SD_READ_PLACE] = { "storage.microsd.read_place", 't', 0, 0, LONGEST, false, "measured", "one card, read over USB at ten places",
        "added to every read command: that card's slower areas took about 180 or 550 us more" },
    [TM_SD_READ_WRITTEN] = { "storage.microsd.read_written", 't', 185 * US, 0, LONGEST, false, "measured", "one card, over USB and in a reader",
        "added when something was once written where the read starts" },
    [TM_SD_READ_LOW] = { "storage.microsd.read_written_low", 't', 370 * US, 0, LONGEST, false, "measured", "one card, over USB and in a reader",
        "added to that before the first cluster: boot area and FAT" },
    [TM_SD_READ_PAGE] = { "storage.microsd.read_same_page", 't', 0, 0, LONGEST, false, "measured", "MUNIX T22: no such buffer",
        "instead of these in the 4 KiB page read last; 0 = no such buffer" },
    [TM_SD_GAP] = { "storage.microsd.block_gap", 't', 550000, 0, LONGEST, false, "fitted", "MUNIX T11",
        "between two blocks of a read" },
    [TM_SD_WRITE] = { "storage.microsd.write", 't', 950 * US, 0, LONGEST, false, "fitted", "MUNIX T25, one card",
        "busy after a write command's last block" },
    [TM_SD_WRITE_SECTOR] = { "storage.microsd.write_sector", 't', 0, 0, LONGEST, false, "fitted", "MUNIX T25: no growth with the size",
        "added to that for each sector written" },
    [TM_SD_PAUSE] = { "storage.microsd.write_pause", 't', 26200 * US, 0, LONGEST, false, "measured", "MUNIX T25, the longest write",
        "busy instead of that when the card pauses" },
    [TM_SD_PAUSE_EVERY] = { "storage.microsd.write_pause_every", 'n', 5000, 0, 1000000000, false, "guessed", "from one such pause in MUNIX T25",
        "every how manyth write command pauses; 0 = none" },
    [TM_SD_PAUSE_SEED] = { "storage.microsd.write_pause_seed", 'n', 0, 0, UINT32_MAX, false, "guessed", "not measured",
        "not 0: at random, once in that many on average; the same seed repeats" },
    [TM_ADC] = { "input.adc_conversion", 't', 13 * US, 0, LONGEST, false, "documented", "RKNanoD TRM",
        "one conversion of the key and battery ADC" },
    [TM_KEY_SETTLE] = { "input.key_settle", 't', 13600 * US, 0, LONGEST, false, "fitted", "MUNIX M5, and M5B agrees",
        "time constant of the key voltage when no key is down; with one down shorter, as its voltage is lower" },
    [TM_KEY_BOUNCE] = { "input.key_bounce", 't', 0, 0, 1000 * MS, false, "guessed", "not measured",
        "a key's contact opens and closes for so long when pressed or released" },
    [TM_KEY_NOISE] = { "input.key_noise", 'n', 0, 0, 100, false, "guessed", "not measured",
        "each reading of the key voltage is up to so many steps off (of 1023)" },
    [TM_WHEEL_BOUNCE] = { "input.wheel_bounce", 't', 0, 0, 1000 * MS, false, "guessed", "MUNIX M5: it bounces, for how long isn't known",
        "each contact of the wheel opens and closes for so long when it changes" },
    [TM_SCAN] = { "screen.scan", 't', 16690 * US, 100 * US, LONGEST, false, "measured", "MUNIX M4N",
        "the panel shows its memory once (59.9 Hz)" },
    [TM_SLEEP_OUT] = { "screen.sleep_out", 't', 120 * MS, 0, LONGEST, false, "documented", "MIPI DCS",
        "after a reset by pin or SLPOUT, until commands are allowed" },
    [TM_PANEL_RESET] = { "screen.soft_reset", 't', 5 * MS, 0, LONGEST, false, "documented", "MIPI DCS",
        "after SWRESET, until commands are allowed" },
    [TM_BACKLIGHT_MIN] = { "screen.backlight_min", 't', 5 * US, 0, LONGEST, false, "measured", "MUNIX M4",
        "shorter pulses leave the backlight dark" },
    [TM_SYNTH] = { "accel.synth", 't', 3 * US, 0, LONGEST, false, "guessed", "nothing measured on an AP30",
        "one slot of the MP3 synthesis block" },
    [TM_HIFIACC] = { "accel.hifiacc", 'c', 1, 0, 100000, false, "fitted", "MUNIX M12a, core B's share with and without it",
        "core-B clocks for each coefficient and sample of its FLAC and ALAC filters" },
    [TM_USB_LEVEL] = { "sound.usb_level", 'n', 47, 0, 400, false, "documented", "datasheets: 0.94 Vrms against the CS43198's 2 Vrms",
        "full scale of the USB audio chip, in percent of the CS43198's" },
    [TM_DAC_RAMP] = { "sound.dac_ramp", 't', 1 * MS, 1 * US, LONGEST, false, "measured", "MUNIX T22",
        "the CS43198's volume moves by 1 dB; at 44.1 kHz it takes 48 / 44.1 as long" },
    [TM_DAC_RESUME] = { "sound.dac_resume", 't', 35 * MS, 0, LONGEST, false, "measured", "MUNIX T22, one run",
        "a volume change that stood still without a clock goes on so long after the clock is back" },
    [TM_BOOT_ROM] = { "loader.boot_rom", 't', 41 * MS, 0, LONGEST, false, "fitted", "MUNIX T38, T40: what the reset takes longer on an AP30",
        "with --loader: from a reset until the boot ROM starts the loader" },
    [TM_I2C_RISE] = { "i2c.scl_rise", 't', 311 * US / 1000, 0, LONGEST, false, "fitted", "MUNIX T43: a byte 25.3 us at 375 kHz, 89.8 at 100",
        "I2C: each bit takes so much longer than CLKDIV says (the controller waits for the slowly rising clock line)" },
    [TM_LOADER_UART] = { "loader.uart_tail", 't', 1700 * US, 0, LONGEST, false, "fitted", "1.3 to 2.9 ms on the device",
        "UART1 is still sending the boot loader's last line; 0 = UART1 as after a reset" },
    [TM_BT_START] = { "bluetooth.start", 't', 1300 * MS, 0, LONGEST, false, "measured", "MUNIX T27", "power to the module's first message" },
    [TM_BT_FIRST] = { "bluetooth.first", 't', 340 * MS, 0, LONGEST, false, "measured", "MUNIX T27", "from the start of a search to the first device" },
    [TM_BT_FOUND] = { "bluetooth.found", 't', 700 * MS, 0, LONGEST, false, "guessed", "not measured", "between two devices found" },
    [TM_BT_SCAN] = { "bluetooth.scan", 't', 25700 * MS, 0, LONGEST, false, "measured", "MUNIX T37, one search", "a search ends by itself after so long" },
    [TM_BT_LINK] = { "bluetooth.connect", 't', 589 * MS, 0, LONGEST, false, "measured", "MUNIX T37", "connecting to headphones in reach" },
    [TM_BT_RELINK] = { "bluetooth.reconnect", 't', 1500 * MS, 0, LONGEST, false, "measured", "MUNIX T27",
        "the same with the reconnect command, after its first answer" },
    [TM_BT_NOLINK] = { "bluetooth.give_up", 't', 5000 * MS, 0, LONGEST, false, "guessed", "not measured", "giving up on others" },
    [TM_BT_ANSWER] = { "bluetooth.answer", 't', 108 * MS, 0, LONGEST, false, "measured", "MUNIX T27, T37", "from a command to its answer" },
    [TM_PC_DEBOUNCE] = { "usb.pc_debounce", 't', 97 * MS, 0, LONGEST, false, "guessed", "a PC's usual order of size", "--usb pc: from plugging in to the bus reset" },
    [TM_PC_RESET] = { "usb.pc_reset", 't', 50 * MS, 0, LONGEST, false, "guessed", "a PC's usual order of size", "the bus reset" },
    [TM_PC_RECOVERY] = { "usb.pc_recovery", 't', 10 * MS, 0, LONGEST, false, "documented", "USB 2.0, 7.1.7.5", "from it to the first request" },
    [TM_PC_RETRY] = { "usb.pc_retry", 't', 24 * US, 0, LONGEST, false, "fitted", "a recording of one laptop reading from an AP30",
        "how soon the PC asks again after the player had no packet ready" },
    [TM_VBUS_FALL] = { "usb.vbus_fall", 't', 36 * MS, 0, LONGEST, false, "measured", "MUNIX M13a, one pull, read every ms",
        "from pulling the cable until the chip sees no USB power" },
    [TM_PULL_SUSPEND] = { "usb.pull_suspend", 't', 0, 0, LONGEST, false, "measured", "MUNIX M13a, one pull",
        "suspend and session-end interrupts so long after the last SOF when the cable is pulled; 0 = neither, as on the AP30" },
};

static const struct { const char *name, *set, *what; } PRESETS[] = {
    { "ap30", "", "every value as on the AP30 (undoes what was set before it)" },
    { "ideal", "storage=x0 storage.internal.write_pause_every=0 storage.microsd.write_pause_every=0",
      "both storages answer at once: is it the storage?" },
    { "slow-card", "storage.microsd.read=x3 storage.microsd.read_hs=x3 storage.microsd.write=x3 storage.microsd.write_pause=250ms "
      "storage.microsd.write_pause_every=500", "an invented bad card: three times slower, a 250 ms pause in every 500th write" },
    { "flash-pauses", "storage.internal.write_pause_every=18", "the internal flash pauses for 94.6 ms as often as in MUNIX M12b's saves" },
};
#define NPRESETS (sizeof PRESETS / sizeof PRESETS[0])

void timing_defaults(uint64_t *tm) { for (unsigned i = 0; i < TM_COUNT; i++) tm[i] = D[i].def; }

static bool in_group(const char *name, const char *group)
{
    size_t n = strlen(group);
    return !strncmp(name, group, n) && name[n] == '.';
}

static bool number(const char *s, char **end, double *v)     /* no sign, "inf" or hexadecimal */
{
    if (!(*s >= '0' && *s <= '9')) return false;
    *v = strtod(s, end);
    for (const char *p = s; p < *end; p++) if (!strchr("0123456789.", *p)) return false;
    return true;
}

/* one entry; 0, or what is wrong with the value */
static const char *set_one(uint64_t *tm, unsigned i, const char *value)
{
    const def_t *d = &D[i];
    char *end;
    double v;
    if (!strcmp(value, "default")) { tm[i] = d->def; return 0; }
    if (!strcmp(value, "off")) {
        if (!d->off) return "can't be off";
        tm[i] = TM_OFF;
        return 0;
    }
    if (*value == 'x') {
        if (!number(value + 1, &end, &v) || *end) return "expected x and a factor, like x3 or x0.5";
        v *= (double)d->def;
    } else {
        if (!number(value, &end, &v)) return d->unit == 't' ? "expected a time like 2ms" : "expected a number";
        if (d->unit == 't') {
            static const struct { const char *u; double ps; } U[] = { { "ns", 1e3 }, { "us", 1e6 }, { "ms", 1e9 }, { "s", 1e12 } };
            unsigned k = 0;
            while (k < 4 && strcmp(end, U[k].u)) k++;
            if (k < 4) v *= U[k].ps;
            else if (*end || v != 0) return "expected a time with ns, us, ms or s";
        } else if (*end || v != (double)(uint64_t)v) return "expected a whole number";
    }
    v += 0.5;
    if (v < (double)d->min || v >= (double)d->max + 1) return "out of range";
    tm[i] = (uint64_t)v;
    return 0;
}

int timing_set(uint64_t *tm, const char *name, const char *value, char *err, int errlen)
{
    unsigned hits = 0;
    const char *why = 0, *at = name;
    for (unsigned i = 0; i < TM_COUNT && !why; i++) {
        bool group = in_group(D[i].name, name);
        if (!group && strcmp(D[i].name, name)) continue;
        hits++;
        if (group && *value != 'x' && strcmp(value, "default")) why = "a group takes xN or default";
        else if (!group || D[i].unit != 'n' || *value != 'x') {
            why = set_one(tm, i, value);
            at = D[i].name;
        }
    }
    if (!hits) why = "no such timing (ap30emu --list-timings)";
    if (!why) return 0;
    snprintf(err, (size_t)errlen, "%s=%s: %s", at, value, why);
    return -1;
}

int timing_set_pair(uint64_t *tm, const char *pair, char *err, int errlen)
{
    char name[64];
    const char *eq = strchr(pair, '=');
    if (!eq || eq == pair || (size_t)(eq - pair) >= sizeof name) {
        snprintf(err, (size_t)errlen, "\"%s\": expected NAME=VALUE, like storage.microsd.write=2ms", pair);
        return -1;
    }
    memcpy(name, pair, (size_t)(eq - pair));
    name[eq - pair] = 0;
    return timing_set(tm, name, eq + 1, err, errlen);
}

int timing_preset(uint64_t *tm, const char *names, char *err, int errlen)
{
    do {
        size_t n = strcspn(names, ",");
        unsigned k = 0;
        while (k < NPRESETS && (strlen(PRESETS[k].name) != n || strncmp(PRESETS[k].name, names, n))) k++;
        if (k == NPRESETS) {
            snprintf(err, (size_t)errlen, "\"%.*s\": no such preset (ap30emu --list-timings)", (int)n, names);
            return -1;
        }
        if (!k) timing_defaults(tm);
        for (const char *p = PRESETS[k].set; *p; ) {
            char one[96];
            size_t m = strcspn(p, " ");
            snprintf(one, sizeof one, "%.*s", (int)m, p);
            if (timing_set_pair(tm, one, err, errlen)) return -1;
            p += m + (p[m] == ' ');
        }
        names += n;
    } while (*names++ == ',');
    return 0;
}

static const char *show(unsigned i, uint64_t v, char *buf, size_t n)
{
    if (v == TM_OFF) snprintf(buf, n, "off");
    else if (D[i].unit != 't') snprintf(buf, n, "%llu", (unsigned long long)v);
    else if (!v) snprintf(buf, n, "0");
    else if (v < US) snprintf(buf, n, "%.6gns", (double)v / 1e3);
    else if (v < MS) snprintf(buf, n, "%.7gus", (double)v / 1e6);
    else snprintf(buf, n, "%.9gms", (double)v / 1e9);
    return buf;
}

void timing_list(const uint64_t *tm, FILE *f)
{
    char a[32], b[32];
    fprintf(f, "%-36s %-10s %-10s %-11s %s\n", "NAME", "AP30", "THIS RUN", "KNOWN", "MEANING (SOURCE)");
    for (unsigned i = 0; i < TM_COUNT; i++)
        fprintf(f, "%-36s %-10s %-10s %-11s %s (%s)\n", D[i].name, show(i, D[i].def, a, sizeof a),
                tm[i] == D[i].def ? "=" : show(i, tm[i], b, sizeof b), D[i].known, D[i].what, D[i].source);
    fprintf(f, "\nPRESETS (--timing NAME[,NAME])\n");
    for (unsigned k = 0; k < NPRESETS; k++) fprintf(f, "%-13s %s\n", PRESETS[k].name, PRESETS[k].what);
    fprintf(f, "\nNot in the table yet: memory and instruction costs, DMA, the display bus, USB packets, the boot loader's own time (0).\n");
}

uint64_t timing_default(unsigned i) { return D[i].def; }
const char *timing_name(unsigned i) { return D[i].name; }
const char *timing_known(unsigned i) { return D[i].known; }

uint64_t timing_use(emu_t *e, timing_id_t id, uint64_t ps)
{
    e->fig.used[id].count++;
    e->fig.used[id].ps += ps;
    if (e->now + ps > e->fig.used[id].end) e->fig.used[id].end = e->now + ps;
    return e->tm[id];
}

void timing_describe(const uint64_t *tm, unsigned i, char *out, size_t n)
{
    char v[32];
    snprintf(out, n, "%s %s", D[i].name, show(i, tm[i], v, sizeof v));
}

bool timing_changed(const uint64_t *tm)
{
    for (unsigned i = 0; i < TM_COUNT; i++) if (tm[i] != D[i].def) return true;
    return false;
}

unsigned timing_log(emu_t *e, const uint64_t *than, const char *what)
{
    unsigned n = 0;
    char a[32], b[32];
    for (unsigned i = 0; i < TM_COUNT; i++) {
        uint64_t was = than ? than[i] : D[i].def;
        if (e->tm[i] == was) continue;
        n++;
        emu_log(e, LOG_INFO, "timing: %s: %s %s (%s %s)", what, D[i].name, show(i, e->tm[i], a, sizeof a),
                than ? "before" : "AP30", show(i, was, b, sizeof b));
    }
    return n;
}

void timing_apply(emu_t *e)
{
    const uint64_t *t = e->tm;
    for (unsigned k = 0; k < 2; k++) {
        sdcard_t *c = e->soc ? e->soc->card[k] : 0;
        if (!c) continue;
        c->access_ps[0] = t[k ? TM_INT_READ : TM_SD_READ];
        c->access_ps[1] = t[k ? TM_INT_READ : TM_SD_READ_HS];
        c->access_clk = k ? 0 : (uint32_t)t[TM_SD_READ_CLOCKS];
        c->region_ps = k ? 0 : t[TM_SD_READ_REGION];
        c->wake_ps = k ? 0 : t[TM_SD_READ_WAKE];
        c->wake_after = t[TM_SD_WAKE_AFTER];
        c->again_ps = k ? 0 : t[TM_SD_READ_AGAIN];
        c->place_ps = k ? 0 : t[TM_SD_READ_PLACE];
        c->written_ps = k ? 0 : t[TM_SD_READ_WRITTEN];
        c->low_ps = k ? 0 : t[TM_SD_READ_LOW];
        c->buffer_ps = k ? 0 : t[TM_SD_READ_PAGE];
        c->block_gap_ps = t[k ? TM_INT_GAP : TM_SD_GAP];
        c->busy_ps = t[k ? TM_INT_WRITE : TM_SD_WRITE];
        c->busy_sector_ps = t[k ? TM_INT_WRITE_SECTOR : TM_SD_WRITE_SECTOR];
        c->long_ps = t[k ? TM_INT_PAUSE : TM_SD_PAUSE];
        c->long_every = (uint32_t)t[k ? TM_INT_PAUSE_EVERY : TM_SD_PAUSE_EVERY];
        c->tidy_after = k ? (uint32_t)t[TM_INT_TIDY_AFTER] : 0;
        c->tidy_ps = t[TM_INT_TIDY];
        c->rest_ps = t[TM_INT_TIDY_REST];
        c->long_seed = (uint32_t)t[k ? TM_INT_PAUSE_SEED : TM_SD_PAUSE_SEED];
    }
}
