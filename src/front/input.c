/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Input script format (one command per line, # comments; times in s / ms / us,
 * absolute from the start of the run):
 *   1.5s press A          press a key (right up left down function play b a power)
 *   1.6s release A
 *   2s   tap play         press, release 100 ms later (or "tap play 300ms")
 *   3s   wheel +5         volume wheel steps (+ up, - down); `wheel +5 200ms`: 200 ms per detent (default 20)
 *   4s   vbus on          also: headphone_35 / headphone_44 / microsd on|off
 *   4s   microsd hang   the card stops answering though still inserted; `microsd ok`: answers again (after an init)
 *   4s   microsd bad_crc 3     the next 3 data blocks read from the card arrive damaged (CRC error; default 1)
 *   4s   microsd no_start 3    ... do not arrive: no start bit, the transfer ends there
 *   4s   microsd unreadable next 3   the next 3 sectors the firmware reads can't be read any more, until it writes them (default 1);
 *                             `unreadable 8192-8199`: these; `unreadable none`: all can again. `internal`: the internal flash
 *   4s   microsd read_fails 3   the next 3 attempts to read a sector fail (default 1), then it works again
 *   4s   microsd write_fails 3  the next 3 sectors written are lost (default 1): the card takes the data, then reports an error
 *   4s   microsd read_only  the card protects itself: every write is lost, with an error; `read_only off`
 *   4s   dmac1 3 stuck disable 20ms   DMA channel 3 runs on when it is disabled, for 20 ms (none: until the controller is
 *                             reset); `suspend`: it ignores being suspended; `both` (default)
 *   4s   dmac1 3 stall 20ms    DMA channel 3 moves nothing for 20 ms (none: until the controller is reset)
 *   4s   irq dmac1 lose 2      the next 2 interrupts of that line which the firmware waits for never arrive (default 1); a
 *                              number or a name (irq_name); `irq dmac1 raise`: one arrives without a cause
 *   4s   i2c0 nak 3            the next 3 chips addressed on I2C0 don't answer (default 1)
 *   0s   hifiacc stall 300     the FLAC / ALAC / APE block's 300th run since power-on takes its input but gives no output and never
 *                              reports the end, until the run is stopped or the block reset through the CRU [assumed: how a real
 *                              stall ends isn't known]; later runs work. `hifiacc stall 300 always`: every run from that one on
 *   4s   dac pdn_done never     the DAC never reports that it has powered down; `late 50ms`: so much later; `normal`. The same for
 *                              `xtal_ready`, its crystal. Only the report: it does power down, and plays
 *   4s   set storage.microsd.read x5   change a timing from here on (--list-timings; xN = N times the AP30's; `default`)
 *   4s   microsd write_pause 95ms   the next write command to the card keeps it busy for so long (`internal write_pause`:
 *                             the internal flash); at most 10 s
 *   5s   battery 3600     battery voltage in mV, from now on
 *   6s   battery 3300 60s linear change from the voltage at 6 s to 3300 mV over 60 s (10 ms steps)
 *   6s   charger done     the charger has stopped though there is USB power (battery full, too hot or cold, a fault); `charging`
 *   8s   bluetooth play   a button on the headphones (play, next, previous); on / off: they are switched on / off
 *   8s   bluetooth send CV1    the Bluetooth module sends these bytes (\xNN for others) at that moment, in any state
 *   7s   reset            a system reset as the watchdog's: RAM and the PMU's scratch registers keep their contents
 *   7s   reset firmware   as if the firmware restarted the player itself (SYSRESETREQ): clocks, pins and timers stay as they are, too
 *   8s   power_cut        the supply fails and comes back at once: RAM is lost, the firmware boots anew
 *   9s   dump out.png     panel picture (296x240 PNG)
 *   10s  quit
 * Waiting instead of a time. A wait begins when the lines above it are done; times after it are written +T, from the moment
 * it ended. The last word is the limit: when it passes, the run ends with exit status 7.
 *   wait uart "ready" 5s      a text in what a UART sends, as the log shows it (uart1 ... : that one only), since the last wait
 *   wait screen menu.png 5s   the panel shows this picture (296x240 PNG); its transparent pixels don't count. It can be
 *                             one that this script dumps further up
 *   wait change 1s            the picture is another one than before the last key or command
 *   wait still 500ms 10s      the picture stays the same for 500 ms
 *   wait lit 2s / dark 90s    the backlight is on / off
 *   wait sound 5s             the DAC puts out something audible after the last key or command
 *   wait silence 1s 300s      nothing audible for 1 s
 *   +200ms tap a
 * When the firmware powers the player off, a headless run goes on if the script still presses Power or connects USB
 * power: that starts the player again, as on the device.
 */
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include "../storage/sdcard.h"
#include "input.h"
#include "../board/board.h"
#include "../board/btmodule.h"
#include "../board/cs43198.h"
#include "../board/panel.h"
#include "../cpu/cpu.h"
#include "../util/png.h"
#include "../util/toml.h"

static const struct { const char *name, *help; } actions[A_COUNT] = {
    { "right", "D-pad right" }, { "up", "D-pad up" }, { "left", "D-pad left" }, { "down", "D-pad down" },
    { "function", "Function (left pill)" }, { "play", "Play (right pill)" }, { "b", "B" }, { "a", "A" },
    { "power", "Power / wheel push" }, { "wheel_up", "wheel: volume up" }, { "wheel_down", "wheel: volume down" },
    { "vbus", "USB power on/off" }, { "headphone_35", "3.5 mm plug in/out" }, { "headphone_44", "4.4 mm plug in/out" },
    { "microsd", "microSD in/out" }, { "help", "this help" }, { "mask", "glass mask" }, { "lines", "outline lines" },
    { "status", "status line" }, { "computer", "is the computer fast enough?" },
    { "pause", "pause" }, { "screenshot", "screenshot (PNG)" },
    { "record", "record the screen (animated GIF) on / off" },
    { "save_session", "save what was pressed so far as a script" }, { "save_state", "save state (quick slot)" },
    { "load_state", "load state (quick slot)" }, { "quit", "quit" },
};

const char *action_name(action_t a) { return a < A_COUNT ? actions[a].name : "?"; }
const char *action_help(action_t a) { return a < A_COUNT ? actions[a].help : "?"; }

int action_from_name(const char *name)
{
    for (int i = 0; i < A_COUNT; i++)
        if (!strcasecmp(actions[i].name, name)) return i;
    return -1;
}

void input_apply(soc_t *s, action_t a, bool down)
{
    board_t *b = s->board;
    if (a <= A_POWER) { board_key(b, (ap30_key_t)a, down); return; }
    if (!down) return;
    switch (a) {
    case A_WHEEL_UP: board_wheel(b, 1); break;
    case A_WHEEL_DOWN: board_wheel(b, -1); break;
    case A_VBUS: board_set_vbus(b, !board_vbus(b)); emu_log(s->emu, LOG_INFO, "input: USB power %s", board_vbus(b) ? "on" : "off"); break;
    case A_HP35: board_set_headphone(b, 0, !board_headphone(b, 0)); emu_log(s->emu, LOG_INFO, "input: 3.5 mm %s", board_headphone(b, 0) ? "in" : "out"); break;
    case A_HP44: board_set_headphone(b, 1, !board_headphone(b, 1)); emu_log(s->emu, LOG_INFO, "input: 4.4 mm %s", board_headphone(b, 1) ? "in" : "out"); break;
    case A_MICROSD: board_set_sd(b, !board_sd(b)); emu_log(s->emu, LOG_INFO, "input: microSD %s", board_sd(b) ? "in" : "out"); break;
    default: break;
    }
}

/* ---- configuration ---------------------------------------------------------------------- */
void config_defaults(config_t *c)
{
    memset(c, 0, sizeof *c);
    static const struct { action_t a; const char *k[BIND_MAX]; } d[] = {
        { A_RIGHT, { "Right" } }, { A_UP, { "Up" } }, { A_LEFT, { "Left" } }, { A_DOWN, { "Down" } },
        { A_FUNCTION, { "Tab" } }, { A_PLAY, { "Space" } }, { A_B, { "Z" } }, { A_A, { "X" } },
        { A_POWER, { "P", "W" } }, { A_WHEEL_UP, { "PageUp", "MouseWheelUp" } },
        { A_WHEEL_DOWN, { "PageDown", "MouseWheelDown" } }, { A_VBUS, { "F5" } }, { A_HP35, { "F6" } },
        { A_HP44, { "F7" } }, { A_MICROSD, { "F8" } }, { A_HELP, { "F1" } }, { A_MASK, { "F2" } },
        { A_LINES, { "F3" } }, { A_STATUS, { "F4" } }, { A_COMPUTER, { "C" } }, { A_PAUSE, { "F9" } }, { A_SCREENSHOT, { "F12" } },
        { A_RECORD, { "R" } }, { A_SAVE_SESSION, { "S" } }, { A_SAVE_STATE, { "F11" } },
        { A_LOAD_STATE, { "F10" } }, { A_QUIT, { "Escape" } },
    };
    for (unsigned i = 0; i < sizeof d / sizeof d[0]; i++)
        for (int k = 0; k < BIND_MAX && d[i].k[k]; k++)
            snprintf(c->binds[d[i].a][k], sizeof c->binds[0][0], "%s", d[i].k[k]);
    c->zoom = 3;
    c->speed = 1.0;
    c->battery_mv = 3950;
    c->dac_hp = -1;
}

/* "none" | "3.5" | "4.4" -> -1 / 0 / 1; -2 if invalid */
int config_dac_hp(const char *v)
{
    return !strcmp(v, "none") ? -1 : !strcmp(v, "3.5") ? 0 : !strcmp(v, "4.4") ? 1 : -2;
}

int config_load(config_t *c, const char *path, bool optional, char *err, int errlen)
{
    FILE *f = fopen(path, "rb");
    if (!f) {
        if (optional) return 0;
        snprintf(err, (size_t)errlen, "%s: cannot open", path);
        return -1;
    }
    static char text[65536];
    size_t n = fread(text, 1, sizeof text - 1, f);
    fclose(f);
    text[n] = 0;
    static toml_t t;
    char e2[160];
    if (toml_parse(&t, text, e2, sizeof e2)) { snprintf(err, (size_t)errlen, "%s: %s", path, e2); return -1; }
    for (int i = 0; i < t.n; i++) {
        const toml_entry_t *en = &t.e[i];
        if (!strcmp(en->table, "keys")) {
            int a = action_from_name(en->key);
            if (a < 0) { snprintf(err, (size_t)errlen, "%s: [keys] %s: unknown action", path, en->key); return -1; }
            memset(c->binds[a], 0, sizeof c->binds[a]);
            if (en->type == 's') snprintf(c->binds[a][0], sizeof c->binds[0][0], "%s", en->str);
            else if (en->type == 'a')
                for (int k = 0; k < en->nitems && k < BIND_MAX; k++)
                    snprintf(c->binds[a][k], sizeof c->binds[0][0], "%s", en->items[k]);
            else { snprintf(err, (size_t)errlen, "%s: [keys] %s: expected a key name or a list", path, en->key); return -1; }
        } else if (!strcmp(en->table, "window")) {
            if (!strcmp(en->key, "zoom") && en->type == 'i') c->zoom = (unsigned)en->num;
            else if (!strcmp(en->key, "mask") && en->type == 'b') c->mask = en->num;
            else if (!strcmp(en->key, "lines") && en->type == 'b') c->lines = en->num;
            else if (!strcmp(en->key, "speed_percent") && en->type == 'i') c->speed = (double)en->num / 100.0;
            else goto unknown;
        } else if (!strcmp(en->table, "board")) {
            if (!strcmp(en->key, "battery_mv") && en->type == 'i') c->battery_mv = (unsigned)en->num;
            else if (!strcmp(en->key, "vbus") && en->type == 'b') c->vbus = en->num;
            else if (!strcmp(en->key, "headphone_35") && en->type == 'b') c->hp35 = en->num;
            else if (!strcmp(en->key, "headphone_44") && en->type == 'b') c->hp44 = en->num;
            else if (!strcmp(en->key, "microsd") && en->type == 'b') c->microsd = en->num;
            else if (!strcmp(en->key, "dac_hp_detect") && en->type == 's' && config_dac_hp(en->str) > -2)
                c->dac_hp = config_dac_hp(en->str);
            else goto unknown;
        } else if (!strcmp(en->table, "boot")) {     /* loader = "FILE" (from this file's folder), "flash" or "builtin" */
            if (strcmp(en->key, "loader") || en->type != 's') goto unknown;
            const char *slash = strrchr(path, '/');
#ifdef _WIN32
            const char *back = strrchr(path, '\\');
            if (back && (!slash || back > slash)) slash = back;
            bool whole = en->str[0] == '/' || en->str[0] == '\\' || (en->str[0] && en->str[1] == ':');
#else
            bool whole = en->str[0] == '/';
#endif
            bool word = !strcmp(en->str, "flash") || !strcmp(en->str, "builtin");
            int dir = whole || word || !slash ? 0 : (int)(slash - path + 1);
            snprintf(c->loader, sizeof c->loader, "%.*s%s", dir, path, en->str);
        } else if (!strcmp(en->table, "timing")) {   /* preset = "slow-card", set = ["storage.microsd.write=2ms"] */
            char why[200];
            uint64_t scratch[TM_COUNT];
            timing_defaults(scratch);
            if (!strcmp(en->key, "preset") && en->type == 's') {
                if (timing_preset(scratch, en->str, why, sizeof why)) goto timing;
                snprintf(c->tm_preset, sizeof c->tm_preset, "%s", en->str);
            } else if (!strcmp(en->key, "set") && en->type == 'a') {
                for (int k = 0; k < en->nitems; k++) {
                    if (timing_set_pair(scratch, en->items[k], why, sizeof why)) goto timing;
                    snprintf(c->tm_set[c->tm_n++], sizeof c->tm_set[0], "%s", en->items[k]);
                }
            } else goto unknown;
            continue;
timing:
            snprintf(err, (size_t)errlen, "%s: [timing] %s", path, why);
            return -1;
        } else {
unknown:
            snprintf(err, (size_t)errlen, "%s: [%s] %s: unknown setting or wrong type", path, en->table, en->key);
            return -1;
        }
    }
    return 0;
}

void config_write(const config_t *c, FILE *f)
{
    fprintf(f, "# ap30emu configuration (defaults). Key names are SDL key names; MouseWheelUp / MouseWheelDown\n"
               "# bind the mouse wheel. Up to %d keys per action.\n\n[keys]\n", BIND_MAX);
    for (int a = 0; a < A_COUNT; a++) {
        fprintf(f, "%-13s = [", action_name((action_t)a));
        for (int k = 0; k < BIND_MAX && c->binds[a][k][0]; k++)
            fprintf(f, "%s\"%s\"", k ? ", " : "", c->binds[a][k]);
        fprintf(f, "]    # %s\n", action_help((action_t)a));
    }
    fprintf(f, "\n[window]\nzoom = %u\nmask = %s\nlines = %s\nspeed_percent = %d\n", c->zoom, c->mask ? "true" : "false",
            c->lines ? "true" : "false", (int)(c->speed * 100));
    if (*c->loader) fprintf(f, "\n[boot]\nloader = \"%s\"\n", c->loader);
    else fprintf(f, "\n# [boot]\n# loader = \"FILE\"    # run this boot loader at every start, as --loader does\n");
    fprintf(f, "\n[board]\nbattery_mv = %u\nvbus = %s\nheadphone_35 = %s\nheadphone_44 = %s\nmicrosd = %s\n",
            c->battery_mv, c->vbus ? "true" : "false", c->hp35 ? "true" : "false", c->hp44 ? "true" : "false",
            c->microsd ? "true" : "false");
    fprintf(f, "dac_hp_detect = \"%s\"    # jack wired to the DAC's HP_DETECT pin (unknown on the AP30): none, 3.5, 4.4\n",
            c->dac_hp < 0 ? "none" : c->dac_hp ? "4.4" : "3.5");
}

/* ---- input scripts ------------------------------------------------------------------------- */
/* an interrupt line [TRM table 2-1], by number or by the name of its block; -1: neither */
static int irq_from_name(const char *n)
{
    static const struct { const char *name; int line; } T[] = {
        { "internal", 3 }, { "microsd", 4 }, { "usb", 5 }, { "dmac1", 6 }, { "adc", 20 }, { "uart5", 21 }, { "uart4", 22 }, { "uart3", 23 },
        { "uart2", 24 }, { "uart1", 25 }, { "uart0", 26 }, { "i2c2", 29 }, { "i2c1", 30 }, { "i2c0", 31 }, { "i2s1", 32 }, { "dmac2", 40 } };
    for (unsigned i = 0; i < sizeof T / sizeof T[0]; i++) if (!strcmp(n, T[i].name)) return T[i].line;
    char *e;
    long v = strtol(n, &e, 10);
    return *n >= '0' && *n <= '9' && !*e && v < IRQ_LINES ? (int)v : -1;
}

enum { S_PRESS, S_RELEASE, S_WHEEL, S_SET, S_DUMP, S_QUIT, S_BATTERY, S_CHARGER, S_HANG, S_SDFAULT, S_WPAUSE, S_TIMING, S_RESET, S_BT, S_SWAP, S_STICK, S_IRQ, S_DEAF, S_DAC, S_HIFI, S_CARD, S_WAIT };
enum { C_NEXT, C_RANGE, C_NONE, C_WRITES, C_READS, C_READ_ONLY };
enum { W_UART, W_SCREEN, W_CHANGE, W_STILL, W_LIT, W_DARK, W_SOUND, W_SILENCE, W_COUNT };
static const char *const wait_name[W_COUNT] = { "uart", "screen", "change", "still", "lit", "dark", "sound", "silence" };
#define PIXELS (SCREEN_W * SCREEN_H)
#define TEXT_MAX 219

typedef struct sitem {
    emu_time_t t;
    int kind, action, arg;
    emu_time_t dur;                              /* S_BATTERY: ramp length (0 = a step); S_WAIT: the limit */
    emu_time_t hold;                             /* S_WAIT still, silence: for how long */
    unsigned part, line;                         /* the lines up to a wait are one part; a wait is its part's last item */
    uint32_t *pic;                               /* S_WAIT screen */
    char path[220];                              /* as long as a word of the script */
} sitem_t;

typedef struct { char s[2 * TEXT_MAX + 2]; unsigned n; } textbuf_t;

struct script {
    sitem_t *items;
    unsigned n, cap, next;
    event_t ev;
    soc_t *soc;
    emu_time_t t0;                               /* the start, or the end of the last wait */
    bool quit, end_quits;
    /* waits */
    unsigned waits, waited;
    const sitem_t *w;                            /* this part's wait, already looked for before it begins */
    bool waiting, seen, acted;                   /* seen: its text or change has come; acted: after a key or command */
    event_t poll_ev;
    emu_time_t wait_t0, seen_t, act_t, since;    /* act_t: the last command that isn't a release */
    uint32_t ref[PIXELS], cur[PIXELS];           /* pictures */
    uint64_t audible;
    bool dark_said;
    /* UART texts */
    textbuf_t all[6], part[6];                   /* for the expectations; for the waits */
    struct late { emu_time_t t; uint8_t port; char c; } late[4096];   /* came after a wait's text and before the wait's end: for the next one */
    unsigned nlate;
    struct expect { char *text; bool never, seen; } *ex;
    unsigned nex;
    char failed[400];
    event_t ramp_ev;                             /* battery ramp: 10 ms steps */
    emu_time_t ramp_t0, ramp_t1;
    unsigned ramp_from, ramp_to;
};

static bool parse_time(const char *s, emu_time_t *out)
{
    char *end;
    double v = strtod(s, &end);
    if (end == s || v < 0) return false;
    double mul = (double)PS_PER_S;
    if (!strcmp(end, "ms")) mul = (double)PS_PER_MS;
    else if (!strcmp(end, "us")) mul = (double)PS_PER_US;
    else if (*end && strcmp(end, "s")) return false;
    *out = (emu_time_t)(v * mul + 0.5);
    return true;
}

/* "CP00\x0D" to bytes, in place; their number, 0 = an escape that isn't one */
static unsigned unescape(char *s)
{
    unsigned n = 0;
    for (const char *p = s; *p; n++) {
        if (*p != '\\') { s[n] = *p++; continue; }
        char h[3] = { 0 }, *e;
        if (p[1] != 'x' || !p[2] || !p[3]) return 0;
        h[0] = p[2]; h[1] = p[3];
        if (!strchr("0123456789abcdefABCDEF", h[0])) return 0;
        unsigned long v = strtoul(h, &e, 16);
        if (*e) return 0;
        s[n] = (char)v;
        p += 4;
    }
    return n;
}

static void add(script_t *sc, sitem_t it)
{
    if (sc->n == sc->cap) {
        sc->cap = sc->cap ? 2 * sc->cap : 32;
        sc->items = realloc(sc->items, sc->cap * sizeof *sc->items);
    }
    sc->items[sc->n++] = it;
}

static int cmp_item(const void *a, const void *b)
{
    const sitem_t *x = a, *y = b;
    if (x->part != y->part) return x->part < y->part ? -1 : 1;
    if ((x->kind == S_WAIT) != (y->kind == S_WAIT)) return x->kind == S_WAIT ? 1 : -1;
    return x->t != y->t ? (x->t < y->t ? -1 : 1) : x->line < y->line ? -1 : x->line > y->line;
}

/* what follows "wait" on a line; false = not understood, or *why says more */
static bool parse_wait(const script_t *sc, sitem_t *it, char *p, const char **why)
{
    char what[16] = "", w[3][220] = { "", "", "" };
    int used = 0;
    if (sscanf(p, "%15s%n", what, &used) != 1) return false;
    p += used;
    int k = 0;
    it->kind = S_WAIT;
    it->arg = -1;
    if (!strncmp(what, "uart", 4) && what[4] >= '0' && what[4] <= '5' && !what[5]) { it->arg = what[4] - '0'; what[4] = 0; }
    while (k < W_COUNT && strcmp(what, wait_name[k])) k++;
    if (k == W_COUNT) return false;
    it->action = k;
    if (k == W_UART) {
        char *a = strchr(p, '"'), *b = a ? strrchr(p, '"') : 0;
        if (!a || b <= a + 1 || strspn(p, " \t") != (size_t)(a - p) || b - a - 1 > TEXT_MAX) return false;
        snprintf(it->path, sizeof it->path, "%.*s", (int)(b - a - 1), a + 1);
        p = b + 1;
    }
    int n = sscanf(p, "%219s %219s %219s", w[0], w[1], w[2]), i = 0;
    if (k == W_SCREEN) {
        if (n < 1) return false;
        memcpy(it->path, w[i], sizeof it->path);
        i++;
    } else if (k == W_STILL || k == W_SILENCE) {
        if (n < 1 || !parse_time(w[i++], &it->hold) || !it->hold) return false;
    }
    if (n <= i) { *why = "a wait needs a limit, such as 5s, as its last word"; return false; }
    if (n != i + 1 || !parse_time(w[i], &it->dur)) return false;
    if (it->hold && it->dur < it->hold) { *why = "the limit is shorter than the time it has to stay so"; return false; }
    if (k == W_SCREEN) {
        if (!(it->pic = malloc(PIXELS * sizeof *it->pic))) return false;
        for (unsigned j = 0; j < sc->n; j++)     /* written by this script: read when the wait begins */
            if (sc->items[j].kind == S_DUMP && !strcmp(sc->items[j].path, it->path)) { it->arg = 1; return true; }
        if ((*why = png_read(it->path, it->pic, SCREEN_W, SCREEN_H))) return false;
    }
    return true;
}

script_t *script_load(const char *path, char *err, int errlen)
{
    FILE *f = fopen(path, "r");
    if (!f) { snprintf(err, (size_t)errlen, "%s: cannot open", path); return 0; }
    script_t *sc = calloc(1, sizeof *sc);
    char line[300];
    int ln = 0;
    unsigned part = 0;
    emu_time_t last = 0;                         /* the latest time in this part */
    while (fgets(line, sizeof line, f)) {
        ln++;
        const char *why = 0;
        char first[8] = "";
        (void)sscanf(line, "%7s", first);
        bool wait = !strcmp(first, "wait"), quoted = false;
        for (char *h = line; *h; h++) {
            if (wait && *h == '"') quoted = !quoted;
            if (*h == '#' && !quoted) { *h = 0; break; }
        }
        char ts[32] = "", cmd[32] = "", a1[220] = "", a2[32] = "";
        int nf = sscanf(line, "%31s %31s %219s %31s", ts, cmd, a1, a2);
        if (nf <= 0) continue;
        sitem_t it = { .part = part, .line = (unsigned)ln };
        if (wait) {
            it.t = last;
            bool ok = parse_wait(sc, &it, strstr(line, "wait") + 4, &why);
            add(sc, it);                         /* first: script_free then frees its picture */
            if (!ok) goto bad;
            sc->waits++;
            part++;
            last = 0;
            continue;
        }
        bool plus = ts[0] == '+';
        if (nf >= 2 && !strcmp(cmd, "wait")) { why = "a wait has no time of its own: it begins when the lines above it are done"; goto bad; }
        if (nf < 2 || !parse_time(ts + plus, &it.t)) goto bad;
        if (part && !plus) { why = "after a wait, times count from its end: write +200ms"; goto bad; }
        unsigned n0 = sc->n;
        if (!strcmp(cmd, "press") || !strcmp(cmd, "release") || !strcmp(cmd, "tap")) {
            int a = action_from_name(a1);
            if (a < 0 || a > A_POWER) goto bad;
            it.action = a;
            it.kind = strcmp(cmd, "release") ? S_PRESS : S_RELEASE;
            add(sc, it);
            if (!strcmp(cmd, "tap")) {
                emu_time_t d = 100 * PS_PER_MS;
                if (nf >= 4 && !parse_time(a2, &d)) goto bad;
                it.kind = S_RELEASE;
                it.t += d;
                add(sc, it);
            }
        } else if (!strcmp(cmd, "wheel")) {
            char *e;
            it.arg = (int)strtol(a1, &e, 10);
            if (e == a1 || *e) goto bad;
            if (nf >= 4 && (!parse_time(a2, &it.dur) || !it.dur)) goto bad;   /* time per detent */
            it.kind = S_WHEEL;
            add(sc, it);
        } else if (!strcmp(cmd, "set")) {
            uint64_t scratch[TM_COUNT];
            timing_defaults(scratch);
            if (nf < 4 || strlen(a1) + strlen(a2) + 2 > sizeof it.path) goto bad;
            if (timing_set(scratch, a1, a2, err, errlen)) {
                char said[200];
                snprintf(said, sizeof said, "%s", err);
                snprintf(err, (size_t)errlen, "%s:%d: %s", path, ln, said);
                fclose(f);
                script_free(sc);
                return 0;
            }
            it.kind = S_TIMING;
            strcpy(it.path, a1);
            strcpy(it.path + strlen(a1) + 1, a2);
            add(sc, it);
        } else if (!strcmp(cmd, "dmac1") || !strcmp(cmd, "dmac2")) {
            char what[12] = "both", len[24] = "", more[2] = "";
            bool two = cmd[4] == '2';
            if (sscanf(line, "%*s %*s %*s %*s %11s %23s %1s", what, len, more) == 3 || (strcmp(a2, "stuck") && strcmp(a2, "stall"))) goto bad;
            if (a1[0] < '0' || a1[0] > (two ? '1' : '5') || a1[1]) goto bad;
            emu_time_t d = 0;
            bool stall = !strcmp(a2, "stall");
            if (stall && *len) goto bad;
            if (stall && nf >= 4 && sscanf(line, "%*s %*s %*s %*s %23s", len) == 1) strcpy(what, "both");
            if (*len && (!parse_time(len, &d) || !d)) goto bad;
            it.arg = stall ? DMAC_STALL : !strcmp(what, "suspend") ? DMAC_NO_SUSPEND : !strcmp(what, "disable") ? DMAC_NO_DISABLE :
                     !strcmp(what, "both") ? DMAC_NO_SUSPEND | DMAC_NO_DISABLE : 0;
            if (!it.arg) goto bad;
            it.kind = S_STICK;
            it.action = two << 4 | (a1[0] - '0');
            it.dur = d;
            add(sc, it);
        } else if (!strcmp(cmd, "hifiacc")) {
            char run[16] = "", how[8] = "", more[2] = "", *e;
            int k = sscanf(line, "%*s %*s %*s %15s %7s %1s", run, how, more);
            long n = strtol(run, &e, 10);
            if (strcmp(a1, "stall") || k < 1 || k > 2 || e == run || *e || n < 1 || n > 1000000000 || (k == 2 && strcmp(how, "always"))) goto bad;
            it.kind = S_HIFI;
            it.arg = (int)n;
            it.action = k == 2;
            add(sc, it);
        } else if (!strcmp(cmd, "dac")) {
            char len[24] = "", more[2] = "";
            bool late = !strcmp(a2, "late");
            if (strcmp(a1, "pdn_done") && strcmp(a1, "xtal_ready")) goto bad;
            if (!late && strcmp(a2, "never") && strcmp(a2, "normal")) goto bad;
            if (sscanf(line, "%*s %*s %*s %*s %23s %1s", len, more) > late) goto bad;
            if (late && (!parse_time(len, &it.dur) || !it.dur || it.dur > 1000 * PS_PER_S)) goto bad;
            if (a2[1] == 'e') it.dur = DAC_NEVER;
            it.kind = S_DAC;
            it.arg = a1[0] == 'p' ? DAC_PDN_DONE : DAC_XTAL_READY;
            add(sc, it);
        } else if (!strcmp(cmd, "irq") || (!strncmp(cmd, "i2c", 3) && cmd[3] >= '0' && cmd[3] <= '2' && !cmd[4])) {
            bool irq = cmd[1] == 'r', raise = irq && !strcmp(a2, "raise");
            char count[16] = "", len[24] = "", more[2] = "", *e;
            bool late = irq && !strcmp(a2, "late");
            if (irq && (it.action = irq_from_name(a1)) < 0) goto bad;
            if (!irq) it.action = cmd[3] - '0';
            if (strcmp(irq ? a2 : a1, irq ? raise ? "raise" : late ? "late" : "lose" : "nak")) goto bad;
            int k = late ? sscanf(line, "%*s %*s %*s %*s %23s %15s %1s", len, count, more) - 1 : irq ? sscanf(line, "%*s %*s %*s %*s %15s %1s", count, more) : sscanf(line, "%*s %*s %*s %15s %1s", count, more);
            if (k > 1 || (raise && k == 1)) goto bad;
            if (late && (!parse_time(len, &it.dur) || !it.dur || it.dur > 1000 * PS_PER_S)) goto bad;
            long n = k == 1 ? strtol(count, &e, 10) : 1;
            if ((k == 1 && (e == count || *e)) || n < 0 || n > 1000000) goto bad;
            it.kind = irq ? S_IRQ : S_DEAF;
            it.arg = raise ? -1 : (int)n;
            add(sc, it);
        } else if ((!strcmp(cmd, "microsd") || !strcmp(cmd, "internal")) &&
                   (!strcmp(a1, "unreadable") || !strcmp(a1, "write_fails") || !strcmp(a1, "read_fails") || !strcmp(a1, "read_only"))) {
            char count[24] = "", more[2] = "", *e = "";
            unsigned long long a = 1, z = 0;
            int k = sscanf(line, "%*s %*s %*s %*s %23s %1s", count, more);
            const char *num = count;
            if (k > 1) goto bad;
            bool fails = strstr(a1, "_fails");
            if (!strcmp(a1, "read_only")) {
                if (*count || (*a2 && strcmp(a2, "off"))) goto bad;
                it.arg = C_READ_ONLY;
                a = !*a2;
            } else if (fails || !strcmp(a2, "next")) {
                if (fails) { if (*count) goto bad; num = a2; }
                it.arg = !fails ? C_NEXT : a1[0] == 'w' ? C_WRITES : C_READS;
                if (*num && (*num < '0' || *num > '9')) goto bad;
                if (*num) a = strtoull(num, &e, 10);
                if (*e || a > 1000000) goto bad;
            } else {
                if (*count) goto bad;
                it.arg = C_RANGE;
                if (!strcmp(a2, "none")) it.arg = C_NONE;
                else {
                    if (*a2 < '0' || *a2 > '9') goto bad;
                    a = z = strtoull(a2, &e, 10);
                    if (*e == '-' && e[1] >= '0' && e[1] <= '9') z = strtoull(e + 1, &e, 10);
                    if (*e || z < a || z - a >= SDCARD_BAD) goto bad;
                }
            }
            it.kind = S_CARD;
            it.action = cmd[0] == 'i';
            it.dur = a;                          /* a count, or the first sector and in hold the last */
            it.hold = z;
            add(sc, it);
        } else if ((!strcmp(cmd, "microsd") || !strcmp(cmd, "internal")) && !strcmp(a1, "write_pause")) {
            emu_time_t d = 0;
            if (nf < 4 || !parse_time(a2, &d) || d < PS_PER_US || d > 10 * PS_PER_S) goto bad;
            it.kind = S_WPAUSE;
            it.action = cmd[0] == 'i';
            it.dur = d;
            add(sc, it);
        } else if (!strcmp(cmd, "vbus") || !strcmp(cmd, "headphone_35") || !strcmp(cmd, "headphone_44") ||
                   !strcmp(cmd, "microsd")) {
            if (!strcmp(cmd, "microsd") && (!strcmp(a1, "bad_crc") || !strcmp(a1, "no_start"))) {
                char *e;
                long n = nf >= 4 ? strtol(a2, &e, 10) : 1;
                if ((nf >= 4 && (e == a2 || *e)) || n < 0 || n > 1000000) goto bad;
                it.kind = S_SDFAULT;
                it.action = !strcmp(a1, "no_start");
                it.arg = (int)n;
                add(sc, it);
                goto added;
            }
            bool sd = !strcmp(cmd, "microsd"), hang = sd && !strcmp(a1, "hang"), ok = sd && !strcmp(a1, "ok");
            if (sd && !strcmp(a1, "swap")) { it.kind = S_SWAP; add(sc, it); goto added; }
            if (strcmp(a1, "on") && strcmp(a1, "off") && !hang && !ok) goto bad;
            it.kind = hang || ok ? S_HANG : S_SET;
            it.action = action_from_name(cmd);
            it.arg = hang || !strcmp(a1, "on");
            add(sc, it);
        } else if (!strcmp(cmd, "bluetooth")) {
            static const char *const what[] = { "play", "next", "previous", "on", "off", "send" };
            int k = 0;
            while (k < 6 && strcmp(a1, what[k])) k++;
            if (k == 6) goto bad;
            if (k == 5) {
                if (sscanf(line, "%*s %*s %*s %219s", it.path) != 1) goto bad;
                unsigned n = unescape(it.path);
                if (!n || n > BT_FRAME) goto bad;
                it.action = (int)n;
            }
            it.kind = S_BT;
            it.arg = k;
            add(sc, it);
        } else if (!strcmp(cmd, "battery") && nf >= 3) {
            char *e;
            long mv = strtol(a1, &e, 10);
            if (e == a1 || *e || mv < 0 || mv > 5000) goto bad;
            it.kind = S_BATTERY;
            it.arg = (int)mv;
            if (nf >= 4 && !parse_time(a2, &it.dur)) goto bad;
            add(sc, it);
        } else if (!strcmp(cmd, "charger")) {
            if (strcmp(a1, "charging") && strcmp(a1, "done")) goto bad;
            it.kind = S_CHARGER;
            it.arg = !strcmp(a1, "done");
            add(sc, it);
        } else if (!strcmp(cmd, "dump") && nf >= 3) {
            it.kind = S_DUMP;
            snprintf(it.path, sizeof it.path, "%s", a1);
            add(sc, it);
        } else if (!strcmp(cmd, "reset") || !strcmp(cmd, "power_cut")) {
            if (nf >= 3 && (cmd[0] == 'p' || strcmp(a1, "firmware"))) goto bad;
            it.kind = S_RESET;
            it.arg = cmd[0] == 'p' ? 1 : nf >= 3 ? 2 : 0;
            add(sc, it);
        } else if (!strcmp(cmd, "quit")) {
            it.kind = S_QUIT;
            add(sc, it);
        } else {
            goto bad;
        }
added:
        for (; n0 < sc->n; n0++) if (sc->items[n0].t > last) last = sc->items[n0].t;
        continue;
bad:
        if (why) snprintf(err, (size_t)errlen, "%s:%d: %s%s%s", path, ln, it.kind == S_WAIT && it.pic ? it.path : "",
                          it.kind == S_WAIT && it.pic ? ": " : "", why);
        else snprintf(err, (size_t)errlen, "%s:%d: not understood: %s", path, ln, line);
        fclose(f);
        script_free(sc);
        return 0;
    }
    fclose(f);
    qsort(sc->items, sc->n, sizeof *sc->items, cmp_item);
    return sc;
}

static void ramp_tick(emu_t *e, void *arg)
{
    script_t *sc = arg;
    board_t *b = sc->soc->board;
    if (e->now >= sc->ramp_t1) { board_set_battery_mv(b, sc->ramp_to); return; }
    double f = (double)(e->now - sc->ramp_t0) / (double)(sc->ramp_t1 - sc->ramp_t0);
    board_set_battery_mv(b, (unsigned)((double)sc->ramp_from + f * ((double)sc->ramp_to - (double)sc->ramp_from) + 0.5));
    emu_time_t next = e->now + 10 * PS_PER_MS;
    event_schedule(e, &sc->ramp_ev, next < sc->ramp_t1 ? next : sc->ramp_t1);
}

static void run_item(script_t *sc, const sitem_t *it)
{
    soc_t *s = sc->soc;
    board_t *b = s->board;
    switch (it->kind) {
    case S_PRESS:
        if (board_backlight(b)) sc->dark_said = false;
        else if (it->action != A_POWER && !sc->dark_said && !board_powered_off(b)) {
            emu_log(s->emu, LOG_INFO, "script: %s pressed while the screen is dark", action_name((action_t)it->action));
            sc->dark_said = true;
        }
        if (s->emu->fig.key) s->emu->fig.key(s->emu->fig.key_arg);
        board_key(b, (ap30_key_t)it->action, true);
        break;
    case S_RELEASE: board_key(b, (ap30_key_t)it->action, false); break;
    case S_WHEEL:
        if (s->emu->fig.key) s->emu->fig.key(s->emu->fig.key_arg);
        board_wheel_timed(b, it->arg, it->dur); break;
    case S_SET:
        if (it->action == A_VBUS) board_set_vbus(b, it->arg);
        else if (it->action == A_HP35) board_set_headphone(b, 0, it->arg);
        else if (it->action == A_HP44) board_set_headphone(b, 1, it->arg);
        else if (it->action == A_MICROSD) board_set_sd(b, it->arg);
        break;
    case S_BT:
        if (it->arg == 5) bt_send(board_bluetooth(b), it->path, (unsigned)it->action);
        else if (it->arg < 3) bt_remote(board_bluetooth(b), (bt_remote_t)it->arg);
        else bt_set_away(board_bluetooth(b), it->arg == 4);
        break;
    case S_SWAP:
        if (board_swap_sd(b)) emu_log(s->emu, LOG_INFO, "script: the other microSD card is next");
        else emu_log(s->emu, LOG_WARN, "script: microsd swap needs --second-microsd, and the slot empty (microsd off)");
        break;
    case S_HANG:
        board_hang_sd(b, it->arg);
        emu_log(s->emu, LOG_INFO, "script: the microSD card %s", it->arg ? "stops answering" : "answers again");
        break;
    case S_WPAUSE:
        board_pause_write(b, it->action, it->dur);
        break;
    case S_TIMING: {
        uint64_t before[TM_COUNT];
        char msg[200];
        memcpy(before, s->emu->tm, sizeof before);
        (void)timing_set(s->emu->tm, it->path, it->path + strlen(it->path) + 1, msg, sizeof msg);   /* checked when read */
        timing_apply(s->emu);
        timing_log(s->emu, before, "script");
        break;
    }
    case S_STICK: {
        char t[40] = "until the controller is reset";
        if (it->dur) snprintf(t, sizeof t, "for %.3f ms", (double)it->dur / PS_PER_MS);
        dmac_stick(s, (unsigned)it->action >> 4, (unsigned)it->action & 15, (unsigned)it->arg, it->dur);
        if (it->arg == DMAC_STALL) emu_log(s->emu, LOG_INFO, "script: DMAC%d channel %d moves nothing, %s", (it->action >> 4) + 1, it->action & 15, t);
        else emu_log(s->emu, LOG_INFO, "script: DMAC%d channel %d ignores being %s, %s", (it->action >> 4) + 1, it->action & 15,
                it->arg == DMAC_NO_SUSPEND ? "suspended" : it->arg == DMAC_NO_DISABLE ? "disabled" : "suspended or disabled", t);
        break;
    }
    case S_IRQ: {
        core_t *c = s->emu->core;
        unsigned e = EXC_IRQ0 + (unsigned)it->action;
        if (it->dur) {
            c[0].irq_late[it->action] = (uint32_t)it->arg;
            c[0].irq_late_by[it->action] = it->dur;
            emu_log(s->emu, LOG_INFO, "script: the next %d interrupts %d arrive %.3f ms late", it->arg, it->action, (double)it->dur / (double)PS_PER_MS);
            break;
        }
        if (it->arg >= 0) {
            c[0].irq_lose[it->action] = (uint32_t)it->arg;
            emu_log(s->emu, LOG_INFO, "script: the next %d interrupts %d get lost", it->arg, it->action);
            break;
        }
        for (int k = 0; k < 2; k++) if (c[k].enabled[e]) cpu_set_pending(&c[k], e);
        emu_log(s->emu, LOG_INFO, "script: interrupt %d without a cause%s", it->action, c[0].enabled[e] || c[1].enabled[e] ? "" : ": no core has it enabled");
        break;
    }
    case S_CARD: {
        sdcard_t *c = s->card[it->action];
        const char *name = it->action ? "internal flash" : "microSD card";
        unsigned n = (unsigned)it->dur;
        if (!c) { emu_log(s->emu, LOG_WARN, "script: there is no %s", name); break; }
        if (it->arg == C_NEXT) {
            c->bad_next = n;
            emu_log(s->emu, LOG_INFO, "script: the next %u sectors read from the %s can't be read any more", n, name);
        } else if (it->arg == C_RANGE) {
            bool ok = sdcard_spoil(c, it->dur, it->hold);
            emu_log(s->emu, ok ? LOG_INFO : LOG_WARN, "script: sectors %llu to %llu of the %s can't be read any more%s", (unsigned long long)it->dur,
                    (unsigned long long)it->hold, name, ok ? "" : ", but not all: there are too many");
        } else if (it->arg == C_NONE) {
            c->nbad = c->bad_next = c->read_fails = 0;
            emu_log(s->emu, LOG_INFO, "script: every sector of the %s can be read again", name);
        } else if (it->arg == C_READS) {
            c->read_fails = n;
            emu_log(s->emu, LOG_INFO, "script: the next %u attempts to read a sector of the %s fail", n, name);
        } else if (it->arg == C_WRITES) {
            c->write_fails = n;
            emu_log(s->emu, LOG_INFO, "script: the next %u sectors written to the %s are lost", n, name);
        } else {
            c->read_only = n;
            emu_log(s->emu, LOG_INFO, "script: the %s %s", name, n ? "is read-only now" : "can be written again");
        }
        break;
    }
    case S_DEAF:
        i2c_deaf((unsigned)it->action, (uint32_t)it->arg);
        emu_log(s->emu, LOG_INFO, "script: the next %d chips addressed on I2C%d don't answer", it->arg, it->action);
        break;
    case S_HIFI: {
        uint32_t at;
        bool came;
        uint32_t runs = hifiacc_runs(&at, &came);
        hifiacc_stall((uint32_t)it->arg, it->action);
        emu_log(s->emu, LOG_INFO, "script: HIFIACC's run %d %s (%u so far)", it->arg, it->action ? "and every later one will stall" : "will stall", runs);
        break;
    }
    case S_DAC: {
        const char *bit = it->arg == DAC_PDN_DONE ? "PDN_DONE" : "XTAL_READY";
        board_fault_dac(b, it->arg, it->dur);
        if (!it->dur || it->dur == DAC_NEVER) emu_log(s->emu, LOG_INFO, "script: from now on the DAC's %s %s", bit, it->dur ? "doesn't come" : "comes as it should");
        else emu_log(s->emu, LOG_INFO, "script: from now on the DAC's %s comes %.3f ms late", bit, (double)it->dur / PS_PER_MS);
        break;
    }
    case S_SDFAULT:
        board_fault_sd(b, it->action, (unsigned)it->arg);
        emu_log(s->emu, LOG_INFO, "script: the next %d blocks read from the microSD card %s", it->arg,
                it->action ? "do not arrive" : "arrive damaged");
        break;
    case S_DUMP: {
        static uint32_t frame[SCREEN_W * SCREEN_H];
        board_render(b, emu_now(s->emu), frame);
        if (png_write(it->path, frame, SCREEN_W, SCREEN_H)) emu_log(s->emu, LOG_ERR, "script: cannot write %s", it->path);
        else emu_log(s->emu, LOG_INFO, "script: frame written to %s%s", it->path, board_backlight(b) ? "" : " (the screen is dark: this is the panel's memory)");
        break;
    }
    case S_QUIT: sc->quit = true; s->emu->stop = true; break;
    case S_RESET:
        if (board_powered_off(b)) emu_log(s->emu, LOG_INFO, "script: %s ignored, the player is off", it->arg == 1 ? "power_cut" : "reset");
        else if (it->arg == 1) emu_request_power_cycle(s->emu, "script: power_cut");
        else emu_request_reset(s->emu, it->arg ? "script: a SYSRESETREQ" : "script: reset");
        break;
    case S_CHARGER:
        board_set_charge_done(b, it->arg);
        emu_log(s->emu, LOG_INFO, "input: charger %s%s", it->arg ? "done" : "charging", board_vbus(b) ? "" : " (once there is USB power)");
        break;
    case S_BATTERY:
        event_cancel(s->emu, &sc->ramp_ev);      /* a new value replaces a ramp still running */
        if (!it->dur) {
            board_set_battery_mv(b, (unsigned)it->arg);
            emu_log(s->emu, LOG_INFO, "input: battery %u mV", (unsigned)it->arg);
            break;
        }
        sc->ramp_from = board_battery_mv(b);
        sc->ramp_to = (unsigned)it->arg;
        sc->ramp_t0 = emu_now(s->emu);
        sc->ramp_t1 = sc->ramp_t0 + it->dur;
        emu_log(s->emu, LOG_INFO, "input: battery %u -> %u mV over %.3f s", sc->ramp_from, sc->ramp_to,
                (double)it->dur / (double)PS_PER_S);
        ramp_tick(s->emu, sc);
        break;
    default: break;
    }
}

/* ---- waits ------------------------------------------------------------------------------------- */
static void picture(script_t *sc, uint32_t *to) { board_render(sc->soc->board, emu_now(sc->soc->emu), to); }

static void wait_char(script_t *sc, unsigned port, char c, emu_time_t t);
static void part_begin(script_t *sc)             /* sc->next is its first item */
{
    emu_time_t now = emu_now(sc->soc->emu);
    sc->t0 = sc->act_t = now;
    sc->waiting = sc->seen = sc->acted = false;
    memset(sc->part, 0, sizeof sc->part);
    unsigned i = sc->next;
    while (i < sc->n && sc->items[i].kind != S_WAIT) i++;
    sc->w = i < sc->n ? &sc->items[i] : 0;
    if (sc->w && sc->w->action == W_CHANGE) picture(sc, sc->ref);
    board_audio_frames(sc->soc->board, &sc->audible);
    unsigned n = sc->nlate;                      /* read faster than it is refilled */
    sc->nlate = 0;
    for (i = 0; i < n; i++) wait_char(sc, sc->late[i].port, sc->late[i].c, sc->late[i].t);
}

static void before_item(script_t *sc, const sitem_t *it)
{
    if (it->kind == S_RELEASE || it->kind == S_DUMP || !sc->w) return;
    sc->act_t = emu_now(sc->soc->emu);
    sc->acted = true;
    if (sc->w->action == W_CHANGE) {             /* looked for at once: a tap's release, and so the wait, comes later */
        picture(sc, sc->ref);
        sc->seen = false;
        event_schedule(sc->soc->emu, &sc->poll_ev, board_next_pass_end(sc->soc->board, sc->act_t + 1));
    }
    board_audio_frames(sc->soc->board, &sc->audible);
}

static void stop_failed(script_t *sc)
{
    emu_log(sc->soc->emu, LOG_ERR, "%s", sc->failed);
    sc->quit = true;
    sc->soc->emu->stop = true;
    emu_shrink_step(sc->soc->emu, sc->soc->emu->cur_core ? core_now(sc->soc->emu->cur_core) : sc->soc->emu->now);
}

static const char *wait_text(const sitem_t *w, char *s, size_t n)
{
    double hold = (double)w->hold / (double)PS_PER_S;
    if (w->action == W_UART) snprintf(s, n, "uart \"%s\"", w->path);
    else if (w->action == W_SCREEN) snprintf(s, n, "screen %s", w->path);
    else if (w->hold) snprintf(s, n, "%s %g s", wait_name[w->action], hold);
    else snprintf(s, n, "%s", wait_name[w->action]);
    return s;
}

/* is it so now? *found: since when */
static bool wait_true(script_t *sc, emu_time_t *found)
{
    const sitem_t *w = sc->w;
    board_t *b = sc->soc->board;
    emu_time_t now = emu_now(sc->soc->emu);
    uint64_t a;
    *found = now;
    switch (w->action) {
    case W_UART: *found = sc->seen_t; return sc->seen;
    case W_LIT: return !board_powered_off(b) && board_backlight(b) > 0;
    case W_DARK: return board_powered_off(b) || !board_backlight(b);
    case W_SOUND: board_audio_frames(b, &a); return a != sc->audible;
    case W_SILENCE:
        board_audio_frames(b, &a);
        if (a != sc->audible) { sc->audible = a; sc->since = now; }
        *found = sc->since;
        return now - sc->since >= w->hold;
    case W_SCREEN:
        picture(sc, sc->cur);
        for (unsigned i = 0; i < PIXELS; i++)
            if (w->pic[i] >> 31 && (w->pic[i] ^ sc->cur[i]) & 0xFFFFFF) return false;
        return true;
    case W_CHANGE:
        if (!sc->seen) {
            picture(sc, sc->cur);
            sc->seen = memcmp(sc->cur, sc->ref, PIXELS * sizeof *sc->cur) != 0;
            sc->seen_t = now;
        }
        *found = sc->seen_t;
        return sc->seen;
    default:
        picture(sc, sc->cur);
        if (memcmp(sc->cur, sc->ref, PIXELS * sizeof *sc->cur)) {
            memcpy(sc->ref, sc->cur, PIXELS * sizeof *sc->cur);
            sc->since = now;
        }
        *found = sc->since;
        return now - sc->since >= w->hold;
    }
}

static void wait_failed(script_t *sc)
{
    const sitem_t *w = sc->w;
    char t[300], more[120] = "";
    if (w->action == W_SCREEN) {                 /* where it differs */
        unsigned n = 0, x0 = SCREEN_W, x1 = 0, y0 = SCREEN_H, y1 = 0;
        for (unsigned i = 0; i < PIXELS; i++)
            if (w->pic[i] >> 31 && (w->pic[i] ^ sc->cur[i]) & 0xFFFFFF) {
                unsigned x = i % SCREEN_W, y = i / SCREEN_W;
                n++;
                if (x < x0) x0 = x;
                if (x > x1) x1 = x;
                if (y < y0) y0 = y;
                if (y > y1) y1 = y;
            }
        snprintf(more, sizeof more, ": %u pixels differ, in x %u to %u, y %u to %u", n, x0, x1, y0, y1);
    } else if (w->action != W_UART && w->action != W_LIT && w->action != W_DARK && w->action != W_SOUND && w->action != W_SILENCE &&
               !board_backlight(sc->soc->board)) snprintf(more, sizeof more, ": the screen is dark");
    snprintf(sc->failed, sizeof sc->failed, "script: line %u: waited %g s for %s, in vain%s", w->line,
             (double)w->dur / (double)PS_PER_S, wait_text(w, t, sizeof t), more);
    stop_failed(sc);
}

static void script_tick(emu_t *e, void *arg);
static void poll_tick(emu_t *e, void *arg)       /* while waiting */
{
    script_t *sc = arg;
    const sitem_t *w = sc->w;
    emu_time_t found, end = sc->wait_t0 + w->dur;
    if (!sc->waiting) {                          /* a change, before its wait begins */
        if (!wait_true(sc, &found)) event_schedule(e, &sc->poll_ev, board_next_pass_end(sc->soc->board, e->now + 1));
        return;
    }
    if (wait_true(sc, &found)) {
        char t[300];
        emu_log(e, LOG_INFO, "script: line %u: %s, %.6f s after %s", w->line, wait_text(w, t, sizeof t),
                found > sc->act_t ? (double)(found - sc->act_t) / (double)PS_PER_S : 0.0,
                sc->acted ? "the last key or command" : sc->waited ? "the wait before" : "the start");
        event_cancel(e, &sc->poll_ev);
        sc->waited++;
        sc->next++;
        part_begin(sc);
        script_tick(e, sc);
        return;
    }
    if (e->now >= end) { wait_failed(sc); return; }
    if (w->action == W_UART) { event_schedule(e, &sc->poll_ev, end); return; }    /* or when the text comes */
    bool pic = w->action == W_SCREEN || w->action == W_CHANGE || w->action == W_STILL;
    emu_time_t next = pic ? board_next_pass_end(sc->soc->board, e->now + 1) : e->now + PS_PER_MS;    /* whole pictures */
    if (w->hold && sc->since + w->hold < next) next = sc->since + w->hold;
    event_schedule(e, &sc->poll_ev, next < end ? next : end);
}

static void text_add(textbuf_t *b, char c)
{
    if (c == '\n') { b->n = 0; return; }
    if (b->n == sizeof b->s) { memmove(b->s, b->s + b->n - TEXT_MAX, TEXT_MAX); b->n = TEXT_MAX; }
    b->s[b->n++] = c;
}

static bool text_ends(const textbuf_t *b, const char *with)
{
    size_t l = strlen(with);
    return l <= b->n && !memcmp(b->s + b->n - l, with, l);
}

static void wait_char(script_t *sc, unsigned port, char c, emu_time_t t)
{
    const sitem_t *w = sc->w;
    if (!w || w->action != W_UART) return;
    if (sc->seen) {
        if (sc->nlate < sizeof sc->late / sizeof sc->late[0]) sc->late[sc->nlate++] = (struct late){ t, (uint8_t)port, c };
        return;
    }
    text_add(&sc->part[port], c);
    if (c == '\n' || (w->arg >= 0 && w->arg != (int)port) || !text_ends(&sc->part[port], w->path)) return;
    sc->seen = true;
    sc->seen_t = t;
    if (sc->waiting) event_schedule(sc->soc->emu, &sc->poll_ev, t);
}

static void script_text(void *arg, unsigned port, const char *s)
{
    script_t *sc = arg;
    emu_t *e = sc->soc->emu;
    emu_time_t t = e->cur_core ? core_now(e->cur_core) : e->now;
    for (; *s && port < 6; s++) {
        wait_char(sc, port, *s, t);
        if (!sc->nex) continue;
        text_add(&sc->all[port], *s);
        for (unsigned i = 0; i < sc->nex && *s != '\n'; i++) {
            struct expect *x = &sc->ex[i];
            if (x->seen || !text_ends(&sc->all[port], x->text)) continue;
            x->seen = true;
            if (x->never && !sc->failed[0]) {
                snprintf(sc->failed, sizeof sc->failed, "expectation: uart%u sent \"%s\" (--fail-text)", port, x->text);
                stop_failed(sc);
            }
        }
    }
}

static void script_tick(emu_t *e, void *arg)
{
    script_t *sc = arg;
    while (sc->next < sc->n && sc->t0 + sc->items[sc->next].t <= e->now + 1) {
        const sitem_t *it = &sc->items[sc->next];
        if (it->kind == S_WAIT) {
            sc->waiting = true;
            event_cancel(e, &sc->poll_ev);
            sc->wait_t0 = sc->since = e->now;
            if (it->action == W_STILL) picture(sc, sc->ref);
            const char *bad = it->action == W_SCREEN && it->arg == 1 ? png_read(it->path, it->pic, SCREEN_W, SCREEN_H) : 0;
            if (bad) {
                snprintf(sc->failed, sizeof sc->failed, "script: line %u: %s: %s", it->line, it->path, bad);
                stop_failed(sc);
                return;
            }
            poll_tick(e, sc);
            return;
        }
        before_item(sc, it);
        run_item(sc, it);
        sc->next++;
    }
    if (sc->next < sc->n)
        event_schedule(e, &sc->ev, sc->t0 + sc->items[sc->next].t);
    else if (sc->end_quits && !sc->quit) {
        emu_log(e, LOG_INFO, "script: done");
        sc->quit = e->stop = true;
    }
}

void script_start(script_t *sc, soc_t *s)
{
    sc->soc = s;
    sc->next = 0;
    event_init(&sc->ev, script_tick, sc);
    event_host(&sc->ev);                         /* not part of save states */
    event_init(&sc->poll_ev, poll_tick, sc);
    event_host(&sc->poll_ev);
    event_init(&sc->ramp_ev, ramp_tick, sc);
    event_host(&sc->ramp_ev);
    part_begin(sc);
    if (sc->waits || sc->nex) {
        s->emu->uart_text = script_text;
        s->emu->uart_text_arg = sc;
    }
    if (sc->n) event_schedule(s->emu, &sc->ev, sc->t0 + sc->items[0].t);
}

script_t *script_empty(void) { return calloc(1, sizeof(script_t)); }
bool script_decides_end(const script_t *sc)
{
    for (unsigned i = 0; sc && i < sc->n; i++)
        if (sc->items[i].kind == S_WAIT || sc->items[i].kind == S_QUIT) return true;
    return false;
}
void script_end_quits(script_t *sc) { sc->end_quits = true; }

bool script_expect(script_t *sc, const char *text, bool never)
{
    struct expect *x = *text && strlen(text) <= TEXT_MAX ? realloc(sc->ex, (sc->nex + 1) * sizeof *x) : 0;
    if (!x) return false;
    sc->ex = x;
    x[sc->nex] = (struct expect){ .text = malloc(strlen(text) + 1), .never = never };
    if (!x[sc->nex].text) return false;
    strcpy(x[sc->nex++].text, text);
    return true;
}

bool script_verdict(const script_t *sc, emu_t *e, unsigned figures, unsigned failed)
{
    static const script_t none;
    /* a fault that never came true: the run says nothing about it */
    for (int i = 0; i < IRQ_LINES; i++) {
        const core_t *c = e->core;
        for (int late = 0; late < 2; late++)
            if (late ? c[0].irq_late[i] : c[0].irq_lose[i])
                emu_log(e, LOG_WARN, "script: %u of the interrupts %d to %s never came%s", late ? c[0].irq_late[i] : c[0].irq_lose[i], i, late ? "delay" : "lose",
                    c[0].enabled[EXC_IRQ0 + i] || c[1].enabled[EXC_IRQ0 + i] ? "" : ": no core has it enabled now");
    }
    for (int k = 0; k < 2; k++) {
        const sdcard_t *c = e->soc->card[k];
        const char *name = k ? "internal flash" : "microSD card";
        if (c && c->bad_next + c->read_fails)
            emu_log(e, LOG_WARN, "script: %u of the reads from the %s to fail never came", c->bad_next + c->read_fails, name);
        if (c && c->write_fails) emu_log(e, LOG_WARN, "script: %u of the writes to the %s to fail never came", c->write_fails, name);
    }
    for (unsigned n = 0; n < 3; n++)
        if (i2c_deaf_left(n)) emu_log(e, LOG_WARN, "script: %u of the addresses on I2C%u to leave unanswered never came", i2c_deaf_left(n), n);
    uint32_t stall;
    bool came;
    uint32_t runs = hifiacc_runs(&stall, &came);
    if (stall && !came) emu_log(e, LOG_WARN, "script: HIFIACC's run %u to stall never came: there were %u", stall, runs);
    for (int i = 0; i < 2; i++) {
        const cs43198_t *d = board_dac(e->soc->board);
        if (d->hold[i] && !d->hold_used[i])
            emu_log(e, LOG_WARN, "script: the DAC's %s to hold back never came", i == DAC_PDN_DONE ? "PDN_DONE" : "XTAL_READY");
    }
    if (!sc) sc = &none;
    if (!sc->waits && !sc->nex && !figures) return true;
    bool ok = !sc->failed[0] && !failed;
    unsigned texts = 0;
    char fig[60] = "";
    if (figures) snprintf(fig, sizeof fig, ", %u of %u figures", figures - failed, figures);
    if (!sc->failed[0] && sc->waited < sc->waits) {
        const sitem_t *w = sc->w;
        char t[300];
        emu_log(e, LOG_ERR, "script: the run ended before the wait in line %u (%s) was over", w ? w->line : 0, w ? wait_text(w, t, sizeof t) : "?");
        ok = false;
    }
    for (unsigned i = 0; i < sc->nex; i++) {
        if (sc->ex[i].never) continue;
        texts += sc->ex[i].seen;
        if (sc->ex[i].seen) continue;
        emu_log(e, LOG_ERR, "expectation: no UART sent \"%s\" (--expect-text)", sc->ex[i].text);
        ok = false;
    }
    emu_log(e, ok ? LOG_INFO : LOG_ERR, "verdict: %s (%u of %u waits, %u expected texts%s%s)", ok ? "passed" : "FAILED", sc->waited, sc->waits,
            texts, fig, sc->failed[0] ? "; the reason is above" : "");
    return ok;
}

bool script_quit_requested(const script_t *sc) { return sc && sc->quit; }

bool script_powers_on(const script_t *sc)
{
    for (unsigned i = sc ? sc->next : 0; sc && i < sc->n; i++) {
        const sitem_t *it = &sc->items[i];
        if (it->kind == S_PRESS && it->action == A_POWER) return true;
        if (it->kind == S_SET && it->action == A_VBUS && it->arg) return true;
    }
    return false;
}

void script_free(script_t *sc)
{
    if (!sc) return;
    for (unsigned i = 0; i < sc->n; i++) free(sc->items[i].pic);
    for (unsigned i = 0; i < sc->nex; i++) free(sc->ex[i].text);
    free(sc->ex);
    free(sc->items);
    free(sc);
}
