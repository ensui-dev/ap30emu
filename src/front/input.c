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
 *   4s   set storage.microsd.read x5   change a timing from here on (--list-timings; xN = N times the AP30's; `default`)
 *   4s   microsd write_pause 95ms   the next write command to the card keeps it busy for so long (`internal write_pause`:
 *                             the internal flash); at most 10 s
 *   5s   battery 3600     battery voltage in mV, from now on
 *   6s   battery 3300 60s linear change from the voltage at 6 s to 3300 mV over 60 s (10 ms steps)
 *   8s   bluetooth play   a button on the headphones (play, next, previous); on / off: they are switched on / off
 *   8s   bluetooth send CV1    the Bluetooth module sends these bytes (\xNN for others) at that moment, in any state
 *   7s   reset            a system reset as the watchdog's: RAM and the PMU's scratch registers keep their contents
 *   8s   power_cut        the supply fails and comes back at once: RAM is lost, the firmware boots anew
 *   9s   dump out.png     panel picture (296x240 PNG)
 *   10s  quit
 * When the firmware powers the player off, a headless run goes on if the script still presses Power or connects USB
 * power: that starts the player again, as on the device.
 */
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include "input.h"
#include "../board/board.h"
#include "../board/btmodule.h"
#include "../board/panel.h"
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
    { "record", "record the screen (animated GIF) on / off" }, { "save_state", "save state (quick slot)" },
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
        { A_RECORD, { "R" } }, { A_SAVE_STATE, { "F11" } },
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
    fprintf(f, "\n[board]\nbattery_mv = %u\nvbus = %s\nheadphone_35 = %s\nheadphone_44 = %s\nmicrosd = %s\n",
            c->battery_mv, c->vbus ? "true" : "false", c->hp35 ? "true" : "false", c->hp44 ? "true" : "false",
            c->microsd ? "true" : "false");
    fprintf(f, "dac_hp_detect = \"%s\"    # jack wired to the DAC's HP_DETECT pin (unknown on the AP30): none, 3.5, 4.4\n",
            c->dac_hp < 0 ? "none" : c->dac_hp ? "4.4" : "3.5");
}

/* ---- input scripts ------------------------------------------------------------------------- */
enum { S_PRESS, S_RELEASE, S_WHEEL, S_SET, S_DUMP, S_QUIT, S_BATTERY, S_HANG, S_SDFAULT, S_WPAUSE, S_TIMING, S_RESET, S_BT, S_SWAP };

typedef struct sitem {
    emu_time_t t;
    int kind, action, arg;
    emu_time_t dur;                              /* S_BATTERY: ramp length (0 = a step) */
    char path[220];                              /* as long as a word of the script */
} sitem_t;

struct script {
    sitem_t *items;
    unsigned n, cap, next;
    event_t ev;
    soc_t *soc;
    emu_time_t t0;
    bool quit;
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
    return x->t < y->t ? -1 : x->t > y->t ? 1 : 0;
}

script_t *script_load(const char *path, char *err, int errlen)
{
    FILE *f = fopen(path, "r");
    if (!f) { snprintf(err, (size_t)errlen, "%s: cannot open", path); return 0; }
    script_t *sc = calloc(1, sizeof *sc);
    char line[300];
    int ln = 0;
    while (fgets(line, sizeof line, f)) {
        ln++;
        char *hash = strchr(line, '#');
        if (hash) *hash = 0;
        char ts[32] = "", cmd[32] = "", a1[220] = "", a2[32] = "";
        int nf = sscanf(line, "%31s %31s %219s %31s", ts, cmd, a1, a2);
        if (nf <= 0) continue;
        sitem_t it = { 0 };
        if (nf < 2 || !parse_time(ts, &it.t)) goto bad;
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
                char why[200];
                snprintf(why, sizeof why, "%s", err);
                snprintf(err, (size_t)errlen, "%s:%d: %s", path, ln, why);
                fclose(f);
                script_free(sc);
                return 0;
            }
            it.kind = S_TIMING;
            strcpy(it.path, a1);
            strcpy(it.path + strlen(a1) + 1, a2);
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
                continue;
            }
            bool sd = !strcmp(cmd, "microsd"), hang = sd && !strcmp(a1, "hang"), ok = sd && !strcmp(a1, "ok");
            if (sd && !strcmp(a1, "swap")) { it.kind = S_SWAP; add(sc, it); continue; }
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
        } else if (!strcmp(cmd, "dump") && nf >= 3) {
            it.kind = S_DUMP;
            snprintf(it.path, sizeof it.path, "%s", a1);
            add(sc, it);
        } else if (!strcmp(cmd, "reset") || !strcmp(cmd, "power_cut")) {
            it.kind = S_RESET;
            it.arg = !strcmp(cmd, "power_cut");
            add(sc, it);
        } else if (!strcmp(cmd, "quit")) {
            it.kind = S_QUIT;
            add(sc, it);
        } else {
            goto bad;
        }
        continue;
bad:
        snprintf(err, (size_t)errlen, "%s:%d: not understood: %s", path, ln, line);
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
    case S_PRESS: board_key(b, (ap30_key_t)it->action, true); break;
    case S_RELEASE: board_key(b, (ap30_key_t)it->action, false); break;
    case S_WHEEL: board_wheel_timed(b, it->arg, it->dur); break;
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
    case S_SDFAULT:
        board_fault_sd(b, it->action, (unsigned)it->arg);
        emu_log(s->emu, LOG_INFO, "script: the next %d blocks read from the microSD card %s", it->arg,
                it->action ? "do not arrive" : "arrive damaged");
        break;
    case S_DUMP: {
        static uint32_t frame[SCREEN_W * SCREEN_H];
        board_render(b, emu_now(s->emu), frame);
        if (png_write(it->path, frame, SCREEN_W, SCREEN_H)) emu_log(s->emu, LOG_ERR, "script: cannot write %s", it->path);
        else emu_log(s->emu, LOG_INFO, "script: frame written to %s", it->path);
        break;
    }
    case S_QUIT: sc->quit = true; s->emu->stop = true; break;
    case S_RESET:
        if (board_powered_off(b)) emu_log(s->emu, LOG_INFO, "script: %s ignored, the player is off", it->arg ? "power_cut" : "reset");
        else if (it->arg) emu_request_power_cycle(s->emu, "script: power_cut");
        else emu_request_reset(s->emu, "script: reset");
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

static void script_tick(emu_t *e, void *arg)
{
    script_t *sc = arg;
    while (sc->next < sc->n && sc->t0 + sc->items[sc->next].t <= e->now + 1)
        run_item(sc, &sc->items[sc->next++]);
    if (sc->next < sc->n)
        event_schedule(e, &sc->ev, sc->t0 + sc->items[sc->next].t);
}

void script_start(script_t *sc, soc_t *s)
{
    sc->soc = s;
    sc->t0 = emu_now(s->emu);
    sc->next = 0;
    event_init(&sc->ev, script_tick, sc);
    event_host(&sc->ev);                         /* not part of save states */
    event_init(&sc->ramp_ev, ramp_tick, sc);
    event_host(&sc->ramp_ev);
    if (sc->n) event_schedule(s->emu, &sc->ev, sc->t0 + sc->items[0].t);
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
    free(sc->items);
    free(sc);
}
