/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * AP30 board wiring:
 *  - POWERHOLD GPIO2_6: output high keeps the player on; driven low = power off.
 *  - Backlight GPIO2_4: GPIO output (high = on) or PWM0 ch0 (duty = off time).
 *  - Key ladder on SAR-ADC channel 1 (one key at a time; codes as measured on a
 *    device by a third party: Right ~0, Up 120, Left 241, Down 365, Function 488,
 *    Play 610, B 733, A 855; released >= 950). The voltage doesn't jump: M5 saw it pass the higher keys' levels for
 *    0-13 ms on the way down. That fits a capacitor on the line, charged through the pull-up: time constant R * C with no
 *    key down, and R * C * code / 1023 with one (its resistor in parallel). With R * C = 13.6 ms M5's image shows within
 *    1 ms the times it showed on the AP30, and M5B's the codes at its decision within 7 of 1023.
 *  - Power (= wheel push, PLAYON) GPIO2_5: input, high = pressed.
 *  - Battery on SAR-ADC channel 0 through a 2:1 divider (mV = code * 5000 / 1024);
 *    the stock firmware powers off at boot at <= 3299 mV without USB power.
 *  - USB power: GRF_SOC_USB_STATUS bits 1-3 (B session, A session, session end), 0xE with the cable in; bit 0 (VBUS valid) is never
 *    set [measured, MUNIX M5]. They change one after the other within about 1 ms on the device, here at once.
 *  - Charger status: GPIO2_3, input, 0 = charging, 1 = not charging: without the cable [both measured, M5, in the same
 *    millisecond as USB power] and, with it, when the battery is full or the charger has stopped [inferred: the usual status pin].
 *  - Volume wheel (ALPS encoder): phase A = GPIO2_0, B = GPIO2_9, external pull-ups.
 *    The firmware counts every A edge; after it, A == B means "volume up" (0x400).
 *    One emulated step = one detent: each phase changes once, half a detent apart (up: B then A; down: A then
 *    B; detents rest at A == B); 20 ms per detent by default, a quick flick (about 4 turns/s at 12 detents per turn
 *    [measured, MUNIX T12]); a script can turn slower (`wheel N TIME`). Contact bounce: input.wheel_bounce, off by default (the
 *    device bounces, up to 39 edges a detent [measured, M5]; how long isn't known). Firmware may debounce A over a
 *    few ms (Aerogel: 2 ms), so faster steps would be lost, as they would on the device.
 *  - Headphone detect: GPIO0_13 = 3.5 mm, 1 = plugged; GPIO2_8 stays 1 and the
 *    4.4 mm plug reaches neither it nor the CS43198's HP_DETECT pin [measured,
 *    MUNIX M5, M7a R3]: the 4.4 mm plug changes no input here. dac_hp_detect wires
 *    a jack to the DAC pin anyway (experiments; default none, as measured).
 *  - CS43198 supply: GPIO2_2 output high = on; otherwise the DAC NAKs and comes back
 *    at its reset values. GPIO1_4, GPIO2_14 and GPIO2_1 do not affect its control
 *    port [measured, MUNIX M7a R2].
 *  - Output path, while playing [measured, MUNIX M7b R1, by ear]: GPIO1_4 = amp
 *    enable (output high = on), GPIO2_1 = mute (1 = muted), GPIO0_12 = output source
 *    (1 = away from the CS43198 path, as stock's USB DAC mode; reads 1 as an input,
 *    pull-up [M7a]); GPIO2_14 has no audible effect. Both jacks carry the output at
 *    once (no switching).
 *  - USB data lines: GPIO0_14 driven low switches them from the RKNanoD to the board's USB audio chip (Realtek
 *    ALC5686, enumerates as 0bda:4a35 "AP30" [measured]); the official firmware drives it low for "USB Audio" and high
 *    again on leaving [seen in its GPIO trace]. As an input the lines stay with the RKNanoD [?].
 *  - Bluetooth module: power GPIO2_7, link UART1 on GPIO2_16 / GPIO2_17 (btmodule.c).
 *  - microSD card detect: GPIO0_11, active low.
 * (AP30 peripherals.md § 1.1, § 1.3, § Pins; display_input.md § Volume wheel;
 *  audio.md § Headphone detect; storage.md § microSD.)
 */
#include <stdlib.h>
#include "board.h"
#include "../storage/sdcard.h"
#include "cs43198.h"
#include "btmodule.h"
#include "usbaudio.h"
#include "rtc.h"
#include "panel.h"
#include "../soc/soc.h"
#include "../state.h"

#define POWERHOLD_BANK 2
#define CHARGER_BANK 2
#define CHARGER_PIN 3
#define POWERHOLD_PIN  6
#define BACKLIGHT_PIN  4
#define POWER_KEY_PIN  5
#define DAC_POWER_PIN  2                          /* GPIO2_2 */
#define BT_POWER_PIN   7                          /* GPIO2_7 */
#define USB_SWITCH_PIN 14                         /* GPIO0_14 */
#define LCD_RESET_PIN  15                         /* GPIO2_15 (JTAG0 TCK while force_jtag = 1) */
#define LCD_QUEUE      1024
enum { WHEEL_A = KEY_COUNT, WHEEL_B, CONTACTS };

struct board {
    soc_t *soc;
    bool keys[KEY_COUNT];
    bool powered_off;
    bool backlight_gpio;
    FILE *gpio_trace;
    panel_t *panel;
    struct { emu_time_t t; uint8_t rs, byte; } q[LCD_QUEUE];
    unsigned qhead, qcount;
    bool pins_warned;
    unsigned battery_mv;
    bool vbus;                                   /* the cable; the chip sees vbus_line, which falls later */
    bool vbus_line;
    event_t vbus_ev;
    bool charge_done;                            /* the charger has stopped, though there is USB power */
    bool wheel_a, wheel_b;                       /* where the wheel stands; what the pins see is in pin[] */
    /* contacts: the eight keys, Power, the wheel's phases. A bouncing one changes at `next` until `until` */
    struct { bool want, pin; emu_time_t next, until; } contact[CONTACTS];
    event_t bounce_ev;
    uint32_t rnd;
    uint16_t key_from, key_to;                   /* the key line's voltage: from the one at key_t0 towards the other */
    emu_time_t key_t0, key_tau;
    int wheel_pending;                           /* queued steps, sign = direction */
    emu_time_t wheel_half;                       /* half a detent's time (0: WHEEL_HALF_DETENT) */
    bool wheel_phase;                            /* true: a detent is half turned (one phase changed) */
    bool wheel_up;                               /* the direction of the detent in progress */
    event_t wheel_ev;
    bool hp[2], sd;
    int dac_hp;                                  /* jack wired to the CS43198's HP_DETECT pin, -1 = none */
    cs43198_t dac;
    rtc_t rtc;
    btmodule_t bt;
    usbaudio_t usbaudio;
    audio_sink_fn sink;
    void *sink_ctx;
    i2s_sink_fn i2s_sink;
    void *i2s_ctx;
    void (*vbus_fn)(void *ctx, bool on);           /* the USB host model follows the cable */
    void *vbus_ctx;
    void (*usb_lines_fn)(void *ctx, uint64_t when);   /* and the switch in the USB data lines */
    uint64_t frames, audible_frames;
};

static void wheel_tick(emu_t *e, void *arg);
#define WHEEL_HALF_DETENT (10 * PS_PER_MS)
static void apply_inputs(board_t *b);

static const uint16_t ladder_code[8] = { 0, 120, 241, 365, 488, 610, 733, 855 };
static const char *key_names[KEY_COUNT] = { "right", "up", "left", "down", "function", "play", "b", "a", "power" };

const char *board_key_name(ap30_key_t k) { return k < KEY_COUNT ? key_names[k] : "?"; }

static uint32_t rnd(board_t *b)                 /* xorshift32: the same in every run */
{
    b->rnd ^= b->rnd << 13;
    b->rnd ^= b->rnd >> 17;
    return b->rnd ^= b->rnd << 5;
}

/* the key line at time t; only basic operations, so that every host gets the same */
static double key_level(const board_t *b, emu_time_t t)
{
    double to = b->key_to, x;
    if (!b->key_tau || t < b->key_t0 || (x = (double)(t - b->key_t0) / (double)b->key_tau) > 12) return to;
    double f = 1 - x / 65536;                    /* e^-x = (1 - x / 65536)^65536 */
    for (int i = 0; i < 16; i++) f *= f;
    return to + (b->key_from - to) * f;
}

uint16_t board_key_adc(board_t *b, emu_time_t t)
{
    int v = (int)(key_level(b, t) + 0.5), n = (int)TM(b->soc->emu, KEY_NOISE);
    if (n) {
        (void)TM_USE(b->soc->emu, KEY_NOISE);
        v += (int)(rnd(b) % (2u * (unsigned)n + 1)) - n;
    }
    return (uint16_t)(v < 0 ? 0 : v > 1023 ? 1023 : v);
}

static void update_ladder(board_t *b)
{
    uint16_t code = 1023;
    for (int k = KEY_RIGHT; k <= KEY_A; k++)     /* lowest voltage wins */
        if (b->contact[k].pin) { code = ladder_code[k]; break; }
    if (code == b->key_to) return;
    emu_time_t now = emu_now(b->soc->emu);
    b->key_from = (uint16_t)(key_level(b, now) + 0.5);
    b->key_to = code;
    b->key_t0 = now;
    b->key_tau = TM_USE(b->soc->emu, KEY_SETTLE) / 1023 * code;
}

static void contact_out(board_t *b, int i)
{
    if (i < KEY_POWER) update_ladder(b);
    else if (i == KEY_POWER) gpio_set_input(b->soc, POWERHOLD_BANK, POWER_KEY_PIN, b->contact[i].pin);
    else gpio_set_input(b->soc, 2, i == WHEEL_A ? 0 : 9, b->contact[i].pin);
}

static void bounce_plan(board_t *b)
{
    emu_time_t first = 0;
    for (int i = 0; i < CONTACTS; i++)
        if (b->contact[i].next && (!first || b->contact[i].next < first)) first = b->contact[i].next;
    if (first) event_schedule(b->soc->emu, &b->bounce_ev, first);
}

static void bounce_next(board_t *b, int i, emu_time_t now, emu_time_t length)
{
    /* gaps from the 2 us M5 saw up to a quarter of the time: about eight changes */
    emu_time_t next = now + 2 * PS_PER_US + (emu_time_t)((double)length / 4 * (rnd(b) / 4294967296.0));
    b->contact[i].next = next < b->contact[i].until ? next : b->contact[i].until;
}

static void vbus_gone(emu_t *e, void *arg);
static void bounce_tick(emu_t *e, void *arg)
{
    board_t *b = arg;
    emu_time_t now = b->bounce_ev.when;
    for (int i = 0; i < CONTACTS; i++) {
        if (!b->contact[i].next || b->contact[i].next > now) continue;
        if (now >= b->contact[i].until) {
            b->contact[i].next = 0;
            b->contact[i].pin = b->contact[i].want;
        } else {
            b->contact[i].pin = !b->contact[i].pin;
            bounce_next(b, i, now, i < WHEEL_A ? TM(e, KEY_BOUNCE) : TM(e, WHEEL_BOUNCE));
        }
        contact_out(b, i);
    }
    bounce_plan(b);
}

static void contact_set(board_t *b, int i, bool on)
{
    if (b->contact[i].want == on) return;
    emu_t *e = b->soc->emu;
    emu_time_t length = i < WHEEL_A ? TM(e, KEY_BOUNCE) : TM(e, WHEEL_BOUNCE);
    b->contact[i].want = b->contact[i].pin = on;
    b->contact[i].next = 0;
    contact_out(b, i);
    if (!length) return;
    (void)(i < WHEEL_A ? TM_USE(e, KEY_BOUNCE) : TM_USE(e, WHEEL_BOUNCE));
    b->contact[i].until = emu_now(e) + length;
    bounce_next(b, i, emu_now(e), length);
    bounce_plan(b);
}

static void contacts_settle(board_t *b)          /* a reset of the player: every contact as it is held */
{
    for (int i = 0; i < CONTACTS; i++) {
        b->contact[i].want = b->contact[i].pin = i < KEY_COUNT ? b->keys[i] : i == WHEEL_A ? b->wheel_a : b->wheel_b;
        b->contact[i].next = 0;
        contact_out(b, i);
    }
    event_cancel(b->soc->emu, &b->bounce_ev);
    b->key_tau = 0;
}

board_t *board_new(soc_t *s)
{
    board_t *b = calloc(1, sizeof *b);
    b->soc = s;
    b->panel = panel_new(s->emu);
    b->battery_mv = 3950;
    event_init(&b->wheel_ev, wheel_tick, b);
    cs43198_init(&b->dac, s);
    b->dac_hp = -1;
    rtc_init(&b->rtc, s, -1);
    bt_init(&b->bt, s);
    usbaudio_init(&b->usbaudio, s);
    event_init(&b->bounce_ev, bounce_tick, b);
    event_init(&b->vbus_ev, vbus_gone, b);
    b->rnd = 0x2545F491u;
    b->key_from = b->key_to = 1023;
    i2c_attach(s, 1, &b->dac.slave);             /* I2C1 route C: CS43198 at 0x66 */
    i2c_attach(s, 0, &b->rtc.slave);             /* I2C0 route A: RTC at 0xA2 */
    return b;
}

void board_free(board_t *b)
{
    if (!b) return;
    panel_free(b->panel);
    usbaudio_close(&b->usbaudio);
    free(b);
}

/* ---- LCD bus ------------------------------------------------------------------------- */
static bool lcd_pins_muxed(board_t *b)
{
    const uint32_t *g = b->soc->grf.reg;
    /* GPIO0_B7 (CSN), C0..C7 (D0..D7), D0/D1 (WRN, RS) in function 1 */
    return ((g[0x04 / 4] >> 14) & 3) == 1 && (g[0x08 / 4] & 0xFFFF) == 0x5555 && (g[0x0C / 4] & 0xF) == 0x5;
}

void board_lcd_flush(board_t *b, emu_time_t t)
{
    while (b->qcount && b->q[b->qhead].t <= t) {
        panel_bus(b->panel, b->q[b->qhead].rs, b->q[b->qhead].byte, b->q[b->qhead].t);
        b->qhead = (b->qhead + 1) % LCD_QUEUE;
        b->qcount--;
    }
}

void board_lcd_bus(board_t *b, bool rs, uint8_t byte, emu_time_t t)
{
    if (!lcd_pins_muxed(b)) {
        if (!b->pins_warned)
            emu_hwwarn(b->soc->emu, "lcd-pins-not-muxed", "VOP output while its pins are not in the LCD function: "
                       "nothing reaches the panel");
        b->pins_warned = true;
        return;
    }
    if (b->qcount == LCD_QUEUE)
        board_lcd_flush(b, b->q[b->qhead].t);
    unsigned i = (b->qhead + b->qcount) % LCD_QUEUE;
    b->q[i].t = t; b->q[i].rs = rs; b->q[i].byte = byte;
    b->qcount++;
}

void board_lcd_drop_after(board_t *b, emu_time_t t)
{
    board_lcd_flush(b, t);
    b->qcount = 0;
}

void board_render(board_t *b, emu_time_t t, uint32_t *rgb)
{
    board_lcd_flush(b, t);
    panel_render(b->panel, t, rgb);
}

void board_set_panel_scan(board_t *b, bool on) { panel_set_scan_model(b->panel, on); }
emu_time_t board_next_pass_end(board_t *b, emu_time_t t)
{
    board_lcd_flush(b, t);
    return panel_next_pass_end(b->panel, t);
}

void board_reset(board_t *b)
{
    b->powered_off = false;
    b->qcount = 0;
    b->pins_warned = false;
    for (int i = 0; i < 8; i++) b->soc->saradc.level[i] = 0;
    board_set_battery_mv(b, b->battery_mv);
    board_set_vbus(b, b->vbus);
    gpio_set_input(b->soc, 0, 12, true);          /* output source switch: pull-up (M7a) */
    b->wheel_pending = 0;
    b->wheel_half = 0;
    b->wheel_phase = false;
    event_cancel(b->soc->emu, &b->wheel_ev);
    apply_inputs(b);
    contacts_settle(b);
    /* the loader drives POWERHOLD high (platform.md § Boot handoff) */
    gpio_t *g = &b->soc->gpio[POWERHOLD_BANK];
    g->dr |= 1u << POWERHOLD_PIN;
    g->ddr |= 1u << POWERHOLD_PIN;
    cs43198_power(&b->dac, g->dr & g->ddr & (1u << DAC_POWER_PIN));   /* unpowered at boot (M7a) */
    bt_power(&b->bt, g->dr & g->ddr & (1u << BT_POWER_PIN), emu_now(b->soc->emu));   /* an input after a reset of the GPIOs: off [inferred] */
    b->backlight_gpio = g->dr & g->ddr & (1u << BACKLIGHT_PIN);
}

void board_gpio_changed(board_t *b, unsigned bank, uint32_t changed, uint32_t levels, uint32_t ddr, emu_time_t t)
{
    if (b->gpio_trace)
        for (unsigned i = 0; i < 32; i++)
            if (changed & (1u << i))
                fprintf(b->gpio_trace, "%.9f %u_%u %s\n", (double)t / (double)PS_PER_S, bank, i,
                        !(ddr & (1u << i)) ? "in" : (levels & (1u << i)) ? "1" : "0");
    if (bank == POWERHOLD_BANK && (changed & (1u << POWERHOLD_PIN))) {
        bool out = ddr & (1u << POWERHOLD_PIN), lv = levels & (1u << POWERHOLD_PIN);
        if (out && !lv && !b->powered_off) {
            b->powered_off = true;
            emu_log(b->soc->emu, LOG_INFO, "board: POWERHOLD driven low: the player powers off");
        }
    }
    if (bank == 0 && (changed & (1u << USB_SWITCH_PIN)) && b->usb_lines_fn) b->usb_lines_fn(b->vbus_ctx, t);
    if (bank == 2 && (changed & (1u << DAC_POWER_PIN)))
        cs43198_power(&b->dac, ddr & levels & (1u << DAC_POWER_PIN));
    if (bank == 2 && (changed & (1u << BT_POWER_PIN))) bt_power(&b->bt, ddr & levels & (1u << BT_POWER_PIN), t);
    if (bank == POWERHOLD_BANK && (changed & (1u << BACKLIGHT_PIN)))
        b->backlight_gpio = (ddr & levels) & (1u << BACKLIGHT_PIN);
    if (bank == 2 && (changed & (1u << LCD_RESET_PIN)) && (ddr & (1u << LCD_RESET_PIN))) {
        if (b->soc->grf.reg[0xC4 / 4] & 1) {
            emu_hwwarn(b->soc->emu, "lcd-reset-under-jtag", "GPIO2_15 (LCD reset) driven while force_jtag = 1: "
                       "JTAG owns the pin, the panel does not see it");
        } else {
            board_lcd_flush(b, t);
            panel_reset_pin(b->panel, levels & (1u << LCD_RESET_PIN), t);
        }
    }
}

void board_key(board_t *b, ap30_key_t k, bool pressed)
{
    if (k >= KEY_COUNT) return;
    if (k == KEY_POWER && pressed && board_powered_off(b)) emu_request_power_cycle(b->soc->emu, "Power pressed");
    b->keys[k] = pressed;
    contact_set(b, k, pressed);
}

unsigned board_backlight(const board_t *b)
{
    uint32_t mux = (b->soc->grf.reg[0x40 / 4] >> 8) & 3;     /* GPIO2A_IOMUX, pin A4: 0 GPIO, 1 PWM0 ch0 */
    if (mux != 1)
        return b->backlight_gpio ? 1000 : 0;
    unsigned high;
    emu_time_t pulse;
    if (!pwm_output(b->soc, 0, 0, &high, &pulse))
        return high ? 1000 : 0;
    if (high < 1000 && pulse < TM(b->soc->emu, BACKLIGHT_MIN))
        return 0;
    return high;
}
bool board_powered_off(const board_t *b) { return b->powered_off && !b->vbus; }
void board_supply_lost(board_t *b) { panel_power_on(b->panel, emu_now(b->soc->emu)); }
void board_stay_off(board_t *b) { b->powered_off = true; }
bool board_vbus(const board_t *b) { return b->vbus; }
bool board_vbus_line(const board_t *b) { return b->vbus_line; }
bool board_headphone(const board_t *b, unsigned jack) { return jack < 2 && b->hp[jack]; }
bool board_sd(const board_t *b) { return b->sd; }

static void apply_inputs(board_t *b)
{
    gpio_set_input(b->soc, 0, 13, b->hp[0]);
    gpio_set_input(b->soc, 2, 8, true);
    cs43198_hp_pin(&b->dac, b->dac_hp < 0 || !b->hp[b->dac_hp]);   /* plug in = tip pulls the pin low (DS 4.4.1) */
    gpio_set_input(b->soc, 0, 11, !b->sd);
    bool present = b->sd && b->soc->card[0];
    if (present && !b->soc->card_present[0])
        sdcard_power_cycle(b->soc->card[0]);     /* a newly inserted card starts in idle */
    b->soc->card_present[0] = present;
}

/* Quadrature with a detent wherever A == B: turning up changes B, then A; turning down retraces, A then B. So after
 * every A edge, A == B means up (the stock decoding: 0x400) and A != B down; each detent changes each phase once
 * (2 counts of a x4 decoder, as measured: MUNIX M5). A detent once started is completed. */
static void wheel_tick(emu_t *e, void *arg)
{
    board_t *b = arg;
    if (!b->wheel_phase) {
        if (!b->wheel_pending) return;
        b->wheel_up = b->wheel_pending > 0;
        b->wheel_pending += b->wheel_up ? -1 : 1;
        if (b->wheel_up) b->wheel_b = !b->wheel_b; else b->wheel_a = !b->wheel_a;
        b->wheel_phase = true;
    } else {
        if (b->wheel_up) b->wheel_a = !b->wheel_a; else b->wheel_b = !b->wheel_b;
        b->wheel_phase = false;
    }
    contact_set(b, WHEEL_A, b->wheel_a);
    contact_set(b, WHEEL_B, b->wheel_b);
    if (b->wheel_pending || b->wheel_phase)
        event_schedule(e, &b->wheel_ev, b->wheel_ev.when + (b->wheel_half ? b->wheel_half : WHEEL_HALF_DETENT));
}

void board_wheel(board_t *b, int steps) { board_wheel_timed(b, steps, 0); }

void board_wheel_timed(board_t *b, int steps, emu_time_t per_detent)
{
    b->wheel_half = per_detent / 2;
    if ((b->wheel_pending > 0 && steps < 0) || (b->wheel_pending < 0 && steps > 0))
        b->wheel_pending = 0;                    /* direction change: drop the backlog */
    b->wheel_pending += steps;
    if (b->wheel_pending && !event_queued(&b->wheel_ev))
        event_schedule(b->soc->emu, &b->wheel_ev, emu_now(b->soc->emu) + PS_PER_MS / 2);
}

void board_set_dac_hp_detect(board_t *b, int jack)
{
    b->dac_hp = jack >= 0 && jack < 2 ? jack : -1;
    apply_inputs(b);
}

void board_set_headphone(board_t *b, unsigned jack, bool plugged)
{
    if (jack > 1) return;
    b->hp[jack] = plugged;
    apply_inputs(b);
}

/* ---- audio: I2S1 -> CS43198 -> (amplifier) -> sink ---------------------------------------------- */
void board_set_audio_sink(board_t *b, audio_sink_fn fn, void *ctx) { b->sink = fn; b->sink_ctx = ctx; }

void board_set_i2s_sink(board_t *b, i2s_sink_fn fn, void *ctx) { b->i2s_sink = fn; b->i2s_ctx = ctx; }

static void heard(board_t *b, emu_time_t t, double fs)
{
    figures_t *g = &b->soc->emu->fig;
    b->audible_frames++;
    if (!g->sounded) { g->sounded = true; g->first_sound = t; }
    g->sound_ps += (uint64_t)((double)PS_PER_S / fs);
}

void board_audio_frame(board_t *b, emu_time_t t, double fs, int32_t l, int32_t r)
{
    if (b->i2s_sink) b->i2s_sink(b->i2s_ctx, fs, l, r);
    float ol = 0, orr = 0;
    bool is_out;
    bool muted = gpio_output_level(b->soc, 2, 1, &is_out) && is_out;   /* GPIO2_1: 1 = muted (AP30 audio.md) */
    bool amp = gpio_output_level(b->soc, 1, 4, &is_out) && is_out;     /* GPIO1_4: amp enable (M7b) */
    muted |= !amp || gpio_output_level(b->soc, 0, 12, 0);              /* GPIO0_12: 1 = source away (M7b) */
    bool on = cs43198_output(&b->dac, t, fs, l, r, &ol, &orr) && !muted;
    b->frames++;
    if (on && (ol != 0 || orr != 0)) heard(b, t, fs);
    if (!on) ol = orr = 0;
    if (b->usbaudio.playing && gpio_output_level(b->soc, 0, 12, 0)) return;   /* the USB audio chip's frames go out */
    if (b->sink) b->sink(b->sink_ctx, fs, ol, orr);
}

/* a frame from the USB audio chip; returns whether the switches let it through to the jacks */
bool board_usb_audio_frame(board_t *b, double fs, float l, float r)
{
    bool is_out;
    if (!gpio_output_level(b->soc, 0, 12, 0)) return false;            /* the CS43198 is the source */
    bool on = gpio_output_level(b->soc, 1, 4, &is_out) && is_out;
    on &= !(gpio_output_level(b->soc, 2, 1, &is_out) && is_out);
    if (!on) l = r = 0;
    b->frames++;
    if (l != 0 || r != 0) heard(b, emu_now(b->soc->emu), fs);
    if (b->sink) b->sink(b->sink_ctx, fs, l, r);
    return on;
}
struct usbaudio *board_usbaudio(board_t *b) { return &b->usbaudio; }

/* ---- UART pins ---------------------------------------------------------------------------------- */
void board_uart_byte(board_t *b, unsigned n, uint8_t byte, double baud, emu_time_t t)
{
    if (n == 1 && (b->soc->grf.reg[0x48 / 4] & 3) == 1) bt_byte(&b->bt, byte, baud, t);   /* GPIO2_16 as uart1a_tx */
}
struct btmodule *board_bluetooth(board_t *b) { return &b->bt; }

void board_audio_clock(board_t *b, bool on, emu_time_t t) { cs43198_lrck(&b->dac, on, t); }

void board_report(board_t *b) { cs43198_report(&b->dac); }
void board_fault_dac(board_t *b, int which, emu_time_t later) { cs43198_hold(&b->dac, which, later); }
const struct cs43198 *board_dac(const board_t *b) { return &b->dac; }

uint64_t board_audio_frames(const board_t *b, uint64_t *audible)
{
    if (audible) *audible = b->audible_frames;
    return b->frames;
}

void board_set_rtc(board_t *b, long long secs) { rtc_init(&b->rtc, b->soc, secs); }

void board_hang_sd(board_t *b, bool hung)
{
    if (b->soc->card[0]) sdcard_hang(b->soc->card[0], hung);
}

void board_fault_sd(board_t *b, bool no_start, unsigned n)
{
    sdcard_t *c = b->soc->card[0];
    if (!c) return;
    if (no_start) c->no_start = n;
    else c->bad_crc = n;
}

void board_pause_write(board_t *b, bool internal, emu_time_t ps)
{
    if (b->soc->card[internal]) b->soc->card[internal]->pause_ps = ps;
}

bool board_swap_sd(board_t *b)
{
    sdcard_t *c = b->soc->card[0];
    if (!c || !c->other || b->sd) return false;
    sdcard_swap(c);
    return true;
}

void board_set_sd(board_t *b, bool inserted)
{
    if (inserted && !b->sd) board_hang_sd(b, false);   /* taken out and put back: a fresh card */
    b->sd = inserted;
    apply_inputs(b);
}

void board_set_battery_mv(board_t *b, unsigned mv)
{
    b->battery_mv = mv;
    unsigned code = mv * 1024 / 5000;
    b->soc->saradc.level[0] = (uint16_t)(code > 1023 ? 1023 : code);
}

unsigned board_battery_mv(const board_t *b) { return b->battery_mv; }

static void vbus_line(board_t *b, bool on)
{
    b->vbus_line = on;
    uint32_t *st = &b->soc->grf.reg[0xE8 / 4];
    *st = on ? (*st | 0xEu) : (*st & ~0xEu);
    gpio_set_input(b->soc, CHARGER_BANK, CHARGER_PIN, !on || b->charge_done);
}

static void vbus_gone(emu_t *e, void *arg) { (void)e; vbus_line(arg, false); }

void board_set_vbus(board_t *b, bool on)
{
    if (on && board_powered_off(b)) emu_request_power_cycle(b->soc->emu, "USB power connected");
    b->vbus = on;
    if (!on && event_queued(&b->vbus_ev)) return;    /* falling already: a reset doesn't change that */
    event_cancel(b->soc->emu, &b->vbus_ev);
    emu_time_t fall = on || !b->vbus_line ? 0 : TM_USE(b->soc->emu, VBUS_FALL);
    if (fall) event_schedule(b->soc->emu, &b->vbus_ev, emu_now(b->soc->emu) + fall);
    else vbus_line(b, on);
    if (b->vbus_fn) b->vbus_fn(b->vbus_ctx, on);
}
void board_set_charge_done(board_t *b, bool done)
{
    b->charge_done = done;
    gpio_set_input(b->soc, CHARGER_BANK, CHARGER_PIN, !b->vbus_line || done);
}
void board_on_usb(board_t *b, void (*vbus)(void *ctx, bool on), void (*lines)(void *ctx, uint64_t when), void *ctx)
{
    b->vbus_fn = vbus;
    b->usb_lines_fn = lines;
    b->vbus_ctx = ctx;
}

bool board_usb_lines_away(const board_t *b)
{
    bool out, level = gpio_output_level(b->soc, 0, USB_SWITCH_PIN, &out);
    return out && !level;
}
void board_set_gpio_trace(board_t *b, FILE *f) { b->gpio_trace = f; }

/* ---- save states ---------------------------------------------------------------------------------------------- */
void board_state(st_t *st, board_t *b)
{
    ST_STRUCT(st, "board", b, ST_KEEP(board_t, soc), ST_KEEP(board_t, gpio_trace), ST_KEEP(board_t, panel),
              ST_KEEP(board_t, wheel_ev.fn), ST_KEEP(board_t, wheel_ev.arg), ST_KEEP(board_t, bounce_ev.fn), ST_KEEP(board_t, bounce_ev.arg), ST_KEEP(board_t, vbus_ev.fn), ST_KEEP(board_t, vbus_ev.arg), ST_KEEP(board_t, dac), ST_KEEP(board_t, bt), ST_KEEP(board_t, usbaudio),
              ST_KEEP(board_t, rtc), ST_KEEP(board_t, sink), ST_KEEP(board_t, sink_ctx),
              ST_KEEP(board_t, i2s_sink), ST_KEEP(board_t, i2s_ctx),
              ST_KEEP(board_t, vbus_fn), ST_KEEP(board_t, usb_lines_fn), ST_KEEP(board_t, vbus_ctx));
    ST_STRUCT(st, "dac", &b->dac, ST_KEEP(cs43198_t, soc), ST_KEEP(cs43198_t, slave), ST_KEEP(cs43198_t, hp_ev.fn),
              ST_KEEP(cs43198_t, hp_ev.arg), ST_KEEP(cs43198_t, pdn_ev.fn), ST_KEEP(cs43198_t, pdn_ev.arg),
              ST_KEEP(cs43198_t, late_ev[0].fn), ST_KEEP(cs43198_t, late_ev[0].arg), ST_KEEP(cs43198_t, late_ev[1].fn), ST_KEEP(cs43198_t, late_ev[1].arg));
    ST_STRUCT(st, "rtc", &b->rtc, ST_KEEP(rtc_t, soc), ST_KEEP(rtc_t, slave));
    bt_state(st, &b->bt);
    usbaudio_state(st, &b->usbaudio);
    panel_state(st, b->panel);
}
