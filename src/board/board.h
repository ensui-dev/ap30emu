/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Hidizs AP30 board: what is wired to the SoC's pins. Sources: AP30
 * display_input.md (key ladder, Power key, backlight), platform.md § Platform
 * pins (POWERHOLD), peripherals.md.
 */
#ifndef AP30EMU_BOARD_H
#define AP30EMU_BOARD_H

#include <stdio.h>
#include "../emu.h"

struct soc;
typedef struct board board_t;

typedef enum {
    KEY_RIGHT, KEY_UP, KEY_LEFT, KEY_DOWN, KEY_FUNCTION, KEY_PLAY, KEY_B, KEY_A, KEY_POWER, KEY_COUNT
} ap30_key_t;

typedef void (*audio_sink_fn)(void *ctx, double fs, float l, float r);
typedef void (*i2s_sink_fn)(void *ctx, double fs, int32_t l, int32_t r);   /* as sent on I2S1, left-aligned */

board_t *board_new(struct soc *s);
/* audio: frames leaving I2S1, through the DAC model, to a sink (WAV file, SDL) */
void board_audio_frame(board_t *b, emu_time_t t, double fs, int32_t l, int32_t r);
/* I2S1's serial clocks start or stop at time t */
void board_audio_clock(board_t *b, bool on, emu_time_t t);
void board_set_audio_sink(board_t *b, audio_sink_fn fn, void *ctx);
void board_set_i2s_sink(board_t *b, i2s_sink_fn fn, void *ctx);
uint64_t board_audio_frames(const board_t *b, uint64_t *audible);
void board_report(board_t *b);                 /* at exit: summaries of the board's parts (the DAC's rate check) */
/* hold back a status bit of the DAC (cs43198_hold) */
void board_fault_dac(board_t *b, int which, emu_time_t later);
const struct cs43198 *board_dac(const board_t *b);   /* tests: the DAC's state */
/* a character UARTn has sent, over at time t: goes to whatever is on its pins */
void board_uart_byte(board_t *b, unsigned n, uint8_t byte, double baud, emu_time_t t);
struct btmodule *board_bluetooth(board_t *b);
bool board_usb_audio_frame(board_t *b, double fs, float l, float r);
struct usbaudio *board_usbaudio(board_t *b);
/* RTC clock fields at power-on: seconds since 1970, or -1 = host local time */
void board_set_rtc(board_t *b, long long secs);
void board_free(board_t *b);
void board_reset(board_t *b);
/* GPIO output change notification from the GPIO model */
void board_gpio_changed(board_t *b, unsigned bank, uint32_t changed, uint32_t levels, uint32_t ddr, emu_time_t t);
void board_key(board_t *b, ap30_key_t k, bool pressed);
uint16_t board_key_adc(board_t *b, emu_time_t t);   /* what the ADC reads on the key line (channel 1) at time t */
/* backlight brightness, 0..1000 per mille (GPIO on / off or PWM on-time) */
unsigned board_backlight(const board_t *b);
/* LCD bus from the VOP: one cycle reaching the panel at time t (queued until then) */
void board_lcd_bus(board_t *b, bool rs, uint8_t byte, emu_time_t t);
/* drop queued bus cycles later than t (a corrupting VOP reconfiguration) */
void board_lcd_drop_after(board_t *b, emu_time_t t);
/* deliver queued bus cycles up to time t to the panel */
void board_lcd_flush(board_t *b, emu_time_t t);
/* the visible 296x240 picture (0xRRGGBB) as the panel shows it at time t, before the backlight */
void board_render(board_t *b, emu_time_t t, uint32_t *rgb);
/* panel scan-out model (tearing) on or off */
void board_set_panel_scan(board_t *b, bool on);
emu_time_t board_next_pass_end(board_t *b, emu_time_t t);
/* the firmware released POWERHOLD and there is no USB power; Power or USB power then starts the player again */
bool board_powered_off(const board_t *b);
void board_supply_lost(board_t *b);             /* a power cycle: the panel forgets its settings and its picture */
void board_stay_off(board_t *b);                /* after a reset of the board's state: off all the same */
/* battery voltage on SAR-ADC channel 0 (2:1 divider, 2.5 V reference: code = mV * 1024 / 5000) */
void board_set_battery_mv(board_t *b, unsigned mv);
unsigned board_battery_mv(const board_t *b);
/* USB power present (GRF_SOC_USB_STATUS bits 1-3; the charger's status pin follows it) */
void board_set_vbus(board_t *b, bool on);
bool board_vbus(const board_t *b);
bool board_vbus_line(const board_t *b);           /* whether the chip still sees USB power (usb.vbus_fall) */
/* the charger has stopped (battery full, too hot or cold, a fault: its status pin doesn't tell which) */
void board_set_charge_done(board_t *b, bool done);
/* the USB host model follows the cable: vbus is called whenever VBUS is set (in / out), lines when the firmware works the
 * switch in the data lines */
void board_on_usb(board_t *b, void (*vbus)(void *ctx, bool on), void (*lines)(void *ctx, uint64_t when), void *ctx);
/* the data lines go to the board's USB audio chip, not to the RKNanoD (GPIO0_14 driven low) */
bool board_usb_lines_away(const board_t *b);
/* volume wheel: queue n steps (+ = towards the firmware's "volume up" code 0x400) */
void board_wheel(board_t *b, int steps);
/* the same, each detent taking per_detent (0: the default 20 ms) from now on */
void board_wheel_timed(board_t *b, int steps, emu_time_t per_detent);
/* headphone jacks: GPIO0_13 = 3.5 mm detect (1 = plugged, measured, MUNIX M7a); the 4.4 mm plug changes
 * no input (GPIO2_8 stays 1), so jack 1 is stored but drives no pin (how the AP30 sees it is open) */
void board_set_headphone(board_t *b, unsigned jack, bool plugged);
bool board_headphone(const board_t *b, unsigned jack);
/* which jack (0 = 3.5 mm, 1 = 4.4 mm) drives the CS43198's HP_DETECT pin; -1 = none (unknown on the AP30) */
void board_set_dac_hp_detect(board_t *b, int jack);
/* microSD card detect (GPIO0_11, active low) */
/* the inserted card stops answering, or answers again as after power-up */
void board_hang_sd(board_t *b, bool hung);
/* the next n data blocks read from the microSD card arrive damaged (CRC error) or not at all (start bit error) */
void board_fault_sd(board_t *b, bool no_start, unsigned n);
/* the next write command to the microSD card, or the internal flash, keeps it busy for so long */
void board_pause_write(board_t *b, bool internal, emu_time_t ps);
void board_set_sd(board_t *b, bool inserted);
bool board_swap_sd(board_t *b);                 /* the other card (--second-microsd) lies ready; false: none, or one is in */
bool board_sd(const board_t *b);
/* write GPIO output transitions as "<seconds> <bank>_<pin> <level>" lines */
void board_set_gpio_trace(board_t *b, FILE *f);
const char *board_key_name(ap30_key_t k);

#endif
