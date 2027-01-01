/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Inputs: named actions (the AP30's buttons, wheel and plugs, plus front-end
 * functions), their key bindings (built-in defaults, overridden by the [keys]
 * table of the configuration file), and timed input scripts for headless runs.
 */
#ifndef AP30EMU_INPUT_H
#define AP30EMU_INPUT_H

#include <stdio.h>
#include "../util/toml.h"
#include "../soc/soc.h"

typedef enum {
    A_RIGHT, A_UP, A_LEFT, A_DOWN, A_FUNCTION, A_PLAY, A_B, A_A, A_POWER,   /* same order as ap30_key_t */
    A_WHEEL_UP, A_WHEEL_DOWN, A_VBUS, A_HP35, A_HP44, A_MICROSD,
    A_HELP, A_MASK, A_LINES, A_STATUS, A_COMPUTER, A_PAUSE, A_SCREENSHOT, A_RECORD, A_SAVE_SESSION, A_SAVE_STATE, A_LOAD_STATE, A_QUIT,
    A_COUNT
} action_t;

#define BIND_MAX 4

typedef struct config {
    char binds[A_COUNT][BIND_MAX][32];           /* key names (SDL names, plus MouseWheelUp / MouseWheelDown) */
    unsigned zoom;
    bool mask, lines;
    double speed;
    unsigned battery_mv;
    bool vbus, hp35, hp44, microsd;
    char tm_preset[128], tm_set[TOML_MAX_ITEMS][TOML_ITEM];   /* [timing] */
    int tm_n;
    char loader[1024];                           /* [boot] loader: a file, "flash", or empty */
    int dac_hp;                                  /* dac_hp_detect: -1 none, 0 = 3.5 mm, 1 = 4.4 mm */
} config_t;

const char *action_name(action_t a);
int action_from_name(const char *name);         /* -1 if unknown */
const char *action_help(action_t a);
/* a board action (press / release); front-end actions are ignored here */
void input_apply(soc_t *s, action_t a, bool down);

void config_defaults(config_t *c);
int config_dac_hp(const char *v);
/* 0 on success; a missing file is not an error when `optional` */
int config_load(config_t *c, const char *path, bool optional, char *err, int errlen);
void config_write(const config_t *c, FILE *f);

/* timed input script: "<time> <command> [arg]" per line, and "wait ..." lines, see input.c */
typedef struct script script_t;
script_t *script_load(const char *path, char *err, int errlen);
script_t *script_empty(void);                    /* for script_expect without a script */
/* a UART text that has to come during the run, or (never) ends it as failed */
bool script_expect(script_t *sc, const char *text, bool never);
bool script_decides_end(const script_t *sc);     /* it has waits or a quit */
void script_end_quits(script_t *sc);             /* the run ends with the script's last line */
/* at the end: log what the waits and expectations gave; false = failed */
bool script_verdict(const script_t *sc, emu_t *e, unsigned figures, unsigned failed);   /* of --expect */
/* schedule the script's events on the emulator's clock (relative to now) */
void script_start(script_t *sc, soc_t *s);
bool script_quit_requested(const script_t *sc);
/* does the script still press Power or connect USB power? (what starts a player that is off) */
bool script_powers_on(const script_t *sc);
void script_free(script_t *sc);

#endif
