/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Front ends: the picture as the user sees it, and the SDL3 window. */
#ifndef AP30EMU_FRONT_H
#define AP30EMU_FRONT_H

#include "../emu_int.h"
#include "../soc/soc.h"
#include "hostmon.h"
#include "../debug/gdb.h"

/* glass cut-off of the AP30 panel (MUNIX M4 R9-R11 measurements): rounded corners of radius 60 px; the
 * outer edges lie half a pixel outside pixels 0 and 295 / 239. LAYOUT_SAFE_R: the 62 px layout circle. */
#define GLASS_R        60
#define LAYOUT_SAFE_R  62

enum { OVL_MASK = 1, OVL_LINES = 2 };

/* compose the visible picture: panel content, backlight, optional overlays */
void front_compose(soc_t *s, emu_time_t t, uint32_t *rgb, unsigned overlays);

struct config;
typedef struct gui_opts {
    const struct config *cfg;                    /* key bindings */
    struct audio *audio;                         /* flushed to SDL every frame (may be 0) */
    unsigned zoom;
    unsigned overlays;
    double speed;                                /* emulated seconds per wall second (1 = real time) */
    emu_time_t until;                            /* 0 = no limit */
    struct disk **disks;                         /* the two cards, for save states */
    const char *state_path;                      /* quick save / load file */
    char *drop_image;                            /* set to an image dropped on the window (main restarts with it) */
    size_t drop_cap;
    gdb_t *gdb;                                  /* a debugger may connect (0 = no) */
    struct session *session;                     /* takes the keys to the player, and keeps them */
    hostmon_t *mon;                              /* counts whether the computer keeps up */
    bool show_computer;                          /* its panel is open from the start (--host-report) */
} gui_opts_t;

/* run with a window until it is closed; returns the exit code */
int gui_run(emu_t *e, soc_t *s, const gui_opts_t *o);
bool gui_available(void);
/* an error message box (window builds; nothing otherwise) */
void gui_message(const char *title, const char *text);

#endif
