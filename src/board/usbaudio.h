/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
#ifndef AP30EMU_USBAUDIO_H
#define AP30EMU_USBAUDIO_H

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "../emu.h"

struct soc;
typedef struct usbaudio {
    struct soc *soc;
    FILE *file;                                  /* what the PC plays (--usb-audio); NULL: nothing */
    long data;                                   /* the samples' place in the file */
    uint32_t total;                              /* frames */
    unsigned channels, bits;
    bool is_float;
    bool playing, silent_noted, sounded;
    uint32_t pos;                                /* the next frame */
    event_t ev;
} usbaudio_t;

void usbaudio_init(usbaudio_t *u, struct soc *s);
/* a WAV file at 48 kHz; false with *err set when it can't be used */
bool usbaudio_open(usbaudio_t *u, const char *path, const char **err);
void usbaudio_close(usbaudio_t *u);
void usbaudio_connect(usbaudio_t *u, emu_time_t t);     /* the PC has found the sound card: playback starts */
void usbaudio_disconnect(usbaudio_t *u);
struct st;
void usbaudio_state(struct st *st, usbaudio_t *u);

#endif
