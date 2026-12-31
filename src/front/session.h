/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * What was pressed in the window, kept as an input script that plays back as the same run. For that, keys reach the player
 * as events at a time of its own, half a millisecond after they were noticed, and the window runs the player in the same
 * steps of 1 ms as a run without a window.
 */
#ifndef AP30EMU_SESSION_H
#define AP30EMU_SESSION_H

#include "input.h"

typedef struct session session_t;

/* head: comment lines for the top of the script. live: also written there, line by line (0 = no) */
session_t *session_new(soc_t *s, const char *head, const char *live, char *err, int errlen);
void session_input(session_t *q, action_t a, bool down);
/* what follows doesn't belong to the same run: a state was loaded. Keys still work */
void session_break(session_t *q, const char *why);
/* up to now, to a file; 0, or what is wrong */
const char *session_save(session_t *q, const char *path);
void session_free(session_t *q);                 /* ends the live file */
/* the last whole step of 1 ms after `from` that isn't past t */
static inline emu_time_t session_grid(emu_time_t from, emu_time_t t) { return t > from ? t - (t - from) % PS_PER_MS : from; }

#endif
