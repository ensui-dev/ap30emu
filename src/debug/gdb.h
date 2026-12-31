/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * GDB server (`--gdb [ADDR:]PORT`): GDB, or an editor that speaks its remote protocol, connects with
 * `target remote :PORT`. Core A is thread 1, core B thread 2; both stop together. While they are stopped emulated time
 * stands still, so the firmware doesn't notice (cpu/debug.h); a computer attached over USB/IP would.
 */
#ifndef AP30EMU_GDB_H
#define AP30EMU_GDB_H

#include "../emu_int.h"

typedef struct gdb gdb_t;

/* wait: the machine doesn't start before a debugger is connected. NULL + a message in err on failure */
gdb_t *gdb_new(emu_t *e, const char *addr, bool wait, char *err, size_t n);
void gdb_free(gdb_t *g);                         /* tells GDB the program has ended */
/* called while stopped, every 20 ms: keep a window alive; false ends the emulator */
void gdb_set_idle(gdb_t *g, bool (*idle)(void *ctx), void *ctx);
/* once per emulated ms, between two emu_run: new clients, GDB's Ctrl-C. Returns when the user goes on */
void gdb_poll(gdb_t *g);
uint64_t gdb_stopped_ns(const gdb_t *g);         /* wall time spent stopped so far */
bool gdb_wants_quit(const gdb_t *g);             /* `kill` or `monitor quit` */

#endif
