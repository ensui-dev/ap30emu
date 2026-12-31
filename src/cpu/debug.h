/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Stopping the cores for a debugger outside the machine (src/debug/gdb.c). A stop happens in place: the core's run loop
 * calls emu->dbg_stop, which returns when the user goes on. Emulated time stands still meanwhile and nothing in the
 * machine changes, so a run with stops is the same run as one without. The firmware can't notice either: no debug
 * register shows it (DHCSR.C_DEBUGEN stays 0).
 */
#ifndef AP30EMU_CPU_DEBUG_H
#define AP30EMU_CPU_DEBUG_H

#include "../emu_int.h"

/* core_t.dbg */
#define DBG_HALT  1                              /* stop before the next instruction (dbg_why says why) */
#define DBG_ONE   2                              /* one instruction or exception entry, then DBG_HALT */
#define DBG_SKIP  4                              /* the stop at this instruction has been told: no breakpoint now */

enum dbg_why { DBG_USER, DBG_STEP, DBG_BREAK, DBG_WATCH, DBG_BKPT, DBG_LOCKUP };
enum dbg_kind { DBG_CODE, DBG_WRITE, DBG_READ, DBG_ACCESS };    /* GDB's Z1 to Z4, Z0 is the first as well */

/* a breakpoint (CODE) or watchpoint at addr, in both cores; false: no room, or no memory there to break in */
bool dbg_add(emu_t *e, enum dbg_kind kind, uint32_t addr, uint32_t len);
bool dbg_remove(emu_t *e, enum dbg_kind kind, uint32_t addr, uint32_t len);
void dbg_clear(emu_t *e);                        /* all of them, and steps under way */
/* c runs one instruction and stops again; with lo < hi it goes on until its PC leaves [lo, hi) */
void dbg_step(core_t *c, uint32_t lo, uint32_t hi);

/* the core at a stop. Memory without the core's timing and without faults: RAM and ROM directly; a register is really
 * read or written, with what that does. The number of bytes done */
uint32_t dbg_pc(const core_t *c);
void dbg_set_pc(core_t *c, uint32_t pc);
uint32_t dbg_read(core_t *c, uint32_t addr, uint8_t *out, uint32_t n);
uint32_t dbg_write(core_t *c, uint32_t addr, const uint8_t *in, uint32_t n);

/* for the run loops (cpu.c, exec.c) */
bool dbg_code_in(const emu_t *e, const ram_t *r, uint32_t off);    /* a breakpoint at this halfword of the RAM */
bool dbg_code_at(const emu_t *e, uint32_t pc);
/* before the instruction at c->insn_pc, already fetched: true = the user moved the PC, don't carry it out */
bool dbg_insn(core_t *c);
bool dbg_bkpt(core_t *c);                        /* a BKPT instruction; false: no debugger, the firmware's own affair */
void dbg_before(core_t *c);                      /* DBG_HALT is set, between two instructions */
bool dbg_covers(const emu_t *e, const ram_t *r, uint32_t off, uint32_t size);   /* a watchpoint in this part of the RAM */
/* an access (r = 0: to a register at addr); by = the core, or 0 for DMA */
void dbg_access(emu_t *e, core_t *by, const ram_t *r, uint32_t off, uint32_t addr, int size, bool write);

#endif
