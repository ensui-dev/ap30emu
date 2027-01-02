/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Internal interface between the executor (exec.c) and the core (cpu.c). */
#ifndef AP30EMU_CPU_INT_H
#define AP30EMU_CPU_INT_H

#include "cpu.h"

#include <string.h>

/* ---- decoded-instruction cache (exec.c) ---- */
typedef unsigned (*exec_fn)(core_t *c, uint32_t h1, uint32_t h2);
struct dc_entry {
    exec_fn fn;                                  /* NULL: not decoded */
    uint16_t h1, h2;
    uint8_t wide;
    uint8_t kind;                                /* DC_COMPLEX, DC_SIMPLE or DC_BRANCH: see dc_kind() */
    uint8_t agu;                                 /* 1: the load or store after it waits for its result (agu_wait) */
    uint8_t hits;                                /* run-loop arrivals here without a compiled block (JIT) */
};
enum { DC_COMPLEX, DC_SIMPLE, DC_BRANCH };
void dc_fill(core_t *c, struct dc_entry *e, uint32_t o);   /* decode the entry for fetch offset o */

/* what the JIT can emit inline for an entry (dc_jop); JOP_CALL: call the handler */
enum {
    JOP_CALL, JOP_NOP, JOP_MOVS8, JOP_CMP8, JOP_ADDS8, JOP_SUBS8, JOP_ADDSUB3, JOP_SHIFT, JOP_DP16,
    JOP_MOVHI, JOP_ADDHI, JOP_CMPHI, JOP_SXTH, JOP_SXTB, JOP_UXTH, JOP_UXTB, JOP_ADDSP, JOP_SUBSP, JOP_ADDRSP,
    JOP_AND_LSL, JOP_BIC_LSL, JOP_ORR_LSL, JOP_EOR_LSL, JOP_ADD_LSL, JOP_SUB_LSL, JOP_MOV_W,
    JOP_AND_IMM, JOP_BIC_IMM, JOP_ORR_IMM, JOP_EOR_IMM, JOP_ADD_IMM, JOP_SUB_IMM, JOP_MOV_IMM, JOP_MVN_IMM, JOP_CMP_IMM,
    JOP_BCC, JOP_CBZ, JOP_B16, JOP_BL,
    JOP_LDST16, JOP_LDST12,
    JOP_PUSH, JOP_POP, JOP_STM16, JOP_LDM16, JOP_LDM32,
    JOP_LDST32,                                  /* other 32-bit single loads / stores (x86-64: indexed, literal) */
    JOP_DPSH, JOP_DPIMM, JOP_DPREG, JOP_LMUL,    /* 32-bit data processing / long multiplies (common forms) */
    JOP_DPPLAIN,                                 /* ADDW / SUBW / MOVW / MOVT / SBFX / UBFX / BFI / BFC */  /* multiple loads / stores, same fast path */                      /* single loads / stores: inline RAM fast path, handler otherwise */
};
unsigned dc_jop(exec_fn fn);
bool dc_stops(const struct dc_entry *e);         /* a debugger's breakpoint: compiled code ends before it */
/* core_t.ls_kind, the last access: a store that is done, a multiple load, a store whose bus hand-over the next access
 * still has to wait for, a single load, one that also updates its base. A single load directly after one of the first
 * three takes 2 + the value (ld_cost in exec.c, and the JITs) */
static inline unsigned ld_nop(const uint8_t *code, uint32_t next, uint32_t size)   /* a NOP comes after the load? (ld_cost) */
{
    return next < size && code[next] == 0x00 && code[next + 1] == 0xBF;
}
enum { LS_STORE = 0, LS_MULTI = 1, LS_STORE_PEND = 2, LS_LOAD = 3, LS_LOAD_WB = 4 };
/* a long multiply's cycles with both operands within 16 bits, + 1 for each that isn't (lmul_cycles in exec.c) */
#define LMUL_VAR 0xFF                            /* the JITs' emit_dp32: its cycles are in a register */
uint32_t dc_expand_imm(uint32_t h1, uint32_t h2);
unsigned dc_it_step(core_t *c, uint32_t h1, uint32_t h2);   /* an instruction inside an IT block */          /* Thumb-2 modified immediate (no carry) */

/* ---- JIT (jit_x64.c or jit_arm64.c by host; stubs in jit_x64.c elsewhere) ---- */
#if defined(__x86_64__) && (defined(__linux__) || defined(__FreeBSD__) || defined(__APPLE__) || defined(_WIN32))
#define JIT_X64 1
#elif defined(__aarch64__) && (defined(__linux__) || defined(__FreeBSD__) || defined(__APPLE__))
#define JIT_ARM64 1
#endif
struct jit_block;
/* run compiled code from c->r[15]: 0 = left normally (c->r[15] is the next PC), 1 = the next instructions must run
 * in the interpreter (the cycle target falls inside a straight run), -1 = no block here */
int jit_run(core_t *c, uint64_t target, struct dc_entry *e);
void jit_invalidate(ram_t *r, uint32_t off, uint32_t len);

/* data access; false = the access faulted (exception already raised) or stalled */
bool mem_read_slow(core_t *c, uint32_t addr, int size);     /* value in c->mv */
bool mem_write_slow(core_t *c, uint32_t addr, int size, uint32_t v);
int32_t mem_fetch16_slow(core_t *c, uint32_t addr);           /* halfword, or -1 */

/* fast paths: RAM in the region of the previous access, no trap on misalignment */
static inline bool mem_read(core_t *c, uint32_t addr, int size, uint32_t *v)
{
    if (!(c->unalign_trp && (addr & (uint32_t)(size - 1)))) {
        const uint8_t *p = 0;
        uint32_t o = addr - c->data_base, o2 = addr - c->data2_base;
        if (o <= c->data_size - (uint32_t)size && c->data_size) { p = c->data_ptr + o; c->stall += c->data_wait; }
        else if (o2 <= c->data2_size - (uint32_t)size && c->data2_size) { p = c->data2_ptr + o2; c->stall += c->data2_wait; }
        if (p) {
            if (size == 4) { uint32_t x; memcpy(&x, p, 4); *v = x; }
            else if (size == 2) { uint16_t x; memcpy(&x, p, 2); *v = x; }
            else *v = *p;
            return true;
        }
    }
    if (!mem_read_slow(c, addr, size)) return false;
    *v = c->mv;
    return true;
}

static inline bool mem_write(core_t *c, uint32_t addr, int size, uint32_t v)
{
    uint8_t *p = 0;
    ram_t *r = 0;
    uint32_t ro = 0;
    if (!(c->unalign_trp && (addr & (uint32_t)(size - 1)))) {
        uint32_t o = addr - c->data_base, o2 = addr - c->data2_base;
        if (o <= c->data_size - (uint32_t)size && c->data_size && c->data_writable) {
            p = c->data_ptr + o; r = c->data_ram; ro = c->data_ramoff + o;
        } else if (o2 <= c->data2_size - (uint32_t)size && c->data2_size && c->data2_writable) {
            p = c->data2_ptr + o2; r = c->data2_ram; ro = c->data2_ramoff + o2;
        }
    }
    if (p) {
        if (size == 4) memcpy(p, &v, 4);
        else if (size == 2) { uint16_t x = (uint16_t)v; memcpy(p, &x, 2); }
        else *p = (uint8_t)v;
        ram_written(r, ro, (uint32_t)size);
        return true;                             /* stores: write buffer, no wait */
    }
    return mem_write_slow(c, addr, size, v);
}

/* halfword at addr, or -1 if the fetch faulted (exception raised) or stalled */
static inline int32_t mem_fetch16(core_t *c, uint32_t addr)
{
    uint32_t o = addr - c->fetch_base;
    if (o < c->fetch_size - 1 && c->fetch_size) {
        uint16_t hw;
        memcpy(&hw, c->fetch_ptr + o, 2);
        return hw;
    }
    return mem_fetch16_slow(c, addr);
}

/* instruction handler: halfwords h1 (and h2 for 32-bit encodings); returns cycles, 0 if it faulted */
/* decoded-instruction entries for a RAM region starting at ram_off (exec.c); NULL if unavailable */
struct dc_entry *dc_for_region(ram_t *r, uint32_t ram_off);

/* events that arrive some cycles behind the instruction that caused them: a watchpoint, a buffered store's bus error */
enum { LATE_WATCH, LATE_BUS };
void cpu_late(core_t *c, unsigned what, unsigned delay);
/* the first cycle one is due at, UINT64_MAX without any */
static inline uint64_t late_first(const core_t *c)
{
    uint64_t t = UINT64_MAX;
    for (int k = 0; k < 2; k++) if ((c->late >> k & 1) && c->late_due[k] < t) t = c->late_due[k];
    return t;
}
/* dwt.c */
void dwt_update(core_t *c);
void dwt_reset(core_t *c);
bool dwt_covers(const core_t *c, uint32_t base, uint32_t size, bool writable);
void dwt_data(core_t *c, uint32_t addr, int size, bool write);
void dwt_insn(core_t *c, uint32_t pc);
/* fpb.c */
void fpb_reset(core_t *c);
bool fpb_hit(const core_t *c, uint32_t pc);

/* raise a synchronous fault for the instruction at c->insn_pc */
void cpu_fault(core_t *c, unsigned exc, uint32_t cfsr_bits);
/* SVC: take exception 11 with the next instruction as return address */
void cpu_svc(core_t *c);
/* BKPT: debug halt (reported, core stopped) */
void cpu_bkpt(core_t *c, unsigned imm);

/* PC writes that may be an exception return or change the Thumb bit */
void cpu_bx_write_pc(core_t *c, uint32_t v);
/* The fetch unit (fetch.c): what an instruction did, for core_t.fev; the costs by fetch-unit state (core_t.fs), one
 * table per response cycle of the code's RAM. fs numbers the states between instructions; from an instruction's start
 * step to its finish step, the ones within. */
/* LDATA: a single load from another bank; DATA: any other access there */
enum { FE_PLAIN, FE_LDATA, FE_LOAD, FE_DATA, FE_LOADM, FE_STORE, FE_STOREM, FE_NOTTAKEN,
       FE_TAKEN, FE_RESET = FE_TAKEN + 2, FE_NTWIDE = FE_RESET + 2, FE_COUNT };   /* TAKEN, RESET: + the new PC's halfword */
#define FE_CYC 16                                /* the prefetch is idle well before */
#define FS_MAX 256                               /* states between instructions (236 / 91 at 1 / 0 wait states) */
#define FS_IN 256                                /* and within one (160 / 70) */
struct fs_step { uint8_t fs, add; };             /* the next state, the cycles it adds */
extern struct fetch_tab {
    struct fs_step start[2][FS_MAX];             /* [32-bit instruction] waits for its words */
    struct fs_step finish[FE_COUNT][FE_CYC][FS_IN];   /* [event][cycles it took] */
    struct fs_step one[2][FS_MAX];               /* a register instruction of 1 cycle: start + finish, all its cycles */
    struct fs_step taken[2][2][FS_MAX];          /* [32-bit][target's halfword] a taken branch of 2 cycles, all of them */
    uint8_t loop[FS_IN];                        /* a pass of "subs; bne to it" that ends in its state, else 0 */
    unsigned nstate, nin;
} fetch_tab[4];
void fetch_init(void);
/* JITs: a run of k instructions (FSTEP each) in one lookup, all its cycles; *before = at most what all but the last take */
#define FSTEP(wide, ev, cyc) ((uint16_t)((wide) | (cyc) << 1 | (ev) << 5))
const struct fs_step *fetch_run(unsigned tab, const uint16_t *step, unsigned k, unsigned *before);
/* the same, with a last instruction whose cost is one of four: v[i] = FLAST(event, cycles), table i at i * FS_MAX;
 * late: cycles more (or fewer) when it has to wait for its words, for k = 0 (a load / store that then no longer
 * comes directly after the one before) */
#define FLAST(ev, cyc) ((uint16_t)((ev) << 8 | (cyc)))
const struct fs_step *fetch_run_last(unsigned tab, const uint16_t *step, unsigned k, bool wide, const uint16_t v[4],
                                     int late);
static inline unsigned fetch_tab_no(const core_t *c) { return (c->fetch_wait != 0) + 2u * (c->id == 1); }   /* core B's stores differ */
static inline struct fetch_tab *fetch_tab_of(const core_t *c) { return &fetch_tab[fetch_tab_no(c)]; }
static inline unsigned fetch_start(core_t *c, bool wide)
{
    struct fs_step s = fetch_tab_of(c)->start[wide][c->fs];
    c->fs = s.fs;
    c->fev = FE_PLAIN;
    return s.add;
}
/* after cyc cycles from c->cycles */
static inline unsigned fetch_finish(core_t *c, unsigned cyc)
{
    struct fs_step s = fetch_tab_of(c)->finish[c->fev][cyc < FE_CYC ? cyc : FE_CYC - 1][c->fs];
    c->fs = s.fs;
    if (c->fev >= FE_LDATA && c->fev <= FE_STOREM) c->ls_end = c->cycles + cyc + s.add;
    return s.add;
}
/* exception entry and return: the fetch starts anew, its time is in their cycles */
static inline void fetch_reset(core_t *c) { c->fs = (c->r[15] >> 1) & 1; c->fev = (uint8_t)(FE_RESET + c->fs); }

/* a taken branch: 2 cycles in the handlers' counts, its target's fetch in the fetch unit's */
static inline void cpu_branch(core_t *c, uint32_t v) { c->r[15] = v & ~1u; c->fev = (uint8_t)(FE_TAKEN + ((v >> 1) & 1)); }

/* special registers */
uint32_t cpu_mrs(core_t *c, unsigned sysm);
void cpu_msr(core_t *c, unsigned sysm, unsigned mask, uint32_t v);
void cpu_cps(core_t *c, bool disable, bool i, bool f);
void cpu_wfi(core_t *c);
void cpu_wfe(core_t *c);
void cpu_sev_all(core_t *c);
bool cpu_privileged(const core_t *c);

/* execute one instruction at c->r[15]; returns the cycles it took (0 if it faulted) */
unsigned exec_one(core_t *c);
void exec_run(core_t *c, uint64_t target);
/* JITs: a handler with the fetch unit's steps around it, added to c->cycles / c->stall */
unsigned jit_step(core_t *c, uint32_t h1, uint32_t h2, exec_fn fn);

#endif
