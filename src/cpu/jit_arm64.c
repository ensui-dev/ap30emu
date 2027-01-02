/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * ARM64 (AArch64) JIT over the decoded-instruction cache (own code): the same blocks, checks and exits as the
 * x86-64 JIT (jit_x64.c, which documents the exactness rules); only the host code differs. Guest flags live in the
 * core's flag bytes as on x86; AArch64's NZCV after ADDS / SUBS has the guest's meaning (C = NOT borrow on a
 * subtraction), so flags are taken with CSET, and a guest condition is tested by loading the four bytes back into
 * NZCV (MSR) and branching on the same condition code.
 * Register use inside blocks: x19 = core, x20 = cycles, x21 = instructions not yet added to insn_count,
 * x22 = cycle target, x23 = &jit_epoch, w24 = epoch at entry; x0-x16 scratch (x16 = call target / large offsets).
 * Executable memory: Linux / FreeBSD map it read-write-execute; macOS (Apple silicon) maps it MAP_JIT and switches
 * the thread between writing and executing (pthread_jit_write_protect_np). The instruction cache is flushed after
 * every write of code.
 */
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include "cpu_int.h"
#include "../emu_int.h"

#if defined(JIT_ARM64)
#include <sys/mman.h>
#if defined(__APPLE__)
#include <libkern/OSCacheControl.h>
#include <pthread.h>
static void write_on(void) { pthread_jit_write_protect_np(0); }
static void write_off(const void *lo, const void *hi)
{
    pthread_jit_write_protect_np(1);
    sys_icache_invalidate((void *)(uintptr_t)lo, (size_t)((const char *)hi - (const char *)lo));
}
#define JIT_MAP_FLAGS (MAP_PRIVATE | MAP_ANONYMOUS | MAP_JIT)
#else
static void write_on(void) {}
static void write_off(const void *lo, const void *hi) { __builtin___clear_cache((char *)(uintptr_t)lo, (char *)(uintptr_t)hi); }
#define JIT_MAP_FLAGS (MAP_PRIVATE | MAP_ANONYMOUS)
#endif

#define BIT(v, n)       (((v) >> (n)) & 1u)
#define BITS(v, hi, lo) (((v) >> (lo)) & ((1u << ((hi) - (lo) + 1)) - 1u))

#define JIT_HOT 8
#define JIT_MAX_INSNS 48
#define JIT_MAX_GUEST ((JIT_MAX_INSNS + 5) * 4)
#define JIT_BUF_SIZE (32u << 20)
#define JIT_BLOCK_ROOM (192u << 10)              /* worst case for one block's host code (fixed 4-byte instructions) */
#define JIT_NOHOT 255

struct jit_block {
    uint32_t pc, fbase, fsz;
    uint32_t ro, bytes;
    uint32_t map;                                /* the mapping's number (jit_link.h) */
    uint8_t ftn;
    uint8_t fw;
    bool plain;                                  /* core_t.fetch_plain: literals read directly */
    uint8_t code[] __attribute__((aligned(16)));
};

#include "jit_link.h"

typedef int (*enter_fn)(core_t *c, uint64_t target, const void *code, uint32_t *epoch);

static uint8_t *buf, *bp, *bstart;
static enter_fn enter;
static const uint8_t *exit_code;
static uint32_t jit_epoch;
static int jit_state;
static ram_t *rams[32];
static unsigned nrams;
static uint64_t nblocks, nbytes;

void jit_stats(uint64_t *blocks, uint64_t *bytes) { *blocks = nblocks; *bytes = nbytes; }

/* ---- registers and condition codes ---- */
enum { X0 = 0, X1, X2, X3, X4, X5, X6, X7, X8, X9, X10, X11, X12, X13, X14, X15, X16, X17,
       XC = 19, XCYC = 20, XINS = 21, XTGT = 22, XEP = 23, WEP0 = 24, WFS = 25, ZR = 31 };
enum { EQ = 0, NE, CS, CC, MI, PL, VS, VC, HI, LS, GE, LT, GT, LE };

#define OFF(f) ((int32_t)offsetof(core_t, f))
#define R(n) (OFF(r) + 4 * (int32_t)(n))

/* ---- emitter ---- */
static void ins(uint32_t v) { memcpy(bp, &v, 4); bp += 4; }

/* move a 32-bit / 64-bit constant into W / X d */
static void movw(unsigned d, uint32_t v)
{
    ins(0x52800000u | ((v & 0xFFFF) << 5) | d);                  /* MOVZ Wd, #lo */
    if (v >> 16) ins(0x72A00000u | ((v >> 16) << 5) | d);       /* MOVK Wd, #hi, LSL 16 */
}
static void movx(unsigned d, uint64_t v)
{
    ins(0xD2800000u | (uint32_t)((v & 0xFFFF) << 5) | d);       /* MOVZ Xd */
    for (unsigned k = 1; k < 4; k++)
        if ((v >> (16 * k)) & 0xFFFF) ins(0xF2800000u | (k << 21) | (uint32_t)(((v >> (16 * k)) & 0xFFFF) << 5) | d);
}

/* load / store with an offset from base register n: size 0 byte, 1 half, 2 word, 3 dword; sx: sign-extend to W */
static void ldst(unsigned size, bool load, bool sx, unsigned t, unsigned n, int32_t off)
{
    static const uint32_t st[4] = { 0x39000000u, 0x79000000u, 0xB9000000u, 0xF9000000u };
    uint32_t op = st[size] | (load ? (sx ? 0x00C00000u : 0x00400000u) : 0);
    if (off >= 0 && !(off & ((1 << size) - 1)) && (off >> size) < 4096) {
        ins(op | ((uint32_t)(off >> size) << 10) | (n << 5) | t);
        return;
    }
    movx(X16, (uint64_t)(int64_t)off);
    ins((op & ~0x01000000u) | 0x00206800u | (X16 << 16) | (n << 5) | t);   /* [Xn, X16] */
}
/* load / store [Xn, Xm] (register offset) */
static void ldst_reg(unsigned size, bool load, bool sx, unsigned t, unsigned n, unsigned m)
{
    static const uint32_t st[4] = { 0x38206800u, 0x78206800u, 0xB8206800u, 0xF8206800u };
    ins(st[size] | (load ? (sx ? 0x00C00000u : 0x00400000u) : 0) | (m << 16) | (n << 5) | t);
}
static void ld(unsigned t, unsigned n) { ldst(2, true, false, t, XC, R(n)); }   /* Wt = guest r n */
/* The host's flags still are those of the last flag-setting instruction, up to host_at (stores keep them): 1 all four,
 * 2 N and Z only */
static const uint8_t *host_at;
static int host_fl;
static void keeps_flags(const uint8_t *from) { if (host_at == from) host_at = bp; }
static void st(unsigned t, unsigned n) { const uint8_t *at = bp; ldst(2, false, false, t, XC, R(n)); keeps_flags(at); }
static void ldb(unsigned t, int32_t off) { ldst(0, true, false, t, XC, off); }
static void stb(unsigned t, int32_t off) { ldst(0, false, false, t, XC, off); }

/* data processing; w: 32-bit forms */
static void add_imm(bool x, bool s, unsigned d, unsigned n, uint32_t imm)   /* imm <= 4095, else via X16 */
{
    if (imm < 4096) { ins((x ? 0x91000000u : 0x11000000u) | (s ? 0x20000000u : 0) | (imm << 10) | (n << 5) | d); return; }
    if (x) movx(X16, imm); else movw(X16, imm);
    ins((x ? 0x8B000000u : 0x0B000000u) | (s ? 0x20000000u : 0) | (X16 << 16) | (n << 5) | d);
}
static void sub_imm(bool x, bool s, unsigned d, unsigned n, uint32_t imm)
{
    if (imm < 4096) { ins((x ? 0xD1000000u : 0x51000000u) | (s ? 0x20000000u : 0) | (imm << 10) | (n << 5) | d); return; }
    if (x) movx(X16, imm); else movw(X16, imm);
    ins((x ? 0xCB000000u : 0x4B000000u) | (s ? 0x20000000u : 0) | (X16 << 16) | (n << 5) | d);
}
/* register forms with LSL #sh on m: ADD 0x0B, SUB 0x4B (S: | 0x20), AND 0x0A, BIC 0x0A2, ORR 0x2A, ORN 0x2A2, EOR 0x4A,
 * ANDS 0x6A, BICS 0x6A2 */
enum { OP_ADD = 0x0B000000u, OP_ADDS = 0x2B000000u, OP_SUB = 0x4B000000u, OP_SUBS = 0x6B000000u,
       OP_AND = 0x0A000000u, OP_BIC = 0x0A200000u, OP_ORR = 0x2A000000u, OP_ORN = 0x2A200000u,
       OP_EOR = 0x4A000000u, OP_ANDS = 0x6A000000u, OP_BICS = 0x6A200000u };
static void rrr(uint32_t op, unsigned d, unsigned n, unsigned m, unsigned sh) { ins(op | (m << 16) | (sh << 10) | (n << 5) | d); }
static void rrr_x(uint32_t op, unsigned d, unsigned n, unsigned m) { ins(op | 0x80000000u | (m << 16) | (n << 5) | d); }
static void mov_w(unsigned d, unsigned m) { rrr(OP_ORR, d, ZR, m, 0); }
static void mov_x(unsigned d, unsigned m) { ins(0xAA000000u | (m << 16) | (ZR << 5) | d); }
static void tst_w(unsigned n) { rrr(OP_ANDS, ZR, n, n, 0); }
static void cset(unsigned d, unsigned cond) { ins(0x1A9F07E0u | ((cond ^ 1) << 12) | d); }
static void ubfm(unsigned d, unsigned n, unsigned immr, unsigned imms) { ins(0x53000000u | (immr << 16) | (imms << 10) | (n << 5) | d); }
static void sbfm(unsigned d, unsigned n, unsigned immr, unsigned imms) { ins(0x13000000u | (immr << 16) | (imms << 10) | (n << 5) | d); }

/* guest flags, a bit each: those the instruction being compiled has to store (the others are overwritten later in the
 * same run, which nothing can leave half-way), and those it has set */
enum { FL_N = 1, FL_Z = 2, FL_C = 4, FL_V = 8, FL_ALL = 15 };
static unsigned fl_live = FL_ALL, fl_set;
static bool fl_dead(int32_t d)
{
    unsigned f = d == OFF(fn) ? FL_N : d == OFF(fz) ? FL_Z : d == OFF(fc) ? FL_C : d == OFF(fv) ? FL_V : 0;
    fl_set |= f;
    return f && !(fl_live & f);
}
static void stf(unsigned t, int32_t off)         /* a guest flag from Wt */
{
    if (fl_dead(off)) return;
    const uint8_t *at = bp;
    stb(t, off);
    keeps_flags(at);
}
static void flag_cond(unsigned cond, int32_t off) { if (!fl_dead(off)) { cset(X1, cond); stb(X1, off); } }
static void store_nz(void) { flag_cond(MI, OFF(fn)); flag_cond(EQ, OFF(fz)); }
static void flags_nz(void) { store_nz(); host_at = bp; host_fl = 2; }
static void flags_arith(void)
{
    store_nz(); flag_cond(CS, OFF(fc)); flag_cond(VS, OFF(fv));
    host_at = bp; host_fl = 1;
}

static void add_cyc(uint32_t v) { if (v) add_imm(true, false, XCYC, XCYC, v); }
static void add_ins(uint32_t v) { if (v) add_imm(true, false, XINS, XINS, v); }
static void cmp_cyc_tgt(void) { rrr_x(OP_SUBS, ZR, XCYC, XTGT); }

/* branches: return the instruction to patch */
static uint8_t *bcond(unsigned cond) { uint8_t *f = bp; ins(0x54000000u | cond); return f; }
static uint8_t *cbz(bool nz, bool x, unsigned t) { uint8_t *f = bp; ins((x ? 0xB4000000u : 0x34000000u) | (nz ? 0x01000000u : 0) | t); return f; }
static uint8_t *tbz(bool nz, unsigned t, unsigned bit) { uint8_t *f = bp; ins(0x36000000u | (nz ? 0x01000000u : 0) | ((bit & 32) << 26) | ((bit & 31) << 19) | t); return f; }
static uint8_t *b_fwd(void) { uint8_t *f = bp; ins(0x14000000u); return f; }

static void patch(uint8_t *f, const uint8_t *to)
{
    uint32_t v;
    memcpy(&v, f, 4);
    int64_t d = (to - f) / 4;
    if ((v & 0x7C000000u) == 0x14000000u) v = (v & 0xFC000000u) | ((uint32_t)d & 0x03FFFFFFu);          /* B / BL */
    else if ((v & 0x7E000000u) == 0x36000000u) v = (v & 0xFFF8001Fu) | (((uint32_t)d & 0x3FFFu) << 5);  /* TBZ */
    else v = (v & 0xFF00001Fu) | (((uint32_t)d & 0x7FFFFu) << 5);                                       /* B.cond, CBZ */
    memcpy(f, &v, 4);
}
static void b_to(const uint8_t *to) { patch(b_fwd(), to); }

static void exit_pc(uint32_t pc, int status) { movw(X0, pc); st(X0, 15); movw(X0, (uint32_t)status); b_to(exit_code); }

static void call_handler(exec_fn fn, uint32_t h1, uint32_t h2)
{
    mov_x(X0, XC);
    movw(X1, h1);
    movw(X2, h2);
    movx(X16, (uint64_t)(uintptr_t)fn);
    ins(0xD63F0000u | (X16 << 5));               /* BLR X16 */
}

/* ---- trampolines ---- */
static void emit_trampolines(void)
{
    enter = (enter_fn)(void *)bp;
    ins(0xA9BA7BFDu);                            /* STP X29, X30, [SP, #-96]! */
    ins(0xA90153F3u);                            /* STP X19, X20, [SP, #16] */
    ins(0xA9025BF5u);                            /* STP X21, X22, [SP, #32] */
    ins(0xA90363F7u);                            /* STP X23, X24, [SP, #48] */
    ldst(3, false, false, WFS, ZR, 64);          /* STR X25, [SP, #64] */
    ins(0x910003FDu);                            /* MOV X29, SP */
    mov_x(XC, X0);
    mov_x(XTGT, X1);
    mov_x(XEP, X3);
    ldst(2, true, false, WEP0, XEP, 0);          /* W24 = epoch */
    ldst(3, true, false, XCYC, XC, OFF(cycles));
    ldb(WFS, OFF(fs));
    movx(XINS, 0);
    ins(0xD61F0000u | (X2 << 5));                /* BR X2 */
    while ((uintptr_t)bp & 15) ins(0xD4200000u); /* BRK */
    exit_code = bp;
    stb(WFS, OFF(fs));
    ldst(3, false, false, XCYC, XC, OFF(cycles));
    ldst(3, true, false, X1, XC, OFF(insn_count));
    rrr_x(OP_ADD, X1, X1, XINS);
    ldst(3, false, false, X1, XC, OFF(insn_count));
    ldst(3, true, false, WFS, ZR, 64);           /* LDR X25, [SP, #64] */
    ins(0xA94363F7u);                            /* LDP X23, X24, [SP, #48] */
    ins(0xA9425BF5u);                            /* LDP X21, X22, [SP, #32] */
    ins(0xA94153F3u);                            /* LDP X19, X20, [SP, #16] */
    ins(0xA8C67BFDu);                            /* LDP X29, X30, [SP], #96 */
    ins(0xD65F03C0u);                            /* RET */
    while ((uintptr_t)bp & 15) ins(0xD4200000u);
    bstart = bp;
}

static bool setup(void)
{
    void *m = mmap(0, JIT_BUF_SIZE, PROT_READ | PROT_WRITE | PROT_EXEC, JIT_MAP_FLAGS, -1, 0);
    if (m == MAP_FAILED) return false;
    buf = bp = m;
    write_on();
    emit_trampolines();
    write_off(buf, bp);
    return true;
}

static void link_jump(uint8_t *field, const uint8_t *to)
{
    write_on();
    patch(field, to);
    write_off(field, field + 4);
}

static void flush_all(void)
{
    link_reset();
    for (unsigned i = 0; i < nrams; i++)
        if (rams[i]->jit) memset(rams[i]->jit, 0, (rams[i]->size / 2) * sizeof *rams[i]->jit);
    bp = bstart;
    jit_epoch++;
}

/* ---- inline register-only instructions; false: call the handler instead ---- */
static void op_imm(uint32_t op, unsigned d, unsigned n, uint32_t imm)   /* op W d, W n, #imm (any 32-bit value) */
{
    if ((op == OP_ADD || op == OP_ADDS) && imm < 4096) { add_imm(false, op == OP_ADDS, d, n, imm); return; }
    if ((op == OP_SUB || op == OP_SUBS) && imm < 4096) { sub_imm(false, op == OP_SUBS, d, n, imm); return; }
    movw(X2, imm);
    rrr(op, d, n, X2, 0);
}

/* in_it: a 16-bit instruction inside an IT block sets no flags (except the comparisons) */
static bool emit_simple_it(unsigned jop, uint32_t h1, uint32_t h2, bool in_it)
{
    unsigned d, n, m, sh;
    uint32_t imm;
    const bool sf = !in_it;
    switch (jop) {
    case JOP_NOP: return true;
    case JOP_MOVS8:
        d = BITS(h1, 10, 8); imm = h1 & 0xFF;
        movw(X0, imm); st(X0, d);
        if (sf) { stf(ZR, OFF(fn)); if (imm) stf(ZR, OFF(fz)); else { movw(X1, 1); stf(X1, OFF(fz)); } }
        return true;
    case JOP_CMP8: ld(X0, BITS(h1, 10, 8)); sub_imm(false, true, ZR, X0, h1 & 0xFF); flags_arith(); return true;
    case JOP_ADDS8: d = BITS(h1, 10, 8); ld(X0, d); add_imm(false, sf, X0, X0, h1 & 0xFF); st(X0, d); if (sf) flags_arith(); return true;
    case JOP_SUBS8: d = BITS(h1, 10, 8); ld(X0, d); sub_imm(false, sf, X0, X0, h1 & 0xFF); st(X0, d); if (sf) flags_arith(); return true;
    case JOP_ADDSUB3:
        d = h1 & 7; n = (h1 >> 3) & 7; m = (h1 >> 6) & 7;
        ld(X0, n);
        if (BIT(h1, 10)) { if (BIT(h1, 9)) sub_imm(false, sf, X0, X0, m); else add_imm(false, sf, X0, X0, m); }
        else { ld(X1, m); rrr(BIT(h1, 9) ? (sf ? OP_SUBS : OP_SUB) : (sf ? OP_ADDS : OP_ADD), X0, X0, X1, 0); }
        st(X0, d);
        if (sf) flags_arith();
        return true;
    case JOP_SHIFT: {
        unsigned type = (h1 >> 11) & 3, k = BITS(h1, 10, 6);
        d = h1 & 7; m = (h1 >> 3) & 7;
        if (!k && type) return false;
        ld(X0, m);
        if (!k) { st(X0, d); if (sf) { tst_w(X0); flags_nz(); } return true; }
        unsigned cbit = type == 0 ? 32 - k : k - 1;
        if (sf) { ubfm(X1, X0, cbit, cbit); stf(X1, OFF(fc)); }   /* the last bit shifted out */
        if (type == 0) ubfm(X0, X0, (32 - k) & 31, 31 - k);    /* LSL */
        else if (type == 1) ubfm(X0, X0, k, 31);                /* LSR */
        else sbfm(X0, X0, k, 31);                               /* ASR */
        st(X0, d);
        if (sf) { tst_w(X0); flags_nz(); }
        return true;
    }
    case JOP_DP16:
        d = h1 & 7; n = (h1 >> 3) & 7;
        switch (BITS(h1, 9, 6)) {
        case 0x0: ld(X0, d); ld(X1, n); rrr(OP_AND, X0, X0, X1, 0); st(X0, d); if (sf) { tst_w(X0); flags_nz(); } return true;
        case 0x1: ld(X0, d); ld(X1, n); rrr(OP_EOR, X0, X0, X1, 0); st(X0, d); if (sf) { tst_w(X0); flags_nz(); } return true;
        case 0xC: ld(X0, d); ld(X1, n); rrr(OP_ORR, X0, X0, X1, 0); st(X0, d); if (sf) { tst_w(X0); flags_nz(); } return true;
        case 0xE: ld(X0, d); ld(X1, n); rrr(OP_BIC, X0, X0, X1, 0); st(X0, d); if (sf) { tst_w(X0); flags_nz(); } return true;
        case 0x8: ld(X0, d); ld(X1, n); rrr(OP_ANDS, ZR, X0, X1, 0); flags_nz(); return true;      /* TST */
        case 0xA: ld(X0, d); ld(X1, n); rrr(OP_SUBS, ZR, X0, X1, 0); flags_arith(); return true;   /* CMP */
        case 0xB: ld(X0, d); ld(X1, n); rrr(OP_ADDS, ZR, X0, X1, 0); flags_arith(); return true;   /* CMN */
        case 0xF: ld(X1, n); rrr(OP_ORN, X0, ZR, X1, 0); st(X0, d); if (sf) { tst_w(X0); flags_nz(); } return true;   /* MVN */
        case 0x9: ld(X1, n); rrr(sf ? OP_SUBS : OP_SUB, X0, ZR, X1, 0); st(X0, d); if (sf) flags_arith(); return true;   /* RSB #0 */
        case 0xD: ld(X0, d); ld(X1, n); ins(0x1B007C00u | (X1 << 16) | (X0 << 5) | X0); st(X0, d);  /* MUL */
                  if (sf) { tst_w(X0); flags_nz(); } return true;
        default: return false;
        }
    case JOP_MOVHI: ld(X0, BITS(h1, 6, 3)); st(X0, (h1 & 7) | (BIT(h1, 7) << 3)); return true;
    case JOP_ADDHI: d = (h1 & 7) | (BIT(h1, 7) << 3); ld(X0, BITS(h1, 6, 3)); ld(X1, d); rrr(OP_ADD, X1, X1, X0, 0); st(X1, d); return true;
    case JOP_CMPHI: ld(X0, (h1 & 7) | (BIT(h1, 7) << 3)); ld(X1, BITS(h1, 6, 3)); rrr(OP_SUBS, ZR, X0, X1, 0); flags_arith(); return true;
    case JOP_SXTH: ld(X0, (h1 >> 3) & 7); sbfm(X0, X0, 0, 15); st(X0, h1 & 7); return true;
    case JOP_SXTB: ld(X0, (h1 >> 3) & 7); sbfm(X0, X0, 0, 7); st(X0, h1 & 7); return true;
    case JOP_UXTH: ld(X0, (h1 >> 3) & 7); ubfm(X0, X0, 0, 15); st(X0, h1 & 7); return true;
    case JOP_UXTB: ld(X0, (h1 >> 3) & 7); ubfm(X0, X0, 0, 7); st(X0, h1 & 7); return true;
    case JOP_ADDSP: ld(X0, 13); add_imm(false, false, X0, X0, (h1 & 0x7F) * 4u); st(X0, 13); return true;
    case JOP_SUBSP: ld(X0, 13); sub_imm(false, false, X0, X0, (h1 & 0x7F) * 4u); st(X0, 13); return true;
    case JOP_ADDRSP: ld(X0, 13); add_imm(false, false, X0, X0, (h1 & 0xFF) * 4u); st(X0, BITS(h1, 10, 8)); return true;
    case JOP_AND_LSL: case JOP_BIC_LSL: case JOP_ORR_LSL: case JOP_EOR_LSL: case JOP_ADD_LSL: case JOP_SUB_LSL: {
        static const uint32_t ops[] = { OP_AND, OP_BIC, OP_ORR, OP_EOR, OP_ADD, OP_SUB };
        d = BITS(h2, 11, 8); n = h1 & 0xF; m = h2 & 0xF; sh = (BITS(h2, 14, 12) << 2) | BITS(h2, 7, 6);
        ld(X0, m); ld(X1, n);
        rrr(ops[jop - JOP_AND_LSL], X0, X1, X0, sh);   /* n op (m << sh) */
        st(X0, d);
        return true;
    }
    case JOP_MOV_W: ld(X0, h2 & 0xF); st(X0, BITS(h2, 11, 8)); return true;
    case JOP_MOV_IMM: movw(X0, dc_expand_imm(h1, h2)); st(X0, BITS(h2, 11, 8)); return true;
    case JOP_MVN_IMM: movw(X0, ~dc_expand_imm(h1, h2)); st(X0, BITS(h2, 11, 8)); return true;
    case JOP_AND_IMM: case JOP_BIC_IMM: case JOP_ORR_IMM: case JOP_EOR_IMM: case JOP_ADD_IMM: case JOP_SUB_IMM: {
        static const uint32_t ops[] = { OP_AND, OP_AND, OP_ORR, OP_EOR, OP_ADD, OP_SUB };
        imm = dc_expand_imm(h1, h2);
        if (jop == JOP_BIC_IMM) imm = ~imm;
        ld(X0, h1 & 0xF); op_imm(ops[jop - JOP_AND_IMM], X0, X0, imm); st(X0, BITS(h2, 11, 8));
        return true;
    }
    case JOP_CMP_IMM: ld(X0, h1 & 0xF); op_imm(OP_SUBS, ZR, X0, dc_expand_imm(h1, h2)); flags_arith(); return true;
    default: return false;
    }
}

static bool emit_simple(unsigned jop, uint32_t h1, uint32_t h2) { return emit_simple_it(jop, h1, h2, false); }

/* the guest flags into NZCV, for a B.cond on the guest's own condition code */
static void load_nzcv(void)
{
    ldb(X0, OFF(fn)); ldb(X1, OFF(fz)); ldb(X2, OFF(fc)); ldb(X3, OFF(fv));
    rrr(OP_ORR, X0, X3, X0, 3);                  /* fv | fn << 3 */
    rrr(OP_ORR, X0, X0, X1, 2);
    rrr(OP_ORR, X0, X0, X2, 1);
    ubfm(X0, X0, 4, 3);                          /* LSL #28 */
    ins(0xD51B4200u | X0);                       /* MSR NZCV, X0 */
}

/* branch when guest condition 0..13 passes: on the host's flags when they are still those of the instruction just before */
static uint8_t *emit_cond(unsigned cond)
{
    static const int32_t flag[4] = { OFF(fz), OFF(fc), OFF(fn), OFF(fv) };
    if (host_at == bp && (host_fl == 1 || cond < 2 || cond == 4 || cond == 5)) return bcond(cond);
    if (cond < 8) { ldb(X0, flag[cond >> 1]); return cbz(!(cond & 1), false, X0); }
    load_nzcv();
    return bcond(cond);
}

struct fix { uint8_t *field; uint32_t pc; uint32_t cost; };
static void exit_indirect(void);

struct slow {                                    /* out-of-line handler call for one load / store */
    uint8_t *field[8]; unsigned nfield;
    const struct fs_step *run; unsigned k;       /* a run of register-only instructions whose time is still to be added */
    int kind, rt;                                /* >= 0: the code at back counts on these stamps (cpu_int.h LS_*) */
    bool prompt[2];                              /* and on the next instruction starting at once */
    exec_fn fn; uint32_t h1, h2, pc, next;
    uint8_t *back;                               /* where the fast path continues */
    uint8_t it;                                  /* non-zero: the last instruction of an IT block, run through
                                                    dc_it_step with this ITSTATE */
};
struct inval { uint8_t *field[2]; uint32_t size, next; uint8_t *back; };
struct ldst {                                   /* mode 0 n+imm, 1 n+m, 2 imm; size = bytes covered */
    bool load, sx; unsigned size, t, n, m; int mode; uint32_t imm;
    bool neg; unsigned shift; int wbmode;        /* n - imm; n + (m << shift); writeback 1 pre (n = address),
                                                    2 post (address n, then n = n +/- imm) */
    bool multi, wb, db; uint32_t list; unsigned cnt;   /* LDM / STM / PUSH / POP: words of list, base n */
};

static bool ldst_decode(unsigned jop, uint32_t h1, uint32_t h2, uint32_t pc, struct ldst *d)
{
    memset(d, 0, sizeof *d);
    if (jop == JOP_LDST12) {
        d->size = 1u << BITS(h1, 6, 5); d->load = BIT(h1, 4); d->sx = BIT(h1, 8);
        d->n = h1 & 0xF; d->t = h2 >> 12; d->imm = h2 & 0xFFF;
        return d->size <= 4;
    }
    if (jop == JOP_LDST32) {                     /* the forms of ldst_single (exec.c), the same results */
        unsigned size = BITS(h1, 6, 5);
        d->load = BIT(h1, 4); d->sx = BIT(h1, 8); d->n = h1 & 0xF; d->t = h2 >> 12; d->size = 1u << size;
        if (size == 3 || (!d->load && d->sx) || d->t == 15) return false;   /* undefined, PLD, loads / stores of PC */
        if (d->n == 15) {                        /* literal */
            if (!d->load) return false;
            uint32_t base = (pc + 4) & ~3u, imm = h2 & 0xFFF;
            d->mode = 2; d->imm = BIT(h1, 7) ? base + imm : base - imm;
            return true;
        }
        if (BIT(h1, 7)) { d->imm = h2 & 0xFFF; return true; }      /* imm12 */
        if (BIT(h2, 11)) {                       /* imm8 with P U W (P U W = 1 1 0, LDRT and friends: handler) */
            unsigned puw = BITS(h2, 10, 8);
            if (puw == 6 || !(puw & 5)) return false;
            d->imm = h2 & 0xFF; d->neg = !BIT(h2, 9);
            d->wbmode = BIT(h2, 8) ? (BIT(h2, 10) ? 1 : 2) : 0;
            if (d->wbmode && d->n == d->t && !d->load) return false;   /* unpredictable: the handler decides */
            return true;
        }
        if (BITS(h2, 11, 6) == 0) {              /* register offset */
            d->mode = 1; d->m = h2 & 0xF; d->shift = BITS(h2, 5, 4);
            return d->m != 13 && d->m != 15;
        }
        return false;
    }
    unsigned rd = h1 & 7, rn = (h1 >> 3) & 7, k = BITS(h1, 10, 6);
    switch (h1 >> 11) {
    case 0x09: d->load = true; d->size = 4; d->t = BITS(h1, 10, 8); d->mode = 2;
               d->imm = ((pc + 4) & ~3u) + (h1 & 0xFF) * 4u; return true;
    case 0x0A: case 0x0B: {
        static const uint8_t sz[8] = { 4, 2, 1, 1, 4, 2, 1, 2 };
        unsigned op = BITS(h1, 11, 9);
        d->size = sz[op]; d->load = op >= 3; d->sx = op == 3 || op == 7;
        d->t = rd; d->n = rn; d->m = (h1 >> 6) & 7; d->mode = 1;
        return true;
    }
    case 0x0C: case 0x0D: d->size = 4; d->imm = k * 4u; break;
    case 0x0E: case 0x0F: d->size = 1; d->imm = k; break;
    case 0x10: case 0x11: d->size = 2; d->imm = k * 2u; break;
    case 0x12: case 0x13:
        d->size = 4; d->load = BIT(h1, 11); d->t = BITS(h1, 10, 8); d->n = 13; d->imm = (h1 & 0xFF) * 4u;
        return true;
    default: return false;
    }
    d->load = BIT(h1, 11); d->t = rd; d->n = rn;
    return true;
}

/* address in w0 -> x1 = offset into the data entry that holds it, x5 = its host pointer, x7 = its ram_t, w8 = its RAM offset
 * (stores); var: w13 = its core_t.data_var, else w6 = its wait (loads); a miss branches to the slow stub. The entries'
 * bases and sizes are multiples of 4 (bus_access), so an aligned access that starts inside ends inside. */
static void emit_region(const struct ldst *d, struct slow *sl, bool var)
{
    struct { int32_t base, size, ptr, wait, wr, ram, ramoff, var; } e[2] = {
        { OFF(data_base), OFF(data_size), OFF(data_ptr), OFF(data_wait), OFF(data_writable), OFF(data_ram), OFF(data_ramoff), OFF(data_var) },
        { OFF(data2_base), OFF(data2_size), OFF(data2_ptr), OFF(data2_wait), OFF(data2_writable), OFF(data2_ram), OFF(data2_ramoff), OFF(data2_var) },
    };
    uint8_t *done = 0;
    unsigned amask = d->multi ? 3 : d->size - 1;
    if (amask) {                                 /* TST W0, #amask (1 or 3); misaligned: the handler */
        ins(0x7200001Fu | ((amask == 3 ? 1u : 0u) << 10));
        sl->field[sl->nfield++] = bcond(NE);
    }
    for (int i = 0; i < 2; i++) {
        uint8_t *miss[3]; unsigned nm = 0;
        ldst(2, true, false, X2, XC, e[i].base);
        rrr(OP_SUB, X1, X0, X2, 0);              /* w1 = address - base (zero-extended into x1) */
        ldst(2, true, false, X3, XC, e[i].size);
        if (d->multi) {
            sub_imm(false, true, X3, X3, d->size);
            miss[nm++] = bcond(CC);              /* size < access (or no region) */
            rrr(OP_SUBS, ZR, X1, X3, 0);
            miss[nm++] = bcond(HI);
        } else {
            rrr(OP_SUBS, ZR, X1, X3, 0);
            miss[nm++] = bcond(CS);
        }
        if (!d->load) { ldb(X4, e[i].wr); miss[nm++] = cbz(false, false, X4); }
        ldst(3, true, false, X5, XC, e[i].ptr);
        if (var) ldst(1, true, false, X13, XC, e[i].var);
        else if (d->load) ldb(X6, e[i].wait);
        if (!d->load) { ldst(3, true, false, X7, XC, e[i].ram); ldst(2, true, false, X8, XC, e[i].ramoff); }
        if (i == 0) {
            done = b_fwd();
            for (unsigned j = 0; j < nm; j++) patch(miss[j], bp);
        } else {
            for (unsigned j = 0; j < nm; j++) sl->field[sl->nfield++] = miss[j];
        }
    }
    patch(done, bp);
}

static bool multi_decode(unsigned jop, uint32_t h1, uint32_t h2, struct ldst *d)
{
    memset(d, 0, sizeof *d);
    d->multi = d->wb = true;
    switch (jop) {
    case JOP_PUSH: d->n = 13; d->list = (h1 & 0xFF) | (BIT(h1, 8) << 14); d->db = true; break;
    case JOP_POP: d->n = 13; d->list = (h1 & 0xFF) | (BIT(h1, 8) << 15); d->load = true; break;
    case JOP_STM16: d->n = BITS(h1, 10, 8); d->list = h1 & 0xFF; break;
    case JOP_LDM16: d->n = BITS(h1, 10, 8); d->list = h1 & 0xFF; d->load = true; break;
    case JOP_LDM32: {
        unsigned op = BITS(h1, 8, 7);
        if (op == 0 || op == 3) return false;
        d->n = h1 & 0xF; d->list = h2; d->db = op == 2; d->load = BIT(h1, 4); d->wb = BIT(h1, 5);
        if (d->n == 15 || (d->list & 0x2000) || (!d->load && (d->list & 0x8000))) return false;
        break;
    }
    default: return false;
    }
    d->cnt = (unsigned)__builtin_popcount(d->list);
    if (!d->cnt) return false;
    if (d->load && (d->list & (1u << d->n))) d->wb = false;
    d->size = 4 * d->cnt;
    return true;
}

/* ram_written() for a store of `size` bytes at RAM offset w8 + w1 (ram_t in x7): a page holding decoded entries
 * (ro - 2 or ro + size - 1) goes to the invalidation stub; w10 keeps the RAM offset for it */
static void emit_code_check(struct inval *iv, uint32_t size, uint32_t next)
{
    ldst(3, true, false, X13, X7, (int32_t)offsetof(ram_t, codepg));
    uint8_t *nocode = cbz(false, true, X13);
    rrr(OP_ADD, X10, X8, X1, 0);                 /* w10 = RAM offset */
    sub_imm(false, true, X11, X10, 2);
    ins(0x1A9F2000u | (X11 << 5) | X11);         /* CSEL W11, W11, WZR, CS: max(off - 2, 0) */
    ubfm(X11, X11, 8, 31);                       /* LSR #8 */
    ldst_reg(0, true, false, X12, X13, X11);
    iv->field[0] = cbz(true, false, X12);
    add_imm(false, false, X11, X10, size - 1);
    ubfm(X11, X11, 8, 31);
    ldst_reg(0, true, false, X12, X13, X11);
    iv->field[1] = cbz(true, false, X12);
    patch(nocode, bp);
    iv->size = size; iv->next = next;
}

/* the block being compiled */
static struct {
    ram_t *r; struct dc_entry *base; uint32_t fbase, olim, fsz, fw, map;
    bool plain; const uint8_t *ptr;              /* core_t.fetch_plain, fetch_ptr */
    unsigned ftn;                                /* the number of */
    const struct fetch_tab *ft;                  /* the fetch unit's costs at fw */
    uint8_t *ind[64]; unsigned nind;
} cx;

/* ---- the fetch unit (cpu_int.h), as jit_x64.c: state in W25 while blocks run ([core + fs] around handlers and
 * outside), cycles to XCYC. All clobber X3, X4 ---- */
static void ldrh_idx(unsigned t, unsigned n, unsigned m) { ins(0x78607800u | (m << 16) | (n << 5) | t); }   /* LDRH Wt, [Xn, Xm, LSL #1] */
static void fs_look(const void *table, unsigned idx)
{
    movx(X4, (uint64_t)(uintptr_t)table);
    ldrh_idx(X3, X4, idx);
}
static void fs_tail(void)                        /* W3 = the fs_step */
{
    ubfm(WFS, X3, 0, 7);
    ubfm(X3, X3, 8, 31);
    rrr_x(OP_ADD, XCYC, XCYC, X3);
}
/* whole instructions, all their cycles in the table */
static void emit_frun(const struct fs_step *t) { fs_look(t, WFS); fs_tail(); }
/* the run before a load / store and the load / store itself in one step: the table of variant (W13 + W6) / FS_MAX,
 * W13 a multiple of FS_MAX, W6 the region's wait (0 or 1) */
static void emit_flast(const struct fs_step *t, bool wait)
{
    rrr(OP_ADD, X3, WFS, X13, 0);
    if (wait) rrr(OP_ADD, X3, X3, X6, 8);
    fs_look(t, X3);
    fs_tail();
}
/* the register-only instructions before the one being compiled, their time not yet added; what the last load / store
 * left behind (cpu_int.h LS_*), as far as it is known here: LSK_ANY, LSK_NONE (time has passed since), or its
 * kind; LSK_START: a block's first instruction, nearly always after a branch: checked, as LSK_NONE if so, else the handler */
enum { LSK_START = -3, LSK_ANY = -2, LSK_NONE = -1 };
struct pend {
    uint16_t step[JIT_MAX_INSNS + 1]; unsigned k; int kind, rt; bool prompt[2];
    bool stamp;                                  /* the load / store leaves its stamps in the core: not when a register-only
                                                    instruction follows, whose time makes them void */
};

/* after a load / store timed by table t (its first nv variants): can the next instruction [32-bit] always start at once? */
static void set_prompt(struct pend *p, const struct fs_step *t, unsigned nv)
{
    for (unsigned w = 0; w < 2; w++) {
        p->prompt[w] = t != 0;
        for (unsigned i = 0; t && i < nv; i++)
            for (unsigned a = 0; a < cx.ft->nstate; a++)
                if (cx.ft->start[w][t[i * FS_MAX + a].fs].add) p->prompt[w] = false;
    }
}
static void start_late(bool wide)                /* W3 = start[wide]'s wait in this state */
{
    fs_look(cx.ft->start[wide], WFS);
    ubfm(X3, X3, 8, 15);
}
/* an instruction starts: its wait to XCYC, the state within it to W12 */
static void emit_fstart(bool wide)
{
    fs_look(cx.ft->start[wide], WFS);
    ubfm(X12, X3, 0, 7);
    ubfm(X3, X3, 8, 31);
    rrr_x(OP_ADD, XCYC, XCYC, X3);
}
_Static_assert(FS_IN == 256 && FE_CYC == 16 && FS_MAX == 256, "the shifts below");
/* and ends after W6 cycles: event ev, + W13 table entries */
static void emit_ffinish(unsigned ev)
{
    movw(X3, FE_CYC - 1);
    rrr(OP_SUBS, ZR, X6, X3, 0);
    ins(0x1A800000u | (X3 << 16) | (CC << 12) | (X6 << 5) | X3);   /* CSEL W3, W6, W3, CC */
    rrr(OP_ADD, X3, X12, X3, 8);
    rrr(OP_ADD, X3, X3, X13, 0);
    rrr_x(OP_ADD, XCYC, XCYC, X6);
    fs_look(cx.ft->finish[ev], X3);
    fs_tail();
}
/* W13 = the entries from FE_DATA (a load: FE_LDATA) to ev when the guest address in W0 lies in the code's bank, else 0 */
static void emit_bank(unsigned ev)
{
    movw(X13, cx.fbase);
    rrr(OP_SUB, X13, X0, X13, 0);
    movw(X3, cx.fsz);
    rrr(OP_SUBS, ZR, X13, X3, 0);
    movw(X13, (ev - (ev == FE_LOAD ? FE_LDATA : FE_DATA)) * FE_CYC * FS_IN);
    ins(0x1A800000u | (ZR << 16) | (CC << 12) | (X13 << 5) | X13);   /* CSEL W13, W13, WZR, CC */
}
/* a taken branch, all its cycles: to the target in W2 */
static void emit_taken_w2(void)
{
    ubfm(X3, X2, 1, 1);
    rrr(OP_ADD, X3, WFS, X3, 8);                 /* + its halfword * FS_MAX */
    fs_look(cx.ft->taken[0], X3);
    fs_tail();
}

static void multi_stamp(bool load)               /* multi_cost's stamps, XCYC = the end */
{
    ldst(3, false, false, XCYC, XC, OFF(ls_end));
    movw(X17, load ? LS_MULTI : LS_STORE_PEND); stb(X17, OFF(ls_kind));
}

static void check_start(struct pend *p, struct slow *sl)
{
    if (p->kind != LSK_START) return;
    ldst(3, true, false, X17, XC, OFF(ls_end));  /* directly after a load / store */
    rrr_x(OP_SUBS, ZR, XCYC, X17);
    sl->field[sl->nfield++] = bcond(EQ);
    p->kind = LSK_NONE;
}

static bool emit_multi(const struct ldst *d, uint32_t next, struct slow *sl, struct inval *iv,
                       struct fix *keep, unsigned *nkeep, bool wide, struct pend *p, bool check)
{
    check_start(p, sl);
    const bool pc = d->load && (d->list & 0x8000);
    const bool known = p->kind != LSK_ANY;       /* the hand-over is known: one step in the fetch unit's tables */
    const unsigned k0 = p->k;
    const struct fs_step *last = 0;
    ld(X0, d->n);
    if (d->db) sub_imm(false, false, X0, X0, d->size);
    emit_region(d, sl, !d->load || (known && !pc));
    rrr_x(OP_ADD, X9, X5, X1);                   /* x9 = host address of the first word */
    iv->field[0] = 0;
    if (d->load) {
        if (pc) {                                /* the new PC first: a value the fast path cannot take -> handler */
            ldst(2, true, false, X10, X9, (int32_t)(4 * (d->cnt - 1)));
            sl->field[sl->nfield++] = tbz(false, X10, 0);          /* Thumb bit clear */
            ldst(2, true, false, X11, XC, OFF(ipsr));
            uint8_t *thread = cbz(false, false, X11);
            ubfm(X11, X10, 28, 31);              /* LSR #28 */
            sub_imm(false, true, ZR, X11, 15);   /* EXC_RETURN */
            sl->field[sl->nfield++] = bcond(EQ);
            patch(thread, bp);
        }
        unsigned k = 0;
        for (unsigned i = 0; i < 15; i++) {
            if (!(d->list & (1u << i))) continue;
            ldst(2, true, false, X2, X9, (int32_t)(4 * k++));
            st(X2, i);
        }
        if (known) {
            unsigned n = (pc ? 5 : 2) + d->cnt + (p->kind == LSK_NONE ? 1 : p->kind == LS_STORE_PEND);
            const uint16_t v[4] = { FLAST(pc ? FE_TAKEN : FE_DATA, n), FLAST(pc ? FE_TAKEN : FE_DATA, n + 1),
                                    FLAST(pc ? FE_TAKEN + 1 : FE_LOADM, n), FLAST(pc ? FE_TAKEN + 1 : FE_LOADM, n + 1) };
            if (pc) {
                ubfm(X13, X10, 1, 1);
                rrr(OP_ADD, X13, ZR, X13, 9);    /* the target's halfword * 2 * FS_MAX */
            }
            last = fetch_run_last(cx.ftn, p->step, k0, wide, v, p->kind >= 0 && p->kind != LS_STORE_PEND);
            emit_flast(last, pc);
            goto timed;
        }
        emit_fstart(wide);
        movw(X15, 1);                            /* multi_cost's hand-over */
        ldst(3, true, false, X17, XC, OFF(ls_end));
        rrr_x(OP_SUBS, ZR, XCYC, X17);
        uint8_t *nd = bcond(NE);
        ldb(X17, OFF(ls_kind));
        sub_imm(false, true, ZR, X17, LS_STORE_PEND);
        cset(X15, EQ);
        patch(nd, bp);
        rrr(OP_ADD, X6, X6, X15, 0);             /* the wait once (burst) */
        add_imm(false, false, X6, X6, (pc ? 5 : 2) + d->cnt);
    timed:;
    } else {
        unsigned k = 0;
        for (unsigned i = 0; i < 15; i++) {
            if (!(d->list & (1u << i))) continue;
            ld(X2, i);
            ldst(2, false, false, X2, X9, (int32_t)(4 * k++));
        }
        const uint16_t v[4] = { FLAST(FE_DATA, 1 + d->cnt), FLAST(FE_DATA, 1 + d->cnt),
                                FLAST(FE_STOREM, 1 + d->cnt), FLAST(FE_STOREM, 1 + d->cnt) };
        last = fetch_run_last(cx.ftn, p->step, k0, wide, v, 0);
        emit_flast(last, false);
    }
    if (d->wb) { ld(X2, d->n); if (d->db) sub_imm(false, false, X2, X2, d->size); else add_imm(false, false, X2, X2, d->size); st(X2, d->n); }
    if (pc) {
        ins(0x121F7800u | (X10 << 5) | X2);      /* AND W2, W10, #~1 */
        st(X2, 15);
        movw(X17, LS_MULTI); stb(X17, OFF(ls_kind));
        if (!known) {
            ubfm(X13, X2, 1, 1);
            rrr(OP_ADD, X13, ZR, X13, 12);       /* the target's halfword * FE_CYC * FS_IN */
            emit_ffinish(FE_TAKEN);
        }
        add_ins(1 + k0);
        sl->back = bp;
        exit_indirect();
        return true;
    }
    if (d->load && !known) {
        emit_bank(FE_LOADM);
        emit_ffinish(FE_DATA);
    }
    if (p->stamp) multi_stamp(d->load);
    p->kind = d->load ? LS_MULTI : LS_STORE_PEND;
    p->rt = -1;
    set_prompt(p, last, 4);
    add_ins(1 + k0);
    if (!d->load) emit_code_check(iv, d->size, next);
    iv->back = bp;
    if (check) {
        cmp_cyc_tgt();
        keep[(*nkeep)++] = (struct fix){ bcond(CS), next, 0 };
    }
    sl->back = bp;
    return false;
}


enum { CK_NORMAL, CK_IT, CK_IT_STEP, CK_IT_LAST };

/* exec.c ld_cost / st_cost inline, as jit_x64.c */
static void emit_ldst(const struct ldst *d, uint32_t next, struct slow *sl, struct inval *iv,
                      struct fix *keep, unsigned *nkeep, bool wide, struct pend *p, bool check)
{
    check_start(p, sl);
    const bool known = p->kind != LSK_ANY;       /* the hand-over is known: one step in the fetch unit's tables */
    const unsigned k0 = p->k;
    const unsigned alone = 3 - ld_nop(cx.ptr, next - cx.fbase, cx.fsz);   /* a load that isn't pipelined */
    const struct fs_step *last = 0;
    if (known && cx.plain && d->load && d->mode == 2 && d->size == 4 && !(d->imm & 3) && d->imm - cx.fbase < cx.fsz) {
        /* a literal: a word of the RAM the code runs from, its place and its cycles known here */
        movx(X0, (uint64_t)(uintptr_t)(cx.ptr + (d->imm - cx.fbase)));
        ldst(2, true, false, X2, X0, 0);
        st(X2, d->t);
        unsigned n = p->kind == LSK_NONE ? alone : p->kind < LS_LOAD ? 2 + (unsigned)p->kind : p->kind == LS_LOAD_WB ? 2 : 1;
        const uint16_t ev = FLAST(FE_LOAD, n + (cx.fw != 0)), v[4] = { ev, ev, ev, ev };
        last = fetch_run_last(cx.ftn, p->step, k0, wide, v, p->kind == LSK_NONE ? 0 : (int)alone - (int)n);
        emit_frun(last);
        goto timed;
    }
    if (d->mode == 2) movw(X0, d->imm);
    else {
        ld(X0, d->n);
        if (d->mode == 1) { ld(X2, d->m); rrr(OP_ADD, X0, X0, X2, d->shift); }   /* ADD W0, W0, W2, LSL #s */
        else if (d->wbmode == 2) {               /* post-indexed: w14 = n +/- imm, the address is n */
            if (d->neg) sub_imm(false, false, X14, X0, d->imm); else add_imm(false, false, X14, X0, d->imm);
        } else {
            if (d->imm) { if (d->neg) sub_imm(false, false, X0, X0, d->imm); else add_imm(false, false, X0, X0, d->imm); }
            if (d->wbmode == 1) mov_w(X14, X0);  /* pre-indexed */
        }
    }
    emit_region(d, sl, known || (!d->load && d->mode == 1));
    const unsigned sz = d->size == 4 ? 2 : d->size == 2 ? 1 : 0;
    if (d->load) {
        ldst_reg(sz, true, d->sx, X2, X5, X1);
        if (d->wbmode) st(X14, d->n);            /* before r t: t wins */
        st(X2, d->t);
        if (known) {
            unsigned n = alone;                  /* ld_cost */
            if (p->kind != LSK_NONE) {
                if (p->kind < LS_LOAD) n = 2 + (unsigned)p->kind;
                else if ((d->mode == 2 || p->rt != (int)d->n) && (d->mode != 1 || p->rt != (int)d->m))
                    n = d->wbmode || p->kind == LS_LOAD_WB ? 2 : 1;
                else n = 3;
            }
            const uint16_t v[4] = { FLAST(FE_LDATA, n), FLAST(FE_LDATA, n + 1), FLAST(FE_LOAD, n), FLAST(FE_LOAD, n + 1) };
            last = fetch_run_last(cx.ftn, p->step, k0, wide, v, p->kind == LSK_NONE ? 0 : (int)alone - (int)n);
            emit_flast(last, false);
            goto timed;
        }
        emit_fstart(wide);
        uint8_t *nd[4]; unsigned nnd = 0;        /* W15 = ld_cost's cycles */
        movw(X15, alone);
        ldst(3, true, false, X17, XC, OFF(ls_end));
        rrr_x(OP_SUBS, ZR, XCYC, X17);
        nd[nnd++] = bcond(NE);                   /* not directly after a load / store */
        ldb(X17, OFF(ls_kind));
        sub_imm(false, true, ZR, X17, LS_LOAD);
        uint8_t *after_ld = bcond(CS);           /* or LS_LOAD_WB */
        add_imm(false, false, X15, X17, 2);
        nd[nnd++] = b_fwd();
        patch(after_ld, bp);
        movw(X15, 3);
        ldb(X17, OFF(ls_rt));                    /* the address uses its register: 3 */
        if (d->mode != 2) { sub_imm(false, true, ZR, X17, d->n); nd[nnd++] = bcond(EQ); }
        if (d->mode == 1) { sub_imm(false, true, ZR, X17, d->m); nd[nnd++] = bcond(EQ); }
        if (d->wbmode) movw(X15, 2);             /* not pipelined */
        else { ldb(X17, OFF(ls_kind)); sub_imm(false, false, X15, X17, LS_LOAD - 1); }   /* 1, after LS_LOAD_WB 2 */
        for (unsigned i = 0; i < nnd; i++) patch(nd[i], bp);
        rrr(OP_ADD, X6, X6, X15, 0);             /* + the region's wait */
        emit_bank(FE_LOAD);
        emit_ffinish(FE_LDATA);
    timed:
        if (p->stamp) {
            ldst(3, false, false, XCYC, XC, OFF(ls_end));
            movw(X17, d->wbmode ? LS_LOAD_WB : LS_LOAD); stb(X17, OFF(ls_kind));
            movw(X17, d->t); stb(X17, OFF(ls_rt));
        }
        p->kind = d->wbmode ? LS_LOAD_WB : LS_LOAD;
        p->rt = (int)d->t;
        set_prompt(p, last, 4);
        add_ins(1 + k0);
        iv->field[0] = 0;
    } else {
        ld(X2, d->t);
        ldst_reg(sz, false, false, X2, X5, X1);
        if (d->wbmode) st(X14, d->n);
        if (known || d->mode == 1) {             /* st_cost; a register offset: whatever came before. W15 = the kind left */
            bool direct = p->kind >= 0 && d->mode != 1, sure = !direct || p->prompt[wide];
            unsigned n = d->mode == 1 ? 3 : 1 + (p->kind == LS_STORE_PEND);
            const uint16_t v[4] = { FLAST(FE_DATA, n), FLAST(FE_DATA, n), FLAST(FE_STORE, n), FLAST(FE_STORE, n) };
            if (!sure) {                         /* LS_STORE, but LS_STORE_PEND if it waits for its words */
                start_late(wide);
                tst_w(X3);
                cset(X15, NE);
                rrr(OP_ADD, X15, X15, X15, 0);
            }
            last = fetch_run_last(cx.ftn, p->step, k0, wide, v, direct ? 1 - (int)n : 0);
            emit_flast(last, false);
            p->kind = !sure ? LSK_ANY : direct || d->mode == 1 ? LS_STORE : LS_STORE_PEND;
            p->rt = -1;
            set_prompt(p, last, 4);
            if (sure) movw(X15, (uint32_t)p->kind);
        } else {
            emit_fstart(wide);
            movw(X6, 1); movw(X15, LS_STORE_PEND);
            ldst(3, true, false, X17, XC, OFF(ls_end));
            rrr_x(OP_SUBS, ZR, XCYC, X17);
            uint8_t *nd = bcond(NE);
            ldb(X17, OFF(ls_kind));
            sub_imm(false, true, ZR, X17, LS_STORE_PEND);
            cset(X6, EQ);
            add_imm(false, false, X6, X6, 1);
            movw(X15, LS_STORE);
            patch(nd, bp);
            emit_bank(FE_STORE);
            emit_ffinish(FE_DATA);
        }
        if (p->stamp) { ldst(3, false, false, XCYC, XC, OFF(ls_end)); stb(X15, OFF(ls_kind)); }
        add_ins(1 + k0);
        emit_code_check(iv, d->size, next);
    }
    iv->back = bp;
    if (check) {
        cmp_cyc_tgt();
        keep[(*nkeep)++] = (struct fix){ bcond(CS), next, 0 };
    }
    sl->back = bp;
}

static void exit_indirect(void)
{
    if (cx.nind < sizeof cx.ind / sizeof cx.ind[0]) cx.ind[cx.nind++] = b_fwd();
    else { movw(X0, 0); b_to(exit_code); }
}

static void emit_indirect_stub(void)
{
    uint8_t *f[4];
    ld(X1, 15);                                  /* w1 = PC */
    movw(X2, cx.fbase);
    rrr(OP_SUB, X0, X1, X2, 0);
    movw(X2, cx.olim);
    rrr(OP_SUBS, ZR, X0, X2, 0);
    f[0] = bcond(CS);
    ubfm(X0, X0, 1, 31);                         /* LSR #1 */
    movx(X2, (uint64_t)(uintptr_t)&cx.r->jit[(uint32_t)(cx.base - cx.r->dc)]);
    ins(0xF8607800u | (X0 << 16) | (X2 << 5) | X0);   /* LDR X0, [X2, X0, LSL #3] */
    f[1] = cbz(false, true, X0);
    ldst(2, true, false, X2, X0, (int32_t)offsetof(struct jit_block, map));
    sub_imm(false, true, ZR, X2, cx.map);
    f[2] = bcond(NE);
    cmp_cyc_tgt();
    f[3] = bcond(CS);
    add_imm(true, false, X0, X0, (uint32_t)offsetof(struct jit_block, code));
    ins(0xD61F0000u | (X0 << 5));                /* BR X0 */
    for (unsigned i = 0; i < 4; i++) patch(f[i], bp);   /* falls into the dispatcher exit that follows */
}

/* as jit_x64.c's: straight into the target's block once there is one (jit_link.h) */
static void exit_chain(uint32_t target)
{
    uint32_t to = target - cx.fbase;
    if (to < cx.olim) {
        uint32_t idx = (uint32_t)(cx.base - cx.r->dc) + to / 2;
        const struct jit_block *b = cx.r->jit[idx];
        cmp_cyc_tgt();
        uint8_t *out = bcond(CS), *jump = b_fwd();
        patch(out, bp);
        patch(jump, bp);
        link_add(cx.r, idx, cx.map, jump, bp, 0);
        if (b && b->map == cx.map) patch(jump, b->code);   /* (this block's code is made visible as a whole) */
    }
    exit_pc(target, 0);
}

static void emit_checked(exec_fn fn, uint32_t h1, uint32_t h2, uint32_t pc, uint32_t next,
                         uint32_t fsz, int mode, struct fix *keep, unsigned *nkeep)
{
    ldst(3, false, false, XCYC, XC, OFF(cycles));
    if (mode == CK_NORMAL || mode == CK_IT) add_ins(1);
    ldst(3, true, false, X0, XC, OFF(insn_count));
    rrr_x(OP_ADD, X0, X0, XINS);
    ldst(3, false, false, X0, XC, OFF(insn_count));
    movx(XINS, 0);
    movw(X0, pc); ldst(2, false, false, X0, XC, OFF(insn_pc));
    movw(X0, next); st(X0, 15);
    movw(X0, 0); ldst(2, false, false, X0, XC, OFF(stall));
    stb(WFS, OFF(fs));
    movx(X3, (uint64_t)(uintptr_t)fn);
    call_handler((exec_fn)(void *)jit_step, h1, h2);
    ldb(WFS, OFF(fs));
    mov_w(X9, X0);                               /* faulted when 0 */
    sub_imm(false, true, ZR, X0, 0);             /* CMP W0, #0 */
    ins(0x1A9F1400u);                            /* CSINC W0, W0, WZR, NE: max(w0, 1) */
    ldst(2, true, false, X1, XC, OFF(stall));
    rrr(OP_ADD, X0, X0, X1, 0);                  /* + the stall */
    ldst(3, true, false, XCYC, XC, OFF(cycles));
    rrr_x(OP_ADD, XCYC, XCYC, X0);
    ldst(3, false, false, XCYC, XC, OFF(cycles));
    keep[(*nkeep)++] = (struct fix){ cbz(false, false, X9), 0, 1 };
    ldb(X0, OFF(tbit));
    keep[(*nkeep)++] = (struct fix){ cbz(false, false, X0), 0, 1 };
    ldb(X0, OFF(arb));
    keep[(*nkeep)++] = (struct fix){ cbz(true, false, X0), 0, 1 };
    ldst(2, true, false, X0, XC, OFF(state));
    sub_imm(false, true, ZR, X0, CORE_RUN);
    keep[(*nkeep)++] = (struct fix){ bcond(NE), 0, 1 };
    ldst(2, true, false, X0, XC, OFF(fetch_size));
    movw(X1, fsz);
    rrr(OP_SUBS, ZR, X0, X1, 0);
    keep[(*nkeep)++] = (struct fix){ bcond(NE), 0, 1 };
    if (mode == CK_NORMAL || mode == CK_IT_LAST) {
        ldb(X0, OFF(itstate));
        ins(0x72000C1Fu);                        /* TST W0, #0xF */
        keep[(*nkeep)++] = (struct fix){ bcond(NE), 0, 1 };
    }
    ldst(2, true, false, X0, XEP, 0);
    rrr(OP_SUBS, ZR, X0, WEP0, 0);               /* code written */
    keep[(*nkeep)++] = (struct fix){ bcond(NE), 0, 1 };
    cmp_cyc_tgt();
    keep[(*nkeep)++] = (struct fix){ bcond(CS), 0, 1 };
    ld(X0, 15);
    movw(X1, next);
    rrr(OP_SUBS, ZR, X0, X1, 0);                 /* the PC moved, every other check passed: indirect exit */
    keep[(*nkeep)++] = (struct fix){ bcond(NE), 0, 2 };
}

/* 32-bit data processing (shifted register, modified immediate, shifts by register) and SMULL / UMULL / SMLAL /
 * UMLAL inline, the same results as the handlers (exec.c); returns the cycles, 0 = not handled (the handler) */
/* dp_plainimm's register-only forms, as jit_x64.c's emit_plain: ADDW / SUBW (not ADR), MOVW, MOVT, SBFX, UBFX, BFI,
 * BFC; 1 cycle; 0 = the handler */
static unsigned emit_plain(uint32_t h1, uint32_t h2)
{
    unsigned op = BITS(h1, 8, 4), n = h1 & 0xF, d = BITS(h2, 11, 8);
    uint32_t imm12 = (BIT(h1, 10) << 11) | (BITS(h2, 14, 12) << 8) | (h2 & 0xFF), imm16 = (n << 12) | imm12;
    unsigned lsb = (BITS(h2, 14, 12) << 2) | BITS(h2, 7, 6), w5 = h2 & 0x1F;
    if (d == 15) return 0;
    switch (op) {
    case 0x00: case 0x0A:                        /* ADDW / SUBW */
        if (n == 15) return 0;
        ld(X0, n);
        if (op) sub_imm(false, false, X0, X0, imm12); else add_imm(false, false, X0, X0, imm12);
        st(X0, d);
        return 1;
    case 0x04: movw(X0, imm16); st(X0, d); return 1;                                 /* MOVW */
    case 0x0C: ld(X0, d); ins(0x72A00000u | (imm16 << 5) | X0); st(X0, d); return 1;   /* MOVT: MOVK W0, #imm16, LSL #16 */
    case 0x14: case 0x1C: {                      /* SBFX / UBFX */
        unsigned width = w5 + 1;
        if (lsb + width > 32 || n == 15) return 0;
        ld(X0, n);
        if (op == 0x1C) ubfm(X0, X0, lsb, lsb + width - 1); else sbfm(X0, X0, lsb, lsb + width - 1);
        st(X0, d);
        return 1;
    }
    case 0x16: {                                 /* BFI / BFC (n = 15: from WZR) */
        unsigned msb = w5;
        if (msb < lsb) return 0;
        ld(X0, d);
        unsigned src = ZR;
        if (n != 15) { ld(X1, n); src = X1; }
        ins(0x33000000u | (((32 - lsb) & 31) << 16) | ((msb - lsb) << 10) | (src << 5) | X0);   /* BFI W0, Wsrc, #lsb, #w */
        st(X0, d);
        return 1;
    }
    default: return 0;
    }
}

static unsigned emit_dp32(unsigned jop, uint32_t h1, uint32_t h2)
{
    unsigned n = h1 & 0xF, d = BITS(h2, 11, 8);
    if (jop == JOP_DPPLAIN) return emit_plain(h1, h2);
    if (jop == JOP_LMUL) {
        unsigned op = (BITS(h1, 6, 4) << 4) | BITS(h2, 7, 4), lo = BITS(h2, 15, 12), m = h2 & 0xF;
        if ((op != 0x00 && op != 0x20 && op != 0x40 && op != 0x60) || n == 15 || m == 15 || lo == 15 || d == 15)
            return 0;
        bool sgn = !(op & 0x20);
        ld(X0, n); ld(X1, m);
        for (unsigned i = 0; i < 2; i++) {       /* lmul_cycles to W6 */
            if (sgn) sbfm(X3, X0 + i, 0, 15); else ubfm(X3, X0 + i, 0, 15);
            rrr(OP_SUBS, ZR, X3, X0 + i, 0);
            cset(i ? X3 : X6, NE);
        }
        rrr(OP_ADD, X6, X6, X3, 0);
        if (op & 0x40) rrr(OP_ADD, X6, X6, X6, 0);
        add_imm(false, false, X6, X6, 3);
        if (op & 0x40) {                         /* X2 = RdHi:RdLo; SMADDL / UMADDL X0, W0, W1, X2 */
            ld(X2, lo); ld(X3, d);
            ins(0xAA000000u | (X3 << 16) | (32u << 10) | (X2 << 5) | X2);   /* ORR X2, X2, X3, LSL #32 */
            ins((sgn ? 0x9B200000u : 0x9BA00000u) | (X1 << 16) | (X2 << 10) | (X0 << 5) | X0);
        } else
            ins((sgn ? 0x9B207C00u : 0x9BA07C00u) | (X1 << 16) | (X0 << 5) | X0);   /* SMULL / UMULL X0, W0, W1 */
        st(X0, lo);
        ins(0xD360FC00u | (X0 << 5) | X0);       /* LSR X0, X0, #32 */
        st(X0, d);                               /* hi after lo, as the handler */
        return LMUL_VAR;
    }
    if (jop == JOP_DPREG) {                      /* LSL / LSR / ASR / ROR by register, without S */
        unsigned m = h2 & 0xF, type = BITS(h1, 6, 5);
        if ((BITS(h1, 7, 4) & 8) || BITS(h2, 7, 4) || BIT(h1, 4) || n == 15 || m == 15 || d == 15) return 0;
        ld(X1, m);
        ins(0x12001C00u | (X1 << 5) | X1);       /* AND W1, W1, #0xFF */
        ld(X0, n);
        if (type == 3) { ins(0x1AC02C00u | (X1 << 16) | (X0 << 5) | X0); st(X0, d); return 1; }   /* RORV: mod 32, as ARM */
        if (type == 2) {                         /* ASR by >= 32: all sign, as ASR #31 */
            movw(X2, 31);
            rrr(OP_SUBS, ZR, X1, X2, 0);
            ins(0x1A800000u | (X1 << 16) | (HI << 12) | (X2 << 5) | X1);   /* CSEL W1, W2, W1, HI */
            ins(0x1AC02800u | (X1 << 16) | (X0 << 5) | X0);   /* ASRV */
        } else {                                 /* LSL / LSR by >= 32: 0 */
            ins((type == 0 ? 0x1AC02000u : 0x1AC02400u) | (X1 << 16) | (X0 << 5) | X0);   /* LSLV / LSRV */
            sub_imm(false, true, ZR, X1, 32);
            ins(0x1A800000u | (ZR << 16) | (CC << 12) | (X0 << 5) | X0);   /* CSEL W0, W0, WZR, CC */
        }
        st(X0, d);
        return 1;
    }
    unsigned op = BITS(h1, 8, 5);
    bool sf = BIT(h1, 4), test = d == 15 && sf && (op == 0 || op == 4 || op == 8 || op == 13);
    bool mov = n == 15 && (op == 2 || op == 3), logical = op <= 4;
    if (!(op <= 4 || op == 8 || op == 13 || op == 14)) return 0;
    if ((d == 15 && !test) || (n == 15 && !mov)) return 0;
    static const uint32_t alu[16] = { OP_AND, OP_AND, OP_ORR, OP_ORR, OP_EOR, 0, 0, 0, OP_ADD, 0, 0, 0, 0, OP_SUB };
    if (jop == JOP_DPSH) {
        unsigned m = h2 & 0xF, type = BITS(h2, 5, 4), amt = (BITS(h2, 14, 12) << 2) | BITS(h2, 7, 6);
        if (m == 15 || (type && !amt) || type == 3) return 0;   /* (ROR #imm: rare, handler) */
        ld(X1, m);
        if (amt) {
            if (sf && logical) {                 /* the shifter's carry: the last bit shifted out */
                unsigned cbit = type == 0 ? 32 - amt : amt - 1;
                ubfm(X3, X1, cbit, cbit);
                stf(X3, OFF(fc));
            }
            if (type == 0) ubfm(X1, X1, (32 - amt) & 31, 31 - amt);   /* LSL */
            else if (type == 1) ubfm(X1, X1, amt, 31);               /* LSR */
            else sbfm(X1, X1, amt, 31);                              /* ASR */
        }
        if (op == 1 || op == 3) rrr(OP_ORN, X1, ZR, X1, 0);   /* MVN: BIC / ORN / MVN */
        if (mov) { mov_w(X0, X1); if (sf) { tst_w(X0); flags_nz(); } }
        else if (op == 14) { ld(X0, n); rrr(sf ? OP_SUBS : OP_SUB, X0, X1, X0, 0); if (sf) flags_arith(); }   /* RSB */
        else {
            ld(X0, n);
            if (sf && (op == 8 || op == 13)) { rrr(op == 8 ? OP_ADDS : OP_SUBS, X0, X0, X1, 0); flags_arith(); }
            else { rrr(alu[op], X0, X0, X1, 0); if (sf) { tst_w(X0); flags_nz(); } }
        }
    } else {                                     /* modified immediate */
        uint32_t imm12 = (BIT(h1, 10) << 11) | (BITS(h2, 14, 12) << 8) | (h2 & 0xFF), imm = dc_expand_imm(h1, h2);
        bool rot = BITS(imm12, 11, 10) != 0;     /* the expansion's carry: bit 31, else C unchanged */
        uint32_t cimm = imm;
        if (op == 1 || op == 3) imm = ~imm;
        if (mov) { movw(X0, imm); if (sf) { tst_w(X0); flags_nz(); } }
        else if (op == 14) { movw(X1, imm); ld(X0, n); rrr(sf ? OP_SUBS : OP_SUB, X0, X1, X0, 0); if (sf) flags_arith(); }
        else {
            ld(X0, n);
            if (sf && (op == 8 || op == 13)) { op_imm(op == 8 ? OP_ADDS : OP_SUBS, X0, X0, imm); flags_arith(); }
            else { op_imm(alu[op], X0, X0, imm); if (sf) { tst_w(X0); flags_nz(); } }
        }
        if (sf && logical && rot) { if (BIT(cimm, 31)) { movw(X1, 1); stf(X1, OFF(fc)); } else stf(ZR, OFF(fc)); }
    }
    if (!test) st(X0, d);
    return 1;
}

/* The countdown loop "subs rX, rX, #1; bne / bhi <the subs>" inline, with op16_03's skipping of whole passes, as in
 * jit_x64.c's emit_countdown (the same registers, flags, cycles and counts as the handler). */
static bool is_countdown(core_t *c, struct dc_entry *base, uint32_t o, uint32_t fsz, uint32_t h1)
{
    if ((h1 & 0xFE00) != 0x1E00 || BITS(h1, 8, 6) != 1 || (h1 & 7) != BITS(h1, 5, 3) || o + 2 >= fsz - 1) return false;
    struct dc_entry *nx = base + ((o + 2) >> 1);
    if (!nx->fn) dc_fill(c, nx, o + 2);
    if (dc_stops(nx)) return false;
    unsigned cond = (nx->h1 >> 8) & 15;
    return (nx->h1 & 0xF0FF) == 0xD0FD && (cond == 1 || cond == 8);
}

static void emit_countdown(uint32_t h1, uint32_t next, struct fix *keep, unsigned *nkeep)
{
    unsigned rd = h1 & 7;
    uint8_t *done[5];
    emit_fstart(false);
    ld(X0, rd);
    sub_imm(false, true, X0, X0, 1);
    st(X0, rd);
    flags_arith();
    sub_imm(false, true, ZR, X0, 1);
    done[0] = bcond(LS);                         /* r <= 1: nothing to skip */
    ldb(X1, OFF(arb));
    done[1] = cbz(true, false, X1);
    movx(X4, (uint64_t)(uintptr_t)cx.ft->loop);
    ldst_reg(0, true, false, X4, X4, X12);       /* W4 = cycles a pass; 0: the fetch unit is not in step yet */
    done[4] = cbz(false, false, X4);
    ldst(3, true, false, X2, XC, OFF(run_target));
    add_imm(true, false, X3, XCYC, 1);           /* now */
    rrr_x(OP_SUBS, ZR, X2, X3);
    done[2] = bcond(LS);                         /* no budget */
    rrr_x(OP_SUB, X2, X2, X3);
    ins(0x9AC00800u | (X4 << 16) | (X2 << 5) | X2);   /* UDIV X2, X2, X4: budget */
    sub_imm(false, false, X5, X0, 1);            /* r - 1 */
    rrr_x(OP_SUBS, ZR, X2, X5);
    ins(0x9A800000u | (X2 << 16) | (HI << 12) | (X5 << 5) | X2);   /* CSEL X2, X5, X2, HI: k = min(r - 1, budget) */
    done[3] = cbz(false, true, X2);
    rrr(OP_SUB, X0, X0, X2, 0);
    st(X0, rd);
    tst_w(X0);
    cset(X1, MI); stb(X1, OFF(fn));
    stb(ZR, OFF(fz)); movw(X1, 1); stb(X1, OFF(fc)); stb(ZR, OFF(fv));   /* as after "subs" from r + 1 */
    ins(0x8B000000u | (X2 << 16) | (1u << 10) | (XINS << 5) | XINS);   /* ADD XINS, XINS, X2, LSL #1 */
    ldst(3, true, false, X3, XC, OFF(loops_skipped));
    rrr_x(OP_ADD, X3, X3, X2);
    ldst(3, false, false, X3, XC, OFF(loops_skipped));
    ins(0x9B007C00u | (X4 << 16) | (X2 << 5) | X3);   /* MUL X3, X2, X4 */
    rrr_x(OP_ADD, XCYC, XCYC, X3);
    for (int i = 0; i < 5; i++) patch(done[i], bp);
    add_cyc(1);
    fs_look(cx.ft->finish[FE_PLAIN][1], X12);
    fs_tail();
    add_ins(1);
    ldb(X1, OFF(arb));                           /* the handler path's checks after it */
    keep[(*nkeep)++] = (struct fix){ cbz(true, false, X1), next, 0 };
    cmp_cyc_tgt();
    keep[(*nkeep)++] = (struct fix){ bcond(CS), next, 0 };
}

/* BX Rm (not BLX, not PC) inline: the common case (Thumb bit set, no EXC_RETURN pattern) sets PC and leaves through
 * the indirect exit, its cycles as the handler's; anything else branches to the fields (the handler path). */
static bool is_bx(uint32_t h1) { return (h1 & 0xFF87) == 0x4700 && BITS(h1, 6, 3) != 15; }

static uint8_t *emit_bx_fast(uint32_t h1, uint8_t **slow2)
{
    ld(X0, BITS(h1, 6, 3));
    ubfm(X1, X0, 28, 31);                        /* LSR W1, W0, #28 */
    sub_imm(false, true, ZR, X1, 15);            /* possibly EXC_RETURN */
    uint8_t *slow1 = bcond(EQ);
    *slow2 = tbz(false, X0, 0);                  /* Thumb bit clear */
    ins(0x121F7800u | (X0 << 5) | X2);           /* AND W2, W0, #~1 */
    st(X2, 15);
    emit_taken_w2();
    add_ins(1);
    exit_indirect();
    return slow1;
}

static void set_itstate(uint32_t v) { if (v) { movw(X0, v); stb(X0, OFF(itstate)); } else stb(ZR, OFF(itstate)); }

/* a branch over the next instruction unless the guest condition holds (cond < 14) */
static uint8_t *emit_cond_skip(unsigned cond) { return emit_cond(cond ^ 1); }

/* An IT block inline (as jit_x64.c's emit_it_inline): its register-only instructions each under its condition, the
 * last instruction of any other kind through dc_it_step with ITSTATE set for it (a last POP / LDM or BX through its
 * fast path under its condition). The register-only part is entered only if the cycle target cannot fall inside it,
 * so ITSTATE stays 0 there. A register-only instruction costs 1 cycle (+ fetch wait) taken or skipped, and a skipped
 * one is not counted (exec_in_it). Returns the bytes covered (IT and block), 0 = nothing emitted. */
static bool it_body_ok(const struct dc_entry *e)
{
    unsigned jop = dc_jop(e->fn);
    if (e->kind == DC_SIMPLE && jop != JOP_CALL) return true;
    return jop == JOP_DPSH || jop == JOP_DPIMM || jop == JOP_DPREG || jop == JOP_DPPLAIN;
}

static uint32_t emit_it_inline(core_t *c, struct dc_entry *base, struct dc_entry *eit, uint32_t o, uint32_t olim,
                               uint32_t fsz, uint32_t pc, unsigned *ninsn, struct fix *keep, unsigned *nkeep,
                               struct slow *slow, unsigned *nslow, struct inval *inv, unsigned *ninv)
{
    uint32_t h1 = eit->h1, it = h1 & 0xFF, firstcond = it >> 4, mask = it & 0xF;
    unsigned cnt = 4 - (unsigned)__builtin_ctz(mask);
    if (firstcond == 15 || (firstcond == 14 && __builtin_popcount(mask) != 1)) return 0;   /* UNDEFINED */
    struct dc_entry *x[4];
    uint32_t state[4], xo[4], o2 = o + 2;
    for (unsigned k = 0; k < cnt; k++) {
        if (o2 >= olim) return 0;
        struct dc_entry *e = base + (o2 >> 1);
        if (!e->fn) dc_fill(c, e, o2);
        if (!it_body_ok(e) && k + 1 < cnt) return 0;   /* only the last one may need its handler */
        state[k] = it;
        it = (it & 7) == 0 ? 0 : (it & 0xE0) | ((it << 1) & 0x1F);
        x[k] = e;
        xo[k] = o2;
        o2 += e->wide ? 4 : 2;
    }
    if ((state[cnt - 1] >> 4) == 15) return 0;
    uint8_t *start = bp;
    unsigned nin = cnt;
    if (!it_body_ok(x[cnt - 1])) nin = cnt - 1;
    uint16_t step[5] = { FSTEP(0, FE_PLAIN, 1) };   /* the IT instruction, then 1 cycle each, taken or skipped */
    for (unsigned k = 0; k < nin; k++) step[1 + k] = FSTEP(x[k]->wide, FE_PLAIN, 1);
    unsigned before;
    fetch_run(cx.ftn, step, 1 + nin, &before);
    uint8_t *check = 0;
    if (nin) {                                   /* the target inside the register-only part: interpret (below) */
        add_imm(true, false, X0, XCYC, before);
        rrr_x(OP_SUBS, ZR, X0, XTGT);
        check = bcond(CS);
    }
    for (unsigned k = 0; k < nin; k++) {
        uint8_t *skip = 0, *at = bp;
        unsigned cond = state[k] >> 4;
        if (cond < 14) skip = emit_cond_skip(cond);
        unsigned jk = dc_jop(x[k]->fn);
        bool ok = (jk >= JOP_DPSH && jk <= JOP_DPREG) || jk == JOP_DPPLAIN ? emit_dp32(jk, x[k]->h1, x[k]->h2) == 1
                                                    : emit_simple_it(jk, x[k]->h1, x[k]->h2, true);
        if (!ok) {
            if (k + 1 < cnt) { bp = start; return 0; }
            bp = at;                             /* the last one after all: its handler */
            nin = k;
            break;
        }
        add_ins(1);
        if (skip) patch(skip, bp);
    }
    emit_frun(fetch_run(cx.ftn, step, 1 + nin, 0));
    add_ins(1);                                  /* the IT instruction */
    *ninsn += 1 + nin;
    if (nin == cnt) {
        cmp_cyc_tgt();
        keep[(*nkeep)++] = (struct fix){ bcond(CS), pc + (o2 - o), 0 };   /* reached the target: leave after it */
    } else {
        struct dc_entry *xl = x[cnt - 1];
        uint32_t lpc = pc + (xo[cnt - 1] - o), llen = xl->wide ? 4 : 2;
        cmp_cyc_tgt();                           /* the target reached before it: leave there, ITSTATE set */
        uint8_t *over = bcond(CC);
        set_itstate(state[cnt - 1]);
        exit_pc(lpc, 0);
        patch(over, bp);
        const struct fs_step *lskip = cx.ft->one[xl->wide];   /* a skipped last one: 1 cycle */
        unsigned ljop = dc_jop(xl->fn);
        struct ldst md;
        if ((ljop == JOP_POP || ljop == JOP_LDM32) && multi_decode(ljop, xl->h1, xl->wide ? xl->h2 : 0, &md) &&
            md.load) {                           /* a last POP / LDM: the fast path under its condition */
            unsigned cond = state[cnt - 1] >> 4;
            uint8_t *skip = 0, *after = 0;
            if (cond < 14) skip = emit_cond_skip(cond);
            struct slow *sl = &slow[(*nslow)++];
            *sl = (struct slow){ .fn = xl->fn, .h1 = xl->h1, .h2 = xl->wide ? xl->h2 : 0, .pc = lpc,
                                 .next = lpc + llen, .kind = -1, .it = (uint8_t)state[cnt - 1] };
            struct pend none = { .kind = LSK_ANY, .stamp = true };
            bool left = emit_multi(&md, lpc + llen, sl, &inv[*ninv], keep, nkeep, xl->wide, &none, true);
            if (inv[*ninv].field[0]) (*ninv)++;
            if (!left) after = b_fwd();
            if (skip) {                          /* skipped: 1 cycle, not counted (exec_in_it) */
                patch(skip, bp);
                emit_frun(lskip);
                cmp_cyc_tgt();
                keep[(*nkeep)++] = (struct fix){ bcond(CS), lpc + llen, 0 };
            }
            if (after) patch(after, bp);
        } else if (is_bx(xl->h1) && !dc_stops(xl)) {              /* a last BX: inline under its condition, else as below */
            unsigned cond = state[cnt - 1] >> 4;
            uint8_t *skip = 0, *slow2;
            if (cond < 14) skip = emit_cond_skip(cond);
            uint8_t *slow1 = emit_bx_fast(xl->h1, &slow2);
            patch(slow1, bp);
            patch(slow2, bp);
            set_itstate(state[cnt - 1]);
            emit_checked(dc_it_step, xl->h1, 0, lpc, lpc + llen, fsz, CK_IT_LAST, keep, nkeep);
            if (skip) {                          /* skipped: 1 cycle, not counted (exec_in_it) */
                uint8_t *j = b_fwd();
                patch(skip, bp);
                emit_frun(lskip);
                patch(j, bp);
            }
            cmp_cyc_tgt();
            keep[(*nkeep)++] = (struct fix){ bcond(CS), lpc + llen, 0 };
        } else {
            set_itstate(state[cnt - 1]);
            emit_checked(dc_it_step, xl->h1, xl->wide ? xl->h2 : 0, lpc, lpc + llen, fsz, CK_IT_LAST, keep,
                         nkeep);
        }
        *ninsn += 1;
    }
    if (check) {                                 /* the target falls inside the register-only part: interpret */
        uint8_t *jmpf = b_fwd();
        patch(check, bp);
        exit_pc(pc, 1);
        patch(jmpf, bp);
    }
    return o2 - o;
}

/* The register-only instructions from offset o on: how many, their steps, and whether the instruction after them takes
 * its time together with theirs (a branch, a load or store with an inline path). */
struct plan { uint16_t step[JIT_MAX_INSNS + 1]; uint8_t live[JIT_MAX_INSNS]; unsigned k; uint32_t end; bool fused; };

static bool reg_only(core_t *c, struct dc_entry *base, uint32_t o, uint32_t fsz, unsigned *cyc)
{
    struct dc_entry *e = base + (o >> 1);
    if (!e->fn) dc_fill(c, e, o);
    *cyc = 1 + e->agu;
    if (e->kind == DC_SIMPLE) return true;
    if (e->kind == DC_BRANCH) return false;
    unsigned jop = dc_jop(e->fn);
    if (jop == JOP_ADDSUB3) return !is_countdown(c, base, o, fsz, e->h1);
    if (jop >= JOP_DPSH && jop <= JOP_DPPLAIN) { /* emitted to see its cycles, then dropped */
        uint8_t *at = bp;
        unsigned own = *cyc = emit_dp32(jop, e->h1, e->h2);
        bp = at;
        host_at = 0;
        if (own && own != LMUL_VAR) *cyc += e->agu;
        return own && own != LMUL_VAR;
    }
    return false;
}

static void plan_run(core_t *c, struct dc_entry *base, uint32_t o, uint32_t olim, uint32_t fsz, uint32_t pc,
                     unsigned room, struct plan *pl)
{
    unsigned cyc, sum = 0;
    pl->k = 0;
    pl->fused = false;
    while (pl->k < room && o < olim && sum < 64 && reg_only(c, base, o, fsz, &cyc)) {
        struct dc_entry *e = base + (o >> 1);
        pl->step[pl->k++] = FSTEP(e->wide, FE_PLAIN, cyc);
        sum += cyc;
        o += e->wide ? 4 : 2;
        pc += e->wide ? 4 : 2;
    }
    pl->end = o;
    if (!pl->k || pl->k >= room || o >= olim) return;
    struct dc_entry *e = base + (o >> 1);
    if (!e->fn) dc_fill(c, e, o);
    unsigned jop = dc_jop(e->fn);
    struct ldst d;
    pl->fused = e->kind == DC_BRANCH || (jop >= JOP_PUSH && jop <= JOP_LDM32 && multi_decode(jop, e->h1, e->h2, &d)) ||
                ((jop == JOP_LDST16 || jop == JOP_LDST12 || jop == JOP_LDST32) && ldst_decode(jop, e->h1, e->h2, pc, &d));
}

static bool emit_reg(const struct dc_entry *x)
{
    unsigned j = dc_jop(x->fn);
    return j >= JOP_DPSH && j <= JOP_DPPLAIN && x->kind != DC_SIMPLE ? emit_dp32(j, x->h1, x->h2) != 0
                                                                   : emit_simple(j, x->h1, x->h2);
}

/* the flags each instruction of the run has to store: all that no later one sets before a handler may read them */
static void live_flags(struct dc_entry *base, uint32_t o, struct plan *pl)
{
    uint8_t set[JIT_MAX_INSNS], *at = bp;
    bool inl[JIT_MAX_INSNS];
    for (unsigned i = 0; i < pl->k; i++) {       /* emitted to see what it sets, then dropped */
        struct dc_entry *x = base + (o >> 1);
        fl_set = 0;
        inl[i] = emit_reg(x);
        set[i] = (uint8_t)fl_set;
        bp = at;
        o += x->wide ? 4 : 2;
    }
    host_at = 0;
    unsigned live = FL_ALL;
    for (unsigned i = pl->k; i-- > 0;) {
        pl->live[i] = (uint8_t)live;
        live = inl[i] ? live & ~(unsigned)set[i] : FL_ALL;
    }
}

static struct jit_block *compile(core_t *c, struct dc_entry *e0, uint32_t idx)
{
    if ((size_t)(bp - buf) + JIT_BLOCK_ROOM > JIT_BUF_SIZE) flush_all();
    ram_t *r = c->fetch_ram;
    struct dc_entry *const base = c->fetch_dc;
    const uint32_t fsz = c->fetch_size, olim = fsz - 3, fw = c->fetch_wait;
    uint32_t o = (uint32_t)(e0 - base) * 2, pc = c->r[15];
    const bool plain = c->fetch_plain;
    int map = link_map(c->fetch_base, fsz, (uint32_t)(base - r->dc), fw | (uint32_t)plain << 8 | fetch_tab_no(c) << 9);
    if (map < 0) { flush_all(); map = link_map(c->fetch_base, fsz, (uint32_t)(base - r->dc), fw | (uint32_t)plain << 8 | fetch_tab_no(c) << 9); }
    if (!r->jit) {
        r->jit = calloc(r->size / 2, sizeof *r->jit);
        if (!r->jit) return 0;
        if (nrams < sizeof rams / sizeof rams[0]) rams[nrams++] = r;
        else { free(r->jit); r->jit = 0; return 0; }
    }
    cx.r = r; cx.base = base; cx.fbase = c->fetch_base; cx.olim = olim; cx.fsz = fsz; cx.fw = fw;
    cx.map = (uint32_t)map; cx.plain = plain; cx.ptr = c->fetch_ptr; cx.ftn = fetch_tab_no(c); cx.ft = &fetch_tab[cx.ftn]; cx.nind = 0;
    while ((uintptr_t)bp & 15) ins(0xD4200000u);
    struct jit_block *b = (struct jit_block *)bp;
    bp = b->code;
    uint8_t *code0 = (uint8_t *)b;
    b->pc = pc; b->fbase = c->fetch_base; b->fsz = fsz; b->fw = (uint8_t)fw; b->ftn = (uint8_t)fetch_tab_no(c); b->map = (uint32_t)map; b->plain = plain;
    b->ro = (uint32_t)(e0 - r->dc) * 2;

    static struct fix taken[JIT_MAX_INSNS], keep[JIT_MAX_INSNS * 18];
    static struct slow slow[JIT_MAX_INSNS];
    static struct inval inv[JIT_MAX_INSNS];
    struct { uint8_t *field; uint32_t o, pc; unsigned k, step; } pre[JIT_MAX_INSNS];   /* a run the target falls into */
    uint16_t steps[JIT_MAX_INSNS];               /* theirs, one after the other */
    unsigned nsteps = 0;
    const struct fs_step *tkrun[JIT_MAX_INSNS];
    struct pend pend = { .kind = LSK_START };
    unsigned ntaken = 0, nkeep = 0, ninsn = 0, nslow = 0, ninv = 0, npre = 0;
    bool ended = false;
    host_at = 0;
    while (!ended && ninsn < JIT_MAX_INSNS && o < olim) {
        struct dc_entry *e = base + (o >> 1);
        if (!e->fn) dc_fill(c, e, o);
        if (dc_stops(e)) break;
        unsigned len = e->wide ? 4 : 2;
        struct plan pl;
        plan_run(c, base, o, olim, fsz, pc, JIT_MAX_INSNS - ninsn, &pl);
        if (pl.k) {
            /* a straight run of register-only instructions, entered only if the target cannot fall inside */
            unsigned before;
            const struct fs_step *run;
            if (pl.fused) {                      /* "before": the whole run */
                pl.step[pl.k] = FSTEP(0, FE_PLAIN, 1);
                fetch_run(cx.ftn, pl.step, pl.k + 1, &before);
                run = 0;
            } else run = fetch_run(cx.ftn, pl.step, pl.k, &before);
            if (pl.k > 1 || pl.fused) {
                add_imm(true, false, X0, XCYC, before);
                rrr_x(OP_SUBS, ZR, X0, XTGT);
                pre[npre].field = bcond(CS);
                pre[npre].o = o; pre[npre].pc = pc; pre[npre].k = pl.k; pre[npre++].step = nsteps;
                memcpy(steps + nsteps, pl.step, pl.k * sizeof steps[0]);
                nsteps += pl.k;
            }
            live_flags(base, o, &pl);
            for (unsigned i = 0; o < pl.end; i++) {
                struct dc_entry *x = base + (o >> 1);
                fl_live = pl.live[i];
                if (!emit_reg(x)) call_handler(x->fn, x->h1, x->h2);
                fl_live = FL_ALL;
                pc += x->wide ? 4 : 2;
                o += x->wide ? 4 : 2;
            }
            ninsn += pl.k;
            pend.kind = LSK_NONE;
            if (pl.fused) {                      /* its time with the next instruction's */
                memcpy(pend.step, pl.step, sizeof pend.step);
                pend.k = pl.k;
                e = base + (o >> 1);
                len = e->wide ? 4 : 2;
            } else {
                emit_frun(run);
                add_ins(pl.k);
                cmp_cyc_tgt();
                keep[nkeep++] = (struct fix){ bcond(CS), pc, 0 };   /* reached the target: leave at pc */
                continue;
            }
        }
        const unsigned k0 = pend.k;              /* 0, or a run whose time goes with this instruction's */
        unsigned jop = dc_jop(e->fn);
        uint32_t next = pc + len;
        if (e->kind == DC_BRANCH) {
            uint32_t h1 = e->h1, h2 = e->h2;
            ninsn++;
            if (jop == JOP_B16 || jop == JOP_BL) {
                uint32_t target;
                if (jop == JOP_B16) {
                    target = pc + 4 + (uint32_t)(((int32_t)((h1 & 0x7FF) << 21)) >> 20);
                } else {
                    uint32_t s = BIT(h1, 10), i1 = !(BIT(h2, 13) ^ s), i2 = !(BIT(h2, 11) ^ s);
                    uint32_t v = (s << 24) | (i1 << 23) | (i2 << 22) | (BITS(h1, 9, 0) << 12) | ((h2 & 0x7FF) << 1);
                    target = pc + 4 + (uint32_t)(((int32_t)(v << 7)) >> 7);
                    if (BIT(h2, 14)) { movw(X0, (pc + 4) | 1u); st(X0, 14); }
                }
                pend.step[k0] = FSTEP(e->wide, FE_TAKEN + ((target >> 1) & 1), 2);
                emit_frun(fetch_run(cx.ftn, pend.step, k0 + 1, 0));
                add_ins(1 + k0);
                exit_chain(target & ~1u);
                o += len;
                ended = true;
                break;
            }
            uint32_t target;
            if (jop == JOP_CBZ) {
                target = pc + 4 + ((BIT(h1, 9) << 6) | (BITS(h1, 7, 3) << 1));
                ld(X0, h1 & 7);
                taken[ntaken++] = (struct fix){ cbz(BIT(h1, 11), false, X0), target & ~1u, 1 + k0 };   /* cost: instructions */
            } else {
                target = pc + 4 + (uint32_t)(((int32_t)((h1 & 0xFF) << 24)) >> 23);
                taken[ntaken++] = (struct fix){ emit_cond(BITS(h1, 11, 8)), target & ~1u, 1 + k0 };
            }
            pend.step[k0] = FSTEP(0, FE_TAKEN + ((target >> 1) & 1), 2);
            tkrun[ntaken - 1] = fetch_run(cx.ftn, pend.step, k0 + 1, 0);
            pend.step[k0] = FSTEP(0, jop == JOP_CBZ ? FE_PLAIN : FE_NOTTAKEN, 1);   /* not taken */
            emit_frun(fetch_run(cx.ftn, pend.step, k0 + 1, 0));
            add_ins(1 + k0);
            pend.k = 0;
            pend.kind = LSK_NONE;
            cmp_cyc_tgt();
            keep[nkeep++] = (struct fix){ bcond(CS), next, 0 };
            pc = next;
            o += len;
            continue;
        }
        uint32_t h1 = e->h1, h2 = e->h2;
        struct ldst d;
        if (jop >= JOP_PUSH && jop <= JOP_LDM32 && multi_decode(jop, h1, h2, &d)) {
            struct slow *sl = &slow[nslow++];
            *sl = (struct slow){ .fn = e->fn, .h1 = h1, .h2 = h2, .pc = pc, .next = next, .kind = -1, .k = k0,
                                 .run = k0 ? fetch_run(cx.ftn, pend.step, k0, 0) : 0 };
            struct plan nx = { .k = 0 };         /* a run with its own check of the target follows: none here */
            if (ninsn + 1 < JIT_MAX_INSNS && o + len < olim)
                plan_run(c, base, o + len, olim, fsz, next, JIT_MAX_INSNS - ninsn - 1, &nx);
            pend.stamp = !nx.k && !(o + len < olim && base[(o + len) >> 1].fn && base[(o + len) >> 1].kind == DC_BRANCH);
            ended = emit_multi(&d, next, sl, &inv[ninv], keep, &nkeep, e->wide, &pend, !nx.k || (nx.k == 1 && !nx.fused));
            pend.k = 0;
            if (!nx.k && !ended) { sl->kind = pend.kind; sl->rt = pend.rt; memcpy(sl->prompt, pend.prompt, sizeof sl->prompt); }
            if (inv[ninv].field[0]) ninv++;
            ninsn++;
            pc = next;
            o += len;
            continue;
        }
        if ((jop == JOP_LDST16 || jop == JOP_LDST12 || jop == JOP_LDST32) && ldst_decode(jop, h1, h2, pc, &d)) {
            struct slow *sl = &slow[nslow++];
            *sl = (struct slow){ .fn = e->fn, .h1 = h1, .h2 = h2, .pc = pc, .next = next, .kind = -1, .k = k0,
                                 .run = k0 ? fetch_run(cx.ftn, pend.step, k0, 0) : 0 };
            struct plan nx = { .k = 0 };         /* a run with its own check of the target follows: none here */
            if (ninsn + 1 < JIT_MAX_INSNS && o + len < olim)
                plan_run(c, base, o + len, olim, fsz, next, JIT_MAX_INSNS - ninsn - 1, &nx);
            pend.stamp = !nx.k && !(o + len < olim && base[(o + len) >> 1].fn && base[(o + len) >> 1].kind == DC_BRANCH);
            emit_ldst(&d, next, sl, &inv[ninv], keep, &nkeep, e->wide, &pend, !nx.k || (nx.k == 1 && !nx.fused));
            pend.k = 0;
            if (!nx.k && !ended) { sl->kind = pend.kind; sl->rt = pend.rt; memcpy(sl->prompt, pend.prompt, sizeof sl->prompt); }
            if (inv[ninv].field[0]) ninv++;
            ninsn++;
            pc = next;
            o += len;
            continue;
        }
        if (jop == JOP_ADDSUB3) {                /* SUBS rX, rX, #1: the countdown loop, or else a plain SUBS */
            if (is_countdown(c, base, o, fsz, h1)) emit_countdown(h1, next, keep, &nkeep);
            else {
                emit_simple(jop, h1, h2);
                emit_frun(cx.ft->one[0]);
                add_ins(1);
                ldb(X1, OFF(arb));               /* the handler path's checks after it */
                keep[nkeep++] = (struct fix){ cbz(true, false, X1), next, 0 };
                cmp_cyc_tgt();
                keep[nkeep++] = (struct fix){ bcond(CS), next, 0 };
            }
            ninsn++;
            pend.kind = LSK_NONE;
            pc = next;
            o += len;
            continue;
        }
        if (jop >= JOP_DPSH && jop <= JOP_DPPLAIN) {   /* 32-bit data processing, long multiplies */
            unsigned cyc = emit_dp32(jop, h1, h2);
            if (cyc) {
                if (cyc == LMUL_VAR) {
                    movw(X13, 0);
                    emit_fstart(true);
                    emit_ffinish(FE_PLAIN);
                } else {
                    uint16_t dp = FSTEP(1, FE_PLAIN, cyc);
                    emit_frun(fetch_run(cx.ftn, &dp, 1, 0));
                }
                add_ins(1);
                cmp_cyc_tgt();
                keep[nkeep++] = (struct fix){ bcond(CS), next, 0 };
                ninsn++;
                pend.kind = LSK_NONE;
                pc = next;
                o += len;
                continue;
            }
        }
        /* a BX right behind the load of its register takes a cycle more: the handler, as if that isn't known here */
        const bool bx_plain = pend.kind == LSK_NONE || (pend.kind == LS_MULTI ? BITS(h1, 6, 3) != 14 :
                                                       pend.kind >= LS_LOAD ? pend.rt != (int)BITS(h1, 6, 3) : pend.kind >= 0);
        pend.kind = LSK_ANY;                     /* handlers, IT blocks */
        if (is_bx(h1) && bx_plain) {             /* BX Rm: inline, the handler for EXC_RETURN or a clear Thumb bit */
            uint8_t *slow2, *slow1 = emit_bx_fast(h1, &slow2);
            patch(slow1, bp);
            patch(slow2, bp);
            emit_checked(e->fn, h1, h2, pc, next, fsz, CK_NORMAL, keep, &nkeep);
            exit_pc(next, 0);                    /* a BX to the next instruction: leave there */
            ninsn++;
            pc = next;
            o += len;
            ended = true;
            continue;
        }
        bool is_it = (h1 & 0xFF00) == 0xBF00 && (h1 & 0xF);
        if (is_it) {
            uint32_t covered = emit_it_inline(c, base, e, o, olim, fsz, pc, &ninsn, keep, &nkeep, slow, &nslow,
                                              inv, &ninv);
            if (covered) { pc += covered; o += covered; continue; }
        }
        ninsn++;
        emit_checked(e->fn, h1, h2, pc, next, fsz, is_it ? CK_IT : CK_NORMAL, keep, &nkeep);
        pc = next;
        o += len;
        if (is_it) {
            unsigned mask = h1 & 0xF, cnt = 4 - (unsigned)__builtin_ctz(mask);
            for (unsigned k = 0; k < cnt; k++) {
                if (o >= olim) break;
                struct dc_entry *x = base + (o >> 1);
                if (!x->fn) dc_fill(c, x, o);
                unsigned xl = x->wide ? 4 : 2;
                emit_checked(dc_it_step, x->h1, x->wide ? x->h2 : 0, pc, pc + xl, fsz,
                             k + 1 == cnt ? CK_IT_LAST : CK_IT_STEP, keep, &nkeep);
                pc += xl;
                o += xl;
                ninsn++;
            }
            continue;
        }
        if ((h1 & 0xFF00) == 0x4700 || (h1 & 0xFF00) == 0xBD00 || (h1 & 0xFE00) == 0xDE00) ended = true;
    }
    if (!ninsn) { bp = (uint8_t *)b; return 0; }
    if (!ended) exit_chain(pc);
    for (unsigned i = 0; i < nslow; i++) {
        struct slow *sl = &slow[i];
        for (unsigned j = 0; j < sl->nfield; j++) patch(sl->field[j], bp);
        if (!sl->nfield) continue;               /* a literal: no way here */
        if (sl->k) { emit_frun(sl->run); add_ins(sl->k); }
        if (sl->it) {
            set_itstate(sl->it);
            emit_checked(dc_it_step, sl->h1, sl->h2, sl->pc, sl->next, fsz, CK_IT_LAST, keep, &nkeep);
        } else
            emit_checked(sl->fn, sl->h1, sl->h2, sl->pc, sl->next, fsz, CK_NORMAL, keep, &nkeep);
        if (sl->kind >= 0) {                     /* the code there was compiled for these stamps: else leave */
            ldst(3, true, false, X0, XC, OFF(ls_end));
            rrr_x(OP_SUBS, ZR, XCYC, X0);
            keep[nkeep++] = (struct fix){ bcond(NE), 0, 2 };
            ldb(X0, OFF(ls_kind));
            sub_imm(false, true, ZR, X0, (uint32_t)sl->kind);
            keep[nkeep++] = (struct fix){ bcond(NE), 0, 2 };
            if (sl->rt >= 0) {
                ldb(X0, OFF(ls_rt));
                sub_imm(false, true, ZR, X0, (uint32_t)sl->rt);
                keep[nkeep++] = (struct fix){ bcond(NE), 0, 2 };
            }
            for (unsigned w = 0; w < 2; w++)
                if (sl->prompt[w]) { start_late(w); keep[nkeep++] = (struct fix){ cbz(true, false, X3), 0, 2 }; }
        }
        b_to(sl->back);
    }
    /* the target falls inside a run (the end of nearly every time slice while both cores run), or is reached already: the
     * run once more, the target checked after every instruction */
    for (unsigned i = 0; i < npre; i++) {
        patch(pre[i].field, bp);
        cmp_cyc_tgt();
        keep[nkeep++] = (struct fix){ bcond(CS), pre[i].pc, 0 };
        uint32_t po = pre[i].o, ppc = pre[i].pc;
        host_at = 0;
        for (unsigned j = 0; j < pre[i].k; j++) {
            struct dc_entry *x = base + (po >> 1);
            if (!emit_reg(x)) call_handler(x->fn, x->h1, x->h2);
            emit_frun(fetch_run(cx.ftn, &steps[pre[i].step + j], 1, 0));
            add_ins(1);
            po += x->wide ? 4 : 2;
            ppc += x->wide ? 4 : 2;
            if (j + 1 == pre[i].k) break;        /* exit_chain checks the target */
            cmp_cyc_tgt();
            keep[nkeep++] = (struct fix){ bcond(CS), ppc, 0 };
        }
        exit_chain(ppc);
    }
    for (unsigned i = 0; i < ninv; i++) {         /* stores that hit decoded code: ram_code_invalidate(ram, off, size) */
        patch(inv[i].field[0], bp);
        patch(inv[i].field[1], bp);
        mov_x(X0, X7);
        mov_w(X1, X10);
        movw(X2, inv[i].size);
        movx(X16, (uint64_t)(uintptr_t)ram_code_invalidate);
        ins(0xD63F0000u | (X16 << 5));
        ldst(2, true, false, X0, XEP, 0);
        rrr(OP_SUBS, ZR, X0, WEP0, 0);
        keep[nkeep++] = (struct fix){ bcond(NE), inv[i].next, 0 };
        b_to(inv[i].back);
    }
    uint8_t *ind_exit = bp;
    emit_indirect_stub();
    for (unsigned i = 0; i < cx.nind; i++) patch(cx.ind[i], ind_exit);
    uint8_t *keep_exit = bp;
    movw(X0, 0);
    b_to(exit_code);
    for (unsigned i = 0; i < nkeep; i++) {
        if (keep[i].cost) { patch(keep[i].field, keep[i].cost == 2 ? ind_exit : keep_exit); continue; }
        patch(keep[i].field, bp);
        exit_pc(keep[i].pc, 0);
    }
    for (unsigned i = 0; i < ntaken; i++) {
        patch(taken[i].field, bp);
        emit_frun(tkrun[i]);
        add_ins(taken[i].cost);
        exit_chain(taken[i].pc);
    }
    b->bytes = o - (uint32_t)(e0 - base) * 2;
    nblocks++;
    nbytes += (uint64_t)(bp - (uint8_t *)b);
    write_off(code0, bp);
    if (r->jit[idx]) link_set(r, idx, r->jit[idx]->map, 0);   /* one for another mapping: no longer found, so never dropped */
    r->jit[idx] = b;
    link_set(r, idx, b->map, b->code);
    return b;
}

int jit_run(core_t *c, uint64_t target, struct dc_entry *e)
{
    if (__builtin_expect(jit_state <= 0, 0)) {
        if (jit_state < 0) return -1;
        jit_state = setup() ? 1 : -1;
        if (jit_state < 0) {
            emu_log(c->emu, LOG_WARN, "JIT: no executable memory; interpreting");
            return -1;
        }
    }
    ram_t *r = c->fetch_ram;
    uint32_t idx = (uint32_t)(e - r->dc);
    struct jit_block *b = r->jit ? r->jit[idx] : 0;
    if (__builtin_expect(b && b->pc == c->r[15] && b->fbase == c->fetch_base && b->fsz == c->fetch_size &&
                         b->fw == c->fetch_wait && b->ftn == fetch_tab_no(c) && b->plain == c->fetch_plain, 1))
        return enter(c, target, b->code, &jit_epoch);
    if (!e->fn) dc_fill(c, e, (uint32_t)(e - c->fetch_dc) * 2);
    if (e->hits == JIT_NOHOT) return -1;
    if (++e->hits < (c->emu->jit_hot ? c->emu->jit_hot : JIT_HOT)) return -1;
    write_on();
    b = compile(c, e, idx);
    if (!b) { write_off(bp, bp); e->hits = JIT_NOHOT; return -1; }
    return enter(c, target, b->code, &jit_epoch);
}

void jit_invalidate(ram_t *r, uint32_t off, uint32_t len)
{
    uint32_t lo = off > JIT_MAX_GUEST ? (off - JIT_MAX_GUEST) / 2 : 0, hi = (off + len - 1) / 2;
    if (hi >= r->size / 2) hi = r->size / 2 - 1;
    bool dropped = false;
    for (uint32_t i = lo; i <= hi; i++) {
        struct jit_block *b = r->jit[i];
        if (b && b->ro < off + len && b->ro + b->bytes > off) { r->jit[i] = 0; link_set(r, i, b->map, 0); dropped = true; }
    }
    if (dropped) jit_epoch++;
}

void jit_forget_ram(ram_t *r)
{
    for (unsigned i = 0; i < nrams; i++)
        if (rams[i] == r) { rams[i] = rams[--nrams]; break; }
}

#endif
