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
    uint8_t fw;
    uint8_t code[] __attribute__((aligned(16)));
};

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
enum { X0 = 0, X1, X2, X3, X4, X5, X6, X7, X8, X9, X10, X11, X12, X13, X14, X15, X16,
       XC = 19, XCYC = 20, XINS = 21, XTGT = 22, XEP = 23, WEP0 = 24, ZR = 31 };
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
static void st(unsigned t, unsigned n) { ldst(2, false, false, t, XC, R(n)); }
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

static void flags_nz(void) { cset(X1, MI); stb(X1, OFF(fn)); cset(X1, EQ); stb(X1, OFF(fz)); }
static void flags_arith(void) { flags_nz(); cset(X1, CS); stb(X1, OFF(fc)); cset(X1, VS); stb(X1, OFF(fv)); }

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
    ins(0x910003FDu);                            /* MOV X29, SP */
    mov_x(XC, X0);
    mov_x(XTGT, X1);
    mov_x(XEP, X3);
    ldst(2, true, false, WEP0, XEP, 0);          /* W24 = epoch */
    ldst(3, true, false, XCYC, XC, OFF(cycles));
    movx(XINS, 0);
    ins(0xD61F0000u | (X2 << 5));                /* BR X2 */
    while ((uintptr_t)bp & 15) ins(0xD4200000u); /* BRK */
    exit_code = bp;
    ldst(3, false, false, XCYC, XC, OFF(cycles));
    ldst(3, true, false, X1, XC, OFF(insn_count));
    rrr_x(OP_ADD, X1, X1, XINS);
    ldst(3, false, false, X1, XC, OFF(insn_count));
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

static void flush_all(void)
{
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

static bool emit_simple(unsigned jop, uint32_t h1, uint32_t h2)
{
    unsigned d, n, m, sh;
    uint32_t imm;
    switch (jop) {
    case JOP_NOP: return true;
    case JOP_MOVS8:
        d = BITS(h1, 10, 8); imm = h1 & 0xFF;
        movw(X0, imm); st(X0, d); stb(ZR, OFF(fn)); movw(X1, imm == 0); stb(X1, OFF(fz));
        return true;
    case JOP_CMP8: ld(X0, BITS(h1, 10, 8)); sub_imm(false, true, ZR, X0, h1 & 0xFF); flags_arith(); return true;
    case JOP_ADDS8: d = BITS(h1, 10, 8); ld(X0, d); add_imm(false, true, X0, X0, h1 & 0xFF); st(X0, d); flags_arith(); return true;
    case JOP_SUBS8: d = BITS(h1, 10, 8); ld(X0, d); sub_imm(false, true, X0, X0, h1 & 0xFF); st(X0, d); flags_arith(); return true;
    case JOP_ADDSUB3:
        d = h1 & 7; n = (h1 >> 3) & 7; m = (h1 >> 6) & 7;
        ld(X0, n);
        if (BIT(h1, 10)) { if (BIT(h1, 9)) sub_imm(false, true, X0, X0, m); else add_imm(false, true, X0, X0, m); }
        else { ld(X1, m); rrr(BIT(h1, 9) ? OP_SUBS : OP_ADDS, X0, X0, X1, 0); }
        st(X0, d);
        flags_arith();
        return true;
    case JOP_SHIFT: {
        unsigned type = (h1 >> 11) & 3, k = BITS(h1, 10, 6);
        d = h1 & 7; m = (h1 >> 3) & 7;
        if (!k && type) return false;
        ld(X0, m);
        if (!k) { st(X0, d); tst_w(X0); flags_nz(); return true; }
        unsigned cbit = type == 0 ? 32 - k : k - 1;
        ubfm(X1, X0, cbit, cbit);                /* the last bit shifted out */
        stb(X1, OFF(fc));
        if (type == 0) ubfm(X0, X0, (32 - k) & 31, 31 - k);    /* LSL */
        else if (type == 1) ubfm(X0, X0, k, 31);                /* LSR */
        else sbfm(X0, X0, k, 31);                               /* ASR */
        st(X0, d);
        tst_w(X0);
        flags_nz();
        return true;
    }
    case JOP_DP16:
        d = h1 & 7; n = (h1 >> 3) & 7;
        switch (BITS(h1, 9, 6)) {
        case 0x0: ld(X0, d); ld(X1, n); rrr(OP_ANDS, X0, X0, X1, 0); st(X0, d); flags_nz(); return true;
        case 0x1: ld(X0, d); ld(X1, n); rrr(OP_EOR, X0, X0, X1, 0); st(X0, d); tst_w(X0); flags_nz(); return true;
        case 0xC: ld(X0, d); ld(X1, n); rrr(OP_ORR, X0, X0, X1, 0); st(X0, d); tst_w(X0); flags_nz(); return true;
        case 0xE: ld(X0, d); ld(X1, n); rrr(OP_BICS, X0, X0, X1, 0); st(X0, d); flags_nz(); return true;
        case 0x8: ld(X0, d); ld(X1, n); rrr(OP_ANDS, ZR, X0, X1, 0); flags_nz(); return true;      /* TST */
        case 0xA: ld(X0, d); ld(X1, n); rrr(OP_SUBS, ZR, X0, X1, 0); flags_arith(); return true;   /* CMP */
        case 0xB: ld(X0, d); ld(X1, n); rrr(OP_ADDS, ZR, X0, X1, 0); flags_arith(); return true;   /* CMN */
        case 0xF: ld(X1, n); rrr(OP_ORN, X0, ZR, X1, 0); st(X0, d); tst_w(X0); flags_nz(); return true;   /* MVN */
        case 0x9: ld(X1, n); rrr(OP_SUBS, X0, ZR, X1, 0); st(X0, d); flags_arith(); return true;   /* RSB #0 */
        case 0xD: ld(X0, d); ld(X1, n); ins(0x1B007C00u | (X1 << 16) | (X0 << 5) | X0); st(X0, d);  /* MUL */
                  tst_w(X0); flags_nz(); return true;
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

struct fix { uint8_t *field; uint32_t pc; uint32_t cost; };
static void exit_indirect(void);

struct slow { uint8_t *field[8]; unsigned nfield; exec_fn fn; uint32_t h1, h2, pc, next; uint8_t *back; };
struct inval { uint8_t *field[2]; uint32_t size, next; uint8_t *back; };
struct ldst { bool load, sx; unsigned size, t, n, m; int mode; uint32_t imm; bool multi, wb, db; uint32_t list; unsigned cnt; };

static bool ldst_decode(unsigned jop, uint32_t h1, uint32_t h2, uint32_t pc, struct ldst *d)
{
    memset(d, 0, sizeof *d);
    if (jop == JOP_LDST12) {
        d->size = 1u << BITS(h1, 6, 5); d->load = BIT(h1, 4); d->sx = BIT(h1, 8);
        d->n = h1 & 0xF; d->t = h2 >> 12; d->imm = h2 & 0xFFF;
        return d->size <= 4;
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

/* address in w0 -> x1 = offset into the matching data entry, x5 = its host pointer, w6 = its wait (loads) or
 * x7 = its ram_t, w8 = its RAM offset (stores); a miss branches to the slow stub */
static void emit_region(const struct ldst *d, struct slow *sl)
{
    struct { int32_t base, size, ptr, wait, wr, ram, ramoff; } e[2] = {
        { OFF(data_base), OFF(data_size), OFF(data_ptr), OFF(data_wait), OFF(data_writable), OFF(data_ram), OFF(data_ramoff) },
        { OFF(data2_base), OFF(data2_size), OFF(data2_ptr), OFF(data2_wait), OFF(data2_writable), OFF(data2_ram), OFF(data2_ramoff) },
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
        sub_imm(false, true, X3, X3, d->size);
        miss[nm++] = bcond(CC);                  /* size < access (or no region) */
        rrr(OP_SUBS, ZR, X1, X3, 0);
        miss[nm++] = bcond(HI);
        if (!d->load) { ldb(X4, e[i].wr); miss[nm++] = cbz(false, false, X4); }
        ldst(3, true, false, X5, XC, e[i].ptr);
        if (d->load) ldb(X6, e[i].wait);
        else { ldst(3, true, false, X7, XC, e[i].ram); ldst(2, true, false, X8, XC, e[i].ramoff); }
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

static void emit_refill_w2(void);
static bool emit_multi(const struct ldst *d, uint32_t next, struct slow *sl, struct inval *iv,
                       struct fix *keep, unsigned *nkeep)
{
    ld(X0, d->n);
    if (d->db) sub_imm(false, false, X0, X0, d->size);
    emit_region(d, sl);
    rrr_x(OP_ADD, X9, X5, X1);                   /* x9 = host address of the first word */
    bool pc = d->load && (d->list & 0x8000);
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
        if (d->cnt > 1) { movw(X11, d->cnt); ins(0x1B007C00u | (X11 << 16) | (X6 << 5) | X6); }   /* wait per word */
        rrr_x(OP_ADD, XCYC, XCYC, X6);
    } else {
        unsigned k = 0;
        for (unsigned i = 0; i < 15; i++) {
            if (!(d->list & (1u << i))) continue;
            ld(X2, i);
            ldst(2, false, false, X2, X9, (int32_t)(4 * k++));
        }
    }
    if (d->wb) { ld(X2, d->n); if (d->db) sub_imm(false, false, X2, X2, d->size); else add_imm(false, false, X2, X2, d->size); st(X2, d->n); }
    if (pc) {
        ins(0x121F7800u | (X10 << 5) | X2);      /* AND W2, W10, #~1 */
        st(X2, 15);
        add_cyc(3 + d->cnt);
        emit_refill_w2();
        add_ins(1);
        sl->back = bp;
        exit_indirect();
        return true;
    }
    add_cyc(1 + d->cnt);
    add_ins(1);
    if (!d->load) emit_code_check(iv, d->size, next);
    iv->back = bp;
    cmp_cyc_tgt();
    keep[(*nkeep)++] = (struct fix){ bcond(CS), next, 0 };
    sl->back = bp;
    return false;
}

static void emit_ldst(const struct ldst *d, uint32_t next, struct slow *sl, struct inval *iv,
                      struct fix *keep, unsigned *nkeep)
{
    if (d->mode == 2) movw(X0, d->imm);
    else {
        ld(X0, d->n);
        if (d->mode == 1) { ld(X2, d->m); rrr(OP_ADD, X0, X0, X2, 0); }
        else if (d->imm) add_imm(false, false, X0, X0, d->imm);
    }
    emit_region(d, sl);
    unsigned sz = d->size == 4 ? 2 : d->size == 2 ? 1 : 0;
    if (d->load) {
        ldst_reg(sz, true, d->sx, X2, X5, X1);
        st(X2, d->t);
        rrr_x(OP_ADD, XCYC, XCYC, X6);           /* the region's wait */
        add_cyc(2);
        add_ins(1);
        iv->field[0] = 0;
    } else {
        ld(X2, d->t);
        ldst_reg(sz, false, false, X2, X5, X1);
        add_cyc(2);
        add_ins(1);
        emit_code_check(iv, d->size, next);
    }
    iv->back = bp;
    cmp_cyc_tgt();
    keep[(*nkeep)++] = (struct fix){ bcond(CS), next, 0 };
    sl->back = bp;
}

enum { CK_NORMAL, CK_IT, CK_IT_STEP, CK_IT_LAST };

static struct {
    ram_t *r; struct dc_entry *base; uint32_t fbase, olim, fsz, fw;
    uint8_t *ind[64]; unsigned nind;
} cx;

/* a taken branch's refill (cpu_refill in cpu_int.h): the wait states of the target's word, and 1 + them again when
 * the target is a 32-bit instruction at an odd halfword of the fetch region (read at run time, as the interpreter
 * does). X4 = the target's offset in the region. Clobbers X3, X4. */
static void refill_wide_x4(void)
{
    ldst(3, true, false, X3, XC, OFF(fetch_ptr));
    rrr_x(OP_ADD, X4, X3, X4);
    ldst(1, true, false, X4, X4, 0);             /* LDRH W4, [X4] */
    movw(X3, 0xE800);
    rrr(OP_SUBS, ZR, X4, X3, 0);
    uint8_t *f = bcond(CC);
    add_cyc(1 + cx.fw);
    patch(f, bp);
}
static void emit_refill_static(uint32_t target)
{
    uint32_t o = target - cx.fbase;
    add_cyc(cx.fw);
    if ((target & 2) && o < cx.fsz - 1) { movw(X4, o); refill_wide_x4(); }
}
static void emit_refill_w2(void)                 /* W2 = the target (bit 0 clear) */
{
    add_cyc(cx.fw);
    ins(0x721F005Fu);                            /* TST W2, #2 */
    uint8_t *f0 = bcond(EQ);
    movw(X3, cx.fbase);
    rrr(OP_SUB, X4, X2, X3, 0);                  /* W4 = target - fbase */
    movw(X3, cx.fsz - 1);
    rrr(OP_SUBS, ZR, X4, X3, 0);
    uint8_t *f1 = bcond(CS);
    refill_wide_x4();
    patch(f0, bp); patch(f1, bp);
}
static unsigned wmin(unsigned cyc, bool wide) { return wide && cyc < 1 + cx.fw ? 1 + cx.fw : cyc; }   /* cpu_fetch_min */

static void exit_indirect(void)
{
    if (cx.nind < sizeof cx.ind / sizeof cx.ind[0]) cx.ind[cx.nind++] = b_fwd();
    else { movw(X0, 0); b_to(exit_code); }
}

/* the checks of a chained entry into block x0; misses go to the fields in f */
static unsigned check_block(uint8_t **f, uint32_t pc_reg_or_imm, bool pc_in_w1)
{
    unsigned n = 0;
    f[n++] = cbz(false, true, X0);
    ldst(2, true, false, X2, X0, (int32_t)offsetof(struct jit_block, pc));
    if (pc_in_w1) rrr(OP_SUBS, ZR, X2, X1, 0);
    else { movw(X3, pc_reg_or_imm); rrr(OP_SUBS, ZR, X2, X3, 0); }
    f[n++] = bcond(NE);
    ldst(2, true, false, X2, X0, (int32_t)offsetof(struct jit_block, fbase));
    movw(X3, cx.fbase);
    rrr(OP_SUBS, ZR, X2, X3, 0);
    f[n++] = bcond(NE);
    ldst(2, true, false, X2, X0, (int32_t)offsetof(struct jit_block, fsz));
    movw(X3, cx.fsz);
    rrr(OP_SUBS, ZR, X2, X3, 0);
    f[n++] = bcond(NE);
    ldst(0, true, false, X2, X0, (int32_t)offsetof(struct jit_block, fw));
    sub_imm(false, true, ZR, X2, cx.fw);
    f[n++] = bcond(NE);
    cmp_cyc_tgt();
    f[n++] = bcond(CS);
    add_imm(true, false, X0, X0, (uint32_t)offsetof(struct jit_block, code));
    ins(0xD61F0000u | (X0 << 5));                /* BR X0 */
    return n;
}

static void emit_indirect_stub(void)
{
    uint8_t *f[8];
    unsigned n = 0;
    ld(X1, 15);                                  /* w1 = PC */
    movw(X2, cx.fbase);
    rrr(OP_SUB, X0, X1, X2, 0);
    movw(X2, cx.olim);
    rrr(OP_SUBS, ZR, X0, X2, 0);
    f[n++] = bcond(CS);
    ubfm(X0, X0, 1, 31);                         /* LSR #1 */
    movx(X2, (uint64_t)(uintptr_t)&cx.r->jit[(uint32_t)(cx.base - cx.r->dc)]);
    ins(0xF8607800u | (X0 << 16) | (X2 << 5) | X0);   /* LDR X0, [X2, X0, LSL #3] */
    n += check_block(f + n, 0, true);
    for (unsigned i = 0; i < n; i++) patch(f[i], bp);   /* falls into the dispatcher exit that follows */
}

static void exit_chain(uint32_t target)
{
    uint32_t to = target - cx.fbase;
    if (to < cx.olim) {
        uint8_t *f[8];
        movx(X0, (uint64_t)(uintptr_t)&cx.r->jit[(uint32_t)(cx.base - cx.r->dc) + to / 2]);
        ldst(3, true, false, X0, X0, 0);
        unsigned n = check_block(f, target, false);
        for (unsigned i = 0; i < n; i++) patch(f[i], bp);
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
    call_handler(fn, h1, h2);
    mov_w(X9, X0);                               /* faulted when 0 */
    sub_imm(false, true, ZR, X0, 0);             /* CMP W0, #0 */
    ins(0x1A9F1400u);                            /* CSINC W0, W0, WZR, NE: max(w0, 1) */
    ldst(2, true, false, X1, XC, OFF(stall));
    rrr(OP_ADD, X0, X0, X1, 0);                  /* + the stall */
    if ((h1 >> 11) >= 0x1D && cx.fw) {          /* a 32-bit instruction: at least 1 + the wait states (wmin) */
        movw(X1, 1 + cx.fw);
        rrr(OP_SUBS, ZR, X0, X1, 0);
        ins(0x1A802000u | (X1 << 16) | (X0 << 5) | X0);   /* CSEL W0, W0, W1, CS */
    }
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

static struct jit_block *compile(core_t *c, struct dc_entry *e0, uint32_t idx)
{
    if ((size_t)(bp - buf) + JIT_BLOCK_ROOM > JIT_BUF_SIZE) flush_all();
    ram_t *r = c->fetch_ram;
    struct dc_entry *const base = c->fetch_dc;
    const uint32_t fsz = c->fetch_size, olim = fsz - 3, fw = c->fetch_wait;
    uint32_t o = (uint32_t)(e0 - base) * 2, pc = c->r[15];
    if (!r->jit) {
        r->jit = calloc(r->size / 2, sizeof *r->jit);
        if (!r->jit) return 0;
        if (nrams < sizeof rams / sizeof rams[0]) rams[nrams++] = r;
        else { free(r->jit); r->jit = 0; return 0; }
    }
    cx.r = r; cx.base = base; cx.fbase = c->fetch_base; cx.olim = olim; cx.fsz = fsz; cx.fw = fw; cx.nind = 0;
    while ((uintptr_t)bp & 15) ins(0xD4200000u);
    struct jit_block *b = (struct jit_block *)bp;
    bp = b->code;
    uint8_t *code0 = (uint8_t *)b;
    b->pc = pc; b->fbase = c->fetch_base; b->fsz = fsz; b->fw = (uint8_t)fw;
    b->ro = (uint32_t)(e0 - r->dc) * 2;

    static struct fix taken[JIT_MAX_INSNS], keep[JIT_MAX_INSNS * 12];
    static struct slow slow[JIT_MAX_INSNS];
    static struct inval inv[JIT_MAX_INSNS];
    unsigned ntaken = 0, nkeep = 0, ninsn = 0, nslow = 0, ninv = 0;
    bool ended = false;
    while (!ended && ninsn < JIT_MAX_INSNS && o < olim) {
        struct dc_entry *e = base + (o >> 1);
        if (!e->fn) dc_fill(c, e, o);
        unsigned len = e->wide ? 4 : 2;
        if (e->kind == DC_SIMPLE) {
            uint32_t o2 = o, sum = 0, last = 0, k = 0;
            while (k < JIT_MAX_INSNS - ninsn && o2 < olim) {
                struct dc_entry *x = base + (o2 >> 1);
                if (!x->fn) dc_fill(c, x, o2);
                if (x->kind != DC_SIMPLE) break;
                last = wmin(1, x->wide);
                sum += last;
                k++;
                o2 += x->wide ? 4 : 2;
            }
            if (k > 1) {                         /* entered only if the cycle target cannot fall inside the run */
                add_imm(true, false, X0, XCYC, sum - last);
                rrr_x(OP_SUBS, ZR, X0, XTGT);
                uint8_t *over = bcond(CC);
                exit_pc(pc, 1);
                patch(over, bp);
            }
            for (uint32_t i = 0; i < k; i++) {
                struct dc_entry *x = base + (o >> 1);
                if (!emit_simple(dc_jop(x->fn), x->h1, x->h2))
                    call_handler(x->fn, x->h1, x->h2);
                pc += x->wide ? 4 : 2;
                o += x->wide ? 4 : 2;
            }
            add_cyc(sum);
            add_ins(k);
            ninsn += k;
            cmp_cyc_tgt();
            keep[nkeep++] = (struct fix){ bcond(CS), pc, 0 };
            continue;
        }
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
                add_cyc(2);
                emit_refill_static(target & ~1u);
                add_ins(1);
                exit_chain(target & ~1u);
                o += len;
                ended = true;
                break;
            }
            uint32_t target;
            if (jop == JOP_CBZ) {
                target = pc + 4 + ((BIT(h1, 9) << 6) | (BITS(h1, 7, 3) << 1));
                ld(X0, h1 & 7);
                taken[ntaken++] = (struct fix){ cbz(BIT(h1, 11), false, X0), target & ~1u, 2 };
            } else {
                target = pc + 4 + (uint32_t)(((int32_t)((h1 & 0xFF) << 24)) >> 23);
                load_nzcv();
                taken[ntaken++] = (struct fix){ bcond(BITS(h1, 11, 8)), target & ~1u, 2 };
            }
            add_cyc(1);
            add_ins(1);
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
            *sl = (struct slow){ .fn = e->fn, .h1 = h1, .h2 = h2, .pc = pc, .next = next };
            ended = emit_multi(&d, next, sl, &inv[ninv], keep, &nkeep);
            if (inv[ninv].field[0]) ninv++;
            ninsn++;
            pc = next;
            o += len;
            continue;
        }
        if ((jop == JOP_LDST16 || jop == JOP_LDST12) && ldst_decode(jop, h1, h2, pc, &d)) {
            struct slow *sl = &slow[nslow++];
            *sl = (struct slow){ .fn = e->fn, .h1 = h1, .h2 = h2, .pc = pc, .next = next };
            emit_ldst(&d, next, sl, &inv[ninv], keep, &nkeep);
            if (inv[ninv].field[0]) ninv++;
            ninsn++;
            pc = next;
            o += len;
            continue;
        }
        bool is_it = (h1 & 0xFF00) == 0xBF00 && (h1 & 0xF);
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
        emit_checked(sl->fn, sl->h1, sl->h2, sl->pc, sl->next, fsz, CK_NORMAL, keep, &nkeep);
        b_to(sl->back);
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
        add_cyc(taken[i].cost);
        emit_refill_static(taken[i].pc);
        add_ins(1);
        exit_chain(taken[i].pc);
    }
    b->bytes = o - (uint32_t)(e0 - base) * 2;
    nblocks++;
    nbytes += (uint64_t)(bp - (uint8_t *)b);
    write_off(code0, bp);
    r->jit[idx] = b;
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
                         b->fw == c->fetch_wait, 1))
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
        if (b && b->ro < off + len && b->ro + b->bytes > off) { r->jit[i] = 0; dropped = true; }
    }
    if (dropped) jit_epoch++;
}

void jit_forget_ram(ram_t *r)
{
    for (unsigned i = 0; i < nrams; i++)
        if (rams[i] == r) { rams[i] = rams[--nrams]; break; }
}

#endif
