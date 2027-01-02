/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * x86-64 JIT over the decoded-instruction cache (own code). A block is a straight run of decoded entries
 * from a branch target: register-only instructions (DC_SIMPLE) become inline x86 working on the guest
 * registers and flag bytes in core_t, direct branches are inline (a not-taken conditional branch falls
 * through, a taken one leaves the block), everything else calls its handler with the same flush and checks
 * as the interpreter's chained run loop (exec.c). Exactness rules, the same as the interpreter's:
 *   - time and the instruction count are exact after every instruction that may look at them; a straight
 *     run of register-only instructions is entered only if the cycle target cannot fall inside it, else an
 *     out-of-line copy that checks the target after every instruction runs it (inside an IT block: the
 *     interpreter, status 1);
 *   - a block is keyed by RAM offset and checked against the mapping it was compiled for (address, region,
 *     wait states); any write to its code drops it (jit_invalidate), and a running block leaves after the
 *     instruction that caused such a write (epoch check).
 * Register use inside blocks: rbx = core, r12 = cycles, r13 = instructions not yet added to insn_count,
 * r14 = cycle target, rbp = &jit_epoch, r15 = the fetch unit's state; eax / ecx / edx / rdi / rsi scratch.
 * Calls into C follow the host's convention: System V (Linux, macOS, BSD) or Windows x64 (arguments in rcx, rdx,
 * r8; 32 bytes of shadow space; rdi / rsi callee-saved, so the entry saves them; code from VirtualAlloc). The
 * registers blocks keep across calls are callee-saved in both, and Windows' volatile set is within System V's.
 * Elsewhere (other hosts, executable memory refused) jit_run() returns -1 and the interpreter runs everything.
 */
#include <stddef.h>
#include <stdlib.h>
#include "cpu_int.h"
#include "../emu_int.h"

#define BIT(v, n)       (((v) >> (n)) & 1u)
#define BITS(v, hi, lo) (((v) >> (lo)) & ((1u << ((hi) - (lo) + 1)) - 1u))

#if defined(JIT_X64)
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#define JIT_WIN64 1
#else
#include <sys/mman.h>
#endif

#define JIT_HOT 8                                /* arrivals before a block is compiled */
#define JIT_MAX_INSNS 48
#define JIT_MAX_GUEST ((JIT_MAX_INSNS + 5) * 4)  /* bytes of guest code a block can cover (+ an IT block) */
#define JIT_BUF_SIZE (32u << 20)
#define JIT_BLOCK_ROOM 65536                     /* worst case for one block's host code */
#define JIT_NOHOT 255                            /* dc_entry.hits: compiling here failed */

struct jit_block {
    uint32_t pc, fbase, fsz;                     /* compiled for this mapping */
    uint32_t ro, bytes;                          /* RAM offset and length of the guest code covered */
    uint32_t map;                                /* the mapping's number (jit_link.h) */
    uint8_t ftn;
    uint8_t fw;                                  /* fetch wait states baked into the cycle counts */
    bool plain;                                  /* core_t.fetch_plain: literals read directly */
    uint8_t code[] __attribute__((aligned(16)));
};

#include "jit_link.h"

typedef int (*enter_fn)(core_t *c, uint64_t target, const void *code, uint32_t *epoch);

static uint8_t *buf, *bp, *bstart;
static enter_fn enter;
static const uint8_t *exit_code;
static uint32_t jit_epoch;
static int jit_state;                            /* 0 = not set up, 1 = ready, -1 = unavailable */
static ram_t *rams[32];
static unsigned nrams;
static uint64_t nblocks, nbytes;

void jit_stats(uint64_t *blocks, uint64_t *bytes) { *blocks = nblocks; *bytes = nbytes; }

/* ---- emitter ---- */
#define OFF(f) ((int32_t)offsetof(core_t, f))
#define R(n) (OFF(r) + 4 * (int32_t)(n))

static void b1(unsigned v) { *bp++ = (uint8_t)v; }
static void b4(uint32_t v) { memcpy(bp, &v, 4); bp += 4; }
static void b8(uint64_t v) { memcpy(bp, &v, 8); bp += 8; }
/* opcode bytes, then ModRM [rbx + disp8 / disp32] with the given reg field */
static void mrm(unsigned reg, int32_t d)
{
    if (d >= -128 && d < 128) { b1(0x40 | (reg << 3) | 3); b1((unsigned)d); }
    else { b1(0x80 | (reg << 3) | 3); b4((uint32_t)d); }
}
static void op1(unsigned o, unsigned reg, int32_t d) { b1(o); mrm(reg, d); }
static void op2(unsigned o1, unsigned o2, unsigned reg, int32_t d) { b1(o1); b1(o2); mrm(reg, d); }

static void ld_eax(unsigned n) { op1(0x8B, 0, R(n)); }
static void ld_ecx(unsigned n) { op1(0x8B, 1, R(n)); }
/* The host's flags still hold those of the last flag-setting instruction, up to host_at (a MOV or SETcc keeps them):
 * 1 all four, as after a subtraction; 2 N and Z only */
static const uint8_t *host_at;
static int host_fl;
static void keeps_flags(const uint8_t *from) { if (host_at == from) host_at = bp; }
static void st_eax(unsigned n) { const uint8_t *at = bp; op1(0x89, 0, R(n)); keeps_flags(at); }
enum { ADD = 0x03, OR = 0x0B, AND = 0x23, SUB = 0x2B, XOR = 0x33, CMP = 0x3B };
static void alu_mem(unsigned op, unsigned n) { op1(op, 0, R(n)); }              /* op eax, [r n] */
static void alu_imm(unsigned op, uint32_t imm)                                  /* op eax, imm8 / imm32 */
{
    if (imm + 128u < 256u) { b1(0x83); b1(0xC0 | (op & 0x38)); b1(imm); }
    else { b1(op + 2); b4(imm); }
}
static void mov_mem_imm(int32_t d, uint32_t v) { op1(0xC7, 0, d); b4(v); }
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
static void mov_mem8(int32_t d, unsigned v)
{
    if (fl_dead(d)) return;
    const uint8_t *at = bp;
    op1(0xC6, 0, d); b1(v);
    keeps_flags(at);
}
static void setcc(unsigned cc, int32_t d) { if (!fl_dead(d)) op2(0x0F, 0x90 | cc, 0, d); }
enum { CC_O = 0, CC_C = 2, CC_NC = 3, CC_Z = 4, CC_NZ = 5, CC_NB = 3, CC_S = 8 };
static void store_nz(void) { setcc(CC_S, OFF(fn)); setcc(CC_Z, OFF(fz)); }
static void flags_nz(void) { store_nz(); host_at = bp; host_fl = 2; }
static void flags_add(void) { store_nz(); setcc(CC_C, OFF(fc)); setcc(CC_O, OFF(fv)); host_at = bp; host_fl = 2; }
static void flags_sub(void)                      /* ARM C = !borrow */
{
    store_nz(); setcc(CC_NC, OFF(fc)); setcc(CC_O, OFF(fv));
    host_at = bp; host_fl = 1;
}
/* the host condition for guest condition cond when the flags of the instruction just before are still there, else -1 */
static int host_cond(unsigned cond)
{
    static const uint8_t after_sub[14] = { 4, 5, 3, 2, 8, 9, 0, 1, 7, 6, 13, 12, 15, 14 };
    if (host_at != bp || (host_fl == 2 && cond > 1 && cond != 4 && cond != 5)) return -1;
    return after_sub[cond];
}
static void test_eax(void) { b1(0x85); b1(0xC0); }

static void add_r12(uint32_t v) { if (v) { b1(0x49); b1(v < 128 ? 0x83 : 0x81); b1(0xC4); if (v < 128) b1(v); else b4(v); } }
static void add_r13(uint32_t v) { if (v) { b1(0x49); b1(v < 128 ? 0x83 : 0x81); b1(0xC5); if (v < 128) b1(v); else b4(v); } }
static void cmp_r12_r14(void) { b1(0x4D); b1(0x39); b1(0xF4); }

static uint8_t *j8(unsigned cc) { b1(0x70 | cc); uint8_t *f = bp; b1(0); return f; }
static void p8(uint8_t *f) { *f = (uint8_t)(bp - (f + 1)); }
/* jcc / jmp rel32; returns the field to patch */
static uint8_t *jcc(unsigned cc) { b1(0x0F); b1(0x80 | cc); uint8_t *f = bp; b4(0); return f; }
enum { J_O = 0, J_B = 2, J_AE = 3, J_E = 4, J_NE = 5, J_A = 7 };
static void patch(uint8_t *f, const uint8_t *to) { int32_t rel = (int32_t)(to - (f + 4)); memcpy(f, &rel, 4); }
static void jmp_to(const uint8_t *to) { b1(0xE9); uint8_t *f = bp; b4(0); patch(f, to); }
static uint8_t *jmp_fwd(void) { b1(0xE9); uint8_t *f = bp; b4(0); return f; }

/* leave with PC = pc and status st */
static void exit_pc(uint32_t pc, int st) { mov_mem_imm(R(15), pc); b1(0xB8); b4((uint32_t)st); jmp_to(exit_code); }

static void call_handler(exec_fn fn, uint32_t h1, uint32_t h2)
{
#ifdef JIT_WIN64
    b1(0x48); b1(0x89); b1(0xD9);                /* mov rcx, rbx */
    b1(0xBA); b4(h1);                            /* mov edx, h1 */
    b1(0x41); b1(0xB8); b4(h2);                  /* mov r8d, h2 */
#else
    b1(0x48); b1(0x89); b1(0xDF);                /* mov rdi, rbx */
    b1(0xBE); b4(h1);                            /* mov esi, h1 */
    b1(0xBA); b4(h2);                            /* mov edx, h2 */
#endif
    b1(0x48); b1(0xB8); b8((uint64_t)(uintptr_t)fn);   /* mov rax, fn */
    b1(0xFF); b1(0xD0);                          /* call rax */
}

/* the fetch unit's state is in r15 while blocks run; [rbx + fs] is current around handlers and outside */
static void fs_load(void) { b1(0x44); op2(0x0F, 0xB6, 7, OFF(fs)); }   /* movzx r15d, byte [fs] */
static void fs_store(void) { b1(0x44); op1(0x88, 7, OFF(fs)); }        /* mov [fs], r15b */

#ifdef JIT_WIN64
#define EPOCH_SLOT 32                            /* above the shadow space */
#else
#define EPOCH_SLOT 0
#endif
static void cmp_epoch(void)                      /* code written since entry? */
{
    b1(0x8B); b1(0x44); b1(0x24); b1(EPOCH_SLOT);   /* mov eax, [rsp + slot] */
    b1(0x39); b1(0x45); b1(0x00);                /* cmp [rbp], eax */
}

/* ---- trampolines ---- */
static void emit_trampolines(void)
{
    enter = (enter_fn)(void *)bp;
    b1(0x53); b1(0x55); b1(0x41); b1(0x54); b1(0x41); b1(0x55); b1(0x41); b1(0x56); b1(0x41); b1(0x57);
#ifdef JIT_WIN64
    b1(0x57); b1(0x56);                          /* push rdi, rsi */
    b1(0x48); b1(0x83); b1(0xEC); b1(0x28);      /* sub rsp, 40: shadow space, rsp % 16 == 0 at calls */
    b1(0x48); b1(0x89); b1(0xCB);                /* mov rbx, rcx */
    b1(0x49); b1(0x89); b1(0xD6);                /* mov r14, rdx */
    b1(0x4C); b1(0x89); b1(0xCD);                /* mov rbp, r9 */
#else
    b1(0x48); b1(0x83); b1(0xEC); b1(0x08);      /* sub rsp, 8: calls from blocks see rsp % 16 == 0 */
    b1(0x48); b1(0x89); b1(0xFB);                /* mov rbx, rdi */
    b1(0x49); b1(0x89); b1(0xF6);                /* mov r14, rsi */
    b1(0x48); b1(0x89); b1(0xCD);                /* mov rbp, rcx */
#endif
    b1(0x8B); b1(0x45); b1(0x00);                /* mov eax, [rbp]: the epoch at entry, kept on the stack */
    b1(0x89); b1(0x44); b1(0x24); b1(EPOCH_SLOT);   /* mov [rsp + slot], eax */
    fs_load();
    b1(0x4C); op1(0x8B, 4, OFF(cycles));         /* mov r12, [rbx + cycles] */
    b1(0x45); b1(0x31); b1(0xED);                /* xor r13d, r13d */
#ifdef JIT_WIN64
    b1(0x41); b1(0xFF); b1(0xE0);                /* jmp r8 */
#else
    b1(0xFF); b1(0xE2);                          /* jmp rdx */
#endif
    while ((uintptr_t)bp & 15) b1(0xCC);
    exit_code = bp;
    fs_store();
    b1(0x4C); op1(0x89, 4, OFF(cycles));         /* mov [rbx + cycles], r12 */
    b1(0x4C); op1(0x01, 5, OFF(insn_count));     /* add [rbx + insn_count], r13 */
#ifdef JIT_WIN64
    b1(0x48); b1(0x83); b1(0xC4); b1(0x28);      /* add rsp, 40 */
    b1(0x5E); b1(0x5F);                          /* pop rsi, rdi */
#else
    b1(0x48); b1(0x83); b1(0xC4); b1(0x08);      /* add rsp, 8 */
#endif
    b1(0x41); b1(0x5F); b1(0x41); b1(0x5E); b1(0x41); b1(0x5D); b1(0x41); b1(0x5C); b1(0x5D); b1(0x5B);
    b1(0xC3);
    while ((uintptr_t)bp & 15) b1(0xCC);
    bstart = bp;
}

static bool setup(void)
{
#ifdef JIT_WIN64
    void *m = VirtualAlloc(NULL, JIT_BUF_SIZE, MEM_COMMIT | MEM_RESERVE, PAGE_EXECUTE_READWRITE);
    if (!m) return false;
#else
    void *m = mmap(0, JIT_BUF_SIZE, PROT_READ | PROT_WRITE | PROT_EXEC, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (m == MAP_FAILED) return false;
#endif
    buf = bp = m;
    emit_trampolines();
    return true;
}

static void link_jump(uint8_t *field, const uint8_t *to) { patch(field, to); }

static void flush_all(void)
{
    link_reset();
    for (unsigned i = 0; i < nrams; i++)
        if (rams[i]->jit) memset(rams[i]->jit, 0, (rams[i]->size / 2) * sizeof *rams[i]->jit);
    bp = bstart;
    jit_epoch++;
}

/* ---- inline register-only instructions; false: call the handler instead (nothing emitted) ----
 * in_it: inside an IT block, where the 16-bit forms that set flags outside one (MOVS, ADDS, ANDS, LSLS, ...)
 * leave them alone; CMP, CMN and TST set them either way. */
static bool emit_simple_it(unsigned jop, uint32_t h1, uint32_t h2, bool in_it)
{
    unsigned d, n, m, sh;
    uint32_t imm;
    const bool sf = !in_it;
    switch (jop) {
    case JOP_NOP: return true;
    case JOP_MOVS8:
        d = BITS(h1, 10, 8); imm = h1 & 0xFF;
        mov_mem_imm(R(d), imm);
        if (sf) { mov_mem8(OFF(fn), 0); mov_mem8(OFF(fz), imm == 0); }
        return true;
    case JOP_CMP8: ld_eax(BITS(h1, 10, 8)); alu_imm(CMP, h1 & 0xFF); flags_sub(); return true;
    case JOP_ADDS8:
        d = BITS(h1, 10, 8); ld_eax(d); alu_imm(ADD, h1 & 0xFF); st_eax(d); if (sf) flags_add(); return true;
    case JOP_SUBS8:
        d = BITS(h1, 10, 8); ld_eax(d); alu_imm(SUB, h1 & 0xFF); st_eax(d); if (sf) flags_sub(); return true;
    case JOP_ADDSUB3:                            /* ADDS / SUBS Rd, Rn, Rm | #imm3 */
        d = h1 & 7; n = (h1 >> 3) & 7; m = (h1 >> 6) & 7;
        ld_eax(n);
        if (BIT(h1, 10)) alu_imm(BIT(h1, 9) ? SUB : ADD, m);
        else alu_mem(BIT(h1, 9) ? SUB : ADD, m);
        st_eax(d);
        if (sf) { if (BIT(h1, 9)) flags_sub(); else flags_add(); }
        return true;
    case JOP_SHIFT: {                            /* LSLS / LSRS / ASRS #imm5 (MOVS Rd, Rm for LSL #0) */
        unsigned type = (h1 >> 11) & 3, k = BITS(h1, 10, 6);
        d = h1 & 7; m = (h1 >> 3) & 7;
        if (!k && type) return false;            /* shift by 32 */
        ld_eax(m);
        if (!k) { st_eax(d); if (sf) { test_eax(); flags_nz(); } return true; }
        b1(0xC1); b1(type == 0 ? 0xE0 : type == 1 ? 0xE8 : 0xF8); b1(k);
        if (sf) { setcc(CC_C, OFF(fc)); flags_nz(); }   /* (C is what the last bit shifted out was) */
        st_eax(d);
        return true;
    }
    case JOP_DP16:                               /* data processing, register (low registers) */
        d = h1 & 7; n = (h1 >> 3) & 7;
        switch (BITS(h1, 9, 6)) {
        case 0x0: ld_eax(d); alu_mem(AND, n); st_eax(d); if (sf) flags_nz(); return true;
        case 0x1: ld_eax(d); alu_mem(XOR, n); st_eax(d); if (sf) flags_nz(); return true;
        case 0xC: ld_eax(d); alu_mem(OR, n); st_eax(d); if (sf) flags_nz(); return true;
        case 0xE:
            ld_ecx(n); b1(0xF7); b1(0xD1); ld_eax(d); b1(0x21); b1(0xC8); st_eax(d); if (sf) flags_nz(); return true;
        case 0x8: ld_eax(d); alu_mem(AND, n); flags_nz(); return true;                       /* TST */
        case 0xA: ld_eax(d); alu_mem(CMP, n); flags_sub(); return true;                      /* CMP */
        case 0xB: ld_eax(d); alu_mem(ADD, n); flags_add(); return true;                      /* CMN */
        case 0xF:                                                                             /* MVN */
            ld_eax(n); b1(0xF7); b1(0xD0); st_eax(d); if (sf) { test_eax(); flags_nz(); } return true;
        case 0x9: b1(0x31); b1(0xC0); alu_mem(SUB, n); st_eax(d); if (sf) flags_sub(); return true;   /* RSB #0 */
        case 0xD:                                                                             /* MUL */
            ld_eax(d); op2(0x0F, 0xAF, 0, R(n)); st_eax(d); if (sf) { test_eax(); flags_nz(); } return true;
        default: return false;                   /* shifts by register, ADC, SBC, ROR */
        }
    case JOP_MOVHI: ld_eax(BITS(h1, 6, 3)); st_eax((h1 & 7) | (BIT(h1, 7) << 3)); return true;
    case JOP_ADDHI: ld_eax(BITS(h1, 6, 3)); op1(0x01, 0, R((h1 & 7) | (BIT(h1, 7) << 3))); return true;
    case JOP_CMPHI: ld_eax((h1 & 7) | (BIT(h1, 7) << 3)); alu_mem(CMP, BITS(h1, 6, 3)); flags_sub(); return true;
    case JOP_SXTH: op2(0x0F, 0xBF, 0, R((h1 >> 3) & 7)); st_eax(h1 & 7); return true;
    case JOP_SXTB: op2(0x0F, 0xBE, 0, R((h1 >> 3) & 7)); st_eax(h1 & 7); return true;
    case JOP_UXTH: op2(0x0F, 0xB7, 0, R((h1 >> 3) & 7)); st_eax(h1 & 7); return true;
    case JOP_UXTB: op2(0x0F, 0xB6, 0, R((h1 >> 3) & 7)); st_eax(h1 & 7); return true;
    case JOP_ADDSP: op1(0x81, 0, R(13)); b4((h1 & 0x7F) * 4u); return true;
    case JOP_SUBSP: op1(0x81, 5, R(13)); b4((h1 & 0x7F) * 4u); return true;
    case JOP_ADDRSP: ld_eax(13); alu_imm(ADD, (h1 & 0xFF) * 4u); st_eax(BITS(h1, 10, 8)); return true;
    case JOP_AND_LSL: case JOP_BIC_LSL: case JOP_ORR_LSL: case JOP_EOR_LSL: case JOP_ADD_LSL: case JOP_SUB_LSL:
        d = BITS(h2, 11, 8); n = h1 & 0xF; m = h2 & 0xF; sh = (BITS(h2, 14, 12) << 2) | BITS(h2, 7, 6);
        ld_eax(m);
        if (sh) { b1(0xC1); b1(0xE0); b1(sh); }
        switch (jop) {
        case JOP_AND_LSL: alu_mem(AND, n); break;
        case JOP_BIC_LSL: b1(0xF7); b1(0xD0); alu_mem(AND, n); break;
        case JOP_ORR_LSL: alu_mem(OR, n); break;
        case JOP_EOR_LSL: alu_mem(XOR, n); break;
        case JOP_ADD_LSL: alu_mem(ADD, n); break;
        default: b1(0xF7); b1(0xD8); alu_mem(ADD, n); break;                  /* n - m = -m + n */
        }
        st_eax(d);
        return true;
    case JOP_MOV_W: ld_eax(h2 & 0xF); st_eax(BITS(h2, 11, 8)); return true;
    case JOP_MOV_IMM: mov_mem_imm(R(BITS(h2, 11, 8)), dc_expand_imm(h1, h2)); return true;
    case JOP_MVN_IMM: mov_mem_imm(R(BITS(h2, 11, 8)), ~dc_expand_imm(h1, h2)); return true;
    case JOP_AND_IMM: case JOP_BIC_IMM: case JOP_ORR_IMM: case JOP_EOR_IMM: case JOP_ADD_IMM: case JOP_SUB_IMM: {
        static const unsigned ops[] = { AND, AND, OR, XOR, ADD, SUB };
        imm = dc_expand_imm(h1, h2);
        if (jop == JOP_BIC_IMM) imm = ~imm;
        ld_eax(h1 & 0xF); alu_imm(ops[jop - JOP_AND_IMM], imm); st_eax(BITS(h2, 11, 8));
        return true;
    }
    case JOP_CMP_IMM: ld_eax(h1 & 0xF); alu_imm(CMP, dc_expand_imm(h1, h2)); flags_sub(); return true;
    default: return false;
    }
}

static bool emit_simple(unsigned jop, uint32_t h1, uint32_t h2) { return emit_simple_it(jop, h1, h2, false); }

/* tests condition 0..13: returns the host condition for "passed" */
static unsigned emit_cond(unsigned cond)
{
    static const int32_t flag[4] = { OFF(fz), OFF(fc), OFF(fn), OFF(fv) };
    if (cond < 8) {                              /* one flag: cmp byte [f], 0 */
        op1(0x80, 7, flag[cond >> 1]); b1(0);
        return cond & 1 ? J_E : J_NE;
    }
    if (cond < 10) {                             /* HI = C & !Z */
        op2(0x0F, 0xB6, 0, OFF(fz)); b1(0x83); b1(0xF0); b1(1);     /* movzx eax, [z]; xor eax, 1 */
        op1(0x22, 0, OFF(fc));                   /* and al, [c] */
        return cond & 1 ? J_E : J_NE;
    }
    op2(0x0F, 0xB6, 0, OFF(fn));                 /* movzx eax, [n] */
    op1(0x32, 0, OFF(fv));                       /* xor al, [v] */
    if (cond >= 12) op1(0x0A, 0, OFF(fz));       /* or al, [z]: GT */
    return cond & 1 ? J_NE : J_E;                /* GE = N == V */
}

struct fix { uint8_t *field; uint32_t pc; uint32_t cost; };   /* cost 1: dispatcher exit, 2: indirect exit */
static void exit_indirect(void);

/* ---- single loads / stores: inline RAM fast path over the core's two data-region entries (mem_read /
 * mem_write in cpu_int.h), the handler with the full flush and checks otherwise (out of line) ---- */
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
struct inval { uint8_t *field[2]; uint32_t size, next; uint8_t *back; };   /* store hit decoded code */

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

/* rcx = offset into the data entry that holds it, rsi = its host pointer, r8 = its ram_t, r9d = its RAM offset (stores);
 * var: edi = its core_t.data_var, else edx = its wait (loads); address in eax; jumps to the slow stub on a miss.
 * The entries' bases and sizes are multiples of 4 (bus_access), so an aligned access that starts inside ends inside. */
static void emit_region(const struct ldst *d, struct slow *sl, bool var)
{
    struct { int32_t base, size, ptr, wait, wr, ram, ramoff, var; } e[2] = {
        { OFF(data_base), OFF(data_size), OFF(data_ptr), OFF(data_wait), OFF(data_writable), OFF(data_ram), OFF(data_ramoff), OFF(data_var) },
        { OFF(data2_base), OFF(data2_size), OFF(data2_ptr), OFF(data2_wait), OFF(data2_writable), OFF(data2_ram), OFF(data2_ramoff), OFF(data2_var) },
    };
    uint8_t *done = 0;
    unsigned amask = d->multi ? 3 : d->size - 1;   /* LDM / STM: word aligned, else the trap-free fast path */
    if (amask) { b1(0xA8); b1(amask); sl->field[sl->nfield++] = jcc(J_NE); }   /* misaligned: the handler */
    for (int i = 0; i < 2; i++) {
        uint8_t *miss[3]; unsigned nm = 0;
        b1(0x89); b1(0xC1);                      /* mov ecx, eax */
        op1(0x2B, 1, e[i].base);                 /* sub ecx, [base] */
        if (d->multi) {
            op1(0x8B, 2, e[i].size);             /* mov edx, [size] */
            b1(0x83); b1(0xEA); b1(d->size);     /* sub edx, size */
            miss[nm++] = jcc(J_B);               /* size < access (or no region) */
            b1(0x39); b1(0xD1);                  /* cmp ecx, edx */
            miss[nm++] = jcc(J_A);
        } else {
            op1(0x3B, 1, e[i].size);             /* cmp ecx, [size] */
            miss[nm++] = jcc(J_AE);
        }
        if (!d->load) { op1(0x80, 7, e[i].wr); b1(0); miss[nm++] = jcc(J_E); }   /* cmp byte [writable], 0 */
        b1(0x48); op1(0x8B, 6, e[i].ptr);        /* mov rsi, [ptr] */
        if (var) op2(0x0F, 0xB7, 7, e[i].var);                                   /* movzx edi, word [var] */
        else if (d->load) op2(0x0F, 0xB6, 2, e[i].wait);                         /* movzx edx, byte [wait] */
        if (!d->load) { b1(0x4C); op1(0x8B, 0, e[i].ram); b1(0x44); op1(0x8B, 1, e[i].ramoff); }   /* r8, r9d */
        if (i == 0) {
            done = jmp_fwd();
            for (unsigned j = 0; j < nm; j++) patch(miss[j], bp);
        } else {
            for (unsigned j = 0; j < nm; j++) sl->field[sl->nfield++] = miss[j];
        }
    }
    patch(done, bp);
}

/* LDM / STM / PUSH / POP (the handler's rules: ascending addresses, write-back unless a load's list holds the
 * base, a loaded PC goes through BXWritePC); false: not a form handled inline */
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

/* the block being compiled */
static struct {
    ram_t *r; struct dc_entry *base; uint32_t fbase, olim, fsz, fw, map;
    bool plain; const uint8_t *ptr;              /* core_t.fetch_plain, fetch_ptr */
    unsigned ftn;                                /* the number of */
    const struct fetch_tab *ft;                  /* the fetch unit's costs at fw */
    uint8_t *ind[64]; unsigned nind;             /* jumps to the block's indirect exit (PC already in the core) */
} cx;

/* ---- the fetch unit (cpu_int.h): state in r15, cycles to r12 ---- */
static void mov_rdx(const void *p) { b1(0x48); b1(0xBA); b8((uint64_t)(uintptr_t)p); }
static void fs_tail(void)                        /* eax = an index into the fs_step table at rdx */
{
    b1(0x0F); b1(0xB7); b1(0x04); b1(0x42);      /* movzx eax, word [rdx + rax * 2] */
    b1(0x44); b1(0x0F); b1(0xB6); b1(0xF8);      /* movzx r15d, al */
    b1(0xC1); b1(0xE8); b1(8);                   /* shr eax, 8 */
    b1(0x49); b1(0x01); b1(0xC4);                /* add r12, rax */
}
/* whole instructions, all their cycles in the table. Clobbers rax, rdx */
static void fs_tail2(void)
{
    b1(0x44); b1(0x0F); b1(0xB6); b1(0xF8);      /* movzx r15d, al */
    b1(0xC1); b1(0xE8); b1(8);                   /* shr eax, 8 */
    b1(0x49); b1(0x01); b1(0xC4);                /* add r12, rax */
}
static void emit_frun(const struct fs_step *t)
{
    mov_rdx(t);
    b1(0x42); b1(0x0F); b1(0xB7); b1(0x04); b1(0x7A);   /* movzx eax, word [rdx + r15 * 2] */
    fs_tail2();
}
/* the run before a load / store and the load / store itself in one step: the table of variant (edi + edx) / FS_MAX.
 * edi, edx: 0 or a multiple of FS_MAX. Clobbers rax, rdx, rdi */
static void emit_flast(const struct fs_step *t, bool use_edx)
{
    if (use_edx) { b1(0x01); b1(0xD7); }         /* add edi, edx */
    b1(0x44); b1(0x01); b1(0xFF);                /* add edi, r15d */
    mov_rdx(t);
    b1(0x0F); b1(0xB7); b1(0x04); b1(0x7A);      /* movzx eax, word [rdx + rdi * 2] */
    fs_tail2();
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
static void cmp_start_late(bool wide)            /* cmp byte [start[wide] + r15].add, 0. Clobbers rdx */
{
    mov_rdx(cx.ft->start[wide]);
    b1(0x42); b1(0x80); b1(0x7C); b1(0x7A); b1((unsigned)offsetof(struct fs_step, add)); b1(0);
}
/* an instruction starts: its wait to r12, the state within it to esi. Clobbers rax */
static void emit_fstart(bool wide)
{
    b1(0x48); b1(0xBE); b8((uint64_t)(uintptr_t)cx.ft->start[wide]);   /* mov rsi, table */
    b1(0x42); b1(0x0F); b1(0xB7); b1(0x04); b1(0x7E);   /* movzx eax, word [rsi + r15 * 2] */
    b1(0x0F); b1(0xB6); b1(0xF0);                /* movzx esi, al */
    b1(0xC1); b1(0xE8); b1(8);                   /* shr eax, 8 */
    b1(0x49); b1(0x01); b1(0xC4);                /* add r12, rax */
}
_Static_assert(FS_IN == 256 && FE_CYC == 16 && FS_MAX == 256 && FE_LOAD - FE_LDATA == 1 && FE_STORE - FE_DATA == 2,
               "the shifts below");
/* and ends after edx cycles: event ev, + edi table entries. Clobbers rax, rdx */
static void emit_ffinish(unsigned ev)
{
    b1(0xB8); b4(FE_CYC - 1);                    /* mov eax, 15 */
    b1(0x39); b1(0xC2);                          /* cmp edx, eax */
    b1(0x0F); b1(0x42); b1(0xC2);                /* cmovb eax, edx */
    b1(0xC1); b1(0xE0); b1(8);                   /* shl eax, 8 */
    b1(0x01); b1(0xF0);                          /* add eax, esi */
    b1(0x01); b1(0xF8);                          /* add eax, edi */
    b1(0x49); b1(0x01); b1(0xD4);                /* add r12, rdx */
    mov_rdx(cx.ft->finish[ev]);
    fs_tail();
}
/* edi = the entries from FE_DATA (a load: FE_LDATA) to ev when the guest address in r10d lies in the code's bank, else 0 */
static void emit_bank(unsigned ev)
{
    b1(0x44); b1(0x89); b1(0xD7);                /* mov edi, r10d */
    b1(0x81); b1(0xEF); b4(cx.fbase);            /* sub edi, fbase */
    b1(0x81); b1(0xFF); b4(cx.fsz);              /* cmp edi, fsz */
    b1(0x19); b1(0xFF);                          /* sbb edi, edi */
    b1(0x81); b1(0xE7); b4((ev - (ev == FE_LOAD ? FE_LDATA : FE_DATA)) * FE_CYC * FS_IN);   /* and edi, entries */
}

/* returns true when the instruction ends the block (a loaded PC) */
static void multi_stamp(bool load)               /* multi_cost's stamps, r12 = the end */
{
    b1(0x4C); op1(0x89, 4, OFF(ls_end));         /* mov [ls_end], r12 */
    mov_mem8(OFF(ls_kind), load ? LS_MULTI : LS_STORE_PEND);
}

static void check_start(struct pend *p, struct slow *sl)
{
    if (p->kind != LSK_START) return;
    b1(0x4C); op1(0x3B, 4, OFF(ls_end));         /* cmp r12, [ls_end]: directly after a load / store */
    sl->field[sl->nfield++] = jcc(J_E);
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
    ld_eax(d->n);
    if (d->db) alu_imm(SUB, d->size);
    const bool var = !d->load || (known && !pc);
    if (!var) { b1(0x41); b1(0x89); b1(0xC2); }  /* mov r10d, eax: the address */
    emit_region(d, sl, var);
    iv->field[0] = 0;
    if (d->load) {
        if (pc) {                                /* the new PC first: a value the fast path cannot take -> handler */
            b1(0x44); b1(0x8B); b1(0x54); b1(0x0E); b1(4 * (d->cnt - 1));   /* mov r10d, [rsi + rcx + off] */
            b1(0x41); b1(0xF6); b1(0xC2); b1(1);                            /* test r10b, 1: Thumb bit */
            sl->field[sl->nfield++] = jcc(J_E);
            op1(0x83, 7, OFF(ipsr)); b1(0);                                 /* cmp dword [ipsr], 0 */
            uint8_t *thread = jcc(J_E);
            b1(0x45); b1(0x89); b1(0xD3);                                   /* mov r11d, r10d */
            b1(0x41); b1(0xC1); b1(0xEB); b1(28);                           /* shr r11d, 28 */
            b1(0x41); b1(0x83); b1(0xFB); b1(15);                           /* cmp r11d, 15: EXC_RETURN */
            sl->field[sl->nfield++] = jcc(J_E);
            patch(thread, bp);
        }
        unsigned k = 0;
        for (unsigned i = 0; i < 15; i++) {
            if (!(d->list & (1u << i))) continue;
            b1(0x8B); b1(0x44); b1(0x0E); b1(4 * k++);                      /* mov eax, [rsi + rcx + off] */
            st_eax(i);
        }
        if (known) {
            unsigned n = (pc ? 5 : 2) + d->cnt + (p->kind == LSK_NONE ? 1 : p->kind == LS_STORE_PEND);
            uint16_t v[4] = { FLAST(pc ? FE_TAKEN : FE_DATA, n), FLAST(pc ? FE_TAKEN : FE_DATA, n + 1),
                              FLAST(pc ? FE_TAKEN + 1 : FE_LOADM, n), FLAST(pc ? FE_TAKEN + 1 : FE_LOADM, n + 1) };
            if (pc) {
                b1(0x44); b1(0x89); b1(0xD7);                               /* mov edi, r10d */
                b1(0x83); b1(0xE7); b1(2);                                  /* and edi, 2: the target's halfword */
                b1(0xC1); b1(0xE7); b1(8);                                  /* shl edi, 8: 2 * FS_MAX */
                b1(0xC1); b1(0xE2); b1(8);                                  /* shl edx, 8: the wait, FS_MAX */
            }
            last = fetch_run_last(cx.ftn, p->step, k0, wide, v, p->kind >= 0 && p->kind != LS_STORE_PEND);
            emit_flast(last, pc);
            goto timed;
        }
        emit_fstart(wide);
        b1(0x31); b1(0xC0);                                                 /* xor eax, eax: multi_cost's hand-over */
        b1(0x4C); op1(0x3B, 4, OFF(ls_end));                                /* cmp r12, [ls_end] */
        uint8_t *open = j8(J_NE);                                           /* 1 */
        op1(0x80, 7, OFF(ls_kind)); b1(LS_STORE_PEND);
        b1(0x75); b1(5);                                                    /* jne: 0 */
        p8(open);
        b1(0xB8); b4(1);                                                    /* mov eax, 1 */
        b1(0x8D); b1(0x54); b1(0x02); b1((pc ? 5 : 2) + d->cnt);            /* lea edx, [rdx + rax + cycles]: the wait once */
    timed:;
    } else {
        unsigned k = 0;
        for (unsigned i = 0; i < 15; i++) {
            if (!(d->list & (1u << i))) continue;
            ld_eax(i);
            b1(0x89); b1(0x44); b1(0x0E); b1(4 * k++);                      /* mov [rsi + rcx + off], eax */
        }
        const uint16_t v[4] = { FLAST(FE_DATA, 1 + d->cnt), FLAST(FE_DATA, 1 + d->cnt),
                                FLAST(FE_STOREM, 1 + d->cnt), FLAST(FE_STOREM, 1 + d->cnt) };
        last = fetch_run_last(cx.ftn, p->step, k0, wide, v, 0);
        emit_flast(last, false);
    }
    if (d->wb) { op1(0x81, d->db ? 5 : 0, R(d->n)); b4(d->size); }          /* add / sub dword [r n], size */
    if (pc) {
        b1(0x44); b1(0x89); b1(0xD0);                                       /* mov eax, r10d */
        b1(0x83); b1(0xE0); b1(0xFE);                                       /* and eax, ~1 */
        st_eax(15);
        b1(0x89); b1(0xC7);                                                 /* mov edi, eax */
        b1(0x83); b1(0xE7); b1(2);                                          /* and edi, 2: the target's halfword */
        b1(0xC1); b1(0xE7); b1(11);                                         /* shl edi, 11: * FE_CYC * FS_IN / 2 */
        mov_mem8(OFF(ls_kind), LS_MULTI);
        if (!known) emit_ffinish(FE_TAKEN);
        add_r13(1 + k0);
        sl->back = bp;                           /* the handler path comes back here too: PC is in the core */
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
    add_r13(1 + k0);
    if (!d->load) {                              /* ram_written over the stored words */
        b1(0x49); b1(0x8B); b1(0x80); b4((uint32_t)offsetof(ram_t, codepg));   /* mov rax, [r8 + codepg] */
        b1(0x48); b1(0x85); b1(0xC0);
        uint8_t *nocode = jcc(J_E);
        b1(0x41); b1(0x8D); b1(0x14); b1(0x09);  /* lea edx, [r9 + rcx] */
        b1(0x89); b1(0xD7); b1(0x83); b1(0xEF); b1(2); b1(0x73); b1(2); b1(0x31); b1(0xFF);
        b1(0xC1); b1(0xEF); b1(8); b1(0x80); b1(0x3C); b1(0x38); b1(0);
        iv->field[0] = jcc(J_NE);
        b1(0x8D); b1(0x7A); b1(d->size - 1);     /* lea edi, [rdx + size - 1] */
        b1(0xC1); b1(0xEF); b1(8); b1(0x80); b1(0x3C); b1(0x38); b1(0);
        iv->field[1] = jcc(J_NE);
        patch(nocode, bp);
        iv->size = d->size; iv->next = next;
    }
    iv->back = bp;
    if (check) {
        cmp_r12_r14();
        keep[(*nkeep)++] = (struct fix){ jcc(J_AE), next, 0 };
    }
    sl->back = bp;
    return false;
}


enum { CK_NORMAL, CK_IT, CK_IT_STEP, CK_IT_LAST };


/* exec.c ld_cost / st_cost inline: wide = a 32-bit instruction */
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
        b1(0xA1); b8((uint64_t)(uintptr_t)(cx.ptr + (d->imm - cx.fbase)));   /* mov eax, [moffs64] */
        st_eax(d->t);
        unsigned n = p->kind == LSK_NONE ? alone : p->kind < LS_LOAD ? 2 + (unsigned)p->kind : p->kind == LS_LOAD_WB ? 2 : 1;
        const uint16_t ev = FLAST(FE_LOAD, n + (cx.fw != 0)), v[4] = { ev, ev, ev, ev };
        last = fetch_run_last(cx.ftn, p->step, k0, wide, v, p->kind == LSK_NONE ? 0 : (int)alone - (int)n);
        emit_frun(last);
        goto timed;
    }
    if (d->mode == 2) { b1(0xB8); b4(d->imm); }
    else {
        ld_eax(d->n);
        if (d->mode == 1) {
            if (d->shift) { ld_ecx(d->m); b1(0xC1); b1(0xE1); b1(d->shift); b1(0x01); b1(0xC8); }   /* add eax, ecx << s */
            else alu_mem(ADD, d->m);
        } else if (d->wbmode == 2) {             /* post-indexed: r11d = n +/- imm, the address is n */
            b1(0x41); b1(0x89); b1(0xC3);        /* mov r11d, eax */
            b1(0x41); b1(0x81); b1(d->neg ? 0xEB : 0xC3); b4(d->imm);   /* sub / add r11d, imm */
        } else {
            if (d->imm) alu_imm(d->neg ? SUB : ADD, d->imm);
            if (d->wbmode == 1) { b1(0x41); b1(0x89); b1(0xC3); }   /* mov r11d, eax: pre-indexed */
        }
    }
    const bool var = known || (!d->load && d->mode == 1);
    if (!var) { b1(0x41); b1(0x89); b1(0xC2); }  /* mov r10d, eax: the address */
    emit_region(d, sl, var);
    if (d->load) {
        switch (d->size) {
        case 4: b1(0x8B); break;
        case 2: b1(0x0F); b1(d->sx ? 0xBF : 0xB7); break;
        default: b1(0x0F); b1(d->sx ? 0xBE : 0xB6); break;
        }
        b1(0x04); b1(0x0E);                      /* eax, [rsi + rcx] */
        if (d->wbmode) { b1(0x44); op1(0x89, 3, R(d->n)); }   /* mov [r n], r11d: before r t (t wins) */
        st_eax(d->t);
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
        b1(0xB8); b4(alone);                     /* mov eax, alone */
        b1(0x4C); op1(0x3B, 4, OFF(ls_end));     /* cmp r12, [ls_end]: directly after a load / store */
        uint8_t *nd = j8(J_NE);
        op2(0x0F, 0xB6, 0, OFF(ls_kind));        /* movzx eax, byte [ls_kind] */
        b1(0x83); b1(0xF8); b1(LS_LOAD);         /* cmp eax, LS_LOAD */
        uint8_t *after_ld = j8(J_AE);            /* or LS_LOAD_WB */
        b1(0x83); b1(0xC0); b1(2);               /* add eax, 2 */
        b1(0xEB); uint8_t *st = bp; b1(0);       /* jmp short */
        p8(after_ld);
        uint8_t *dep[2]; unsigned ndep = 0;
        b1(0xB8); b4(3);                         /* mov eax, 3 */
        if (d->mode != 2) { op1(0x80, 7, OFF(ls_rt)); b1(d->n); dep[ndep++] = j8(J_E); }   /* address uses its register */
        if (d->mode == 1) { op1(0x80, 7, OFF(ls_rt)); b1(d->m); dep[ndep++] = j8(J_E); }
        if (d->wbmode) { b1(0xB8); b4(2); }      /* mov eax, 2: not pipelined */
        else {
            op2(0x0F, 0xB6, 0, OFF(ls_kind));    /* movzx eax, byte [ls_kind] */
            b1(0x83); b1(0xE8); b1(LS_LOAD - 1); /* sub eax, 2: 1, after LS_LOAD_WB 2 */
        }
        p8(nd); p8(st);
        for (unsigned i = 0; i < ndep; i++) p8(dep[i]);
        b1(0x01); b1(0xC2);                      /* add edx, eax: + the region's wait */
        emit_bank(FE_LOAD);
        emit_ffinish(FE_LDATA);
    timed:
        if (p->stamp) {
            b1(0x4C); op1(0x89, 4, OFF(ls_end)); /* mov [ls_end], r12 */
            mov_mem8(OFF(ls_kind), d->wbmode ? LS_LOAD_WB : LS_LOAD); mov_mem8(OFF(ls_rt), d->t);
        }
        p->kind = d->wbmode ? LS_LOAD_WB : LS_LOAD;
        p->rt = (int)d->t;
        set_prompt(p, last, 4);
        add_r13(1 + k0);
        iv->field[0] = 0;
    } else {
        ld_eax(d->t);
        if (d->size == 2) b1(0x66);              /* operand size 16 */
        b1(d->size == 1 ? 0x88 : 0x89); b1(0x04); b1(0x0E);   /* mov [rsi + rcx], eax / ax / al */
        if (d->wbmode) { b1(0x44); op1(0x89, 3, R(d->n)); }   /* mov [r n], r11d */
        if (known || d->mode == 1) {             /* st_cost; a register offset: whatever came before */
            bool direct = p->kind >= 0 && d->mode != 1, sure = !direct || p->prompt[wide];
            unsigned n = d->mode == 1 ? 3 : 1 + (p->kind == LS_STORE_PEND);
            const uint16_t v[4] = { FLAST(FE_DATA, n), FLAST(FE_DATA, n), FLAST(FE_STORE, n), FLAST(FE_STORE, n) };
            if (!sure && p->stamp) {             /* LS_STORE, but LS_STORE_PEND if it waits for its words */
                cmp_start_late(wide);
                b1(0x0F); b1(0x95); b1(0xC0);    /* setne al */
                b1(0x00); b1(0xC0);              /* add al, al */
                op1(0x88, 0, OFF(ls_kind));      /* mov [ls_kind], al */
            }
            last = fetch_run_last(cx.ftn, p->step, k0, wide, v, direct ? 1 - (int)n : 0);
            emit_flast(last, false);
            p->kind = !sure ? LSK_ANY : direct || d->mode == 1 ? LS_STORE : LS_STORE_PEND;
            p->rt = -1;
            set_prompt(p, last, 4);
            if (sure && p->stamp) mov_mem8(OFF(ls_kind), (unsigned)p->kind);
        } else {
            emit_fstart(wide);
            b1(0xBA); b4(1);                     /* mov edx, 1 */
            b1(0x4C); op1(0x3B, 4, OFF(ls_end)); /* cmp r12, [ls_end] */
            uint8_t *nd = j8(J_NE);
            b1(0x31); b1(0xD2);                  /* xor edx, edx */
            op1(0x80, 7, OFF(ls_kind)); b1(LS_STORE_PEND);
            b1(0x0F); b1(0x94); b1(0xC2);        /* sete dl */
            b1(0xFF); b1(0xC2);                  /* inc edx */
            mov_mem8(OFF(ls_kind), LS_STORE);
            b1(0xEB); uint8_t *dn = bp; b1(0);   /* jmp short */
            p8(nd);
            mov_mem8(OFF(ls_kind), LS_STORE_PEND);
            p8(dn);
            emit_bank(FE_STORE);
            emit_ffinish(FE_DATA);
        }
        if (p->stamp) { b1(0x4C); op1(0x89, 4, OFF(ls_end)); }   /* mov [ls_end], r12 */
        add_r13(1 + k0);
        /* ram_written(): decoded entries on the pages of ro - 2 or ro + size - 1 */
        b1(0x49); b1(0x8B); b1(0x80); b4((uint32_t)offsetof(ram_t, codepg));   /* mov rax, [r8 + codepg] */
        b1(0x48); b1(0x85); b1(0xC0);            /* test rax, rax */
        uint8_t *nocode = jcc(J_E);
        b1(0x41); b1(0x8D); b1(0x14); b1(0x09);  /* lea edx, [r9 + rcx]: RAM offset */
        b1(0x89); b1(0xD7);                      /* mov edi, edx */
        b1(0x83); b1(0xEF); b1(2);               /* sub edi, 2 */
        b1(0x73); b1(2);                         /* jae +2 */
        b1(0x31); b1(0xFF);                      /* xor edi, edi */
        b1(0xC1); b1(0xEF); b1(8);               /* shr edi, 8 */
        b1(0x80); b1(0x3C); b1(0x38); b1(0);     /* cmp byte [rax + rdi], 0 */
        iv->field[0] = jcc(J_NE);
        b1(0x8D); b1(0x7A); b1(d->size - 1);     /* lea edi, [rdx + size - 1] */
        b1(0xC1); b1(0xEF); b1(8);
        b1(0x80); b1(0x3C); b1(0x38); b1(0);
        iv->field[1] = jcc(J_NE);
        patch(nocode, bp);
        iv->size = d->size; iv->next = next;
    }
    iv->back = bp;                               /* the invalidation stub comes back to the cycle check */
    if (check) {
        cmp_r12_r14();
        keep[(*nkeep)++] = (struct fix){ jcc(J_AE), next, 0 };
    }
    sl->back = bp;
}
/* a taken branch, all its cycles: to a known target, to the one in eax (bit 0 clear) */
static void emit_taken_eax(void)
{
    b1(0x89); b1(0xC1);                          /* mov ecx, eax */
    b1(0x83); b1(0xE1); b1(2);                   /* and ecx, 2 */
    b1(0xC1); b1(0xE1); b1(7);                   /* shl ecx, 7: * FS_MAX / 2 */
    b1(0x42); b1(0x8D); b1(0x04); b1(0x39);      /* lea eax, [rcx + r15] */
    mov_rdx(cx.ft->taken[0]);
    fs_tail();
}

/* leave for the PC in the core after an indirect branch (BX, POP / LDM with PC, any handler that moved the PC),
 * once every check of a normal exit has passed: the same lookup as exit_chain, at run time */
static void exit_indirect(void)
{
    if (cx.nind < sizeof cx.ind / sizeof cx.ind[0]) cx.ind[cx.nind++] = jmp_fwd();
    else { b1(0xB8); b4(0); jmp_to(exit_code); }
}

static void emit_indirect_stub(void)
{
    uint8_t *f[8];
    op1(0x8B, 0, R(15));                         /* mov eax, [rbx + r15] */
    b1(0x2D); b4(cx.fbase);                      /* sub eax, fbase */
    b1(0x3D); b4(cx.olim);                       /* cmp eax, olim */
    f[0] = jcc(J_AE);
    b1(0xD1); b1(0xE8);                          /* shr eax, 1 */
    b1(0x48); b1(0xBA); b8((uint64_t)(uintptr_t)&cx.r->jit[(uint32_t)(cx.base - cx.r->dc)]);   /* mov rdx, table */
    b1(0x48); b1(0x8B); b1(0x04); b1(0xC2);      /* mov rax, [rdx + rax * 8] */
    b1(0x48); b1(0x85); b1(0xC0);                /* test rax, rax */
    f[1] = jcc(J_E);
    b1(0x83); b1(0x78); b1((unsigned)offsetof(struct jit_block, map)); b1(cx.map);   /* cmp dword [rax + map], map */
    f[2] = jcc(J_NE);
    cmp_r12_r14();
    f[3] = jcc(J_AE);
    b1(0x48); b1(0x05); b4((uint32_t)offsetof(struct jit_block, code));     /* add rax, code */
    b1(0xFF); b1(0xE0);                          /* jmp rax */
    for (int i = 0; i < 4; i++) patch(f[i], bp);   /* falls into the dispatcher exit that follows */
}

/* leave for a known PC after a branch (state, arbitration and the Thumb / IT state cannot have changed): straight into
 * the target's block when there is one for this mapping (jit_link.h) and the cycle target is not reached, else return
 * to the dispatcher */
static void exit_chain(uint32_t target)
{
    uint32_t to = target - cx.fbase;
    if (to < cx.olim) {
        uint32_t idx = (uint32_t)(cx.base - cx.r->dc) + to / 2;
        const struct jit_block *b = cx.r->jit[idx];
        cmp_r12_r14();
        uint8_t *jump = jcc(J_B);
        patch(jump, bp);
        link_add(cx.r, idx, cx.map, jump, bp, b && b->map == cx.map ? b->code : 0);
    }
    exit_pc(target, 0);
}

/* call a handler with the interpreter's flush, then its checks; exits that keep the core's PC go to keep[].
 * CK_IT: the IT instruction (ITSTATE is set afterwards); CK_IT_STEP / CK_IT_LAST: dc_it_step, which counts
 * the instruction itself; ITSTATE must be clear after the last one. */
static void emit_checked(exec_fn fn, uint32_t h1, uint32_t h2, uint32_t pc, uint32_t next,
                         uint32_t fsz, int mode, struct fix *keep, unsigned *nkeep)
{
    b1(0x4C); op1(0x89, 4, OFF(cycles));     /* mov [rbx + cycles], r12 */
    if (mode == CK_NORMAL || mode == CK_IT) { b1(0x49); b1(0x83); b1(0xC5); b1(1); }   /* add r13, 1 */
    b1(0x4C); op1(0x01, 5, OFF(insn_count)); /* add [rbx + insn_count], r13 */
    b1(0x45); b1(0x31); b1(0xED);            /* xor r13d, r13d */
    mov_mem_imm(OFF(insn_pc), pc);
    mov_mem_imm(R(15), next);
    mov_mem_imm(OFF(stall), 0);
    fs_store();
#ifdef JIT_WIN64
    b1(0x49); b1(0xB9); b8((uint64_t)(uintptr_t)fn);   /* mov r9, fn */
#else
    b1(0x48); b1(0xB9); b8((uint64_t)(uintptr_t)fn);   /* mov rcx, fn */
#endif
    call_handler((exec_fn)(void *)jit_step, h1, h2);
    b1(0x89); b1(0xC1);                      /* mov ecx, eax */
    b1(0x83); b1(0xF8); b1(1); b1(0x83); b1(0xD0); b1(0);   /* eax = max(eax, 1) */
    op1(0x03, 0, OFF(stall));                /* add eax, [rbx + stall] */
    fs_load();
    b1(0x4C); op1(0x8B, 4, OFF(cycles));     /* mov r12, [rbx + cycles] */
    b1(0x49); b1(0x01); b1(0xC4);            /* add r12, rax */
    b1(0x4C); op1(0x89, 4, OFF(cycles));     /* mov [rbx + cycles], r12 */
    b1(0x85); b1(0xC9);                      /* test ecx, ecx: faulted */
    keep[(*nkeep)++] = (struct fix){ jcc(J_E), 0, 1 };
    op1(0x80, 7, OFF(tbit)); b1(0);
    keep[(*nkeep)++] = (struct fix){ jcc(J_E), 0, 1 };
    op1(0x80, 7, OFF(arb)); b1(0);
    keep[(*nkeep)++] = (struct fix){ jcc(J_NE), 0, 1 };
    op1(0x83, 7, OFF(state)); b1(CORE_RUN);
    keep[(*nkeep)++] = (struct fix){ jcc(J_NE), 0, 1 };
    op1(0x81, 7, OFF(fetch_size)); b4(fsz);
    keep[(*nkeep)++] = (struct fix){ jcc(J_NE), 0, 1 };
    if (mode == CK_NORMAL || mode == CK_IT_LAST) {
        op1(0xF6, 0, OFF(itstate)); b1(0x0F);
        keep[(*nkeep)++] = (struct fix){ jcc(J_NE), 0, 1 };
    }
    cmp_epoch();
    keep[(*nkeep)++] = (struct fix){ jcc(J_NE), 0, 1 };
    cmp_r12_r14();
    keep[(*nkeep)++] = (struct fix){ jcc(J_AE), 0, 1 };
    op1(0x81, 7, R(15)); b4(next);           /* the PC moved, every other check passed: indirect exit */
    keep[(*nkeep)++] = (struct fix){ jcc(J_NE), 0, 2 };
}

/* 32-bit data processing (dp_shifted, dp_modimm, dp_register's shifts by register) and long multiplies inline, with
 * the handlers' results, flags and cycles (exec.c): logical ops with S take C from the shifter (or the immediate's
 * rotation) and keep V; ADD / SUB / RSB set NZCV (C = not borrow). Returns the cycles, 0 = not covered (nothing
 * emitted): ADC / SBC, LSR / ASR #32 and RRX, a destination of PC, operands of PC outside MOV / MVN. */
static void op_eax_ecx(unsigned op) { b1(op); b1(0xC1); }   /* op eax, ecx */

/* dp_plainimm's register-only forms (exec.c): ADDW / SUBW (not ADR), MOVW, MOVT, SBFX, UBFX, BFI, BFC; 1 cycle.
 * Returns 0 for the rest (ADR, SSAT / USAT, a destination of PC, an UNDEFINED field): the handler. */
static unsigned emit_plain(uint32_t h1, uint32_t h2)
{
    unsigned op = BITS(h1, 8, 4), n = h1 & 0xF, d = BITS(h2, 11, 8);
    uint32_t imm12 = (BIT(h1, 10) << 11) | (BITS(h2, 14, 12) << 8) | (h2 & 0xFF), imm16 = (n << 12) | imm12;
    unsigned lsb = (BITS(h2, 14, 12) << 2) | BITS(h2, 7, 6), w5 = h2 & 0x1F;
    if (d == 15) return 0;
    switch (op) {
    case 0x00: case 0x0A:                        /* ADDW / SUBW */
        if (n == 15) return 0;
        ld_eax(n); alu_imm(op ? SUB : ADD, imm12); st_eax(d);
        return 1;
    case 0x04: mov_mem_imm(R(d), imm16); return 1;                                   /* MOVW */
    case 0x0C: b1(0x66); op1(0xC7, 0, R(d) + 2); b1(imm16 & 0xFF); b1(imm16 >> 8); return 1;   /* MOVT */
    case 0x14: case 0x1C: {                      /* SBFX / UBFX */
        unsigned width = w5 + 1;
        if (lsb + width > 32 || n == 15) return 0;
        ld_eax(n);
        if (op == 0x1C) {
            if (lsb) { b1(0xC1); b1(0xE8); b1(lsb); }                                /* shr eax, lsb */
            if (width < 32) alu_imm(AND, (1u << width) - 1);
        } else {
            if (32 - lsb - width) { b1(0xC1); b1(0xE0); b1(32 - lsb - width); }      /* shl eax, k */
            if (32 - width) { b1(0xC1); b1(0xF8); b1(32 - width); }                  /* sar eax, k */
        }
        st_eax(d);
        return 1;
    }
    case 0x16: {                                 /* BFI / BFC (n = 15) */
        unsigned msb = w5;
        if (msb < lsb) return 0;
        uint32_t mask = (msb - lsb == 31 ? 0xFFFFFFFFu : ((1u << (msb - lsb + 1)) - 1)) << lsb;
        if (n != 15) {
            ld_ecx(n);
            if (lsb) { b1(0xC1); b1(0xE1); b1(lsb); }                                /* shl ecx, lsb */
            b1(0x81); b1(0xE1); b4(mask);                                            /* and ecx, mask */
        }
        ld_eax(d);
        alu_imm(AND, ~mask);
        if (n != 15) { b1(0x09); b1(0xC8); }                                         /* or eax, ecx */
        st_eax(d);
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
        if (sgn) { b1(0x48); op1(0x63, 0, R(n)); b1(0x48); op1(0x63, 1, R(m)); }   /* movsxd rax / rcx, [r] */
        else { op1(0x8B, 0, R(n)); op1(0x8B, 1, R(m)); }                         /* mov eax / ecx (zero-extended) */
        unsigned ext = sgn ? 0xBF : 0xB7;                                           /* lmul_cycles to edi: */
        b1(0x0F); b1(ext); b1(0xD0); b1(0x39); b1(0xC2);                            /* movsx / movzx edx, ax; cmp edx, eax */
        b1(0x0F); b1(0x95); b1(0xC2); b1(0x0F); b1(0xB6); b1(0xD2);                 /* setne dl; movzx edx, dl */
        b1(0x0F); b1(ext); b1(0xF9); b1(0x39); b1(0xCF);                            /* movsx / movzx edi, cx; cmp edi, ecx */
        b1(0x40); b1(0x0F); b1(0x95); b1(0xC7); b1(0x40); b1(0x0F); b1(0xB6); b1(0xFF);   /* setne dil; movzx edi, dil */
        if (op & 0x40) { b1(0x01); b1(0xFA); b1(0x8D); b1(0x7C); b1(0x12); b1(3); } /* add edx, edi; lea edi, [rdx + rdx + 3] */
        else { b1(0x8D); b1(0x7C); b1(0x3A); b1(3); }                               /* lea edi, [rdx + rdi + 3] */
        b1(0x48); b1(0x0F); b1(0xAF); b1(0xC1);                                     /* imul rax, rcx */
        if (op & 0x40) {                                                            /* + RdHi:RdLo */
            op1(0x8B, 2, R(d));                                                     /* mov edx, [hi] */
            b1(0x48); b1(0xC1); b1(0xE2); b1(32);                                   /* shl rdx, 32 */
            op1(0x8B, 1, R(lo));                                                    /* mov ecx, [lo] */
            b1(0x48); b1(0x09); b1(0xCA);                                           /* or rdx, rcx */
            b1(0x48); b1(0x01); b1(0xD0);                                           /* add rax, rdx */
        }
        st_eax(lo);
        b1(0x48); b1(0xC1); b1(0xE8); b1(32);                                       /* shr rax, 32 */
        st_eax(d);                                                                  /* hi after lo, as the handler */
        return LMUL_VAR;
    }
    if (jop == JOP_DPREG) {                      /* LSL / LSR / ASR / ROR by register, without S */
        unsigned m = h2 & 0xF, type = BITS(h1, 6, 5);
        if ((BITS(h1, 7, 4) & 8) || BITS(h2, 7, 4) || BIT(h1, 4) || n == 15 || m == 15 || d == 15) return 0;
        op1(0x8B, 1, R(m));                      /* mov ecx, [r m] */
        b1(0x81); b1(0xE1); b4(0xFF);            /* and ecx, 0xFF */
        ld_eax(n);
        if (type == 3) { b1(0xD3); b1(0xC8); st_eax(d); return 1; }   /* ror eax, cl: the count mod 32, as ARM */
        b1(0x83); b1(0xF9); b1(32);              /* cmp ecx, 32 */
        b1(0x72); b1(5);                         /* jb shift (over 3 + 2 bytes) */
        if (type == 2) { b1(0xC1); b1(0xF8); b1(31); }   /* sar eax, 31: all sign */
        else { b1(0x31); b1(0xC0); b1(0x90); }           /* xor eax, eax (+ nop): shifted out */
        b1(0xEB); b1(2);                         /* jmp done */
        b1(0xD3); b1(type == 0 ? 0xE0 : type == 1 ? 0xE8 : 0xF8);   /* shl / shr / sar eax, cl */
        st_eax(d);
        return 1;
    }
    unsigned op = BITS(h1, 8, 5);
    bool sf = BIT(h1, 4), test = d == 15 && sf && (op == 0 || op == 4 || op == 8 || op == 13);
    bool mov = n == 15 && (op == 2 || op == 3), logical = op <= 4;
    if (!(op <= 4 || op == 8 || op == 13 || op == 14)) return 0;
    if ((d == 15 && !test) || (n == 15 && !mov)) return 0;
    if (jop == JOP_DPSH) {
        unsigned m = h2 & 0xF, type = BITS(h2, 5, 4), amt = (BITS(h2, 14, 12) << 2) | BITS(h2, 7, 6);
        if (m == 15 || (type && !amt) || type == 3) return 0;   /* (ROR #imm: rare, handler) */
        op1(0x8B, 1, R(m));                      /* mov ecx, [r m] */
        if (amt) {
            b1(0xC1); b1(type == 0 ? 0xE1 : type == 1 ? 0xE9 : 0xF9); b1(amt);   /* shl / shr / sar ecx, amt */
            if (sf && logical) setcc(CC_C, OFF(fc));   /* the shifter's carry */
        }
        if (op == 1 || op == 3) { b1(0xF7); b1(0xD1); }   /* not ecx: BIC / ORN / MVN */
        if (mov) { b1(0x89); b1(0xC8); if (sf) { test_eax(); flags_nz(); } }   /* mov eax, ecx */
        else if (op == 14) { b1(0x89); b1(0xC8); alu_mem(SUB, n); if (sf) flags_sub(); }   /* RSB: m' - n */
        else {
            static const unsigned alu[16] = { AND, AND, OR, OR, XOR, 0, 0, 0, ADD, 0, 0, 0, 0, SUB };
            ld_eax(n);
            op_eax_ecx(alu[op]);
            if (sf) { if (op == 8) flags_add(); else if (op == 13) flags_sub(); else flags_nz(); }
        }
    } else {                                     /* modified immediate */
        uint32_t imm12 = (BIT(h1, 10) << 11) | (BITS(h2, 14, 12) << 8) | (h2 & 0xFF), imm = dc_expand_imm(h1, h2);
        bool rot = BITS(imm12, 11, 10) != 0;     /* the expansion's carry: bit 31, else C unchanged */
        if (op == 1 || op == 3) imm = ~imm;
        if (mov) { b1(0xB8); b4(imm); if (sf) { test_eax(); flags_nz(); } }
        else if (op == 14) { b1(0xB8); b4(imm); alu_mem(SUB, n); if (sf) flags_sub(); }
        else {
            static const unsigned alu[16] = { AND, AND, OR, OR, XOR, 0, 0, 0, ADD, 0, 0, 0, 0, SUB };
            ld_eax(n);
            alu_imm(alu[op], imm);
            if (sf) { if (op == 8) flags_add(); else if (op == 13) flags_sub(); else flags_nz(); }
        }
        if (sf && logical && rot) mov_mem8(OFF(fc), BIT(op == 1 || op == 3 ? ~imm : imm, 31));
    }
    if (!test) st_eax(d);
    return 1;
}

/* The countdown loop "subs rX, rX, #1; bne / bhi <the subs>" (firmware delay loops) inline, with op16_03's skipping
 * of whole passes (exec.c): within the cycle budget of the current run (c->run_target), all but one of the remaining
 * passes are charged at once (fetch_tab.loop each: SUBS, the taken branch, its fetch), unless c->arb is set.
 * Registers, flags, cycles and counts as the handler gives them; then the handler path's arbitration and cycle
 * checks. A handler call per pass otherwise: with both cores running a slice holds only a few passes. */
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
    ld_eax(rd);
    alu_imm(SUB, 1);
    st_eax(rd);
    flags_sub();
    b1(0x83); b1(0xF8); b1(1);                   /* cmp eax, 1 */
    done[0] = jcc(6);                            /* jbe: r <= 1, nothing to skip */
    op1(0x80, 7, OFF(arb)); b1(0);
    done[1] = jcc(J_NE);
    b1(0x49); b1(0xB9); b8((uint64_t)(uintptr_t)cx.ft->loop);   /* mov r9, table */
    b1(0x45); b1(0x0F); b1(0xB6); b1(0x0C); b1(0x31);           /* movzx r9d, byte [r9 + rsi]: cycles a pass */
    b1(0x45); b1(0x85); b1(0xC9);                /* test r9d, r9d */
    done[4] = jcc(J_E);                          /* the fetch unit is not in step with the loop yet */
    b1(0x48); op1(0x8B, 1, OFF(run_target));     /* mov rcx, [rbx + run_target] */
    b1(0x49); b1(0x8D); b1(0x54); b1(0x24); b1(1);   /* lea rdx, [r12 + 1]: now */
    b1(0x48); b1(0x39); b1(0xD1);                /* cmp rcx, rdx */
    done[2] = jcc(6);                            /* jbe: no budget */
    b1(0x48); b1(0x29); b1(0xD1);                /* sub rcx, rdx */
    b1(0x41); b1(0x89); b1(0xC0);                /* mov r8d, eax: r */
    b1(0x48); b1(0x89); b1(0xC8);                /* mov rax, rcx */
    b1(0x31); b1(0xD2);                          /* xor edx, edx */
    b1(0x49); b1(0xF7); b1(0xF1);                /* div r9: rax = budget */
    b1(0x41); b1(0x8D); b1(0x78); b1(0xFF);      /* lea edi, [r8 - 1] */
    b1(0x48); b1(0x39); b1(0xF8);                /* cmp rax, rdi */
    b1(0x48); b1(0x0F); b1(0x47); b1(0xC7);      /* cmova rax, rdi: k = min(r - 1, budget) */
    b1(0x48); b1(0x85); b1(0xC0);                /* test rax, rax */
    done[3] = jcc(J_E);
    b1(0x41); b1(0x29); b1(0xC0);                /* sub r8d, eax */
    b1(0x44); op1(0x89, 0, R(rd));               /* mov [r rd], r8d */
    b1(0x45); b1(0x85); b1(0xC0);                /* test r8d, r8d */
    setcc(CC_S, OFF(fn));
    mov_mem8(OFF(fz), 0); mov_mem8(OFF(fc), 1); mov_mem8(OFF(fv), 0);   /* as after "subs" from r + 1 */
    b1(0x48); b1(0x8D); b1(0x0C); b1(0x00);      /* lea rcx, [rax + rax] */
    b1(0x49); b1(0x01); b1(0xCD);                /* add r13, rcx: 2 instructions a pass */
    b1(0x48); op1(0x01, 0, OFF(loops_skipped));  /* add [rbx + loops_skipped], rax */
    b1(0x49); b1(0x0F); b1(0xAF); b1(0xC1);      /* imul rax, r9 */
    b1(0x49); b1(0x01); b1(0xC4);                /* add r12, rax */
    for (int i = 0; i < 5; i++) patch(done[i], bp);
    b1(0x89); b1(0xF0);                          /* mov eax, esi */
    add_r12(1);
    mov_rdx(cx.ft->finish[FE_PLAIN][1]);
    fs_tail();
    add_r13(1);
    op1(0x80, 7, OFF(arb)); b1(0);               /* the handler path's checks after it */
    keep[(*nkeep)++] = (struct fix){ jcc(J_NE), next, 0 };
    cmp_r12_r14();
    keep[(*nkeep)++] = (struct fix){ jcc(J_AE), next, 0 };
}

/* BX Rm (not BLX, not PC) inline: the common case (Thumb bit set, no EXC_RETURN pattern) sets PC and leaves through
 * the indirect exit, its cycles as the handler's; anything else jumps to the field returned (the caller's handler path). */
static bool is_bx(uint32_t h1) { return (h1 & 0xFF87) == 0x4700 && BITS(h1, 6, 3) != 15; }

static uint8_t *emit_bx_fast(uint32_t h1, uint8_t **slow2)
{
    ld_eax(BITS(h1, 6, 3));
    b1(0x89); b1(0xC1);                          /* mov ecx, eax */
    b1(0xC1); b1(0xE9); b1(28);                  /* shr ecx, 28 */
    b1(0x83); b1(0xF9); b1(15);                  /* cmp ecx, 15: possibly EXC_RETURN */
    uint8_t *slow1 = jcc(J_E);
    b1(0xA8); b1(1);                             /* test al, 1: Thumb bit */
    *slow2 = jcc(J_E);
    b1(0x83); b1(0xE0); b1(0xFE);                /* and eax, ~1 */
    st_eax(15);
    emit_taken_eax();
    add_r13(1);
    exit_indirect();
    return slow1;
}

/* An IT block inline: its register-only instructions each under its condition, the last instruction of any other
 * kind through dc_it_step with ITSTATE set for it. The register-only part is entered only if the cycle target
 * cannot fall inside it (as a simple run), so ITSTATE stays 0 there; if the target is reached just before a last
 * dc_it_step instruction, the block leaves there with ITSTATE set, where the interpreter would stop too. As in
 * exec_in_it, a register-only instruction costs 1 cycle (+ fetch wait) taken or skipped, and a skipped one is not
 * counted. eit = the IT instruction at offset o and address pc; returns the bytes covered (IT and block), 0 =
 * nothing emitted (the generic path: dc_it_step for every instruction). */
static bool it_body_ok(const struct dc_entry *e)   /* inline in an IT block's register-only part */
{
    unsigned jop = dc_jop(e->fn);
    if (e->kind == DC_SIMPLE && jop != JOP_CALL) return true;
    return jop == JOP_DPSH || jop == JOP_DPIMM || jop == JOP_DPREG || jop == JOP_DPPLAIN;   /* 1 cycle, taken or skipped alike */
}

static uint32_t emit_it_inline(core_t *c, struct dc_entry *base, struct dc_entry *eit, uint32_t o, uint32_t olim,
                               uint32_t fw, uint32_t fsz, uint32_t pc, unsigned *ninsn, struct fix *keep,
                               unsigned *nkeep, struct slow *slow, unsigned *nslow, struct inval *inv,
                               unsigned *ninv)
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
    /* the register-only part: IT and the instructions before a last one that needs its handler */
    unsigned nin = cnt;
    if (!it_body_ok(x[cnt - 1])) nin = cnt - 1;
    uint16_t step[5] = { FSTEP(0, FE_PLAIN, 1) };   /* the IT instruction, then 1 cycle each, taken or skipped */
    for (unsigned k = 0; k < nin; k++) step[1 + k] = FSTEP(x[k]->wide, FE_PLAIN, 1);
    unsigned before;
    fetch_run(cx.ftn, step, 1 + nin, &before);
    uint8_t *check = 0;
    if (nin) {                                   /* lea rax, [r12 + before]; cmp rax, r14: ...; patched below */
        b1(0x49); b1(0x8D); b1(0x84); b1(0x24); b4(before);
        b1(0x4C); b1(0x39); b1(0xF0);
        check = jcc(J_AE);
    }
    for (unsigned k = 0; k < nin; k++) {
        uint8_t *skip = 0, *at = bp;
        unsigned cond = state[k] >> 4;
        if (cond < 14) skip = jcc(emit_cond(cond) ^ 1);
        unsigned jk = dc_jop(x[k]->fn);
        bool ok = (jk >= JOP_DPSH && jk <= JOP_DPREG) || jk == JOP_DPPLAIN ? emit_dp32(jk, x[k]->h1, x[k]->h2) == 1
                                                    : emit_simple_it(jk, x[k]->h1, x[k]->h2, true);
        if (!ok) {
            if (k + 1 < cnt) { bp = start; return 0; }
            bp = at;                             /* the last one after all: its handler */
            nin = k;
            break;
        }
        add_r13(1);
        if (skip) patch(skip, bp);
    }
    emit_frun(fetch_run(cx.ftn, step, 1 + nin, 0));
    add_r13(1);                                  /* the IT instruction */
    *ninsn += 1 + nin;
    if (nin == cnt) {
        cmp_r12_r14();
        keep[(*nkeep)++] = (struct fix){ jcc(J_AE), pc + (o2 - o), 0 };   /* reached the target: leave after it */
    } else {
        struct dc_entry *xl = x[cnt - 1];
        uint32_t lpc = pc + (xo[cnt - 1] - o), llen = xl->wide ? 4 : 2;
        cmp_r12_r14();                           /* the target reached before it: leave there, ITSTATE set */
        b1(0x72); b1(0);                         /* jb over */
        uint8_t *over = bp - 1;
        mov_mem8(OFF(itstate), state[cnt - 1]);
        exit_pc(lpc, 0);
        *over = (uint8_t)(bp - (over + 1));
        const struct fs_step *lskip = cx.ft->one[xl->wide];   /* a skipped last one: 1 cycle */
        unsigned ljop = dc_jop(xl->fn);
        struct ldst md;
        if ((ljop == JOP_POP || ljop == JOP_LDM32) && multi_decode(ljop, xl->h1, xl->wide ? xl->h2 : 0, &md) &&
            md.load) {                           /* a last POP / LDM: the fast path under its condition */
            unsigned cond = state[cnt - 1] >> 4;
            uint8_t *skip = 0, *after = 0;
            if (cond < 14) skip = jcc(emit_cond(cond) ^ 1);
            struct slow *sl = &slow[(*nslow)++];
            *sl = (struct slow){ .fn = xl->fn, .h1 = xl->h1, .h2 = xl->wide ? xl->h2 : 0, .pc = lpc,
                                 .next = lpc + llen, .kind = -1, .it = (uint8_t)state[cnt - 1] };
            struct pend none = { .kind = LSK_ANY, .stamp = true };
            bool left = emit_multi(&md, lpc + llen, sl, &inv[*ninv], keep, nkeep, xl->wide, &none, true);
            if (inv[*ninv].field[0]) (*ninv)++;
            if (!left) after = jmp_fwd();
            if (skip) {                          /* skipped: 1 cycle, not counted (exec_in_it) */
                patch(skip, bp);
                emit_frun(lskip);
                cmp_r12_r14();
                keep[(*nkeep)++] = (struct fix){ jcc(J_AE), lpc + llen, 0 };
            }
            if (after) patch(after, bp);
        } else if (is_bx(xl->h1) && !dc_stops(xl)) {                     /* a last BX: inline under its condition, else as below */
            unsigned cond = state[cnt - 1] >> 4;
            uint8_t *skip = 0, *slow2;
            if (cond < 14) skip = jcc(emit_cond(cond) ^ 1);
            uint8_t *slow1 = emit_bx_fast(xl->h1, &slow2);
            patch(slow1, bp);
            patch(slow2, bp);
            mov_mem8(OFF(itstate), state[cnt - 1]);
            emit_checked(dc_it_step, xl->h1, 0, lpc, lpc + llen, fsz, CK_IT_LAST, keep, nkeep);
            if (skip) {                          /* skipped: 1 cycle, not counted (exec_in_it) */
                uint8_t *j = jmp_fwd();
                patch(skip, bp);
                emit_frun(lskip);
                patch(j, bp);
            }
            cmp_r12_r14();
            keep[(*nkeep)++] = (struct fix){ jcc(J_AE), lpc + llen, 0 };
        } else {
            mov_mem8(OFF(itstate), state[cnt - 1]);
            emit_checked(dc_it_step, xl->h1, xl->wide ? xl->h2 : 0, lpc, lpc + llen, fsz, CK_IT_LAST, keep,
                         nkeep);
        }
        *ninsn += 1;
    }
    if (check) {                                 /* the target falls inside the register-only part: interpret */
        uint8_t *jmpf = jmp_fwd();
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
    while ((uintptr_t)bp & 15) b1(0xCC);
    struct jit_block *b = (struct jit_block *)bp;
    bp = b->code;
    b->pc = pc; b->fbase = c->fetch_base; b->fsz = fsz; b->fw = (uint8_t)fw; b->ftn = (uint8_t)fetch_tab_no(c); b->map = (uint32_t)map; b->plain = plain;
    b->ro = (uint32_t)(e0 - r->dc) * 2;

    struct fix taken[JIT_MAX_INSNS], keep[JIT_MAX_INSNS * 18];
    struct slow slow[JIT_MAX_INSNS];
    struct inval inv[JIT_MAX_INSNS];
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
            if (pl.k > 1 || pl.fused) {          /* lea rax, [r12 + before]; cmp rax, r14; jae -> out of line */
                b1(0x49); b1(0x8D); b1(0x84); b1(0x24); b4(before);
                b1(0x4C); b1(0x39); b1(0xF0);
                pre[npre].field = jcc(J_AE);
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
                add_r13(pl.k);
                cmp_r12_r14();
                keep[nkeep++] = (struct fix){ jcc(J_AE), pc, 0 };   /* reached the target: leave at pc */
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
                    if (BIT(h2, 14)) mov_mem_imm(R(14), (pc + 4) | 1u);
                }
                pend.step[k0] = FSTEP(e->wide, FE_TAKEN + ((target >> 1) & 1), 2);
                emit_frun(fetch_run(cx.ftn, pend.step, k0 + 1, 0));
                add_r13(1 + k0);
                exit_chain(target & ~1u);
                o += len;                        /* the block covers the branch too (invalidation) */
                ended = true;
                break;
            }
            uint32_t target;
            if (jop == JOP_CBZ) {
                unsigned rn = h1 & 7;
                target = pc + 4 + ((BIT(h1, 9) << 6) | (BITS(h1, 7, 3) << 1));
                op1(0x83, 7, R(rn)); b1(0);      /* cmp dword [r n], 0 */
                taken[ntaken++] = (struct fix){ jcc(BIT(h1, 11) ? J_NE : J_E), target & ~1u, 0 };
            } else {                             /* B<c> */
                target = pc + 4 + (uint32_t)(((int32_t)((h1 & 0xFF) << 24)) >> 23);
                int hc = host_cond(BITS(h1, 11, 8));
                taken[ntaken++] = (struct fix){ jcc(hc < 0 ? emit_cond(BITS(h1, 11, 8)) : (unsigned)hc), target & ~1u, 0 };
            }
            pend.step[k0] = FSTEP(0, FE_TAKEN + ((target >> 1) & 1), 2);
            tkrun[ntaken - 1] = fetch_run(cx.ftn, pend.step, k0 + 1, 0);
            taken[ntaken - 1].cost = 1 + k0;     /* instructions */
            pend.step[k0] = FSTEP(0, jop == JOP_CBZ ? FE_PLAIN : FE_NOTTAKEN, 1);
            emit_frun(fetch_run(cx.ftn, pend.step, k0 + 1, 0));
            add_r13(1 + k0);
            pend.k = 0;
            pend.kind = LSK_NONE;
            cmp_r12_r14();
            keep[nkeep++] = (struct fix){ jcc(J_AE), next, 0 };
            pc = next;
            o += len;
            continue;
        }
        /* everything else: the handler, with the interpreter's flush and checks */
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
        if (jop >= JOP_DPSH && jop <= JOP_DPPLAIN) {   /* 32-bit data processing, long multiplies */
            unsigned cyc = emit_dp32(jop, h1, h2);
            if (cyc) {
                if (cyc == LMUL_VAR) {
                    b1(0x89); b1(0xFA); b1(0x31); b1(0xFF);   /* mov edx, edi; xor edi, edi */
                    emit_fstart(true);
                    emit_ffinish(FE_PLAIN);
                } else {
                    uint16_t dp = FSTEP(1, FE_PLAIN, cyc);
                    emit_frun(fetch_run(cx.ftn, &dp, 1, 0));
                }
                add_r13(1);
                cmp_r12_r14();
                keep[nkeep++] = (struct fix){ jcc(J_AE), next, 0 };
                ninsn++;
                pend.kind = LSK_NONE;
                pc = next;
                o += len;
                continue;
            }
        }
        if (jop == JOP_ADDSUB3) {                /* SUBS rX, rX, #1: the countdown loop, or else a plain SUBS */
            if (is_countdown(c, base, o, fsz, h1)) emit_countdown(h1, next, keep, &nkeep);
            else {
                emit_simple(jop, h1, h2);
                emit_frun(cx.ft->one[0]);
                add_r13(1);
                op1(0x80, 7, OFF(arb)); b1(0);   /* the handler path's checks after it */
                keep[nkeep++] = (struct fix){ jcc(J_NE), next, 0 };
                cmp_r12_r14();
                keep[nkeep++] = (struct fix){ jcc(J_AE), next, 0 };
            }
            ninsn++;
            pend.kind = LSK_NONE;
            pc = next;
            o += len;
            continue;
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
            uint32_t covered = emit_it_inline(c, base, e, o, olim, fw, fsz, pc, &ninsn, keep, &nkeep, slow, &nslow,
                                              inv, &ninv);
            if (covered) { pc += covered; o += covered; continue; }
        }
        ninsn++;
        emit_checked(e->fn, h1, h2, pc, next, fsz, is_it ? CK_IT : CK_NORMAL, keep, &nkeep);
        pc = next;
        o += len;
        if (is_it) {                             /* the IT block: generic handlers through dc_it_step */
            unsigned mask = h1 & 0xF, cnt = 4 - (unsigned)__builtin_ctz(mask);
            for (unsigned k = 0; k < cnt; k++) {
                if (o >= olim) break;            /* the region ends inside the IT block: leave at pc */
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
    if (!ended) exit_chain(pc);                  /* block length or region end */
    /* loads / stores that missed the fast path: the handler, then back */
    for (unsigned i = 0; i < nslow; i++) {
        struct slow *sl = &slow[i];
        for (unsigned j = 0; j < sl->nfield; j++) patch(sl->field[j], bp);
        if (!sl->nfield) continue;               /* a literal: no way here */
        if (sl->k) { emit_frun(sl->run); add_r13(sl->k); }
        if (sl->it) {
            mov_mem8(OFF(itstate), sl->it);
            emit_checked(dc_it_step, sl->h1, sl->h2, sl->pc, sl->next, fsz, CK_IT_LAST, keep, &nkeep);
        } else {
            emit_checked(sl->fn, sl->h1, sl->h2, sl->pc, sl->next, fsz, CK_NORMAL, keep, &nkeep);
        }
        if (sl->kind >= 0) {                     /* the code there was compiled for these stamps: else leave */
            b1(0x4C); op1(0x3B, 4, OFF(ls_end)); /* cmp r12, [ls_end] */
            keep[nkeep++] = (struct fix){ jcc(J_NE), 0, 2 };
            op1(0x80, 7, OFF(ls_kind)); b1((unsigned)sl->kind);
            keep[nkeep++] = (struct fix){ jcc(J_NE), 0, 2 };
            if (sl->rt >= 0) { op1(0x80, 7, OFF(ls_rt)); b1((unsigned)sl->rt); keep[nkeep++] = (struct fix){ jcc(J_NE), 0, 2 }; }
            for (unsigned w = 0; w < 2; w++)
                if (sl->prompt[w]) { cmp_start_late(w); keep[nkeep++] = (struct fix){ jcc(J_NE), 0, 2 }; }
        }
        jmp_to(sl->back);
    }
    /* the target falls inside a run (the end of nearly every time slice while both cores run), or is reached already: the
     * run once more, the target checked after every instruction */
    for (unsigned i = 0; i < npre; i++) {
        patch(pre[i].field, bp);
        cmp_r12_r14();
        keep[nkeep++] = (struct fix){ jcc(J_AE), pre[i].pc, 0 };
        uint32_t po = pre[i].o, ppc = pre[i].pc;
        host_at = 0;
        for (unsigned j = 0; j < pre[i].k; j++) {
            struct dc_entry *x = base + (po >> 1);
            if (!emit_reg(x)) call_handler(x->fn, x->h1, x->h2);
            emit_frun(fetch_run(cx.ftn, &steps[pre[i].step + j], 1, 0));
            add_r13(1);
            po += x->wide ? 4 : 2;
            ppc += x->wide ? 4 : 2;
            if (j + 1 == pre[i].k) break;        /* exit_chain checks the target */
            cmp_r12_r14();
            keep[nkeep++] = (struct fix){ jcc(J_AE), ppc, 0 };
        }
        exit_chain(ppc);
    }
    /* stores that hit decoded code: ram_code_invalidate(ram, offset, size); leave if a block was dropped */
    for (unsigned i = 0; i < ninv; i++) {
        patch(inv[i].field[0], bp);
        patch(inv[i].field[1], bp);
#ifdef JIT_WIN64
        b1(0x4C); b1(0x89); b1(0xC1);            /* mov rcx, r8 (edx already holds the offset) */
        b1(0x41); b1(0xB8); b4(inv[i].size);     /* mov r8d, size */
#else
        b1(0x4C); b1(0x89); b1(0xC7);            /* mov rdi, r8 */
        b1(0x89); b1(0xD6);                      /* mov esi, edx */
        b1(0xBA); b4(inv[i].size);               /* mov edx, size */
#endif
        b1(0x48); b1(0xB8); b8((uint64_t)(uintptr_t)ram_code_invalidate);
        b1(0xFF); b1(0xD0);                      /* call rax */
        cmp_epoch();
        keep[nkeep++] = (struct fix){ jcc(J_NE), inv[i].next, 0 };
        jmp_to(inv[i].back);
    }
    /* out-of-line exits */
    uint8_t *ind_exit = bp;                      /* PC in the core, all checks passed: chain to its block */
    emit_indirect_stub();
    for (unsigned i = 0; i < cx.nind; i++) patch(cx.ind[i], ind_exit);
    uint8_t *keep_exit = bp;                     /* PC already in the core */
    b1(0xB8); b4(0); jmp_to(exit_code);
    for (unsigned i = 0; i < nkeep; i++) {
        if (keep[i].cost) { patch(keep[i].field, keep[i].cost == 2 ? ind_exit : keep_exit); continue; }
        patch(keep[i].field, bp);
        exit_pc(keep[i].pc, 0);
    }
    for (unsigned i = 0; i < ntaken; i++) {
        patch(taken[i].field, bp);
        emit_frun(tkrun[i]);
        add_r13(taken[i].cost);
        exit_chain(taken[i].pc);
    }
    b->bytes = o - (uint32_t)(e0 - base) * 2;
    nblocks++;
    nbytes += (uint64_t)(bp - (uint8_t *)b);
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
    b = compile(c, e, idx);
    if (!b) { e->hits = JIT_NOHOT; return -1; }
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
    if (dropped) jit_epoch++;                    /* a running block leaves after the writing instruction */
}

void jit_forget_ram(ram_t *r)
{
    for (unsigned i = 0; i < nrams; i++)
        if (rams[i] == r) { rams[i] = rams[--nrams]; break; }
}

#elif !defined(JIT_ARM64)  /* no JIT on this host */

int jit_run(core_t *c, uint64_t target, struct dc_entry *e) { (void)c; (void)target; (void)e; return -1; }
void jit_stats(uint64_t *blocks, uint64_t *bytes) { *blocks = *bytes = 0; }
void jit_invalidate(ram_t *r, uint32_t off, uint32_t len) { (void)r; (void)off; (void)len; }
void jit_forget_ram(ram_t *r) { (void)r; }

#endif
