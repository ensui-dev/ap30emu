/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * ARMv7-M Thumb / Thumb-2 instruction decode and execute (Cortex-M3: no FPU,
 * no DSP extension). Written from the ARMv7-M Architecture Reference Manual's
 * encoding tables and pseudocode descriptions.
 *
 * Conventions: c->r[15] holds the address of the next instruction while an
 * instruction executes; reading PC as an operand gives insn_pc + 4 (RD(15)).
 */
#include <string.h>
#include <stdlib.h>
#include "cpu_int.h"
#include "debug.h"
#include "../emu_int.h"


#define BIT(v, n)       (((v) >> (n)) & 1u)
#define BITS(v, hi, lo) (((v) >> (lo)) & ((1u << ((hi) - (lo) + 1)) - 1u))

/* bit count of a register list (<= 16 bits); __builtin_popcount is a libc call without -mpopcnt */
static inline unsigned popcount16(uint32_t v)
{
    v = v - ((v >> 1) & 0x5555u);
    v = (v & 0x3333u) + ((v >> 2) & 0x3333u);
    v = (v + (v >> 4)) & 0x0F0Fu;
    return (v + (v >> 8)) & 0x1Fu;
}

static inline uint32_t RD(core_t *c, unsigned n) { return n == 15 ? c->insn_pc + 4 : c->r[n]; }
static inline uint32_t align4(uint32_t v) { return v & ~3u; }
static inline uint32_t sext(uint32_t v, unsigned bits) { uint32_t m = 1u << (bits - 1); return (v ^ m) - m; }
static inline uint32_t ror32(uint32_t v, unsigned n) { n &= 31; return n ? (v >> n) | (v << (32 - n)) : v; }

static inline bool in_it(const core_t *c) { return (c->itstate & 0xF) != 0; }
static inline bool last_in_it(const core_t *c) { return (c->itstate & 0xF) == 8; }
static inline bool carry(const core_t *c) { return c->fc; }
static inline bool vflag(const core_t *c) { return c->fv; }

static inline void set_nz(core_t *c, uint32_t r) { c->fn = (uint8_t)(r >> 31); c->fz = r == 0; }
static inline void set_nzc(core_t *c, uint32_t r, bool cy) { set_nz(c, r); c->fc = cy; }
static inline void set_nzcv(core_t *c, uint32_t r, bool cy, bool ov) { set_nz(c, r); c->fc = cy; c->fv = ov; }

/* x + y + cin with carry out and signed overflow (AddWithCarry) */
static inline uint32_t add_c(uint32_t x, uint32_t y, bool cin, bool *cout, bool *ov)
{
    uint32_t r = x + y + cin;
    *cout = cin ? r <= x : r < x;
    *ov = ((x ^ r) & (y ^ r)) >> 31;
    return r;
}

static bool cond_pass(const core_t *c, unsigned cond)
{
    bool n = c->fn, z = c->fz, cy = c->fc, v = c->fv, r;
    switch (cond >> 1) {
    case 0: r = z; break;
    case 1: r = cy; break;
    case 2: r = n; break;
    case 3: r = v; break;
    case 4: r = cy && !z; break;
    case 5: r = n == v; break;
    case 6: r = !z && n == v; break;
    default: r = true; break;
    }
    if ((cond & 1) && cond != 15)
        r = !r;
    return r;
}

/* shifts: type 0 LSL, 1 LSR, 2 ASR, 3 ROR, 4 RRX */
static uint32_t shift_c(uint32_t v, unsigned type, unsigned n, bool cin, bool *cout)
{
    *cout = cin;
    if (type == 4) {                             /* RRX */
        *cout = v & 1;
        return (v >> 1) | ((uint32_t)cin << 31);
    }
    if (n == 0)
        return v;
    switch (type) {
    case 0:
        if (n < 32) { *cout = BIT(v, 32 - n); return v << n; }
        *cout = n == 32 ? (v & 1) : 0;
        return 0;
    case 1:
        if (n < 32) { *cout = BIT(v, n - 1); return v >> n; }
        *cout = n == 32 ? BIT(v, 31) : 0;
        return 0;
    case 2:
        if (n < 32) { *cout = BIT(v, n - 1); return (uint32_t)((int32_t)v >> n); }
        *cout = BIT(v, 31);
        return BIT(v, 31) ? 0xFFFFFFFFu : 0;
    default: {
        uint32_t r = ror32(v, n);
        *cout = BIT(r, 31);
        return r;
    }
    }
}

/* DecodeImmShift */
static void decode_imm_shift(unsigned type, unsigned imm5, unsigned *t, unsigned *n)
{
    *t = type;
    *n = imm5;
    if (type == 1 || type == 2) {
        if (!imm5)
            *n = 32;
    } else if (type == 3 && !imm5) {
        *t = 4;
        *n = 1;
    }
}

static uint32_t thumb_expand_imm_c(uint32_t imm12, bool cin, bool *cout)
{
    *cout = cin;
    uint32_t b = imm12 & 0xFF;
    if (BITS(imm12, 11, 10) == 0) {
        switch (BITS(imm12, 9, 8)) {
        case 0: return b;
        case 1: return b | (b << 16);
        case 2: return (b << 8) | (b << 24);
        default: return b | (b << 8) | (b << 16) | (b << 24);
        }
    }
    uint32_t r = ror32(0x80u | (imm12 & 0x7F), BITS(imm12, 11, 7));
    *cout = BIT(r, 31);
    return r;
}

static void it_advance(core_t *c)
{
    if ((c->itstate & 7) == 0)
        c->itstate = 0;
    else
        c->itstate = (uint8_t)((c->itstate & 0xE0) | ((c->itstate << 1) & 0x1F));
}

static unsigned undef(core_t *c)
{
    cpu_fault(c, EXC_USAGEFAULT, CFSR_UNDEFINSTR);
    return 0;
}

/* register write with the PC rules of data-processing instructions */
static void wr_alu(core_t *c, unsigned d, uint32_t v)
{
    if (d == 15)
        cpu_branch(c, v);
    else
        c->r[d] = v;
}

/* LoadWritePC for loads into PC */
static void wr_load(core_t *c, unsigned t, uint32_t v)
{
    if (t == 15)
        cpu_bx_write_pc(c, v);
    else
        c->r[t] = v;
}

/* ---- shared data-processing core ------------------------------------------------------ */
/* op: 0 AND 1 BIC 2 ORR 3 ORN 4 EOR 8 ADD 10 ADC 11 SBC 13 SUB 14 RSB (Thumb-2 numbering) */
static bool dp_op(core_t *c, unsigned op, uint32_t n, uint32_t m, bool sc, uint32_t *res, bool *cy, bool *ov,
                  bool *arith)
{
    *arith = false;
    *cy = sc;
    *ov = vflag(c);
    switch (op) {
    case 0: *res = n & m; break;
    case 1: *res = n & ~m; break;
    case 2: *res = n | m; break;
    case 3: *res = n | ~m; break;
    case 4: *res = n ^ m; break;
    case 8: *res = add_c(n, m, 0, cy, ov); *arith = true; break;
    case 10: *res = add_c(n, m, carry(c), cy, ov); *arith = true; break;
    case 11: *res = add_c(n, ~m, carry(c), cy, ov); *arith = true; break;
    case 13: *res = add_c(n, ~m, 1, cy, ov); *arith = true; break;
    case 14: *res = add_c(~n, m, 1, cy, ov); *arith = true; break;
    default: return false;
    }
    return true;
}

/* ---- out-of-line pieces: rare, or need register-list buffers ------------------------------------ */
/* ---- load / store timing (fitted to MUNIX T10 R1 / R2) -----------------------------------------------------------
 * The data bus is handed over when an access does not directly follow another: 1 cycle. "Directly" = the instruction
 * starts at the cycle the last access ended (c->ls_end); any instruction between moves the clock on.
 * - A single load: 2 cycles + the hand-over + the region's wait states; directly after a load 1 + the wait states
 *   (its address phase overlaps the data phase before it), unless its address uses the register just loaded: then as
 *   after a hand-over. T10 at W = 0 / 1: B1 (loads in a row) 1.24 / 2.26, H2 (each address the last load's result)
 *   2.99 / 3.98.
 *   One that isn't pipelined takes 1 less when a NOP follows: the processor drops the NOP. T22, a word outside the code's
 *   bank: LDR + NOP 2.99 / 4.01, LDR + 3 NOPs 5.00 / 6.01; STR + NOP and STR + 3 NOPs have no such gain.
 *   A load that updates its base isn't pipelined, nor is the load after it: 2 instead of the 1 (Cortex-M3 TRM; the
 *   load after it [inferred]).
 * - A store with an immediate offset: 1 cycle; the write buffer hides its wait states and its hand-over, but the
 *   access directly after it pays for the hand-over: a store 1 cycle (B2 1.11 / 1.26), a load 2, for the store has to
 *   leave the bus first (H10 5.87 / 6.86 per load + ADDS + store; H4, store + load pairs in a row, 3.25 / 4.22: only
 *   the first pays).
 * - A store with a register offset: always 3 (H3, in a row, 2.99 / 3.02).
 * - A multiple load: 2 + n + the hand-over, a multiple store 1 + n, hidden as for a single one; a multiple load
 *   directly after it 1 more (H9, PUSH + POP of 8 registers, 19.99 / 20.99). LDRD / STRD the same [inferred]. Only
 *   single accesses overlap (Cortex-M3 TRM), so a single load after a multiple one takes 3 [inferred].
 * - A load into the PC: 6 cycles, 7 from the code's bank; POP / LDM with the PC: 5 + n + the hand-over; TBB / TBH: 8 from
 *   the code's bank (measured 2027-01).
 * The JITs emit the same rules inline. */
static bool in_code_bank(const core_t *c, uint32_t addr) { return addr - c->fetch_base < c->fetch_size; }

/* after a single load of register t at addr through base n / offset m (0xFF: none): its cycles, the stamps set
 * (ls_end by fetch_finish) */
static unsigned ld_cost(core_t *c, unsigned t, uint32_t addr, unsigned n, unsigned m, bool wb)
{
    unsigned k = 3 - ld_nop(c->fetch_ptr, c->r[15] - c->fetch_base, c->fetch_size);
    if (c->cycles == c->ls_end) {
        if (c->ls_kind < LS_LOAD) k = 2 + c->ls_kind;      /* 2 / 3 / 4: LS_STORE / _MULTI / _STORE_PEND */
        else if (c->ls_rt == n || c->ls_rt == m) k = 3;
        else k = wb || c->ls_kind == LS_LOAD_WB ? 2 : 1;
    }
    if (c->far_at == c->cycles && (c->cycles != c->ls_end || c->ls_kind != LS_LOAD)) k += c->far_alone;
    c->ls_kind = wb ? LS_LOAD_WB : LS_LOAD;
    c->ls_rt = (uint8_t)t;
    c->fev = in_code_bank(c, addr) ? FE_LOAD : FE_LDATA;
    return k;
}

static unsigned st_cost(core_t *c, uint32_t addr, bool regoff)
{
    bool direct = c->cycles == c->ls_end;
    unsigned k = regoff ? 3 : 1 + (direct && c->ls_kind == LS_STORE_PEND);
    c->ls_kind = direct || regoff ? LS_STORE : LS_STORE_PEND;
    c->fev = in_code_bank(c, addr) ? FE_STORE : FE_DATA;
    return k;
}

/* a multiple load / store of k cycles from address a0 */
static unsigned multi_cost(core_t *c, bool load, uint32_t a0, unsigned k)
{
    if (load) k += c->cycles == c->ls_end ? c->ls_kind == LS_STORE_PEND : 1;
    c->ls_kind = load ? LS_MULTI : LS_STORE_PEND;
    c->fev = !in_code_bank(c, a0) ? FE_DATA : load ? FE_LOADM : FE_STOREM;
    return k;
}

/* a multiple load reads its words in one burst: the region's wait states once, not per word (T10 H9: PUSH + POP of 8
 * registers 19.99 / 20.99 cycles at W = 0 / 1), when all of them lie in one of the core's RAM data regions (the
 * accesses that cross to the other core's clock domain go through bus_access and keep their cost per word) */
static void multi_wait_once(core_t *c, uint32_t a0, unsigned cnt)
{
    uint32_t bytes = 4u * cnt, o = a0 - c->data_base, o2 = a0 - c->data2_base;
    unsigned w;
    if (c->data_size && bytes <= c->data_size && o <= c->data_size - bytes) w = c->data_wait;
    else if (c->data2_size && bytes <= c->data2_size && o2 <= c->data2_size - bytes) w = c->data2_wait;
    else if (c->nwatch | c->dwt_rd | c->dwt_wr | c->emu->nwp) {   /* --watch and watchpoints keep regions off the inline paths: same cost */
        const region_t *r = bus_lookup(c->map, a0);
        if (!r || (r->kind != REG_RAM && r->kind != REG_ROM) || r->ram->gated_banks || (r->xload | r->xstore) ||
            a0 - r->base > r->size - bytes) return;
        w = r->ram->wait;
    } else return;
    c->stall -= (cnt - 1) * w;
}

/* multiple, dual and exclusive accesses fault on an address that is not aligned, whatever CCR.UNALIGN_TRP says (ARMv7-M
 * ARM A3.2.1). PUSH and POP cannot: bits 1:0 of SP are always 0. */
static inline bool misaligned(core_t *c, uint32_t a, uint32_t size)
{
    if (!(a & (size - 1))) return false;
    cpu_fault(c, EXC_USAGEFAULT, CFSR_UNALIGNED);
    return true;
}

static __attribute__((noinline)) unsigned pop16(core_t *c, uint32_t hw)
{
    uint32_t list = (hw & 0xFF) | (BIT(hw, 8) << 15);
    unsigned cnt = popcount16(list);
    if (!cnt) return undef(c);
    uint32_t a = c->r[13], v[16];
    for (unsigned i = 0; i < 16; i++)
        if (list & (1u << i)) {
            if (!mem_read(c, a, 4, &v[i])) return 0;
            a += 4;
        }
    multi_wait_once(c, c->r[13], cnt);
    c->r[13] = a;
    for (unsigned i = 0; i < 15; i++)
        if (list & (1u << i))
            c->r[i] = v[i];
    if (list & 0x8000) {
        unsigned k = multi_cost(c, true, a - 4, 5 + cnt);
        cpu_bx_write_pc(c, v[15]);
        return k;
    }
    return multi_cost(c, true, a - 4, 2 + cnt);
}

static __attribute__((noinline)) unsigned ldm16(core_t *c, uint32_t hw)
{
    unsigned n = BITS(hw, 10, 8), cnt = popcount16(hw & 0xFF);
    if (!cnt) return undef(c);
    uint32_t a = c->r[n], v[8];
    if (misaligned(c, a, 4)) return 0;
    for (unsigned i = 0; i < 8; i++)
        if (hw & (1u << i)) {
            if (!mem_read(c, a, 4, &v[i])) return 0;
            a += 4;
        }
    multi_wait_once(c, c->r[n], cnt);
    for (unsigned i = 0; i < 8; i++)
        if (hw & (1u << i))
            c->r[i] = v[i];
    if (!(hw & (1u << n)))
        c->r[n] = a;
    return multi_cost(c, true, a - 4, 2 + cnt);
}

/* ---- 16-bit instructions -------------------------------------------------------------------- */
/* one handler per hw[15:11] group (dispatched through op16[]) */
static unsigned op16_00(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    {           /* LSL/LSR/ASR imm (MOV reg when LSL #0) */
    unsigned type = hw >> 11, t, n;
    decode_imm_shift(type, BITS(hw, 10, 6), &t, &n);
    r = shift_c(c->r[rn], t, n, carry(c), &cy);
    c->r[rd] = r;
    if (sf) set_nzc(c, r, cy);
    return 1;
    }
}

static unsigned op16_03(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    {                                 /* ADD/SUB reg / imm3 */
    uint32_t op2 = BIT(hw, 10) ? rm : c->r[rm];
    if (BIT(hw, 9))
        r = add_c(c->r[rn], ~op2, 1, &cy, &ov);
    else
        r = add_c(c->r[rn], op2, 0, &cy, &ov);
    c->r[rd] = r;
    if (sf) set_nzcv(c, r, cy, ov);
    /* countdown loop "subs rX, rX, #1; bne/bhi <this subs>" (firmware delay loops): skip whole passes
     * within the cycle budget, leaving at least one real pass so the exit is executed normally. Exact:
     * registers, flags, cycles and the instruction count come out as if every pass had run. */
    if (sf && (hw & 0xFE00) == 0x1E00 && rm == 1 && rd == rn && r > 1 && !c->arb) {
        uint32_t o = c->r[15] - c->fetch_base, nx = 0;
        if (c->fetch_size && o < c->fetch_size - 1) { uint16_t h; memcpy(&h, c->fetch_ptr + o, 2); nx = h; }
        unsigned cond = (nx >> 8) & 15;
        if ((nx & 0xF0FF) == 0xD0FD && (cond == 1 || cond == 8) &&
            !(c->emu->nbp && (dbg_code_at(c->emu, c->insn_pc) || dbg_code_at(c->emu, c->r[15])))) {
            unsigned pass = fetch_tab_of(c)->loop[c->fs];   /* 0: the fetch unit is not in step with the loop yet */
            uint64_t now = c->cycles + 1 + c->stall;
            uint64_t budget = pass && c->run_target > now ? (c->run_target - now) / pass : 0;
            uint64_t k = r - 1 < budget ? r - 1 : budget;
            if (k) {
                r -= (uint32_t)k;
                c->r[rd] = r;
                set_nzcv(c, r, 1, 0);            /* as after "subs" from r + 1: no borrow, no overflow */
                c->cycles += k * pass;           /* not part of this instruction: the fetch unit is where it was */
                c->insn_count += 2 * k;
                c->loops_skipped += k;
            }
        }
    }
    return 1;
    }
}

static unsigned op16_04(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    rd = BITS(hw, 10, 8); r = hw & 0xFF; c->r[rd] = r; if (sf) set_nz(c, r); return 1;   /* MOV imm8 */
}

static unsigned op16_05(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    rd = BITS(hw, 10, 8); r = add_c(c->r[rd], ~(hw & 0xFFu), 1, &cy, &ov); set_nzcv(c, r, cy, ov); return 1;
}

static unsigned op16_06(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    rd = BITS(hw, 10, 8); r = add_c(c->r[rd], hw & 0xFF, 0, &cy, &ov); c->r[rd] = r; if (sf) set_nzcv(c, r, cy, ov); return 1;
}

static unsigned op16_07(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    rd = BITS(hw, 10, 8); r = add_c(c->r[rd], ~(hw & 0xFFu), 1, &cy, &ov); c->r[rd] = r; if (sf) set_nzcv(c, r, cy, ov); return 1;
}

static unsigned op16_08(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    if (!BIT(hw, 10)) {                      /* data processing, register */
        unsigned op = BITS(hw, 9, 6);
        uint32_t a = c->r[rd], b = c->r[rn];
        switch (op) {
        case 0x0: r = a & b; c->r[rd] = r; if (sf) set_nz(c, r); break;
        case 0x1: r = a ^ b; c->r[rd] = r; if (sf) set_nz(c, r); break;
        case 0x2: r = shift_c(a, 0, b & 0xFF, carry(c), &cy); c->r[rd] = r; if (sf) set_nzc(c, r, cy); break;
        case 0x3: r = shift_c(a, 1, b & 0xFF, carry(c), &cy); c->r[rd] = r; if (sf) set_nzc(c, r, cy); break;
        case 0x4: r = shift_c(a, 2, b & 0xFF, carry(c), &cy); c->r[rd] = r; if (sf) set_nzc(c, r, cy); break;
        case 0x5: r = add_c(a, b, carry(c), &cy, &ov); c->r[rd] = r; if (sf) set_nzcv(c, r, cy, ov); break;
        case 0x6: r = add_c(a, ~b, carry(c), &cy, &ov); c->r[rd] = r; if (sf) set_nzcv(c, r, cy, ov); break;
        case 0x7: r = shift_c(a, 3, b & 0xFF, carry(c), &cy); c->r[rd] = r; if (sf) set_nzc(c, r, cy); break;
        case 0x8: set_nz(c, a & b); break;                                    /* TST */
        case 0x9: r = add_c(~b, 0, 1, &cy, &ov); c->r[rd] = r; if (sf) set_nzcv(c, r, cy, ov); break; /* RSB #0 */
        case 0xA: r = add_c(a, ~b, 1, &cy, &ov); set_nzcv(c, r, cy, ov); break;  /* CMP */
        case 0xB: r = add_c(a, b, 0, &cy, &ov); set_nzcv(c, r, cy, ov); break;   /* CMN */
        case 0xC: r = a | b; c->r[rd] = r; if (sf) set_nz(c, r); break;
        case 0xD: r = a * b; c->r[rd] = r; if (sf) set_nz(c, r); break;
        case 0xE: r = a & ~b; c->r[rd] = r; if (sf) set_nz(c, r); break;
        default: r = ~b; c->r[rd] = r; if (sf) set_nz(c, r); break;
        }
        return 1;
    }
    {                                        /* special data / branch exchange */
        unsigned op = BITS(hw, 9, 8);
        unsigned d = rd | (BIT(hw, 7) << 3), m = BITS(hw, 6, 3);
        switch (op) {
        case 0: r = RD(c, d) + RD(c, m); if (d == 15) cpu_branch(c, r); else c->r[d] = r; return d == 15 ? 2 : 1;
        case 1: r = add_c(RD(c, d), ~RD(c, m), 1, &cy, &ov); set_nzcv(c, r, cy, ov); return 1;
        case 2: r = RD(c, m); if (d == 15) cpu_branch(c, r); else c->r[d] = r; return d == 15 ? 2 : 1;
        default:
            if (BIT(hw, 7)) {                /* BLX reg */
                uint32_t t = RD(c, m);
                c->r[14] = (c->insn_pc + 2) | 1u;
                cpu_bx_write_pc(c, t);
            } else {
                cpu_bx_write_pc(c, RD(c, m));
                /* right behind the load of its register: a cycle more at 48 MHz, none at 200 (measured 2027-01, POP {.., LR} + BX LR) */
                if (!c->fetch_wait && c->cycles == c->ls_end && (c->ls_kind == LS_MULTI ? m == 14 : c->ls_kind >= LS_LOAD && c->ls_rt == m)) return 3;
            }
            return 2;
        }
    }
}

static unsigned op16_09(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    {                                 /* LDR literal */
    uint32_t v;
    uint32_t a = align4(c->insn_pc + 4) + (hw & 0xFF) * 4u;
    if (!mem_read(c, a, 4, &v)) return 0;
    c->r[BITS(hw, 10, 8)] = v;
    return ld_cost(c, BITS(hw, 10, 8), a, 0xFF, 0xFF, false);
    }
}

static unsigned op16_0A(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    {                      /* load / store register offset */
    uint32_t a = c->r[rn] + c->r[rm], v;
    switch (BITS(hw, 11, 9)) {
    case 0: return mem_write(c, a, 4, c->r[rd]) ? st_cost(c, a, true) : 0;
    case 1: return mem_write(c, a, 2, c->r[rd]) ? st_cost(c, a, true) : 0;
    case 2: return mem_write(c, a, 1, c->r[rd]) ? st_cost(c, a, true) : 0;
    case 3: if (!mem_read(c, a, 1, &v)) return 0; c->r[rd] = sext(v, 8); break;
    case 4: if (!mem_read(c, a, 4, &v)) return 0; c->r[rd] = v; break;
    case 5: if (!mem_read(c, a, 2, &v)) return 0; c->r[rd] = v; break;
    case 6: if (!mem_read(c, a, 1, &v)) return 0; c->r[rd] = v; break;
    default: if (!mem_read(c, a, 2, &v)) return 0; c->r[rd] = sext(v, 16); break;
    }
    return ld_cost(c, rd, a, rn, rm, false);
    }
}

static unsigned op16_0C(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    uint32_t a = c->r[rn] + BITS(hw, 10, 6) * 4u;
    return mem_write(c, a, 4, c->r[rd]) ? st_cost(c, a, false) : 0;
}

static unsigned op16_0D(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    { uint32_t v, a = c->r[rn] + BITS(hw, 10, 6) * 4u; if (!mem_read(c, a, 4, &v)) return 0; c->r[rd] = v;
      return ld_cost(c, rd, a, rn, 0xFF, false); }
}

static unsigned op16_0E(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    uint32_t a = c->r[rn] + BITS(hw, 10, 6);
    return mem_write(c, a, 1, c->r[rd]) ? st_cost(c, a, false) : 0;
}

static unsigned op16_0F(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    { uint32_t v, a = c->r[rn] + BITS(hw, 10, 6); if (!mem_read(c, a, 1, &v)) return 0; c->r[rd] = v;
      return ld_cost(c, rd, a, rn, 0xFF, false); }
}

static unsigned op16_10(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    uint32_t a = c->r[rn] + BITS(hw, 10, 6) * 2u;
    return mem_write(c, a, 2, c->r[rd]) ? st_cost(c, a, false) : 0;
}

static unsigned op16_11(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    { uint32_t v, a = c->r[rn] + BITS(hw, 10, 6) * 2u; if (!mem_read(c, a, 2, &v)) return 0; c->r[rd] = v;
      return ld_cost(c, rd, a, rn, 0xFF, false); }
}

static unsigned op16_12(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    uint32_t a = c->r[13] + (hw & 0xFF) * 4u;
    return mem_write(c, a, 4, c->r[BITS(hw, 10, 8)]) ? st_cost(c, a, false) : 0;
}

static unsigned op16_13(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    { uint32_t v, a = c->r[13] + (hw & 0xFF) * 4u; if (!mem_read(c, a, 4, &v)) return 0; c->r[BITS(hw, 10, 8)] = v;
      return ld_cost(c, BITS(hw, 10, 8), a, 13, 0xFF, false); }
}

static unsigned op16_14(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    c->r[BITS(hw, 10, 8)] = align4(c->insn_pc + 4) + (hw & 0xFF) * 4u; return 1;    /* ADR */
}

static unsigned op16_15(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    c->r[BITS(hw, 10, 8)] = c->r[13] + (hw & 0xFF) * 4u; return 1;                 /* ADD Rd, SP, #imm */
}

static unsigned op16_16(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    {                      /* miscellaneous */
    unsigned op = BITS(hw, 11, 5);
    if ((op & 0x7C) == 0x00) { c->r[13] += (hw & 0x7F) * 4u; return 1; }
    if ((op & 0x7C) == 0x04) { c->r[13] -= (hw & 0x7F) * 4u; return 1; }
    if ((op & 0x28) == 0x08) {               /* CBZ / CBNZ: hw bit 10 = 0, bit 8 = 1 */
        if (in_it(c)) return undef(c);
        uint32_t off = (BIT(hw, 9) << 6) | (BITS(hw, 7, 3) << 1);
        bool nz = BIT(hw, 11);
        if ((c->r[rd] != 0) == nz) { cpu_branch(c, c->insn_pc + 4 + off); return 2; }
        return 1;
    }
    if ((op & 0x7E) == 0x10) { c->r[rd] = sext(c->r[rn] & 0xFFFF, 16); return 1; }       /* SXTH */
    if ((op & 0x7E) == 0x12) { c->r[rd] = sext(c->r[rn] & 0xFF, 8); return 1; }          /* SXTB */
    if ((op & 0x7E) == 0x14) { c->r[rd] = c->r[rn] & 0xFFFF; return 1; }                 /* UXTH */
    if ((op & 0x7E) == 0x16) { c->r[rd] = c->r[rn] & 0xFF; return 1; }                   /* UXTB */
    if ((op & 0x70) == 0x20) {               /* PUSH */
        uint32_t list = (hw & 0xFF) | (BIT(hw, 8) << 14);
        unsigned cnt = popcount16(list);
        if (!cnt) return undef(c);
        uint32_t a = c->r[13] - 4u * cnt;
        for (unsigned i = 0; i < 15; i++)
            if (list & (1u << i)) {
                if (!mem_write(c, a, 4, c->r[i])) return 0;
                a += 4;
            }
        c->r[13] -= 4u * cnt;
        return multi_cost(c, false, a - 4, 1 + cnt);
    }
    if (op == 0x33) {                        /* CPS: a CPSID + CPSIE pair takes 3 cycles (T10 H6C 3.00 / 3.13); the
                                                second cycle is put on CPSIE [assumption: only the pair is measured] */
        cpu_cps(c, BIT(hw, 4), BIT(hw, 1), BIT(hw, 0));
        return BIT(hw, 4) ? 1 : 2;
    }
    if ((op & 0x7E) == 0x50) { c->r[rd] = __builtin_bswap32(c->r[rn]); return 1; }       /* REV */
    if ((op & 0x7E) == 0x52) {                                                           /* REV16 */
        uint32_t v = c->r[rn];
        c->r[rd] = ((v & 0xFF00FF00u) >> 8) | ((v & 0x00FF00FFu) << 8);
        return 1;
    }
    if ((op & 0x7E) == 0x56) {                                                           /* REVSH */
        uint32_t v = c->r[rn];
        c->r[rd] = sext(((v & 0xFF) << 8) | ((v >> 8) & 0xFF), 16);
        return 1;
    }
    if ((op & 0x70) == 0x60)                 /* POP */
        return pop16(c, hw);
    if ((op & 0x78) == 0x70) {               /* BKPT */
        cpu_bkpt(c, hw & 0xFF);
        return 0;
    }
    if ((op & 0x78) == 0x78) {               /* IT and hints */
        unsigned firstcond = BITS(hw, 7, 4), mask = hw & 0xF;
        if (mask) {
            if (in_it(c) || firstcond == 15 || (firstcond == 14 && popcount16(mask) != 1))
                return undef(c);
            c->itstate = (uint8_t)(hw & 0xFF);
            c->it_written = true;
            return 1;
        }
        switch (firstcond) {
        case 0: case 1: return 1;            /* NOP, YIELD */
        case 2: cpu_wfe(c); return 1;
        case 3: cpu_wfi(c); return 1;
        case 4: cpu_sev_all(c); return 1;
        default: return 1;
        }
    }
    return undef(c);
    }
}

static unsigned op16_18(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    {                                 /* STMIA Rn! */
    unsigned n = BITS(hw, 10, 8), cnt = popcount16(hw & 0xFF);
    if (!cnt) return undef(c);
    uint32_t a = c->r[n];
    if (misaligned(c, a, 4)) return 0;
    for (unsigned i = 0; i < 8; i++)
        if (hw & (1u << i)) {
            if (!mem_write(c, a, 4, c->r[i])) return 0;
            a += 4;
        }
    c->r[n] = a;
    return multi_cost(c, false, a - 4, 1 + cnt);
    }
}

static unsigned op16_19(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    /* LDMIA Rn(!) */
    return ldm16(c, hw);
}

static unsigned op16_1A(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    {                      /* B<c>, UDF, SVC */
    unsigned cond = BITS(hw, 11, 8);
    if (cond == 14) return undef(c);
    if (cond == 15) { cpu_svc(c); return 0; }
    if (in_it(c)) return undef(c);
    if (cond_pass(c, cond)) { cpu_branch(c, c->insn_pc + 4 + sext((hw & 0xFF) << 1, 9)); return 2; }
    c->fev = FE_NOTTAKEN;
    return 1;
    }
}

static unsigned op16_1C(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    /* B */
    if (in_it(c) && !last_in_it(c)) return undef(c);
    cpu_branch(c, c->insn_pc + 4 + sext((hw & 0x7FF) << 1, 12));
    return 2;
}

static unsigned op16_undef(core_t *c, uint32_t hw, uint32_t h2)
{
    bool sf = !in_it(c);                         /* 16-bit data processing sets flags outside IT */
    unsigned rd = hw & 7, rn = (hw >> 3) & 7, rm = (hw >> 6) & 7;
    bool cy, ov;
    uint32_t r;

    (void)sf; (void)rd; (void)rn; (void)rm; (void)cy; (void)ov; (void)r;
    return undef(c);
}

static unsigned (*const op16[32])(core_t *, uint32_t, uint32_t) = {
    op16_00,
    op16_00,
    op16_00,
    op16_03,
    op16_04,
    op16_05,
    op16_06,
    op16_07,
    op16_08,
    op16_09,
    op16_0A,
    op16_0A,
    op16_0C,
    op16_0D,
    op16_0E,
    op16_0F,
    op16_10,
    op16_11,
    op16_12,
    op16_13,
    op16_14,
    op16_15,
    op16_16,
    op16_16,
    op16_18,
    op16_19,
    op16_1A,
    op16_1A,
    op16_1C,
    op16_undef,
    op16_undef,
    op16_undef,
};

/* ---- 32-bit instructions ------------------------------------------------------------------- */
static __attribute__((noinline)) unsigned ldst_multiple(core_t *c, uint32_t h1, uint32_t h2)
{
    unsigned op = BITS(h1, 8, 7), n = h1 & 0xF;
    bool w = BIT(h1, 5), l = BIT(h1, 4);
    uint32_t list = h2;
    unsigned cnt = popcount16(list);
    if (op == 0 || op == 3) return undef(c);     /* SRS / RFE: not in ARMv7-M */
    if (!cnt || n == 15 || (list & 0x2000) || (!l && (list & 0x8000))) return undef(c);
    uint32_t base = c->r[n], a = op == 1 ? base : base - 4u * cnt;
    if (misaligned(c, a, 4)) return 0;
    uint32_t wb = op == 1 ? base + 4u * cnt : base - 4u * cnt;
    if (l) {
        uint32_t v[16], a0 = a;
        for (unsigned i = 0; i < 16; i++)
            if (list & (1u << i)) {
                if (!mem_read(c, a, 4, &v[i])) return 0;
                a += 4;
            }
        multi_wait_once(c, a0, cnt);
        if (w && !(list & (1u << n)))
            c->r[n] = wb;
        for (unsigned i = 0; i < 15; i++)
            if (list & (1u << i))
                c->r[i] = v[i];
        if (list & 0x8000) {
            unsigned k = multi_cost(c, true, a - 4, 5 + cnt);
            cpu_bx_write_pc(c, v[15]);
            return k;
        }
        return multi_cost(c, true, a - 4, 2 + cnt);
    } else {
        for (unsigned i = 0; i < 15; i++)
            if (list & (1u << i)) {
                if (!mem_write(c, a, 4, c->r[i])) return 0;
                a += 4;
            }
        if (w)
            c->r[n] = wb;
    }
    return multi_cost(c, false, a - 4, 1 + cnt);
}

static __attribute__((noinline)) unsigned ldst_dual_excl(core_t *c, uint32_t h1, uint32_t h2)
{
    unsigned op1 = BITS(h1, 8, 7), op2 = BITS(h1, 5, 4), op3 = BITS(h2, 7, 4);
    unsigned n = h1 & 0xF, t = BITS(h2, 15, 12), t2 = BITS(h2, 11, 8), d = h2 & 0xF;
    uint32_t v;
    if (op1 == 0 && op2 == 0) {                  /* STREX */
        uint32_t a = c->r[n] + (h2 & 0xFF) * 4u;
        d = BITS(h2, 11, 8);
        if (misaligned(c, a, 4)) return 0;       /* before the monitor is looked at */
        if (c->excl_valid) {
            if (!mem_write(c, a, 4, c->r[t])) return 0;
            c->r[d] = 0;
        } else {
            c->r[d] = 1;
        }
        c->excl_valid = false;
        return 2;
    }
    if (op1 == 0 && op2 == 1) {                  /* LDREX */
        uint32_t a = c->r[n] + (h2 & 0xFF) * 4u;
        if (misaligned(c, a, 4)) return 0;
        if (!mem_read(c, a, 4, &v)) return 0;
        c->r[t] = v;
        c->excl_valid = true;
        c->excl_addr = a;
        return 2;
    }
    if ((op1 & 2) || (op2 & 2)) {                /* LDRD / STRD */
        bool p = BIT(h1, 8), u = BIT(h1, 7), w = BIT(h1, 5), l = BIT(h1, 4);
        uint32_t off = (h2 & 0xFF) * 4u;
        uint32_t base = n == 15 ? align4(c->insn_pc + 4) : c->r[n];
        uint32_t addr = u ? base + off : base - off;
        uint32_t a = p ? addr : base;
        if (misaligned(c, a, 4)) return 0;
        if (l) {
            uint32_t v2;
            if (!mem_read(c, a, 4, &v) || !mem_read(c, a + 4, 4, &v2)) return 0;
            c->r[t] = v;
            c->r[t2] = v2;
        } else {
            if (!mem_write(c, a, 4, c->r[t]) || !mem_write(c, a + 4, 4, c->r[t2])) return 0;
        }
        if (w && n != 15)
            c->r[n] = addr;
        return multi_cost(c, l, a, 3);
    }
    if (op1 == 1 && op2 == 0) {                  /* STREXB / STREXH */
        if (op3 != 4 && op3 != 5) return undef(c);
        if (misaligned(c, c->r[n], op3 == 4 ? 1 : 2)) return 0;
        if (c->excl_valid) {
            if (!mem_write(c, c->r[n], op3 == 4 ? 1 : 2, c->r[t])) return 0;
            c->r[d] = 0;
        } else {
            c->r[d] = 1;
        }
        c->excl_valid = false;
        return 2;
    }
    if (op1 == 1 && op2 == 1) {
        if (op3 == 0 || op3 == 1) {              /* TBB / TBH */
            uint32_t m = h2 & 0xF;
            if (in_it(c) && !last_in_it(c)) return undef(c);
            uint32_t base = RD(c, n);
            if (op3 == 0) {
                if (!mem_read(c, base + c->r[m], 1, &v)) return 0;
            } else {
                if (!mem_read(c, base + (c->r[m] << 1), 2, &v)) return 0;
            }
            uint32_t at = base + (c->r[m] << op3);
            cpu_branch(c, c->insn_pc + 4 + 2 * v);
            return 7 + in_code_bank(c, at);      /* measured 2027-01, a table in the code: TBH 8.00 / 10.00 with its words aligned; elsewhere
                                                  * [inferred from LDR PC] */
        }
        if (op3 == 4 || op3 == 5) {              /* LDREXB / LDREXH */
            if (misaligned(c, c->r[n], op3 == 4 ? 1 : 2)) return 0;
            if (!mem_read(c, c->r[n], op3 == 4 ? 1 : 2, &v)) return 0;
            c->r[t] = v;
            c->excl_valid = true;
            c->excl_addr = c->r[n];
            return 2;
        }
    }
    return undef(c);
}

static __attribute__((noinline)) unsigned dp_shifted(core_t *c, uint32_t h1, uint32_t h2)
{
    unsigned op = BITS(h1, 8, 5), n = h1 & 0xF, d = BITS(h2, 11, 8), m = h2 & 0xF;
    bool s = BIT(h1, 4);
    unsigned type, amt;
    decode_imm_shift(BITS(h2, 5, 4), (BITS(h2, 14, 12) << 2) | BITS(h2, 7, 6), &type, &amt);
    bool sc;
    uint32_t sh = shift_c(c->r[m], type, amt, carry(c), &sc);
    uint32_t res;
    bool cy, ov, arith;
    bool test = d == 15 && s && (op == 0 || op == 4 || op == 8 || op == 13);
    uint32_t nv = (n == 15 && (op == 2 || op == 3)) ? (op == 2 ? 0 : 0xFFFFFFFFu) : c->r[n];
    if (n == 15 && op == 2) { res = sh; arith = false; cy = sc; ov = vflag(c); }       /* MOV / shifts */
    else if (n == 15 && op == 3) { res = ~sh; arith = false; cy = sc; ov = vflag(c); } /* MVN */
    else if (!dp_op(c, op, nv, sh, sc, &res, &cy, &ov, &arith)) return undef(c);
    if (!test)
        wr_alu(c, d, res);
    if (s) {
        if (arith) set_nzcv(c, res, cy, ov);
        else set_nzc(c, res, cy);
    }
    return d == 15 && !test ? 2 : 1;
}

static __attribute__((noinline)) unsigned dp_modimm(core_t *c, uint32_t h1, uint32_t h2)
{
    unsigned op = BITS(h1, 8, 5), n = h1 & 0xF, d = BITS(h2, 11, 8);
    bool s = BIT(h1, 4);
    uint32_t imm12 = (BIT(h1, 10) << 11) | (BITS(h2, 14, 12) << 8) | (h2 & 0xFF);
    bool ic;
    uint32_t imm = thumb_expand_imm_c(imm12, carry(c), &ic);
    uint32_t res;
    bool cy, ov, arith;
    bool test = d == 15 && s && (op == 0 || op == 4 || op == 8 || op == 13);
    if (n == 15 && op == 2) { res = imm; arith = false; cy = ic; ov = 0; }        /* MOV */
    else if (n == 15 && op == 3) { res = ~imm; arith = false; cy = ic; ov = 0; }  /* MVN */
    else if (!dp_op(c, op, c->r[n], imm, ic, &res, &cy, &ov, &arith)) return undef(c);
    if (!test) {
        if (d == 15) return undef(c);
        c->r[d] = res;
    }
    if (s) {
        if (arith) set_nzcv(c, res, cy, ov);
        else set_nzc(c, res, cy);
    }
    return 1;
}

static uint32_t sat_signed(core_t *c, int64_t v, unsigned bits)
{
    int64_t hi = ((int64_t)1 << (bits - 1)) - 1, lo = -((int64_t)1 << (bits - 1));
    if (v > hi) { c->fq = 1; return (uint32_t)hi; }
    if (v < lo) { c->fq = 1; return (uint32_t)lo; }
    return (uint32_t)v;
}

static uint32_t sat_unsigned(core_t *c, int64_t v, unsigned bits)
{
    int64_t hi = ((int64_t)1 << bits) - 1;
    if (v > hi) { c->fq = 1; return (uint32_t)hi; }
    if (v < 0) { c->fq = 1; return 0; }
    return (uint32_t)v;
}

static __attribute__((noinline)) unsigned dp_plainimm(core_t *c, uint32_t h1, uint32_t h2)
{
    unsigned op = BITS(h1, 8, 4), n = h1 & 0xF, d = BITS(h2, 11, 8);
    uint32_t imm12 = (BIT(h1, 10) << 11) | (BITS(h2, 14, 12) << 8) | (h2 & 0xFF);
    uint32_t imm16 = (n << 12) | imm12;
    unsigned lsb = (BITS(h2, 14, 12) << 2) | BITS(h2, 7, 6), w5 = h2 & 0x1F;
    switch (op) {
    case 0x00: c->r[d] = (n == 15 ? align4(c->insn_pc + 4) : c->r[n]) + imm12; return 1;    /* ADDW / ADR */
    case 0x0A: c->r[d] = (n == 15 ? align4(c->insn_pc + 4) : c->r[n]) - imm12; return 1;    /* SUBW / ADR */
    case 0x04: c->r[d] = imm16; return 1;                                                    /* MOVW */
    case 0x0C: c->r[d] = (c->r[d] & 0xFFFF) | (imm16 << 16); return 1;                       /* MOVT */
    case 0x10: case 0x12: {                      /* SSAT (0x12 with sh) */
        if (op == 0x12 && lsb == 0) return undef(c);   /* SSAT16: DSP, not on M3 */
        bool cyx;
        uint32_t v = shift_c(c->r[n], BIT(h1, 5) ? 2 : 0, lsb, carry(c), &cyx);
        c->r[d] = sat_signed(c, (int32_t)v, w5 + 1);
        return 1;
    }
    case 0x18: case 0x1A: {                      /* USAT */
        if (op == 0x1A && lsb == 0) return undef(c);
        bool cyx;
        uint32_t v = shift_c(c->r[n], BIT(h1, 5) ? 2 : 0, lsb, carry(c), &cyx);
        c->r[d] = sat_unsigned(c, (int32_t)v, w5);
        return 1;
    }
    case 0x14: {                                 /* SBFX */
        unsigned width = w5 + 1;
        if (lsb + width > 32) return undef(c);
        c->r[d] = sext((c->r[n] >> lsb) & (width == 32 ? 0xFFFFFFFFu : ((1u << width) - 1)), width);
        return 1;
    }
    case 0x1C: {                                 /* UBFX */
        unsigned width = w5 + 1;
        if (lsb + width > 32) return undef(c);
        c->r[d] = (c->r[n] >> lsb) & (width == 32 ? 0xFFFFFFFFu : ((1u << width) - 1));
        return 1;
    }
    case 0x16: {                                 /* BFI / BFC */
        unsigned msb = w5;
        if (msb < lsb) return undef(c);
        uint32_t mask = (msb - lsb == 31 ? 0xFFFFFFFFu : ((1u << (msb - lsb + 1)) - 1)) << lsb;
        uint32_t src = n == 15 ? 0 : c->r[n] << lsb;
        c->r[d] = (c->r[d] & ~mask) | (src & mask);
        return 1;
    }
    default:
        return undef(c);
    }
}

static __attribute__((noinline)) unsigned branch_misc(core_t *c, uint32_t h1, uint32_t h2)
{
    unsigned op1 = BITS(h2, 14, 12), op = BITS(h1, 10, 4);
    if ((op1 & 5) == 0) {
        if ((op & 0x38) != 0x38) {               /* B<c> T3 */
            if (in_it(c)) return undef(c);
            uint32_t off = (BIT(h1, 10) << 20) | (BIT(h2, 11) << 19) | (BIT(h2, 13) << 18) |
                           (BITS(h1, 5, 0) << 12) | ((h2 & 0x7FF) << 1);
            if (cond_pass(c, BITS(h1, 9, 6))) { cpu_branch(c, c->insn_pc + 4 + sext(off, 21)); return 2; }
            if (!c->fetch_wait) c->fev = FE_NOTTAKEN;   /* measured 2027-01: as the 16-bit form at 48 MHz, no fetch for nothing at 200 */
            return 1;
        }
        if ((op & 0x7E) == 0x38) {               /* MSR */
            if (!cpu_privileged(c) && (h2 & 0xFF) >= 4) return 1;
            cpu_msr(c, h2 & 0xFF, BITS(h2, 11, 10), c->r[h1 & 0xF]);
            return 1;
        }
        if (op == 0x3A) {                        /* hints */
            switch (h2 & 0xFF) {
            case 2: cpu_wfe(c); return 1;
            case 3: cpu_wfi(c); return 1;
            case 4: cpu_sev_all(c); return 1;
            default: return 1;
            }
        }
        if (op == 0x3B) {                        /* misc control */
            switch (BITS(h2, 7, 4)) {
            case 2: c->excl_valid = false; return 1;     /* CLREX */
            case 4: case 5:                              /* DSB DMB: wait for the write buffer, and so for its bus error */
                if (c == &c->emu->core[0]) {         /* (cru_write) */
                    if (c->emu->apb_next == APB_NEXT) c->emu->apb_next = APB_I2C;
                    else if (c->emu->apb_next == APB_ONE_ALL) c->emu->apb_next = APB_ONE_ALL_DSB;
                }
                if ((c->late >> LATE_BUS & 1) && c->late_due[LATE_BUS] > c->cycles + 1)
                    c->stall += (uint32_t)(c->late_due[LATE_BUS] - c->cycles - 1);
                return 1;
            case 6: c->stall += c->fetch_wait; fetch_reset(c); return 3; /* ISB: the pipeline refilled (T10 H5I 2.99 / 3.98) */
            default: return undef(c);
            }
        }
        if ((op & 0x7E) == 0x3E) {               /* MRS */
            c->r[BITS(h2, 11, 8)] = cpu_mrs(c, h2 & 0xFF);
            return 1;
        }
        return undef(c);
    }
    if (op1 == 2 && op == 0x7F)                  /* UDF.W */
        return undef(c);
    if (op1 & 1) {                               /* B T4 / BL */
        uint32_t s = BIT(h1, 10), i1 = !(BIT(h2, 13) ^ s), i2 = !(BIT(h2, 11) ^ s);
        uint32_t off = sext((s << 24) | (i1 << 23) | (i2 << 22) | (BITS(h1, 9, 0) << 12) | ((h2 & 0x7FF) << 1), 25);
        if (in_it(c) && !last_in_it(c)) return undef(c);
        if (op1 & 4)                             /* BL */
            c->r[14] = (c->insn_pc + 4) | 1u;
        cpu_branch(c, c->insn_pc + 4 + off);
        return 2;
    }
    return undef(c);
}

static __attribute__((noinline)) unsigned ldst_single(core_t *c, uint32_t h1, uint32_t h2)
{
    unsigned size = BITS(h1, 6, 5), n = h1 & 0xF, t = BITS(h2, 15, 12);
    bool l = BIT(h1, 4), s = BIT(h1, 8);
    int bytes = 1 << size;
    uint32_t addr, wbaddr = 0;
    bool wb = false, regoff = false;
    if (size == 3 || (!l && s)) return undef(c);
    if (n == 15) {                               /* literal */
        if (!l) return undef(c);
        uint32_t base = align4(c->insn_pc + 4), imm = h2 & 0xFFF;
        addr = BIT(h1, 7) ? base + imm : base - imm;
    } else if (BIT(h1, 7)) {                     /* imm12 */
        addr = c->r[n] + (h2 & 0xFFF);
    } else if (BIT(h2, 11)) {                    /* imm8 with P U W */
        bool p = BIT(h2, 10), u = BIT(h2, 9), w = BIT(h2, 8);
        uint32_t imm = h2 & 0xFF, off = u ? c->r[n] + imm : c->r[n] - imm;
        addr = p ? off : c->r[n];
        if (w) { wb = true; wbaddr = off; }
        if (!p && !w) return undef(c);
    } else if (BITS(h2, 11, 6) == 0) {           /* register offset */
        addr = c->r[n] + (c->r[h2 & 0xF] << BITS(h2, 5, 4));
        regoff = true;
    } else {
        return undef(c);
    }
    if (l) {
        if (t == 15 && size < 2)                 /* PLD / PLI and friends */
            return 1;
        uint32_t v;
        if (!mem_read(c, addr, bytes, &v)) return 0;
        if (s) v = sext(v, 8u * (unsigned)bytes);
        if (wb) c->r[n] = wbaddr;
        wr_load(c, t, v);
        if (t == 15) return 6 + in_code_bank(c, addr);   /* measured 2027-01: 8.12 / 10.13 with an ADDS, 9.13 / 11.25 from the code's bank */
        return ld_cost(c, t, addr, n == 15 ? 0xFF : n, regoff ? h2 & 0xF : 0xFF, wb);
    }
    if (t == 15) return undef(c);
    if (!mem_write(c, addr, bytes, c->r[t])) return 0;
    if (wb) c->r[n] = wbaddr;
    return st_cost(c, addr, regoff);
}

static __attribute__((noinline)) unsigned dp_register(core_t *c, uint32_t h1, uint32_t h2)
{
    unsigned op1 = BITS(h1, 7, 4), op2 = BITS(h2, 7, 4);
    unsigned n = h1 & 0xF, d = BITS(h2, 11, 8), m = h2 & 0xF;
    bool cy;
    uint32_t r;
    if ((op1 & 8) == 0 && op2 == 0) {            /* LSL/LSR/ASR/ROR register */
        r = shift_c(c->r[n], BITS(h1, 6, 5), c->r[m] & 0xFF, carry(c), &cy);
        c->r[d] = r;
        if (BIT(h1, 4)) set_nzc(c, r, cy);
        return 1;
    }
    if ((op1 & 8) == 0 && (op2 & 8)) {           /* extends */
        if (n != 15) return undef(c);            /* SXTAH etc. are DSP */
        uint32_t v = ror32(c->r[m], 8 * BITS(h2, 5, 4));
        switch (op1) {
        case 0: c->r[d] = sext(v & 0xFFFF, 16); return 1;
        case 1: c->r[d] = v & 0xFFFF; return 1;
        case 4: c->r[d] = sext(v & 0xFF, 8); return 1;
        case 5: c->r[d] = v & 0xFF; return 1;
        default: return undef(c);
        }
    }
    if ((op1 & 0xC) == 8 && (op2 & 0xC) == 8) {  /* misc */
        uint32_t v = c->r[m];
        switch (((op1 & 3) << 2) | (op2 & 3)) {
        case 0x4: c->r[d] = __builtin_bswap32(v); return 1;
        case 0x5: c->r[d] = ((v & 0xFF00FF00u) >> 8) | ((v & 0x00FF00FFu) << 8); return 1;
        case 0x6: {
            uint32_t x = 0;
            for (int i = 0; i < 32; i++) x |= ((v >> i) & 1u) << (31 - i);
            c->r[d] = x;
            return 1;
        }
        case 0x7: c->r[d] = sext(((v & 0xFF) << 8) | ((v >> 8) & 0xFF), 16); return 1;
        case 0xC: c->r[d] = v ? (uint32_t)__builtin_clz(v) : 32; return 1;
        default: return undef(c);
        }
    }
    return undef(c);
}

static __attribute__((noinline)) unsigned multiply(core_t *c, uint32_t h1, uint32_t h2)
{
    unsigned op1 = BITS(h1, 6, 4), op2 = BITS(h2, 5, 4);
    unsigned n = h1 & 0xF, a = BITS(h2, 15, 12), d = BITS(h2, 11, 8), m = h2 & 0xF;
    if (op1 != 0 || BITS(h2, 7, 6)) return undef(c);
    if (op2 == 0) { c->r[d] = c->r[n] * c->r[m] + (a == 15 ? 0 : c->r[a]); return a == 15 ? 1 : 2; }
    if (op2 == 1) { c->r[d] = c->r[a] - c->r[n] * c->r[m]; return 2; }
    return undef(c);
}

/* SDIV / UDIV: 2-12 cycles by both operands (Cortex-M3 TRM): 5, and one more for every 4 bits the dividend is longer than
 * the divisor [measured: MUNIX T22, twelve pairs]; 2 for a divisor of 0 [the same] and for a dividend shorter than the
 * divisor [inferred: the TRM's minimum] */
static unsigned div_cycles(uint32_t n, uint32_t d)
{
    int longer = __builtin_clz(d) - (n ? __builtin_clz(n) : 32);
    return longer < 0 ? 2 : 5 + (unsigned)longer / 4;
}

/* SMULL / UMULL 3 cycles and one more for each operand that doesn't fit 16 bits, SMLAL / UMLAL 3 and two more for each
 * [measured for the signed ones: MUNIX T22, five pairs each; the unsigned ones inferred] */
static unsigned lmul_cycles(uint32_t n, uint32_t m, bool sgn, bool acc)
{
    unsigned wide = sgn ? (n != (uint32_t)(int16_t)n) + (m != (uint32_t)(int16_t)m) : (n >> 16 != 0) + (m >> 16 != 0);
    return 3 + (wide << acc);
}

/* a divide of k cycles is abandoned for an exception and starts again behind it (Cortex-M3 TRM); here for the late
 * events only, whose return address tells it (MUNIX T32). 0: it runs to its end */
static unsigned div_abandon(core_t *c, unsigned k)
{
    if (!c->late || (c->actlr & ACTLR_DISMCYCINT) || in_it(c)) return 0;
    uint64_t due = late_first(c);
    if (due <= c->cycles || due >= c->cycles + k) return 0;
    c->r[15] = c->insn_pc;
    return (unsigned)(due - c->cycles);
}

static __attribute__((noinline)) unsigned long_mul_div(core_t *c, uint32_t h1, uint32_t h2)
{
    unsigned op1 = BITS(h1, 6, 4), op2 = BITS(h2, 7, 4);
    unsigned n = h1 & 0xF, lo = BITS(h2, 15, 12), hi = BITS(h2, 11, 8), m = h2 & 0xF;
    uint64_t r;
    switch ((op1 << 4) | op2) {
    case 0x00: r = (uint64_t)((int64_t)(int32_t)c->r[n] * (int32_t)c->r[m]); break;
    case 0x20: r = (uint64_t)c->r[n] * c->r[m]; break;
    case 0x40: r = (uint64_t)((int64_t)(int32_t)c->r[n] * (int32_t)c->r[m]) + (((uint64_t)c->r[hi] << 32) | c->r[lo]); break;
    case 0x60: r = (uint64_t)c->r[n] * c->r[m] + (((uint64_t)c->r[hi] << 32) | c->r[lo]); break;
    case 0x1F: case 0x3F: {                      /* SDIV / UDIV (Rd in bits 11:8) */
        uint32_t dv = c->r[m];
        if (dv == 0) {
            if (c->ccr & (1u << 4)) { cpu_fault(c, EXC_USAGEFAULT, CFSR_DIVBYZERO); return 0; }
            c->r[hi] = 0;
            return 2;
        }
        uint32_t nv = c->r[n];
        unsigned k;
        if (op1 == 1) {                          /* the magnitudes; INT32_MIN / -1 = INT32_MIN */
            uint32_t an = nv >> 31 ? 0u - nv : nv, ad = dv >> 31 ? 0u - dv : dv, q = an / ad;
            if ((k = div_abandon(c, div_cycles(an, ad)))) return k;
            c->r[hi] = (nv ^ dv) >> 31 ? 0u - q : q;
            return div_cycles(an, ad);
        }
        if ((k = div_abandon(c, div_cycles(nv, dv)))) return k;
        c->r[hi] = nv / dv;
        return div_cycles(nv, dv);
    }
    default:
        return undef(c);
    }
    unsigned cyc = lmul_cycles(c->r[n], c->r[m], !(op1 & 2), op1 & 4);   /* before the results: they may overwrite them */
    c->r[lo] = (uint32_t)r;
    c->r[hi] = (uint32_t)(r >> 32);
    return cyc;
}

static unsigned exec32_nocp(core_t *c, uint32_t h1, uint32_t h2)
{
    cpu_fault(c, EXC_USAGEFAULT, CFSR_NOCP);   /* coprocessor */
    return 0;
}

static unsigned exec32_undef(core_t *c, uint32_t h1, uint32_t h2) { return undef(c); }

/* handler of a 32-bit instruction (the decision depends on the encoding only) */
static exec_fn resolve32(uint32_t h1, uint32_t h2)
{
    unsigned op1 = BITS(h1, 12, 11), op2 = BITS(h1, 10, 4);
    switch (op1) {
    case 1:
        if ((op2 & 0x64) == 0x00) return ldst_multiple;
        if ((op2 & 0x64) == 0x04) return ldst_dual_excl;
        if ((op2 & 0x60) == 0x20) return dp_shifted;
        return exec32_nocp;
    case 2:
        if (BIT(h2, 15)) return branch_misc;
        if (!BIT(h1, 9)) return dp_modimm;
        return dp_plainimm;
    default:
        if ((op2 & 0x71) == 0x00 || (op2 & 0x67) == 0x01 || (op2 & 0x67) == 0x03 || (op2 & 0x67) == 0x05)
            return ldst_single;
        if ((op2 & 0x70) == 0x20) return dp_register;
        if ((op2 & 0x78) == 0x30) return multiply;
        if ((op2 & 0x78) == 0x38) return long_mul_div;
        if (op2 & 0x40) return exec32_nocp;
        return exec32_undef;
    }
}

/* bits 1:0 of SP read as zero and ignore writes (ARMv7-M ARM B1.4.1). The instructions that may write other values there
 * run through sp_word(), which clears them; PUSH, POP, ADD / SUB SP, #imm7 * 4 and aligned immediates cannot, and keep
 * their own handlers. */
static bool sp_low_bits(uint32_t h1, uint32_t h2, bool wide)
{
    if (!wide) return (h1 & 0xFD87) == 0x4485;   /* ADD / MOV SP, Rm */
    exec_fn gen = resolve32(h1, h2);
    unsigned n = h1 & 0xF;
    if (gen == ldst_single)                      /* a load to SP; write-back by an offset that is not of words */
        return (BIT(h1, 4) && BITS(h2, 15, 12) == 13) ||
               (n == 13 && !BIT(h1, 7) && BIT(h2, 11) && BIT(h2, 8) && (h2 & 3));
    if ((gen != dp_shifted && gen != dp_modimm && gen != dp_plainimm && gen != dp_register) || BITS(h2, 11, 8) != 13)
        return false;
    if (n == 13 && gen == dp_modimm && (BITS(h1, 8, 5) == 8 || BITS(h1, 8, 5) == 13))
        return dc_expand_imm(h1, h2) & 3;
    if (n == 13 && gen == dp_plainimm && (BITS(h1, 8, 4) == 0 || BITS(h1, 8, 4) == 0xA))
        return h2 & 3;
    return true;
}

static unsigned sp_word(core_t *c, uint32_t h1, uint32_t h2)
{
    unsigned cyc = ((h1 >> 11) >= 0x1D ? resolve32(h1, h2) : op16[h1 >> 11])(c, h1, h2);
    c->r[13] &= ~3u;
    return cyc;
}

static exec_fn resolve(uint32_t h1, uint32_t h2, bool wide)
{
    if (sp_low_bits(h1, h2, wide)) return sp_word;
    return wide ? resolve32(h1, h2) : op16[h1 >> 11];
}

/* ---- specialised handlers for the decoded-instruction cache ---------------------------------------
 * Picked by resolve_fast() for common encodings. They run only outside IT blocks (instructions in an
 * IT block always go through the generic handlers), so they skip the IT checks; everything else
 * (results, flags, PC rules, cycles) is exactly the generic handler's. */
static unsigned f_movs_imm8(core_t *c, uint32_t hw, uint32_t h2)
{ uint32_t r = hw & 0xFF; c->r[BITS(hw, 10, 8)] = r; set_nz(c, r); return 1; }
static unsigned f_cmp_imm8(core_t *c, uint32_t hw, uint32_t h2)
{ bool cy, ov; uint32_t r = add_c(c->r[BITS(hw, 10, 8)], ~(hw & 0xFFu), 1, &cy, &ov); set_nzcv(c, r, cy, ov); return 1; }
static unsigned f_adds_imm8(core_t *c, uint32_t hw, uint32_t h2)
{ bool cy, ov; unsigned d = BITS(hw, 10, 8); uint32_t r = add_c(c->r[d], hw & 0xFF, 0, &cy, &ov); c->r[d] = r; set_nzcv(c, r, cy, ov); return 1; }
static unsigned f_subs_imm8(core_t *c, uint32_t hw, uint32_t h2)
{ bool cy, ov; unsigned d = BITS(hw, 10, 8); uint32_t r = add_c(c->r[d], ~(hw & 0xFFu), 1, &cy, &ov); c->r[d] = r; set_nzcv(c, r, cy, ov); return 1; }

#define BCC16(name, test) \
static unsigned name(core_t *c, uint32_t hw, uint32_t h2) \
{ if (test) { cpu_branch(c, c->insn_pc + 4 + sext((hw & 0xFF) << 1, 9)); return 2; } c->fev = FE_NOTTAKEN; return 1; }
BCC16(f_beq, c->fz) BCC16(f_bne, !c->fz) BCC16(f_bcs, c->fc) BCC16(f_bcc, !c->fc)
BCC16(f_bmi, c->fn) BCC16(f_bpl, !c->fn) BCC16(f_bvs, c->fv) BCC16(f_bvc, !c->fv)
BCC16(f_bhi, c->fc && !c->fz) BCC16(f_bls, !(c->fc && !c->fz)) BCC16(f_bge, c->fn == c->fv)
BCC16(f_blt, c->fn != c->fv) BCC16(f_bgt, !c->fz && c->fn == c->fv) BCC16(f_ble, !(!c->fz && c->fn == c->fv))
static exec_fn const bcc16[14] = { f_beq, f_bne, f_bcs, f_bcc, f_bmi, f_bpl, f_bvs, f_bvc, f_bhi, f_bls, f_bge,
                                   f_blt, f_bgt, f_ble };
static unsigned f_b16(core_t *c, uint32_t hw, uint32_t h2)
{ cpu_branch(c, c->insn_pc + 4 + sext((hw & 0x7FF) << 1, 12)); return 2; }

static unsigned f_add_sp(core_t *c, uint32_t hw, uint32_t h2) { c->r[13] += (hw & 0x7F) * 4u; return 1; }
static unsigned f_sub_sp(core_t *c, uint32_t hw, uint32_t h2) { c->r[13] -= (hw & 0x7F) * 4u; return 1; }
static unsigned f_cbz(core_t *c, uint32_t hw, uint32_t h2)
{
    uint32_t off = (BIT(hw, 9) << 6) | (BITS(hw, 7, 3) << 1);
    if ((c->r[hw & 7] != 0) == BIT(hw, 11)) { cpu_branch(c, c->insn_pc + 4 + off); return 2; }
    return 1;
}
static unsigned f_sxth(core_t *c, uint32_t hw, uint32_t h2) { c->r[hw & 7] = sext(c->r[(hw >> 3) & 7] & 0xFFFF, 16); return 1; }
static unsigned f_sxtb(core_t *c, uint32_t hw, uint32_t h2) { c->r[hw & 7] = sext(c->r[(hw >> 3) & 7] & 0xFF, 8); return 1; }
static unsigned f_uxth(core_t *c, uint32_t hw, uint32_t h2) { c->r[hw & 7] = c->r[(hw >> 3) & 7] & 0xFFFF; return 1; }
static unsigned f_uxtb(core_t *c, uint32_t hw, uint32_t h2) { c->r[hw & 7] = c->r[(hw >> 3) & 7] & 0xFF; return 1; }
static unsigned f_push(core_t *c, uint32_t hw, uint32_t h2)
{
    uint32_t list = (hw & 0xFF) | (BIT(hw, 8) << 14);
    unsigned cnt = popcount16(list);
    uint32_t a = c->r[13] - 4u * cnt;
    for (uint32_t l = list; l; l &= l - 1) {
        if (!mem_write(c, a, 4, c->r[__builtin_ctz(l)])) return 0;
        a += 4;
    }
    c->r[13] -= 4u * cnt;
    return multi_cost(c, false, a - 4, 1 + cnt);
}
static unsigned f_pop(core_t *c, uint32_t hw, uint32_t h2) { return pop16(c, hw); }
static unsigned f_nop(core_t *c, uint32_t hw, uint32_t h2) { return 1; }

/* 16-bit data processing, register (flags always set outside IT) */
static unsigned f_ands(core_t *c, uint32_t hw, uint32_t h2) { unsigned d = hw & 7; uint32_t r = c->r[d] & c->r[(hw >> 3) & 7]; c->r[d] = r; set_nz(c, r); return 1; }
static unsigned f_eors(core_t *c, uint32_t hw, uint32_t h2) { unsigned d = hw & 7; uint32_t r = c->r[d] ^ c->r[(hw >> 3) & 7]; c->r[d] = r; set_nz(c, r); return 1; }
static unsigned f_orrs(core_t *c, uint32_t hw, uint32_t h2) { unsigned d = hw & 7; uint32_t r = c->r[d] | c->r[(hw >> 3) & 7]; c->r[d] = r; set_nz(c, r); return 1; }
static unsigned f_bics(core_t *c, uint32_t hw, uint32_t h2) { unsigned d = hw & 7; uint32_t r = c->r[d] & ~c->r[(hw >> 3) & 7]; c->r[d] = r; set_nz(c, r); return 1; }
static unsigned f_tst(core_t *c, uint32_t hw, uint32_t h2) { set_nz(c, c->r[hw & 7] & c->r[(hw >> 3) & 7]); return 1; }
static unsigned f_cmp_reg(core_t *c, uint32_t hw, uint32_t h2)
{ bool cy, ov; uint32_t r = add_c(c->r[hw & 7], ~c->r[(hw >> 3) & 7], 1, &cy, &ov); set_nzcv(c, r, cy, ov); return 1; }
/* hi-register MOV / ADD / CMP without the PC (d, m != 15) */
static unsigned f_mov_hi(core_t *c, uint32_t hw, uint32_t h2) { c->r[(hw & 7) | (BIT(hw, 7) << 3)] = c->r[BITS(hw, 6, 3)]; return 1; }
static unsigned f_add_hi(core_t *c, uint32_t hw, uint32_t h2) { unsigned d = (hw & 7) | (BIT(hw, 7) << 3); c->r[d] += c->r[BITS(hw, 6, 3)]; return 1; }
static unsigned f_cmp_hi(core_t *c, uint32_t hw, uint32_t h2)
{ bool cy, ov; uint32_t r = add_c(c->r[(hw & 7) | (BIT(hw, 7) << 3)], ~c->r[BITS(hw, 6, 3)], 1, &cy, &ov); set_nzcv(c, r, cy, ov); return 1; }

/* 32-bit: load / store with a 12-bit immediate offset (Rn != PC, Rt != PC) */
#define LDST12(name, bytes, load, sx) \
static unsigned name(core_t *c, uint32_t h1, uint32_t h2) \
{ \
    uint32_t addr = c->r[h1 & 0xF] + (h2 & 0xFFF), v; \
    if (load) { if (!mem_read(c, addr, bytes, &v)) return 0; c->r[h2 >> 12] = sx ? sext(v, 8u * bytes) : v; \
                return ld_cost(c, h2 >> 12, addr, h1 & 0xF, 0xFF, false); } \
    return mem_write(c, addr, bytes, c->r[h2 >> 12]) ? st_cost(c, addr, false) : 0; \
}
LDST12(f_ldr12, 4, 1, 0) LDST12(f_ldrh12, 2, 1, 0) LDST12(f_ldrb12, 1, 1, 0) LDST12(f_ldrsh12, 2, 1, 1)
LDST12(f_ldrsb12, 1, 1, 1) LDST12(f_str12, 4, 0, 0) LDST12(f_strh12, 2, 0, 0) LDST12(f_strb12, 1, 0, 0)

/* 32-bit: data processing with a shifted register, S = 0, Rd and Rn not the PC, LSL */
#define DPSH(name, expr) \
static unsigned name(core_t *c, uint32_t h1, uint32_t h2) \
{ \
    uint32_t n = c->r[h1 & 0xF], m = c->r[h2 & 0xF] << ((BITS(h2, 14, 12) << 2) | BITS(h2, 7, 6)); \
    c->r[BITS(h2, 11, 8)] = (expr); \
    return 1; \
}
DPSH(f_and_lsl, n & m) DPSH(f_bic_lsl, n & ~m) DPSH(f_orr_lsl, n | m) DPSH(f_eor_lsl, n ^ m)
DPSH(f_add_lsl, n + m) DPSH(f_sub_lsl, n - m)
static unsigned f_mov_w(core_t *c, uint32_t h1, uint32_t h2) { c->r[BITS(h2, 11, 8)] = c->r[h2 & 0xF]; return 1; }

/* 32-bit: data processing with a modified immediate, S = 0, Rd and Rn not the PC */
#define DPIMM(name, expr) \
static unsigned name(core_t *c, uint32_t h1, uint32_t h2) \
{ \
    bool ic; \
    uint32_t m = thumb_expand_imm_c((BIT(h1, 10) << 11) | (BITS(h2, 14, 12) << 8) | (h2 & 0xFF), 0, &ic); \
    uint32_t n = c->r[h1 & 0xF]; (void)n; \
    c->r[BITS(h2, 11, 8)] = (expr); \
    return 1; \
}
DPIMM(f_and_imm, n & m) DPIMM(f_bic_imm, n & ~m) DPIMM(f_orr_imm, n | m) DPIMM(f_eor_imm, n ^ m)
DPIMM(f_add_imm, n + m) DPIMM(f_sub_imm, n - m) DPIMM(f_mov_imm, m) DPIMM(f_mvn_imm, ~m)
static unsigned f_cmp_imm(core_t *c, uint32_t h1, uint32_t h2)
{
    bool ic, cy, ov;
    uint32_t m = thumb_expand_imm_c((BIT(h1, 10) << 11) | (BITS(h2, 14, 12) << 8) | (h2 & 0xFF), 0, &ic);
    uint32_t r = add_c(c->r[h1 & 0xF], ~m, 1, &cy, &ov);
    set_nzcv(c, r, cy, ov);
    return 1;
}

/* 32-bit: BL and B.W (T4) */
static unsigned f_bl(core_t *c, uint32_t h1, uint32_t h2)
{
    uint32_t s = BIT(h1, 10), i1 = !(BIT(h2, 13) ^ s), i2 = !(BIT(h2, 11) ^ s);
    uint32_t off = sext((s << 24) | (i1 << 23) | (i2 << 22) | (BITS(h1, 9, 0) << 12) | ((h2 & 0x7FF) << 1), 25);
    if (BIT(h2, 14)) c->r[14] = (c->insn_pc + 4) | 1u;
    cpu_branch(c, c->insn_pc + 4 + off);
    return 2;
}

/* the specialised handler for an encoding, or the generic one; used only outside IT blocks */
static exec_fn resolve_fast(uint32_t h1, uint32_t h2, bool wide)
{
    if (sp_low_bits(h1, h2, wide)) return sp_word;
    if (!wide) {
        unsigned g = h1 >> 11;
        switch (g) {
        case 0x04: return f_movs_imm8;
        case 0x05: return f_cmp_imm8;
        case 0x06: return f_adds_imm8;
        case 0x07: return f_subs_imm8;
        case 0x08:
            if (!BIT(h1, 10)) {
                switch (BITS(h1, 9, 6)) {
                case 0x0: return f_ands;
                case 0x1: return f_eors;
                case 0x8: return f_tst;
                case 0xA: return f_cmp_reg;
                case 0xC: return f_orrs;
                case 0xE: return f_bics;
                default: break;
                }
            } else {
                unsigned d = (h1 & 7) | (BIT(h1, 7) << 3), m = BITS(h1, 6, 3);
                if (d != 15 && m != 15) {
                    switch (BITS(h1, 9, 8)) {
                    case 0: return f_add_hi;
                    case 1: return f_cmp_hi;
                    case 2: return f_mov_hi;
                    default: break;
                    }
                }
            }
            break;
        case 0x16: case 0x17: {                  /* misc 16-bit: 0xB000-0xBFFF */
            if (h1 == 0xBF00) return f_nop;
            unsigned op = BITS(h1, 11, 5);
            if ((op & 0x7C) == 0x00) return f_add_sp;
            if ((op & 0x7C) == 0x04) return f_sub_sp;
            if ((op & 0x28) == 0x08) return f_cbz;
            if ((op & 0x7E) == 0x10) return f_sxth;
            if ((op & 0x7E) == 0x12) return f_sxtb;
            if ((op & 0x7E) == 0x14) return f_uxth;
            if ((op & 0x7E) == 0x16) return f_uxtb;
            if ((op & 0x70) == 0x20 && ((h1 & 0xFF) | BIT(h1, 8))) return f_push;
            if ((op & 0x70) == 0x60 && ((h1 & 0xFF) | BIT(h1, 8))) return f_pop;
            break;
        }
        case 0x1A: case 0x1B: {                  /* B<c>: 0xD000-0xDFFF (14 UDF, 15 SVC stay generic) */
            unsigned cond = BITS(h1, 11, 8);
            if (cond < 14) return bcc16[cond];
            break;
        }
        case 0x1C: return f_b16;
        default: break;
        }
        return op16[g];
    }
    exec_fn gen = resolve32(h1, h2);
    if (gen == ldst_single) {
        unsigned size = BITS(h1, 6, 5), n = h1 & 0xF, t = BITS(h2, 15, 12);
        bool l = BIT(h1, 4), sx = BIT(h1, 8);
        if (BIT(h1, 7) && n != 15 && t != 15) {
            if (l && !sx) return size == 2 ? f_ldr12 : size == 1 ? f_ldrh12 : size == 0 ? f_ldrb12 : gen;
            if (l && sx) return size == 1 ? f_ldrsh12 : size == 0 ? f_ldrsb12 : gen;
            if (!l && !sx) return size == 2 ? f_str12 : size == 1 ? f_strh12 : size == 0 ? f_strb12 : gen;
        }
        return gen;
    }
    if (gen == dp_shifted) {
        unsigned op = BITS(h1, 8, 5), n = h1 & 0xF, d = BITS(h2, 11, 8), m = h2 & 0xF;
        unsigned type = BITS(h2, 5, 4), imm5 = (BITS(h2, 14, 12) << 2) | BITS(h2, 7, 6);
        if (BIT(h1, 4) || d == 15 || type != 0) return gen;
        (void)m;
        if (n == 15) return op == 2 && imm5 == 0 ? f_mov_w : gen;
        switch (op) {
        case 0: return f_and_lsl;
        case 1: return f_bic_lsl;
        case 2: return f_orr_lsl;
        case 4: return f_eor_lsl;
        case 8: return f_add_lsl;
        case 13: return f_sub_lsl;
        default: return gen;
        }
    }
    if (gen == dp_modimm) {
        unsigned op = BITS(h1, 8, 5), n = h1 & 0xF, d = BITS(h2, 11, 8);
        bool sbit = BIT(h1, 4);
        if (sbit && d == 15 && op == 13 && n != 15) return f_cmp_imm;
        if (sbit || d == 15) return gen;
        if (n == 15) return op == 2 ? f_mov_imm : op == 3 ? f_mvn_imm : gen;
        switch (op) {
        case 0: return f_and_imm;
        case 1: return f_bic_imm;
        case 2: return f_orr_imm;
        case 4: return f_eor_imm;
        case 8: return f_add_imm;
        case 13: return f_sub_imm;
        default: return gen;
        }
    }
    if (gen == branch_misc && (BITS(h2, 14, 12) & 1) && !(BITS(h2, 14, 12) == 2 && BITS(h1, 10, 4) == 0x7F))
        return f_bl;
    return gen;
}

/* A single load or store directly after the register instruction that computed its address waits a cycle [measured: MUNIX T38
 * N4, N6, N7 (loads) and N8 (a store) on core A, T22 B16 and B17 on core B]. The index register of a register offset and
 * the 32-bit multiplies count as well [inferred]; multiple and dual accesses don't, for they weren't measured. The cycle
 * is charged to the register instruction: what comes after it is known from the code, so all engines agree. */
static unsigned dp_dest(uint32_t h1, uint32_t h2, bool wide)   /* the register it computes, 15: none */
{
    if (wide) {
        if (((h1 & 0xF800) == 0xF000 && !(h2 & 0x8000)) || (h1 & 0xFE00) == 0xEA00 || (h1 & 0xFF00) == 0xFA00 ||
            (h1 & 0xFF80) == 0xFB00)
            return BITS(h2, 11, 8);
        return 15;
    }
    switch (h1 >> 11) {
    case 0x00: case 0x01: case 0x02: case 0x03: return h1 & 7;
    case 0x04: case 0x06: case 0x07: case 0x14: case 0x15: return BITS(h1, 10, 8);
    case 0x08:
        if (!BIT(h1, 10)) { unsigned op = BITS(h1, 9, 6); return op == 8 || op == 10 || op == 11 ? 15 : h1 & 7; }
        return BITS(h1, 9, 8) == 0 || BITS(h1, 9, 8) == 2 ? (h1 & 7) | (BIT(h1, 7) << 3) : 15;
    case 0x16:
        if ((h1 & 0xFF00) == 0xB000) return 13;
        return (h1 & 0xFF00) == 0xB200 ? h1 & 7 : 15;
    case 0x17: return (h1 & 0xFF00) == 0xBA00 ? h1 & 7 : 15;
    default: return 15;
    }
}

static unsigned agu_wait(const uint8_t *code, uint32_t o, uint32_t size, uint32_t h1, uint32_t h2, bool wide)
{
    unsigned d = dp_dest(h1, h2, wide), n = 15, m = 15;
    o += wide ? 4 : 2;
    if (d == 15 || size < 4 || o > size - 4) return 0;
    uint32_t a = code[o] | (uint32_t)code[o + 1] << 8, b = code[o + 2] | (uint32_t)code[o + 3] << 8;
    if ((a >> 12) == 5) { n = BITS(a, 5, 3); m = BITS(a, 8, 6); }
    else if ((a >> 12) >= 6 && (a >> 12) <= 8) n = BITS(a, 5, 3);
    else if ((a >> 12) == 9) n = 13;
    else if ((a & 0xFE00) == 0xF800) {
        n = a & 15;
        if (n != 15 && !BIT(a, 7) && !(b & 0x0FC0)) m = b & 15;
    }
    return d == n || d == m;
}

/* ---- decoded-instruction cache --------------------------------------------------------------------
 * One entry per halfword of each executable RAM, filled on first execution, dropped by any write that
 * overlaps it (ram_written). Entries do not depend on the address or the core: aliases and both cores
 * share them. */

/* Register-only handlers outside IT blocks: one cycle, no memory access, no PC read or write, no fault, no
 * change to the core state or the exception state, no access to the time. A run of them needs no checks
 * between its instructions and no up-to-date PC, time or instruction count (exec_chain). */
static bool is_simple(exec_fn fn, uint32_t h1)
{
    static const exec_fn tab[] = {
        f_movs_imm8, f_cmp_imm8, f_adds_imm8, f_subs_imm8, f_add_sp, f_sub_sp, f_sxth, f_sxtb, f_uxth, f_uxtb,
        f_nop, f_ands, f_eors, f_orrs, f_bics, f_tst, f_cmp_reg, f_mov_hi, f_add_hi, f_cmp_hi,
        f_and_lsl, f_bic_lsl, f_orr_lsl, f_eor_lsl, f_add_lsl, f_sub_lsl, f_mov_w,
        f_and_imm, f_bic_imm, f_orr_imm, f_eor_imm, f_add_imm, f_sub_imm, f_mov_imm, f_mvn_imm, f_cmp_imm,
        op16_00, op16_15,
    };
    for (unsigned i = 0; i < sizeof tab / sizeof tab[0]; i++)
        if (fn == tab[i]) return true;
    if (fn == op16_03)                           /* ADD/SUB reg / imm3, but not the countdown-loop SUBS */
        return !((h1 & 0xFE00) == 0x1E00 && BITS(h1, 8, 6) == 1 && (h1 & 7) == BITS(h1, 5, 3));
    if (fn == op16_08)
        return !BIT(h1, 10);                     /* data processing, register (not hi-register ops / BX) */
    return false;
}

/* DC_BRANCH: direct branches outside IT blocks. They read the instruction address and write the PC (and LR),
 * nothing else: no memory, no fault, no state change, no access to the time; 1 or 3 cycles. */
static unsigned dc_kind(exec_fn fn, uint32_t h1)
{
    if (is_simple(fn, h1)) return DC_SIMPLE;
    if (fn == f_b16 || fn == f_cbz || fn == f_bl) return DC_BRANCH;
    for (unsigned i = 0; i < 14; i++)
        if (fn == bcc16[i]) return DC_BRANCH;
    return DC_COMPLEX;
}

struct dc_entry *dc_for_region(ram_t *r, uint32_t ram_off)
{
    if (!r->dc) {
        r->dc = calloc(r->size / 2, sizeof *r->dc);
        r->codepg = calloc((r->size + 255) / 256, 1);
        if (!r->dc || !r->codepg) { free(r->dc); free(r->codepg); r->dc = 0; r->codepg = 0; return 0; }
    }
    return r->dc + ram_off / 2;
}

void ram_code_reset(ram_t *r)
{
    ram_code_invalidate(r, 0, r->size);          /* drops the compiled blocks */
    free(r->dc);
    free(r->codepg);
    r->dc = 0;
    r->codepg = 0;
}

void ram_code_invalidate(ram_t *r, uint32_t off, uint32_t len)
{
    if (!r->dc || !len) return;
    uint32_t lo = (off >= 6 ? off - 6 : 0) / 2,   /* agu_wait looks at the instruction after */
             hi = (off + len - 1) / 2;
    if (hi >= r->size / 2) hi = r->size / 2 - 1;
    for (uint32_t i = lo; i <= hi; i++) r->dc[i].fn = 0;
    if (r->jit) jit_invalidate(r, off, len);
}

/* the JIT's view of a handler: which ones it emits inline (the decode fields come from h1 / h2) */
unsigned dc_jop(exec_fn fn)
{
    static const struct { exec_fn fn; unsigned op; } tab[] = {
        { f_nop, JOP_NOP }, { f_movs_imm8, JOP_MOVS8 }, { f_cmp_imm8, JOP_CMP8 }, { f_adds_imm8, JOP_ADDS8 },
        { f_subs_imm8, JOP_SUBS8 }, { op16_03, JOP_ADDSUB3 }, { op16_00, JOP_SHIFT }, { op16_08, JOP_DP16 },
        { f_ands, JOP_DP16 }, { f_eors, JOP_DP16 }, { f_orrs, JOP_DP16 }, { f_bics, JOP_DP16 }, { f_tst, JOP_DP16 },
        { f_cmp_reg, JOP_DP16 }, { f_mov_hi, JOP_MOVHI }, { f_add_hi, JOP_ADDHI }, { f_cmp_hi, JOP_CMPHI },
        { f_sxth, JOP_SXTH }, { f_sxtb, JOP_SXTB }, { f_uxth, JOP_UXTH }, { f_uxtb, JOP_UXTB },
        { f_add_sp, JOP_ADDSP }, { f_sub_sp, JOP_SUBSP }, { op16_15, JOP_ADDRSP },
        { f_and_lsl, JOP_AND_LSL }, { f_bic_lsl, JOP_BIC_LSL }, { f_orr_lsl, JOP_ORR_LSL }, { f_eor_lsl, JOP_EOR_LSL },
        { f_add_lsl, JOP_ADD_LSL }, { f_sub_lsl, JOP_SUB_LSL }, { f_mov_w, JOP_MOV_W },
        { f_and_imm, JOP_AND_IMM }, { f_bic_imm, JOP_BIC_IMM }, { f_orr_imm, JOP_ORR_IMM }, { f_eor_imm, JOP_EOR_IMM },
        { f_add_imm, JOP_ADD_IMM }, { f_sub_imm, JOP_SUB_IMM }, { f_mov_imm, JOP_MOV_IMM }, { f_mvn_imm, JOP_MVN_IMM },
        { f_cmp_imm, JOP_CMP_IMM }, { f_cbz, JOP_CBZ }, { f_b16, JOP_B16 }, { f_bl, JOP_BL },
        { op16_09, JOP_LDST16 }, { op16_0A, JOP_LDST16 }, { op16_0C, JOP_LDST16 }, { op16_0D, JOP_LDST16 },
        { op16_0E, JOP_LDST16 }, { op16_0F, JOP_LDST16 }, { op16_10, JOP_LDST16 }, { op16_11, JOP_LDST16 },
        { op16_12, JOP_LDST16 }, { op16_13, JOP_LDST16 },
        { f_push, JOP_PUSH }, { f_pop, JOP_POP }, { op16_18, JOP_STM16 }, { op16_19, JOP_LDM16 },
        { ldst_multiple, JOP_LDM32 }, { ldst_single, JOP_LDST32 },
        { dp_shifted, JOP_DPSH }, { dp_modimm, JOP_DPIMM }, { dp_register, JOP_DPREG }, { long_mul_div, JOP_LMUL },
        { dp_plainimm, JOP_DPPLAIN },
        { f_ldr12, JOP_LDST12 }, { f_ldrh12, JOP_LDST12 }, { f_ldrb12, JOP_LDST12 }, { f_ldrsh12, JOP_LDST12 },
        { f_ldrsb12, JOP_LDST12 }, { f_str12, JOP_LDST12 }, { f_strh12, JOP_LDST12 }, { f_strb12, JOP_LDST12 },
    };
    for (unsigned i = 0; i < sizeof tab / sizeof tab[0]; i++)
        if (tab[i].fn == fn) return tab[i].op;
    for (unsigned i = 0; i < 14; i++)
        if (bcc16[i] == fn) return JOP_BCC;
    return JOP_CALL;
}

uint32_t dc_expand_imm(uint32_t h1, uint32_t h2)
{
    bool ic;
    return thumb_expand_imm_c((BIT(h1, 10) << 11) | (BITS(h2, 14, 12) << 8) | (h2 & 0xFF), 0, &ic);
}

/* a debugger's breakpoint: stop, then the instruction itself */
static unsigned f_stop(core_t *c, uint32_t h1, uint32_t h2)
{
    if (dbg_insn(c)) return 1;
    return resolve(h1, h2, (h1 >> 11) >= 0x1D)(c, h1, h2);
}

bool dc_stops(const struct dc_entry *e) { return e->fn == f_stop; }

__attribute__((noinline)) void dc_fill(core_t *c, struct dc_entry *e, uint32_t o)
{
    uint32_t w;
    memcpy(&w, c->fetch_ptr + o, 4);
    e->h1 = (uint16_t)w;
    e->wide = (e->h1 >> 11) >= 0x1D;
    e->h2 = e->wide ? (uint16_t)(w >> 16) : 0;
    e->fn = resolve_fast(e->h1, e->h2, e->wide);
    ram_t *r = c->fetch_ram;
    uint32_t ro = (uint32_t)(e - r->dc) * 2;
    if (c->emu->nbp && dbg_code_in(c->emu, r, ro)) e->fn = f_stop;
    e->kind = (uint8_t)dc_kind(e->fn, e->h1);
    e->agu = (uint8_t)agu_wait(c->fetch_ptr, o, c->fetch_size, e->h1, e->h2, e->wide);
    e->hits = 0;
    /* ram_written looks at the pages of off - 2 and off + len - 1: mark the pages of ro and ro + 2 */
    r->codepg[ro >> 8] = 1;
    if (ro + 2 < r->size) r->codepg[(ro + 2) >> 8] = 1;
}

/* an instruction inside an IT block (ITSTATE non-zero before it): condition check, then ITSTATE advance */
static __attribute__((noinline)) unsigned exec_in_it(core_t *c, exec_fn fn, uint32_t h1, uint32_t h2)
{
    if (c->emu->nbp && dbg_insn(c)) return 1;    /* the ones skipped stop as well, as in hardware */
    uint8_t it = c->itstate;
    if (!((h1 & 0xFF00) == 0xBF00 && (h1 & 0xF)) && !cond_pass(c, it >> 4)) {
        it_advance(c);
        return 1;
    }
    c->it_written = false;
    unsigned cyc = fn(c, h1, h2);
    /* advance unless the instruction faulted or wrote ITSTATE itself: an IT, or an exception return that
     * restored the interrupted code's ITSTATE (comparing values is not enough: the restored state can equal
     * the handler's own) */
    if (cyc && !c->it_written)
        it_advance(c);
    c->insn_count++;
    return cyc;
}

/* JIT: one instruction inside an IT block (condition, generic handler, ITSTATE advance; counts it) */
unsigned dc_it_step(core_t *c, uint32_t h1, uint32_t h2)
{
    bool wide = (h1 >> 11) >= 0x1D;
    return exec_in_it(c, resolve(h1, h2, wide), h1, h2);
}

unsigned jit_step(core_t *c, uint32_t h1, uint32_t h2, exec_fn fn)
{
    c->cycles += fetch_start(c, (h1 >> 11) >= 0x1D);
    c->stall += agu_wait(c->fetch_ptr, c->r[15] - c->fetch_base - ((h1 >> 11) >= 0x1D ? 4 : 2), c->fetch_size, h1, h2, (h1 >> 11) >= 0x1D);
    unsigned n = fn(c, h1, h2);
    c->stall += fetch_finish(c, (n ? n : 1) + c->stall);
    return n;
}

static inline __attribute__((always_inline)) unsigned exec_body(core_t *c)
{
    uint32_t pc = c->r[15];
    c->insn_pc = pc;
    if (__builtin_expect(!c->tbit, 0)) {
        cpu_fault(c, EXC_USAGEFAULT, CFSR_INVSTATE);
        return 0;
    }
    uint32_t h1, h2 = 0, o = pc - c->fetch_base;
    bool wide;
    exec_fn fn;
    if (__builtin_expect(o < c->fetch_size - 3 && c->fetch_size >= 4 && c->fetch_dc != 0, 1)) {
        struct dc_entry *e = &c->fetch_dc[o >> 1];
        if (__builtin_expect(!e->fn, 0))
            dc_fill(c, e, o);
        fn = e->fn; h1 = e->h1; h2 = e->h2; wide = e->wide;
        if (!(c->itstate & 0xF)) c->stall += e->agu;
        /* the core fetches 32-bit words: one wait per word touched */
    } else {
        int32_t f1 = mem_fetch16(c, pc);
        if (f1 < 0)
            return 0;
        h1 = (uint32_t)f1;
        wide = (h1 >> 11) >= 0x1D;
        if (wide) {
            int32_t f2 = mem_fetch16(c, pc + 2);
            if (f2 < 0)
                return 0;
            h2 = (uint32_t)f2;
        }
        fn = c->emu->nbp ? f_stop : resolve(h1, h2, wide);
    }
    c->r[15] = pc + (wide ? 4 : 2);
    c->cycles += fetch_start(c, wide);

    unsigned cyc;
    if (__builtin_expect(c->itstate & 0xF, 0)) {
        /* generic handlers only: the specialised ones assume no IT block; counts the instruction itself */
        cyc = exec_in_it(c, resolve(h1, h2, wide), h1, h2);
    } else {
        cyc = fn(c, h1, h2);
        c->insn_count++;
    }
    c->stall += fetch_finish(c, (cyc ? cyc : 1) + c->stall);
    return cyc;
}

unsigned exec_one(core_t *c) { c->run_target = 0; return exec_body(c); }   /* single steps never skip */

/* Straight-line run through decoded entries: from the current PC while it stays in the fetch region,
 * outside IT blocks and in Thumb state. Per instruction exactly what exec_body + exec_run do (time stays
 * current for devices, the same cycle and instruction counts), without the region lookup and the state
 * checks: those are folded into one test after the instruction, which leaves the run on a taken branch or
 * exception (PC not the next instruction), a fault, an IT instruction, a state change, arbitration or the
 * cycle target. */
static inline __attribute__((always_inline)) void chain_impl(core_t *c, uint64_t target, uint32_t o, bool stop)
{
    struct dc_entry *const base = c->fetch_dc, *e = base + (o >> 1);
    const uint32_t fbase = c->fetch_base, fsz = c->fetch_size;   /* fetch_size is zeroed when the region or
                                                                   * its wait states change */
    const uint32_t olim = fsz - 3;               /* instructions at offsets below olim have a whole entry */
    struct dc_entry *const lim = base + ((fsz - 2) >> 1);
    uint32_t pc = c->r[15];
    const struct fetch_tab *const ft = fetch_tab_of(c);
    uint64_t now = c->cycles, count = 0;         /* flushed to the core before anything that may look */
    for (;;) {
        if (__builtin_expect(!e->fn, 0))
            dc_fill(c, e, (uint32_t)(e - base) * 2);
        uint32_t next = pc + (e->wide ? 4 : 2);
        if (e->kind == DC_SIMPLE) {
            const unsigned step = e->wide ? 2 : 1;
            struct fs_step s = ft->one[e->wide][c->fs];
            if (e->agu) {
                const struct fs_step a = ft->start[e->wide][c->fs];
                s = ft->finish[FE_PLAIN][2][a.fs];
                s.add = (uint8_t)(s.add + a.add + 2);
            }
            e->fn(c, e->h1, e->h2);              /* fields read before the call are not reloaded after it */
            now += s.add;
            c->fs = s.fs;
            count++;
            e += step;
            pc = next;
            if (__builtin_expect((now >= target) | (e >= lim), 0))
                break;
            continue;
        }
        if (e->kind == DC_BRANCH) {
            c->insn_pc = pc;
            c->r[15] = next;
            c->stall = 0;
            now += fetch_start(c, e->wide);
            unsigned n = e->fn(c, e->h1, e->h2);
            now += n + fetch_finish(c, n);
            count++;
            pc = c->r[15];
            if (pc == next) {
                e += e->wide ? 2 : 1;
                if (__builtin_expect((now >= target) | (e >= lim), 0))
                    break;
            } else {
                if (stop) break;                 /* JIT: back to the dispatcher at every branch target */
                uint32_t no = pc - fbase;
                if (__builtin_expect((now >= target) | (no >= olim), 0))
                    break;
                e = base + (no >> 1);
            }
            continue;
        }
        c->cycles = now + fetch_start(c, e->wide);
        c->insn_count += count + 1;
        count = 0;
        c->insn_pc = pc;
        c->r[15] = next;
        c->stall = e->agu;
        unsigned n = e->fn(c, e->h1, e->h2);
        now = c->cycles + (n ? n : 1) + c->stall;
        now += fetch_finish(c, (unsigned)(now - c->cycles));
        c->cycles = now;
        if (__builtin_expect((n == 0) | !c->tbit | (now >= target) | c->arb | (c->state != CORE_RUN) |
                             (c->fetch_size != fsz), 0))
            return;
        pc = c->r[15];
        /* an IT instruction: its block runs here through the generic handlers (as exec_body would) */
        while (__builtin_expect(c->itstate & 0xF, 0)) {
            if (pc == next) {
                e += e->wide ? 2 : 1;
            } else {
                uint32_t no = pc - fbase;
                if (no >= olim) return;
                e = base + (no >> 1);
            }
            if (__builtin_expect(e >= lim, 0))
                return;
            if (__builtin_expect(!e->fn, 0))
                dc_fill(c, e, (uint32_t)(e - base) * 2);
            next = pc + (e->wide ? 4 : 2);
            c->insn_pc = pc;
            c->r[15] = next;
            c->stall = 0;
            c->cycles += fetch_start(c, e->wide);
            n = exec_in_it(c, resolve(e->h1, e->h2, e->wide), e->h1, e->h2);   /* counts the instruction */
            now = c->cycles + (n ? n : 1) + c->stall;
            now += fetch_finish(c, (unsigned)(now - c->cycles));
            c->cycles = now;
            if (__builtin_expect((n == 0) | !c->tbit | (now >= target) | c->arb | (c->state != CORE_RUN) |
                                 (c->fetch_size != fsz), 0))
                return;
            pc = c->r[15];
        }
        if (pc == next) {
            e += e->wide ? 2 : 1;
            if (__builtin_expect(e >= lim, 0))
                return;
        } else {                                 /* taken branch: follow it inside the region */
            if (stop) return;
            uint32_t no = pc - fbase;
            if (__builtin_expect(no >= olim, 0))
                return;
            e = base + (no >> 1);
        }
    }
    /* left after a simple instruction or a branch */
    c->cycles = now;
    c->insn_count += count;
    c->r[15] = pc;
}

static void exec_chain(core_t *c, uint64_t target, uint32_t o) { chain_impl(c, target, o, false); }
static void exec_chain_stop(core_t *c, uint64_t target, uint32_t o) { chain_impl(c, target, o, true); }

/* Run loop for cpu_run: executes until the cycle count reaches `target`, the core
 * leaves the run state, or exception arbitration is needed (c->arb). Returns with
 * c->cycles updated. */
void exec_run(core_t *c, uint64_t target)
{
    /* c->cycles stays current: devices read the core's time during an instruction and
     * may add wait cycles to it (a store to a full VOP FIFO) */
    c->run_target = target;
    while (c->cycles < target && c->state == CORE_RUN && !c->arb) {
        uint32_t o = c->r[15] - c->fetch_base;
        if (__builtin_expect(c->tbit && !(c->itstate & 0xF) && o < c->fetch_size - 3 && c->fetch_size >= 4 &&
                             c->fetch_dc != 0, 1)) {
            if (!c->emu->no_jit) {
                if (jit_run(c, target, c->fetch_dc + (o >> 1)) == 0)
                    continue;
                /* no block yet, or the cycle target falls inside an IT block: interpret to the next branch */
                exec_chain_stop(c, target, c->r[15] - c->fetch_base);
                continue;
            }
            exec_chain(c, target, o);
            continue;
        }
        c->stall = 0;
        unsigned n = exec_body(c);
        c->cycles += (n ? n : 1) + c->stall;
    }
}
