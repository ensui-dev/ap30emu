# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
"""Developer-only differential test: random Thumb / Thumb-2 instructions executed once in
ap30emu's interpreter and once in Unicorn (QEMU, Cortex-M mode); registers, flags and memory
must agree. Unicorn is not a dependency of the emulator; install it in a local venv:

    python3 -m venv .venv && PIP_USER=0 .venv/bin/pip install unicorn
    .venv/bin/python tests/diff_unicorn.py [--n 20000] [--seed 1]

--seq K runs sequences of about K instructions (the generators below, forward branches and IT
blocks) through the production run loop instead (exec_run with its chained fast paths). Sequences
on which Unicorn faults are discarded (faults are covered by the single-instruction cases), and so
are sequences that store outside the data window: that is self-modifying code, which needs an ISB
on the core, and Unicorn keeps running its translated copy.

Encodings the architecture calls UNPREDICTABLE (PC / SP as operands where not allowed) are
not generated, since the two cores may legitimately differ there.
"""
import argparse
import random
import struct
import sys

from unicorn import Uc, UcError, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from unicorn import arm_const as A

from cpulib import Core

CODE = 0x1000
DATA = 0x10000          # data window 0x10000-0x1FFFF
UREGS = [getattr(A, "UC_ARM_REG_R%d" % i) for i in range(13)] + [A.UC_ARM_REG_SP, A.UC_ARM_REG_LR]


def rb(r, bits):
    return r.getrandbits(bits)


def reg_lo(r):
    return r.randrange(8)


def reg_any(r, avoid=(13, 15)):
    while True:
        x = r.randrange(16)
        if x not in avoid:
            return x


# ---- generators: each returns (bytes, needs_mem_pointers) --------------------------------
def g16_dp(r):
    while True:
        hw = rb(r, 16)
        top = hw >> 11
        if top <= 0x08 and not (top == 0x08 and (hw >> 10) & 1):     # shifts, add/sub/mov/cmp imm, ALU
            return struct.pack("<H", hw), False
        if (hw & 0xFF00) in (0xB200,) or (hw & 0xFF00) == 0xBA00 and ((hw >> 6) & 3) != 2:
            return struct.pack("<H", hw), False                      # extends, REV*
        if (hw & 0xFC00) == 0x4400:                                  # ADD/CMP/MOV high, no PC/SP dest
            d = (hw & 7) | ((hw >> 4) & 8)
            m = (hw >> 3) & 15
            op = (hw >> 8) & 3
            if op < 3 and d not in (13, 15) and m not in (13, 15):
                if op == 1 and d < 8 and m < 8:
                    continue                                         # CMP low,low is UNPREDICTABLE here
                return struct.pack("<H", hw), False


def g16_mem(r):
    choices = [
        lambda: 0x5000 | (rb(r, 3) << 9) | (reg_lo(r) << 6) | (reg_lo(r) << 3) | reg_lo(r),   # reg offset
        lambda: 0x6000 | (rb(r, 2) << 11) | (rb(r, 5) << 6) | (reg_lo(r) << 3) | reg_lo(r),  # imm5 word/byte
        lambda: 0x8000 | (rb(r, 1) << 11) | (rb(r, 5) << 6) | (reg_lo(r) << 3) | reg_lo(r),  # imm5 half
        lambda: 0x9000 | (rb(r, 1) << 11) | (reg_lo(r) << 8) | rb(r, 8),                    # SP relative
        lambda: 0xB400 | (rb(r, 1) << 8) | (rb(r, 8) or 1),                                 # PUSH
        lambda: 0xBC00 | (rb(r, 8) or 1),                                                   # POP (no PC)
        lambda: 0xC000 | (rb(r, 1) << 11) | (reg_lo(r) << 8) | (rb(r, 8) or 1),             # STM/LDM
        lambda: 0xA000 | (rb(r, 1) << 11) | (reg_lo(r) << 8) | rb(r, 8),                    # ADR / ADD SP
        lambda: 0xB000 | (rb(r, 1) << 7) | rb(r, 7),                                        # ADD/SUB SP
    ]
    while True:
        hw = r.choice(choices)()
        if (hw & 0xF800) == 0xC000:                                  # STM: base must not be in list unless lowest
            n = (hw >> 8) & 7
            lst = hw & 0xFF
            if lst & (1 << n) and lst & ((1 << n) - 1):
                continue
        if (hw & 0xF800) == 0xC800:                                  # LDM with base in list: no writeback form ok
            pass
        return struct.pack("<H", hw), True


def t32(h1, h2):
    return struct.pack("<HH", h1, h2)


def g32_modimm(r):
    while True:
        op = r.choice([0, 1, 2, 3, 4, 8, 10, 11, 13, 14])
        s = rb(r, 1)
        n, d = reg_any(r), reg_any(r)
        if op in (2, 3) and r.random() < 0.3:
            n = 15                                                   # MOV / MVN
        if op in (0, 4, 8, 13) and s and r.random() < 0.3:
            d = 15                                                   # TST TEQ CMN CMP
        h1 = 0xF000 | (rb(r, 1) << 10) | (op << 5) | (s << 4) | n
        h2 = (rb(r, 3) << 12) | (d << 8) | rb(r, 8)
        return t32(h1, h2), False


def g32_plainimm(r):
    while True:
        op = r.choice([0x00, 0x04, 0x0A, 0x0C, 0x10, 0x14, 0x16, 0x18, 0x1C])
        n, d = reg_any(r), reg_any(r)
        h2_lo = rb(r, 8)
        if op in (0x04, 0x0C):
            n = rb(r, 4)                                             # imm4
        if op == 0x16 and r.random() < 0.3:
            n = 15                                                   # BFC
        if op in (0x14, 0x1C, 0x16):
            lsb = rb(r, 5)
            w = rb(r, 5)
            if op == 0x16 and w < lsb:
                continue
            if op != 0x16 and lsb + w + 1 > 32:
                continue
            h2 = ((lsb >> 2) << 12) | (d << 8) | ((lsb & 3) << 6) | w
            h1 = 0xF200 | (op << 4) | n
            return t32(h1, h2), False
        if op in (0x10, 0x18):
            sh = rb(r, 1)
            imm5 = rb(r, 5)
            if sh and imm5 == 0:
                continue
            h1 = 0xF300 | ((op | (sh << 1)) << 4 & 0xF0) | n
            h1 = 0xF200 | ((op | (sh << 1)) << 4) | n
            h2 = ((imm5 >> 2) << 12) | (d << 8) | ((imm5 & 3) << 6) | rb(r, 5)
            return t32(h1, h2), False
        h1 = 0xF200 | (rb(r, 1) << 10) | (op << 4) | n
        h2 = (rb(r, 3) << 12) | (d << 8) | h2_lo
        if op in (0x00, 0x0A) and n == 15:
            continue
        return t32(h1, h2), False


def g32_shifted(r):
    op = r.choice([0, 1, 2, 3, 4, 8, 10, 11, 13, 14])
    s = rb(r, 1)
    n, d, m = reg_any(r), reg_any(r), reg_any(r)
    if op in (2, 3) and r.random() < 0.4:
        n = 15
    if op in (0, 4, 8, 13) and s and r.random() < 0.3:
        d = 15
    h1 = 0xEA00 | (op << 5) | (s << 4) | n
    h2 = (rb(r, 3) << 12) | (d << 8) | (rb(r, 2) << 6) | (rb(r, 2) << 4) | m
    return t32(h1, h2), False


def g32_reg(r):
    n, d, m = reg_any(r), reg_any(r), reg_any(r)
    kind = r.randrange(4)
    if kind == 0:                                                    # shift by register
        h1 = 0xFA00 | (rb(r, 2) << 5) | (rb(r, 1) << 4) | n
        h2 = 0xF000 | (d << 8) | m
    elif kind == 1:                                                  # SXTH UXTH SXTB UXTB
        op = r.choice([0, 1, 4, 5])
        h1 = 0xFA00 | (op << 4) | 15
        h2 = 0xF080 | (d << 8) | (rb(r, 2) << 4) | m
    elif kind == 2:                                                  # REV REV16 RBIT REVSH CLZ
        op1, op2 = r.choice([(1, 0), (1, 1), (1, 2), (1, 3), (3, 0)])
        h1 = 0xFA80 | (op1 << 4) | m
        h2 = 0xF080 | (d << 8) | (op2 << 4) | m
    else:                                                            # MUL MLA MLS / long multiply / divide
        sub = r.randrange(3)
        a = reg_any(r)
        if sub == 0:
            op2 = r.choice([0, 1])
            if op2 == 0 and r.random() < 0.4:
                a = 15
            h1 = 0xFB00 | n
            h2 = (a << 12) | (d << 8) | (op2 << 4) | m
        elif sub == 1:
            op1 = r.choice([0, 2, 4, 6])
            lo, hi = reg_any(r), reg_any(r)
            while hi == lo:
                hi = reg_any(r)
            h1 = 0xFB80 | (op1 << 4) | n
            h2 = (lo << 12) | (hi << 8) | m
        else:
            op1 = r.choice([1, 3])
            h1 = 0xFB80 | (op1 << 4) | n
            h2 = 0xF0F0 | (d << 8) | m
    return t32(h1, h2), False


def g32_mem(r):
    kind = r.randrange(4)
    n, t = reg_any(r), reg_any(r)
    while t == n:
        t = reg_any(r)
    if kind == 0:                                                    # imm12
        size, l = r.randrange(3), rb(r, 1)
        s = rb(r, 1) if l and size < 2 else 0
        h1 = 0xF880 | (s << 8) | (size << 5) | (l << 4) | n
        h2 = (t << 12) | rb(r, 8)
    elif kind == 1:                                                  # imm8 P U W
        size, l = r.randrange(3), rb(r, 1)
        s = rb(r, 1) if l and size < 2 else 0
        p, u, w = rb(r, 1), rb(r, 1), rb(r, 1)
        if not p and not w:
            p = 1
        if p and u and not w:
            u = 0                                                    # avoid the unprivileged LDRT form
        h1 = 0xF800 | (s << 8) | (size << 5) | (l << 4) | n
        h2 = (t << 12) | 0x800 | (p << 10) | (u << 9) | (w << 8) | rb(r, 8)
    elif kind == 2:                                                  # register offset
        size, l = r.randrange(3), rb(r, 1)
        s = rb(r, 1) if l and size < 2 else 0
        m = reg_lo(r)
        h1 = 0xF800 | (s << 8) | (size << 5) | (l << 4) | n
        h2 = (t << 12) | (rb(r, 2) << 4) | m
    else:                                                            # LDRD / STRD
        t2 = reg_any(r)
        while t2 in (t, n):
            t2 = reg_any(r)
        p, u, w, l = 1, rb(r, 1), rb(r, 1), rb(r, 1)
        h1 = 0xE840 | (p << 8) | (u << 7) | (w << 5) | (l << 4) | n
        h2 = (t << 12) | (t2 << 8) | rb(r, 6)
    return t32(h1, h2), True


def g32_ldm(r):
    n = reg_any(r)
    w, l = rb(r, 1), rb(r, 1)
    ia = rb(r, 1)
    lst = rb(r, 13) & ~(1 << 13) or 1
    if lst & (1 << n) and w:
        lst &= ~(1 << n) or 1
    if bin(lst).count("1") < 2:
        lst |= 3 if n not in (0, 1) else 0x30
    h1 = 0xE800 | ((1 if ia else 2) << 7) | (w << 5) | (l << 4) | n
    return t32(h1, lst & 0x1FFF), True


GENS = [g16_dp, g16_mem, g32_modimm, g32_plainimm, g32_shifted, g32_reg, g32_mem, g32_ldm]


def run_case(core, r, gen):
    insn, mem = gen(r)
    regs = [rb(r, 32) for _ in range(15)]
    if mem or r.random() < 0.2:
        for i in range(13):
            regs[i] = DATA + 0x4000 + (r.randrange(0x400) << 2)
    regs[13] = DATA + 0x8000 + (r.randrange(0x100) << 3)
    apsr = rb(r, 5) << 27
    data = bytes(rb(r, 8) for _ in range(0x10000))

    # ours
    core.write(CODE, insn + b"\x00\xbf" * 4)
    core.write(DATA, data)
    for i in range(15):
        core.reg(i, regs[i])
    core.reg(15, CODE)
    core.apsr(apsr)
    core.itstate(0)
    exc = core.step()

    # Unicorn
    uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    uc.mem_map(0, 0x20000)
    uc.mem_write(CODE, insn + b"\x00\xbf" * 4)
    uc.mem_write(DATA, data)
    for i, ur in enumerate(UREGS):
        uc.reg_write(ur, regs[i])
    uc.reg_write(A.UC_ARM_REG_XPSR, apsr | (1 << 24))
    uerr = None
    try:
        uc.emu_start(CODE | 1, 0xFFFFFFFF, count=1)
    except UcError as e:
        uerr = e
    if exc or uerr:
        return ("fault", insn, exc, uerr) if bool(exc) != bool(uerr) else None
    diffs = []
    for i, ur in enumerate(UREGS):
        a, b = core.reg(i), uc.reg_read(ur)
        if a != b:
            diffs.append("r%d ours %08x uc %08x" % (i, a, b))
    a, b = core.reg(15), uc.reg_read(A.UC_ARM_REG_PC)
    if a != b:
        diffs.append("pc ours %08x uc %08x" % (a, b))
    fa, fb = core.apsr() & 0xF8000000, uc.reg_read(A.UC_ARM_REG_XPSR) & 0xF8000000
    if fa != fb:
        diffs.append("apsr ours %08x uc %08x" % (fa, fb))
    ma, mb = core.read(DATA, 0x10000), bytes(uc.mem_read(DATA, 0x10000))
    if ma != mb:
        k = next(i for i in range(0x10000) if ma[i] != mb[i])
        diffs.append("mem at %05x ours %02x uc %02x" % (DATA + k, ma[k], mb[k]))
    if diffs:
        return ("diff", insn, regs, apsr, diffs)
    return None


def branch(r, at, target, size):
    """a direct branch of `size` bytes at byte offset `at` to `target` (relative to CODE, target >= at + 4)"""
    off = target - (at + 4)
    kind = r.choice(["bl", "bw"] if size == 4 else ["b16", "bcc", "cbz"] if off <= 126 else ["b16", "bcc"])
    if kind == "b16":
        return struct.pack("<H", 0xE000 | ((off >> 1) & 0x7FF))
    if kind == "bcc":
        return struct.pack("<H", 0xD000 | (r.randrange(14) << 8) | ((off >> 1) & 0xFF))
    if kind == "cbz":
        return struct.pack("<H", 0xB100 | (rb(r, 1) << 11) | (((off >> 6) & 1) << 9) | (((off >> 1) & 0x1F) << 3) |
                           reg_lo(r))
    imm11, imm10 = (off >> 1) & 0x7FF, (off >> 12) & 0x3FF
    h2 = (0xD000 if kind == "bl" else 0x9000) | (1 << 13) | (1 << 11) | imm11      # S = 0, I1 = I2 = 0
    return t32(0xF000 | imm10, h2)


def run_seq_case(core, r, k, jit_check=False):
    """None if the sequence matched, "skip" if Unicorn faulted, else a mismatch tuple"""
    kinds = []
    while len(kinds) < k:
        if r.random() < 0.1:                     # an IT block: IT, then 1-4 instructions
            kinds.append("it")
            kinds += [r.choice(GENS) for _ in range(r.randint(1, 4))]
        else:
            kinds.append("br" if r.random() < 0.2 else r.choice(GENS))
    sizes = [4 if g == "br" and r.random() < 0.4 else 2 if g == "br" else 0 for g in kinds]
    insns = [None] * len(kinds)
    for i, g in enumerate(kinds):
        if g == "it":
            cnt = 1
            while i + cnt < len(kinds) and kinds[i + cnt] not in ("it", "br") and cnt < 5:
                cnt += 1
            cnt = min(cnt - 1, 4)
            cond = r.randrange(14)
            mask = 0
            for j in range(1, cnt):              # then / else for instructions 2..cnt
                mask |= (cond & 1 if r.random() < 0.5 else (cond & 1) ^ 1) << (4 - j)
            mask |= 1 << (4 - cnt)
            insns[i] = struct.pack("<H", 0xBF00 | (cond << 4) | mask)
            sizes[i] = 2
        elif g != "br":
            insns[i] = g(r)[0]
            sizes[i] = len(insns[i])
    k = len(kinds)
    offs = [sum(sizes[:i]) for i in range(k)]
    in_it = set()
    for i, g in enumerate(kinds):
        if g == "it":
            m = insns[i][0] & 0xF
            cnt = 4 - ((m & -m).bit_length() - 1)
            in_it.update(range(i + 1, i + 1 + cnt))
    end = sum(sizes)
    for i, g in enumerate(kinds):
        if g == "br":
            later = [o for j, o in enumerate(offs[i + 1:], i + 1) if j not in in_it and o >= offs[i] + 4]
            later += [end + 2 * j for j in range(4) if end + 2 * j >= offs[i] + 4]
            insns[i] = branch(r, offs[i], r.choice(later), sizes[i])
    code = b"".join(insns) + b"\x00\xbf" * (k + 8)
    regs = [DATA + 0x4000 + (r.randrange(0x400) << 2) if r.random() < 0.7 else rb(r, 32) for _ in range(13)]
    regs += [DATA + 0x8000 + (r.randrange(0x100) << 3), rb(r, 32)]
    apsr = rb(r, 5) << 27
    data = bytes(rb(r, 8) for _ in range(0x10000))

    uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    uc.mem_map(0, 0x20000)
    uc.mem_write(CODE, code)
    uc.mem_write(DATA, data)
    for i, ur in enumerate(UREGS):
        uc.reg_write(ur, regs[i])
    uc.reg_write(A.UC_ARM_REG_XPSR, apsr | (1 << 24))
    try:
        uc.emu_start(CODE | 1, 0xFFFFFFFF, count=k)
    except UcError:
        return "skip"
    if bytes(uc.mem_read(0, DATA)) != bytes(CODE) + code + bytes(DATA - CODE - len(code)):
        return "skip"                            # stored to its own code (e.g. BL's LR used as a base)

    def ours():
        core.write(0, bytes(DATA))               # like Unicorn's fresh map: no stores left by earlier cases
        core.write(CODE, code)
        core.write(DATA, data)
        for i in range(15):
            core.reg(i, regs[i])
        core.reg(15, CODE)
        core.apsr(apsr)
        core.itstate(0)
        c0 = core.cycles()
        n = core.run_seq(k)
        return n, core.cycles() - c0, [core.reg(i) for i in range(16)], core.apsr(), core.read(DATA, 0x10000)

    diffs = []
    if jit_check:                                # the interpreter first: the JIT run must match it exactly
        core.jit(0)
        ref = ours()
        core.jit(1)
    ran, cyc, *state = ours()
    if jit_check and [ran, cyc] + state != list(ref):
        diffs.append("JIT run differs from the interpreter (ran %d / %d, cycles %d / %d)" % (ran, ref[0], cyc, ref[1]))
    if ran != k:
        diffs.append("ran %d instructions, not %d" % (ran, k))
    for i, ur in enumerate(UREGS):
        a, b = core.reg(i), uc.reg_read(ur)
        if a != b:
            diffs.append("r%d ours %08x uc %08x" % (i, a, b))
    a, b = core.reg(15), uc.reg_read(A.UC_ARM_REG_PC)
    if a != b:
        diffs.append("pc ours %08x uc %08x" % (a, b))
    fa, fb = core.apsr() & 0xF8000000, uc.reg_read(A.UC_ARM_REG_XPSR) & 0xF8000000
    if fa != fb:
        diffs.append("apsr ours %08x uc %08x" % (fa, fb))
    ma, mb = core.read(DATA, 0x10000), bytes(uc.mem_read(DATA, 0x10000))
    if ma != mb:
        j = next(i for i in range(0x10000) if ma[i] != mb[i])
        diffs.append("mem at %05x ours %02x uc %02x" % (DATA + j, ma[j], mb[j]))
    return ("diff", code[:end], regs, apsr, diffs) if diffs else None


def main_seq(a):
    r = random.Random(a.seed)
    core = Core()
    core.jit(a.jit)
    done = skipped = 0
    fails = []
    while done < a.n:
        res = run_seq_case(core, r, a.seq, jit_check=bool(a.jit))
        if res == "skip":
            skipped += 1
            continue
        done += 1
        if res:
            fails.append(res)
    core.close()
    print("%d sequences of %d instructions (%d discarded: Unicorn fault or store to code), %d mismatches" %
          (a.n, a.seq, skipped, len(fails)))
    for res in fails[: a.show]:
        print("    %s apsr %08x: %s" % (res[1].hex(), res[3], "; ".join(res[4])))
    return 1 if fails else 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=20000)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--show", type=int, default=12)
    ap.add_argument("--seq", type=int, default=0, help="sequences of this many instructions (run loop)")
    ap.add_argument("--jit", type=int, default=1, help="with --seq: 1 = JIT compiling at the first arrival, 0 = off")
    a = ap.parse_args()
    if a.seq:
        return main_seq(a)
    r = random.Random(a.seed)
    core = Core()
    fails = {}
    for i in range(a.n):
        gen = GENS[i % len(GENS)]
        res = run_case(core, r, gen)
        if res:
            fails.setdefault(gen.__name__, []).append(res)
    core.close()
    total = sum(len(v) for v in fails.values())
    print("%d cases, %d mismatches" % (a.n, total))
    for g, lst in fails.items():
        print("  %-14s %d" % (g, len(lst)))
        for res in lst[: a.show]:
            if res[0] == "fault":
                print("    %s fault mismatch: ours exc %s, unicorn %s" % (res[1].hex(), res[2], res[3]))
            else:
                print("    %s apsr %08x: %s" % (res[1].hex(), res[3], "; ".join(res[4])))
    return 1 if total else 0


if __name__ == "__main__":
    sys.exit(main())
