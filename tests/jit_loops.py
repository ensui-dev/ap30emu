# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
"""The JIT against the interpreter on random loops: loads and stores of all inline forms next to each other (their
timing depends on the instruction before and on the fetch unit), multiples, register instructions, IT blocks and short
branches, all with valid pointers. After the same number of cycles both must have run the same instructions in the same
time, to the same registers, flags and memory. Needs only libcputest (cpulib.py), no assembler and no Unicorn.

Usage: python3 tests/jit_loops.py [LOOPS [SEED]]"""
import os
import random
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cpulib import Core  # noqa: E402

CODE, DATA = 0x1000, 0x10000


def hw(*w):
    return struct.pack("<%dH" % len(w), *w)


class Gen:
    """r0-r2 pointers, r3 a small index, r4-r11 data (r4-r7 for 16-bit forms), r12 the loop's counter"""

    def __init__(self, rnd):
        self.r = rnd

    def lo(self):
        return self.r.randrange(4, 8)

    def hi(self):
        return self.r.randrange(4, 12)

    def ptr(self):
        return self.r.randrange(3)

    def bit(self):
        return self.r.getrandbits(1)

    def ls16(self):
        k, n, t, i, ld = self.r.randrange(9), self.ptr(), self.lo(), self.r.randrange(32), self.bit() << 11
        if k < 3:
            return hw(0x6000 | ld | i << 6 | n << 3 | t)                    # word, imm5
        if k == 3:
            return hw(0x7000 | ld | i << 6 | n << 3 | t)                    # byte
        if k == 4:
            return hw(0x8000 | ld | i << 6 | n << 3 | t)                    # halfword
        if k < 7:
            return hw(0x5000 | self.r.randrange(8) << 9 | 3 << 6 | n << 3 | t)   # [n, r3], all eight
        if k == 7:
            return hw(0x9000 | ld | t << 8 | i)                             # SP
        return hw(0x4800 | t << 8 | self.r.randrange(8))                    # literal

    def ls32(self):
        n, t, size, ld = self.ptr(), self.hi(), self.r.randrange(3), self.bit()
        op = 0xF800 | (ld and size < 2 and self.bit()) << 8 | size << 5 | ld << 4 | n
        k = self.r.randrange(4)
        if k == 0:
            return hw(op | 0x80, t << 12 | self.r.randrange(64) * 4)        # imm12
        if k == 1:
            return hw(op, t << 12 | self.r.randrange(3) << 4 | 3)           # [n, r3, lsl #s]
        if k == 2:                                                          # write-back, and back again
            step, up, pre = self.r.choice((4, 8)), self.bit(), self.bit()
            w = 0x900 | pre << 10 | step
            return (hw(op, t << 12 | w | up << 9) + (self.ls16() if self.bit() else b"") +
                    hw(op, self.hi() << 12 | w | (1 - up) << 9))
        return hw(0xE9C0 | ld << 4 | n, 4 << 12 | self.r.randrange(6, 9) << 8 | self.r.randrange(32))   # LDRD / STRD

    def multi(self):
        if self.r.random() < 0.25:
            m = self.r.randrange(1, 16) << 4
            return hw(0xB400 | m) + (self.dp16() if self.bit() else b"") + hw(0xBC00 | m)
        regs = self.r.sample(range(4, 12), self.r.randrange(2, 9))
        return hw(0xE880 | self.bit() << 4 | self.ptr(), sum(1 << x for x in regs))

    def dp16(self):
        d, m, r = self.lo(), self.lo(), self.r
        return hw(r.choice((0x2000 | d << 8 | r.getrandbits(8), 0x3000 | d << 8 | r.getrandbits(8),
                            0x4000 | r.randrange(16) << 6 | m << 3 | d,
                            0x1800 | r.randrange(4) << 9 | m << 6 | self.lo() << 3 | d,
                            r.randrange(3) << 11 | r.randrange(32) << 6 | m << 3 | d, 0xBF00,
                            0xB200 | r.randrange(4) << 6 | m << 3 | d)))

    def dp32(self):
        n, d, m, r = self.hi(), self.hi(), self.hi(), self.r
        k = r.randrange(5)
        if k == 0:
            return hw(0xEB00 | n, r.randrange(8) << 12 | d << 8 | r.randrange(4) << 4 | m)   # ADD, shifted
        if k == 1:
            return hw(0xF100 | n, d << 8 | r.getrandbits(8))
        if k == 2:
            return hw(0xFB00 | n, 0xF000 | d << 8 | m)                      # MUL
        if k == 3:
            return hw(0xFB80 | r.choice((0, 2, 4, 6)) << 4 | n, 4 << 12 | (d if d != 4 else 5) << 8 | m)   # long multiplies
        return hw(0xFA00 | r.randrange(4) << 5 | n, 0xF000 | d << 8 | m)    # shifts by register

    def branch(self):
        body = b"".join(self.r.choice((self.ls16, self.dp16, self.ls32))() for _ in range(self.r.randrange(1, 3)))
        skip = len(body) // 2 - 1
        if self.r.random() < 0.4:
            return hw(self.r.choice((0xB900, 0xB100)) | skip << 3 | self.lo()) + body       # CBNZ / CBZ over it
        return hw(0xD000 | self.r.randrange(14) << 8 | skip & 0xFF) + body

    def it(self):
        return hw(0xBF08 | self.r.randrange(14) << 4) + self.r.choice((self.ls16, self.dp16))()

    def loop(self):
        kinds = [self.ls16] * 8 + [self.ls32] * 5 + [self.multi] * 2 + [self.dp16] * 5 + [self.dp32] * 3 + \
                [self.branch] * 2 + [self.it]
        body = b"".join(self.r.choice(kinds)() for _ in range(self.r.randrange(1, 24)))
        code = hw(*[0xBF00] * self.r.randrange(4)) + body + hw(0xF1BC, 0x0C01)      # subs.w r12, r12, #1
        off = -(len(body) + 8)                                              # bne to the body
        if off < -250:
            code += hw(0xF000 | 1 << 10 | 1 << 6 | off >> 12 & 0x3F, 0xA800 | off >> 1 & 0x7FF)
        else:
            code += hw(0xD100 | off >> 1 & 0xFF)
        return code + hw(0xE7FE)                                            # b .


def compare(core, seed):
    """None if both agree, else what differs"""
    r = random.Random(seed)
    code = Gen(r).loop()
    base = CODE + 2 * r.getrandbits(1)
    regs = [DATA + 0x1000 * k + 4 * r.randrange(0x200) for k in range(3)] + [4 * r.randrange(16)]
    regs += [r.getrandbits(32 if r.random() < 0.6 else 8) for _ in range(8)]
    regs += [r.randrange(2, 30), DATA + 0x8000, 0xFFFFFFFF]
    if r.random() < 0.25:
        regs[r.randrange(3)] = CODE + 0x800                                 # stores near the code
    literals, data = r.randbytes(64), r.randbytes(0x4000)
    steps, apsr = r.choice((50, 300, 1500)), r.getrandbits(5) << 27
    core.wait(r.getrandbits(1))

    def run(jit):
        core.jit(jit)
        core.write(0, bytes(0x3000))
        core.write(base, code + literals)
        core.write(DATA, data + bytes(0x5000))
        for i, v in enumerate(regs):
            core.reg(i, v)
        core.reg(15, base)
        core.apsr(apsr)
        core.itstate(0)
        c0 = core.cycles()
        n = core.run_seq(steps)
        return (n, core.cycles() - c0, [core.reg(i) for i in range(16)], core.apsr(), core.read(DATA, 0x9000),
                core.read(0, 0x3000))

    ref = run(0)
    for _ in range(2):
        got = run(1)
        if got != ref:
            return "seed %d: %s: ran %d / %d, cycles %d / %d, registers %s" % (
                seed, code.hex(), got[0], ref[0], got[1], ref[1],
                [i for i in range(16) if got[2][i] != ref[2][i]] or "equal")
    return None


def check(loops, seed=0):
    core = Core()
    before = core.jit_blocks()
    bad = [x for x in (compare(core, seed + i) for i in range(loops)) if x]
    if before == core.jit_blocks() != -1:
        raise AssertionError("the JIT compiled nothing")
    core.close()
    return bad


if __name__ == "__main__":
    count = int(sys.argv[1]) if len(sys.argv) > 1 else 3000
    fails = check(count, int(sys.argv[2]) if len(sys.argv) > 2 else 0)
    print("%d loops, %d differ" % (count, len(fails)))
    for f in fails[:5]:
        print("  " + f)
    sys.exit(1 if fails else 0)
