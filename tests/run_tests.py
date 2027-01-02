# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
"""ap30emu tests: CPU programs (IT blocks, branches, exception model, NVIC) assembled with
arm-none-eabi binutils and run on the interpreter alone, plus host-side tool tests.
Run with `make test`. CPU program tests are skipped when binutils are missing."""
import collections
import json
import math
import os
import shlex
import re
import shutil
import struct
import time
import threading
import socket
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools"))
import asm  # noqa: E402
from cpulib import Machine  # noqa: E402
import blinktrace  # noqa: E402
import mkfw  # noqa: E402
import rsp  # noqa: E402
import subprocess  # noqa: E402
import tempfile  # noqa: E402
import zlib  # noqa: E402

# the emulator: build/ap30emu, or the command in $AP30EMU (e.g. "qemu-aarch64-static /path/ap30emu" to run
# another host's build); a list, so call sites use [*EMU, ...]
for _v in ("XDG_CONFIG_HOME", "APPDATA"):      # not with the settings of whoever runs this
    os.environ[_v] = os.path.join(os.path.dirname(os.path.abspath(__file__)), "no-configuration")
EMU = shlex.split(os.environ["AP30EMU"]) if os.environ.get("AP30EMU") else [os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "build", "ap30emu")]
HAVE_EMU = bool(os.environ.get("AP30EMU")) or os.path.exists(EMU[0])

LOG = 0x6000            # handlers append markers here: word 0 = count, then entries

LOG_MACRO = """
.macro LOG val
  push {r0, r1, r2}
  ldr r0, =0x6000
  ldr r1, [r0]
  adds r1, #1
  str r1, [r0]
  movs r2, #\\val
  str r2, [r0, r1, lsl #2]
  pop {r0, r1, r2}
.endm
"""


def run(body, handlers=None, steps=200000, pre=None, jit=None):
    """jit: True compiles at the first arrival, False interprets only, None as the emulator does by default"""
    m = Machine()
    if jit is not None:
        m.jit(jit)
    img = asm.program(LOG_MACRO + body, handlers)
    m.write(LOG, b"\0" * 0x100)
    if pre:
        pre(m)
    m.boot(img)
    before = m.jit_blocks()
    n, state = m.run(steps)
    if jit and before == m.jit_blocks() != -1:
        raise AssertionError("the JIT compiled nothing")
    return m, state


def bkpt_imm(m):
    hw = struct.unpack("<H", m.read(m.reg(15), 2))[0]
    return hw & 0xFF if (hw & 0xFF00) == 0xBE00 else None


def log_of(m):
    n = struct.unpack("<I", m.read(LOG, 4))[0]
    return list(struct.unpack("<%dI" % n, m.read(LOG + 4, 4 * n))) if n else []


COND = ["eq", "ne", "cs", "cc", "mi", "pl", "vs", "vc", "hi", "ls", "ge", "lt", "gt", "le"]


def cond_true(c, n, z, cy, v):
    return {"eq": z, "ne": not z, "cs": cy, "cc": not cy, "mi": n, "pl": not n, "vs": v, "vc": not v,
            "hi": cy and not z, "ls": (not cy) or z, "ge": n == v, "lt": n != v, "gt": (not z) and n == v,
            "le": z or n != v}[c]


@unittest.skipUnless(asm.TOOLS, "arm-none-eabi binutils not installed")
class CpuPrograms(unittest.TestCase):
    def test_it_conditions(self):
        body = "  ldr r4, =0x7000\n  ldr r0, [r4]\n  msr APSR_nzcvq, r0\n  ldr r5, =0x7100\n"
        for c in COND:
            body += "  mov.w r1, #0\n  it %s\n  mov%s r1, #1\n  str r1, [r5], #4\n" % (c, c)
        body += "  bkpt #0\n"
        img = asm.program(body)
        for flags in range(16):
            n, z, cy, v = bool(flags & 8), bool(flags & 4), bool(flags & 2), bool(flags & 1)
            m = Machine()
            m.write(0x7000, struct.pack("<I", flags << 28))
            m.boot(img)
            _, st = m.run()
            self.assertEqual(st, "held")
            got = struct.unpack("<14I", m.read(0x7100, 56))
            for i, c in enumerate(COND):
                self.assertEqual(bool(got[i]), cond_true(c, n, z, cy, v), "%s with NZCV=%x" % (c, flags))

    def test_it_block_mixed(self):
        m, st = run("""
  movs r0, #0
  cmp r0, #0
  ite eq
  moveq r1, #1
  movne r1, #2
  itte ne
  movne r2, #3
  movne r2, #4
  moveq r2, #5
  ittt eq
  addeq r3, r1, r2
  lsleq r3, r3, #1
  subeq r3, #2
  bkpt #0
""")
        self.assertEqual(st, "held")
        self.assertEqual((m.reg(1), m.reg(2), m.reg(3)), (1, 5, 10))

    def test_branches(self):
        m, st = run("""
  movs r0, #0
  bl func
  adds r0, #1           @ r0 = 101
  movs r1, #0
  cbz r1, 1f
  movs r0, #0
1:
  cbnz r1, 2f
  adds r0, #10          @ 111
2:
  movs r2, #2
  tbb [pc, r2]
tbl:
  .byte (c0 - tbl) / 2, (c1 - tbl) / 2, (c2 - tbl) / 2, 0
c0: movs r3, #1
  b.w done
c1: movs r3, #2
  b.w done
c2: movs r3, #3
  b.w done
func:
  movs r0, #100
  bx lr
done:
  movs r2, #1
  tbh [pc, r2, lsl #1]
tbh_tbl:
  .hword (h0 - tbh_tbl) / 2, (h1 - tbh_tbl) / 2
h0: movs r4, #7
  bkpt #1
h1: movs r4, #8
  bkpt #0
""")
        self.assertEqual(st, "held")
        self.assertEqual(bkpt_imm(m), 0)
        self.assertEqual((m.reg(0), m.reg(3), m.reg(4)), (111, 3, 8))

    def test_svc_frame_and_return(self):
        m, st = run("""
  movs r0, #41
  movs r4, #44
  svc #5
  bkpt #0
svc_h:
  ldr r1, =0x6800
  str lr, [r1]
  ldr r2, [sp]          @ stacked r0
  adds r2, #1
  str r2, [sp]
  mrs r3, ipsr
  str r3, [r1, #4]
  bx lr
""", {11: "svc_h"})
        self.assertEqual((st, bkpt_imm(m)), ("held", 0))
        self.assertEqual((m.reg(0), m.reg(4)), (42, 44))
        lr, ipsr = struct.unpack("<II", m.read(0x6800, 8))
        self.assertEqual((lr, ipsr), (0xFFFFFFF9, 11))
        self.assertEqual(m.reg(13), 0x8000)

    def test_it_state_survives_same_it_return(self):
        # an exception taken inside an IT block, whose handler returns from inside an IT block with the
        # same ITSTATE: the return restores ITSTATE, which must not be advanced again (found with the
        # official firmware: its message check's "it ne; movne" ran unconditionally after an interrupt)
        m, st = run("""
  movs r2, #0
  cmp r2, #0            @ Z = 1
  ite eq
  svceq #1              @ taken; returns into the IT block with ITSTATE = (ne, last)
  movne r2, #0x55       @ must be skipped
  bkpt #0
svc_h:
  movs r1, #1
  cmp r1, #0
  it ne
  bxne lr               @ same ITSTATE (ne, last) as the interrupted code
""", {11: "svc_h"})
        self.assertEqual((st, bkpt_imm(m)), ("held", 0))
        self.assertEqual(m.reg(2), 0)

    def test_code_rewritten_after_running(self, jit=False):
        # decoded-instruction cache: code that already ran is overwritten and must run in its new form;
        # the second patch changes only the second halfword of a 32-bit instruction
        m, st = run("""
  bl f16
  mov r4, r0
  bl f32
  mov r5, r0
  adr r1, f16
  movs r2, #0x2002 & 0xFF
  movt r2, #0
  orr r2, r2, #0x2000   @ "movs r0, #2"
  strh r2, [r1]
  adr r1, f32
  movs r2, #3
  strb r2, [r1, #4]     @ add.w r0, r0, #1 -> #3 (low byte of its second halfword)
  bl f16
  mov r6, r0
  bl f32
  mov r7, r0
  bkpt #0
  .align 2
f16:
  movs r0, #1
  bx lr
  .align 2
f32:
  movs r0, #0
  add.w r0, r0, #1
  bx lr
""", jit=jit)
        self.assertEqual((st, bkpt_imm(m)), ("held", 0))
        self.assertEqual((m.reg(4), m.reg(5), m.reg(6), m.reg(7)), (1, 1, 2, 3))

    def test_code_rewritten_after_running_jit(self):
        # the same with the JIT compiling at the first arrival: compiled blocks must be dropped too
        self.test_code_rewritten_after_running(jit=True)

    def test_jit_same_as_interpreter_in_random_loops(self):
        self.assertEqual(jit_loops.check(600), [])

    def test_jit_block_ending_in_bl_rewritten(self):
        # a compiled block whose last instruction is a BL; the BL is rewritten to call the next function. The block
        # must cover its final branch (it once did not, and a stale block ran the old call during playback)
        for jit in (False, True):
            m, st = run("""
  bl caller
  mov r4, r0
  adr r1, caller
  ldrh r2, [r1, #4]     @ second halfword of "bl fa"
  adds r2, r2, #2       @ +4 bytes: "bl fb"
  strh r2, [r1, #4]
  bl caller
  mov r5, r0
  bkpt #0
  .align 2
caller:
  push {lr}
  bl fa
  pop {pc}
  .align 2
fa:
  movs r0, #1
  bx lr
fb:
  movs r0, #2
  bx lr
""", jit=jit)
            self.assertEqual((st, bkpt_imm(m)), ("held", 0))
            self.assertEqual((m.reg(4), m.reg(5)), (1, 2), "jit" if jit else "interpreter")

    def test_jit_blocks_that_jump_to_a_rewritten_one(self):
        # a loop of blocks joined by plain branches, which jump straight into each other: from pass 20 on "step" is
        # rewritten before each jump to it and adds 2 and 1 in turn; the literal it reads changes as well
        for jit in (False, True):
            m, st = run("""
  movs r0, #0
  movs r5, #0
  movs r6, #0
  adr r1, step
  adr r2, lit
  ldr r3, =0x3001       @ "adds r0, #1"
top:
  adds r5, #1
  cmp r5, #20
  blo go
  eor r3, r3, #3        @ #1 <-> #2
  strh r3, [r1]
  str r5, [r2]
go:
  b step
  .align 2
step:
  adds r0, #1
  ldr r4, lit
  adds r6, r6, r4
  b next
  .align 2
  .word 0, 0            @ (a store beside a block's end drops it as well)
lit:
  .word 0
next:
  cmp r5, #60
  bne top
  bkpt #0
""", jit=jit)
            self.assertEqual((st, bkpt_imm(m)), ("held", 0))
            self.assertEqual((m.reg(0), m.reg(6)), (19 + 21 * 2 + 20, sum(range(20, 61))), "jit" if jit else "interpreter")

    def test_countdown_skip_is_exact(self):
        # "subs r0, r0, #1; bne" loops are skipped in whole passes; the result must equal single-stepping
        prog = """
  ldr r0, =250000
  movs r3, #7
1:subs r0, r0, #1
  bne 1b
  mrs r1, apsr
  ldr r2, =100
2:subs r2, r2, #1
  bhi 2b
  bkpt #0
"""
        img = asm.program(LOG_MACRO + prog)
        a, b = Machine(), Machine()
        for m in (a, b):
            m.write(LOG, b"\0" * 0x100)
            m.boot(img)
        a.run(2000000)
        while b.lib.ct_state(b.h) == 0:      # one instruction per run: a zero budget, no skipping
            b.run(1)
        for m in (a, b):
            self.assertEqual(bkpt_imm(m), 0)
        self.assertEqual([a.reg(i) for i in range(4)], [b.reg(i) for i in range(4)])
        self.assertEqual(a.apsr(), b.apsr())
        self.assertEqual(a.lib.ct_insns(a.h), b.lib.ct_insns(b.h))
        self.assertEqual(a.lib.ct_cycles(a.h), b.lib.ct_cycles(b.h))
        self.assertEqual((a.reg(0), a.reg(2), a.reg(3)), (0, 0, 7))

    def test_fault_escalation(self):
        m, st = run("  udf #1\n  bkpt #0\n")
        self.assertEqual(bkpt_imm(m), 3)              # disabled UsageFault -> HardFault
        self.assertTrue(m.xreg("hfsr") & (1 << 30))
        self.assertTrue(m.cfsr() & (1 << 16))
        m, st = run("""
  ldr r0, =0xE000ED24
  mov r1, #0x70000
  str r1, [r0]          @ enable MemManage / BusFault / UsageFault
  udf #1
  bkpt #0
""")
        self.assertEqual(bkpt_imm(m), 6)

    def test_accesses_that_must_be_aligned(self):
        # multiple, dual and exclusive accesses fault without CCR.UNALIGN_TRP, before any register or memory changes
        ops = ("ldmia.w r0, {r1, r2}", "ldmia.w r0!, {r1, r2}", "ldmdb r0!, {r1, r2}", "ldmia r0!, {r1, r2}",
               "stmia.w r0, {r1, r2}", "stmdb r0!, {r1, r2}", "stmia r0!, {r1, r2}", "ldrd r1, r2, [r0]", "ldrd r1, r2, [r0], #8",
               "strd r1, r2, [r0]", "ldrex r1, [r0]", "strex r3, r1, [r0]", "ldrexh r1, [r0]", "strexh r3, r1, [r0]")
        for off in (1, 2, 3):
            for op in ops:
                m, st = run("  ldr r0, =0x%x\n  movs r1, #1\n  movs r2, #2\n  movs r3, #3\n  %s\n  bkpt #0\n" %
                            (0x7100 + off, op))
                if off == 2 and "exh" in op:
                    self.assertEqual(bkpt_imm(m), 0, op)
                    continue
                self.assertEqual((st, bkpt_imm(m)), ("held", 3), op)
                self.assertTrue(m.cfsr() & (1 << 24), op)
                self.assertEqual([m.reg(i) for i in range(4)], [0x7100 + off, 1, 2, 3], op)
                self.assertEqual(m.read(0x70F0, 32), bytes(32), op)

    def test_sp_is_always_word_aligned(self):
        # bits 1:0 of SP ignore writes, whatever writes them; in a loop, so that compiled code does it too
        for op, want in (("mov sp, r0", 0x7000), ("add sp, r1", 0x7F04), ("add.w sp, sp, #3", 0x7F00),
                         ("addw sp, sp, #7", 0x7F04), ("sub.w sp, sp, r1", 0x7EF8), ("sub.w sp, sp, #8", 0x7EF8),
                         ("ldr sp, [r5]", 0x7000), ("ldr sp, [r5, r6]", 0x7000), ("ldr.w r3, [sp], #5", 0x7F04),
                         ("str.w r3, [sp, #-5]!", 0x7EF8), ("itt ne\n  movne sp, r0\n  addne r7, #1", 0x7000)):
            m, st = run("""
  ldr r5, =0x7100
  ldr r0, =0x7003
  str r0, [r5]
  movs r1, #7
  movs r6, #0
  mov r4, #300
1: ldr r2, =0x7F00
  msr msp, r2
  cmp r4, #0            @ NE
  %s
  mov r2, sp
  subs r4, #1
  bne 1b
  bkpt #0
""" % op)
            self.assertEqual((st, bkpt_imm(m), hex(m.reg(2))), ("held", 0, hex(want)), op)

    def test_misaligned_multiple_in_a_loop(self):
        # aligned until the code is compiled, then not
        m, st = run("""
  ldr r0, =0x7100
  mov r4, #400
1: ldmia.w r0, {r1, r2}
  strd r1, r2, [r0, #16]
  subs r4, #1
  cmp r4, #20
  it eq
  addeq r0, #2
  cmp r4, #0
  bne 1b
  bkpt #0
""")
        self.assertEqual((st, bkpt_imm(m), m.reg(4)), ("held", 3, 20))
        self.assertTrue(m.cfsr() & (1 << 24))

    def test_unaligned_access_to_registers(self):
        # split into aligned bytes and halfwords; the last priority register has nothing after it
        m, st = run("""
  ldr r0, =0xE000E400
  ldr r1, =0x40302010
  str r1, [r0, #1]
  ldr r2, [r0, #0]
  ldr r3, [r0, #4]
  ldr r4, [r0, #1]
  mvn r1, #0
  str r1, [r0, #61]
  strh r1, [r0, #63]
  ldr r5, [r0, #60]
  bkpt #0
""")
        self.assertEqual((st, bkpt_imm(m)), ("held", 0))
        mask = m.reg(5) >> 24                      # the priority bits there are
        self.assertEqual(m.reg(5), mask * 0x01010100)
        b = [x & mask for x in (0x10, 0x20, 0x30, 0x40)]
        self.assertEqual(m.reg(2), b[0] << 8 | b[1] << 16 | b[2] << 24)
        self.assertEqual(m.reg(3), b[3])
        self.assertEqual(m.reg(4), b[0] | b[1] << 8 | b[2] << 16 | b[3] << 24)

    # Bus errors while an exception's registers are saved or restored (ARMv7-M ARM B1.5.11, B1.5.12)
    BAD_SP = "  ldr r0, =0x30000000\n  mov sp, r0\n"          # nothing there

    def check_stkerr(self, m, bit=12):
        self.assertTrue(m.cfsr() & (1 << bit))
        self.assertFalse(m.cfsr() & (1 << 15 | 1 << 9))         # neither BFARVALID nor PRECISERR

    def test_stacking_error_is_a_hardfault(self):
        m, st = run(self.BAD_SP + "  svc #0\n  bkpt #0\n")
        self.assertEqual((st, bkpt_imm(m)), ("held", 3))
        self.check_stkerr(m)
        self.assertTrue(m.xreg("hfsr") & (1 << 30))
        self.assertEqual(m.reg(13), 0x30000000 - 0x20)          # moved all the same

    def test_stacking_error_takes_the_higher_priority_first(self):
        for svc, bus, first in ((0x40, 0x00, 5), (0x00, 0x40, 11)):
            m, st = run("""
  ldr r0, =0xE000ED24
  mov r1, #0x20000
  str r1, [r0]          @ enable BusFault
  ldr r0, =0xE000ED18
  movs r1, #%d
  strb r1, [r0, #1]     @ BusFault priority
  movs r1, #%d
  strb r1, [r0, #7]     @ SVCall priority
""" % (bus, svc) + self.BAD_SP + "  svc #0\n  bkpt #0\nsvc_h:\n  bkpt #11\n", {11: "svc_h"})
            self.assertEqual((st, bkpt_imm(m)), ("held", first))
            self.check_stkerr(m)

    def test_fault_on_a_lost_stack_ends(self):
        # the fault, then its handler's own push at priority -1, without the write buffer: lockup, not a fault without end
        prog = "%s  udf #1\n  bkpt #0\nhard_h:\n  push {r0}\n  dsb\n  bkpt #9\n"
        nobuf = "  ldr r0, =0xE000E008\n  movs r1, #2\n  str r1, [r0]\n"
        m, st = run(nobuf + prog % self.BAD_SP, {3: "hard_h"})
        self.assertEqual(st, "lockup")
        self.assertTrue(m.cfsr() & (1 << 12))
        # with it the push's error comes late, is pended and "does not cause a lockup" (ARMv7-M ARM B1.5)
        m, st = run(prog % self.BAD_SP, {3: "hard_h"})
        self.assertEqual((st, bkpt_imm(m)), ("held", 9))
        self.assertEqual(m.cfsr() & 0x1E00, 1 << 12 | 1 << 10)

    def test_unstacking_error_is_a_hardfault(self):
        m, st = run("  svc #0\n  bkpt #0\nsvc_h:\n" + self.BAD_SP + "  bx lr\n", {11: "svc_h"})
        self.assertEqual((st, bkpt_imm(m)), ("held", 3))
        self.check_stkerr(m, 11)
        self.assertEqual((m.reg(13), m.reg(14)), (0x30000000, 0xFFFFFFF9))   # tail-chained: nothing saved again

    def test_unreadable_vectors_lock_up(self):
        m, st = run("  ldr r0, =0xE000ED08\n  ldr r1, =0x30000000\n  str r1, [r0]\n  svc #0\n  bkpt #0\n")
        self.assertEqual(st, "lockup")
        self.assertTrue(m.xreg("hfsr") & (1 << 1))

    def test_divide_by_zero(self):
        m, st = run("  movs r0, #7\n  movs r1, #0\n  udiv r2, r0, r1\n  sdiv r3, r0, r1\n  bkpt #0\n")
        self.assertEqual((bkpt_imm(m), m.reg(2), m.reg(3)), (0, 0, 0))
        m, st = run("""
  ldr r0, =0xE000ED24
  mov r1, #0x70000
  str r1, [r0]
  ldr r0, =0xE000ED14
  ldr r1, [r0]
  orr r1, #0x10         @ DIV_0_TRP
  str r1, [r0]
  movs r0, #7
  movs r1, #0
  udiv r2, r0, r1
  bkpt #0
""")
        self.assertEqual(bkpt_imm(m), 6)
        self.assertTrue(m.cfsr() & (1 << 25))

    def test_cycles_by_operand_size_and_base_update(self):
        # cycles that depend on the values: 300 rounds each, against the same loop with the cheapest form
        def cycles(insns, r0, r1, jit):
            m, st = run("""
  movw r0, #%#x
  movt r0, #%#x
  movw r1, #%#x
  movt r1, #%#x
  movw r6, #300
1:movs r2, #0
  movs r3, #0
  movw r5, #0x4000
  movt r5, #0x0200
%s
  subs r6, #1
  bne 1b
  bkpt #0
""" % (r0 & 0xFFFF, r0 >> 16, r1 & 0xFFFF, r1 >> 16, insns), jit=jit)
            self.assertEqual((st, bkpt_imm(m)), ("held", 0))
            return m.lib.ct_cycles(m.h)

        for jit in (False, True):
            for op, each in (("smull", 1), ("umull", 1), ("smlal", 2), ("umlal", 2)):     # MUNIX T22
                neg = 0xFFFF8000 if op[0] == "s" else 0xFFFF        # the last value of 16 bits
                none = cycles("  mla r4, r0, r1, r0\n  mla r4, r0, r1, r0\n", 7, 7, jit)     # 2 cycles
                for r0, r1, wide in ((7, neg, 0), (0x10000, 7, 1), (7, 0xFFFF0000, 1), (0x12345, 0x89ABCDEF, 2)):
                    c = cycles("  %s r2, r3, r0, r1\n" % op * 2, r0, r1, jit)
                    self.assertEqual(c - none, 300 * 2 * (3 + each * wide - 2), (op, hex(r0), hex(r1), jit))
            # data in the second RAM, where no fetch is in the way
            pair = cycles("  ldr.w r2, [r5, #4]\n  ldr.w r3, [r5, #8]\n", 0, 0, jit)
            first = cycles("  ldr.w r2, [r5, #4]!\n  ldr.w r3, [r5, #4]\n", 7, 7, jit)
            second = cycles("  ldr.w r2, [r5, #4]\n  ldr.w r3, [r5, #8]!\n", 7, 7, jit)
            self.assertEqual((first - pair, second - pair), (300, 300), jit)
            none = cycles("", 7, 7, jit)
            for n, d, want in ((7, 9, 2), (7, 0, 2), (7, 7, 5), (0x1F, 1, 6), (0x100, 1, 7), (0x10000, 1, 9), (0xFFFFFFFF, 1, 12)):
                self.assertEqual(cycles("  udiv r2, r0, r1\n", n, d, jit) - none, 300 * want, (hex(n), hex(d), jit))
            # a NOP right after a load costs nothing (T22 K1, K3), after a store it does
            load, nop = (cycles("  ldr.w r2, [r5, #4]\n%s  movs r3, #1\n" % x, 0, 0, jit) for x in ("", "  nop\n"))
            self.assertEqual(nop - load, 0, jit)
            store, nop = (cycles("  str.w r2, [r5, #4]\n%s  movs r3, #1\n" % x, 0, 0, jit) for x in ("", "  nop\n"))
            self.assertEqual(nop - store, 300, jit)

    def test_address_just_computed(self):
        """MUNIX T22 B16, B17, T38 N4 to N8: one cycle more when the instruction before computed the address"""
        def cycles(insns, jit):
            m, st = run("""
  movw r5, #0x4000
  movt r5, #0x0200
  mov r0, r5
  mov r4, r5
  movs r1, #0
  movw r6, #300
1:%s
  movs r3, #1
  subs r6, #1
  bne 1b
  bkpt #0
""" % insns, jit=jit)
            self.assertEqual((st, bkpt_imm(m)), ("held", 0))
            return m.lib.ct_cycles(m.h)

        for jit in (False, True):
            for alu in "adds %s, #0", "mov %s, r0", "add.w %s, r0, #0", "ubfx %s, r0, #0, #32", "lsls %s, r0, #0":
                for mem, more in (("ldr r2, [r5]", 300), ("str r2, [r5]", 300), ("ldrb.w r2, [r5, #1]", 300), ("ldr r2, [r5, r1]", 300), ("ldr r2, [r1, r5]", 300),
                                  ("str.w r2, [r5], #0", 300), ("str r5, [r0]", 0), ("ldmia.w r5, {r2, r3}", 0), ("nop", 0)):
                    own, other = (cycles("  %s\n  %s\n" % (alu % r, mem), jit) for r in ("r5", "r4"))
                    self.assertEqual(own - other, more, (alu, mem, jit))
                    far = cycles("  %s\n  nop\n  %s\n" % (alu % "r5", mem), jit) - cycles("  %s\n  nop\n  %s\n" % (alu % "r4", mem), jit)
                    self.assertEqual(far, 0, (alu, mem, jit))
            # in an IT block the JIT and the interpreter leave it out alike
            self.assertEqual(cycles("  cmp r6, #0\n  it ne\n  movne r5, r0\n  ldr r2, [r5]\n", jit), cycles("  cmp r6, #0\n  it ne\n  movne r4, r0\n  ldr r2, [r5]\n", jit))

    def test_nested_preemption_and_basepri(self):
        m, st = run("""
  ldr r0, =0xE000E400
  ldr r1, =0x00004080   @ IRQ0 prio 0x80, IRQ1 prio 0x40
  str r1, [r0]
  ldr r0, =0xE000E100
  movs r1, #3
  str r1, [r0]          @ enable IRQ0, IRQ1
  ldr r0, =0xE000E200
  movs r1, #1
  str r1, [r0]          @ pend IRQ0 -> runs, pends IRQ1 inside -> nested
  LOG 9
  movs r1, #0x40
  msr basepri, r1       @ mask priority 0x40 and below
  ldr r0, =0xE000E200
  movs r1, #2
  str r1, [r0]          @ pend IRQ1: masked
  LOG 8
  movs r1, #0
  msr basepri, r1       @ now taken
  LOG 7
  bkpt #0
irq0:
  LOG 1
  ldr r0, =0xE000E200
  movs r1, #2
  str r1, [r0]
  LOG 3
  bx lr
irq1:
  LOG 2
  bx lr
""", {16: "irq0", 17: "irq1"})
        self.assertEqual((st, bkpt_imm(m)), ("held", 0))
        self.assertEqual(log_of(m), [1, 2, 3, 9, 8, 2, 7])

    def test_primask_and_tail_chain(self):
        m, st = run("""
  ldr r0, =0xE000E100
  movs r1, #0xC
  str r1, [r0]          @ enable IRQ2, IRQ3 (equal priority)
  cpsid i
  ldr r0, =0xE000E200
  str r1, [r0]          @ pend both while masked
  LOG 5
  cpsie i               @ IRQ2 then IRQ3, tail-chained
  LOG 6
  bkpt #0
irq2:
  LOG 2
  bx lr
irq3:
  LOG 3
  bx lr
""", {18: "irq2", 19: "irq3"})
        self.assertEqual(log_of(m), [5, 2, 3, 6])

    def test_psp_thread_mode(self):
        m, st = run("""
  ldr r0, =0x4000
  msr psp, r0
  movs r0, #2
  msr control, r0       @ thread mode uses PSP
  isb
  mov r5, sp            @ = PSP
  svc #0
  mov r6, sp
  bkpt #0
svc_h:
  ldr r1, =0x6800
  str lr, [r1]
  mrs r2, psp
  str r2, [r1, #4]
  str sp, [r1, #8]
  bx lr
""", {11: "svc_h"})
        self.assertEqual((m.reg(5), m.reg(6)), (0x4000, 0x4000))
        lr, psp_in, msp_in = struct.unpack("<III", m.read(0x6800, 12))
        self.assertEqual((lr, psp_in, msp_in), (0xFFFFFFFD, 0x4000 - 32, 0x8000))

    def test_stack_alignment(self):
        m, st = run("""
  ldr r0, =0x7FF4       @ SP = 4 mod 8
  mov sp, r0
  svc #0
  mov r6, sp
  bkpt #0
svc_h:
  ldr r1, =0x6800
  str sp, [r1]
  ldr r2, [sp, #28]     @ stacked xPSR
  str r2, [r1, #4]
  bx lr
""", {11: "svc_h"})
        frame, xpsr = struct.unpack("<II", m.read(0x6800, 8))
        self.assertEqual(frame, 0x7FD0)               # (0x7FF4 - 0x20) & ~7
        self.assertTrue(xpsr & (1 << 9))
        self.assertEqual(m.reg(6), 0x7FF4)

    def test_exclusives(self):
        m, st = run("""
  ldr r0, =0x7000
  movs r1, #5
  str r1, [r0]
  ldrex r2, [r0]
  adds r2, #1
  strex r3, r2, [r0]    @ succeeds: r3 = 0
  ldrex r2, [r0]
  clrex
  strex r4, r2, [r0]    @ fails: r4 = 1
  ldr r5, [r0]
  bkpt #0
""")
        self.assertEqual((m.reg(3), m.reg(4), m.reg(5)), (0, 1, 6))

    def test_pendsv_lowest(self):
        m, st = run("""
  ldr r0, =0xE000ED20
  ldr r1, =0x00FF0000   @ PendSV priority 0xFF (reads back 0xF8)
  str r1, [r0]
  ldr r0, =0xE000ED04
  mov r1, #0x10000000   @ PENDSVSET
  str r1, [r0]
  LOG 2
  bkpt #0
pendsv:
  LOG 1
  bx lr
""", {14: "pendsv"})
        self.assertEqual(log_of(m), [1, 2])


# ---- SoC tests: tiny RKnanoFW images driving the VOP and panel -----------------------------------
SOC_PRE = """
  ldr r4, =0x50010000          @ GRF
  ldr r1, =0xC0004000
  str r1, [r4, #0x04]          @ GPIO0_B7 = LCD CSN
  ldr r1, =0xFFFF5555
  str r1, [r4, #0x08]          @ GPIO0_C = LCD D0..D7
  ldr r1, =0x000F0005
  str r1, [r4, #0x0C]          @ GPIO0_D0/D1 = WRN, RS
  ldr r1, =0x00010000
  str r1, [r4, #0xC4]          @ force_jtag off
  ldr r4, =0x50030000          @ GPIO2: LCD reset (pin 15) high
  ldr r1, [r4, #4]
  orr r1, #0x8000
  str r1, [r4, #4]
  ldr r1, [r4]
  orr r1, #0x8000
  str r1, [r4]
  ldr r5, =0x60070000          @ VOP
  mov r1, #0x800
  str r1, [r5]                 @ byte mode
  movs r1, #0x11
  str r1, [r5, #0x28]          @ SLPOUT
  ldr r0, =2000000
1: subs r0, #1
  bne 1b                       @ ~125 ms (3 cycles a pass at 48 MHz)
  movs r1, #0x29
  str r1, [r5, #0x28]          @ DISPON
  movs r1, #0x36
  str r1, [r5, #0x28]
  movs r1, #0xA0
  str r1, [r5, #0x2C]          @ MADCTL 0xA0
  movs r1, #0x3A
  str r1, [r5, #0x28]
  movs r1, #0x05
  str r1, [r5, #0x2C]          @ COLMOD 16 bpp
  movs r1, #0x2A
  str r1, [r5, #0x28]          @ CASET 24..25
  movs r1, #0
  str r1, [r5, #0x2C]
  movs r1, #24
  str r1, [r5, #0x2C]
  movs r1, #0
  str r1, [r5, #0x2C]
  movs r1, #25
  str r1, [r5, #0x2C]
  movs r1, #0x2B
  str r1, [r5, #0x28]          @ RASET 0..0
  movs r1, #0
  str r1, [r5, #0x2C]
  str r1, [r5, #0x2C]
  str r1, [r5, #0x2C]
  str r1, [r5, #0x2C]
  movs r1, #0x2C
  str r1, [r5, #0x28]          @ RAMWR
"""
DRAIN = """
  ldr r0, =1000
2: subs r0, #1
  bne 2b                       @ ~80 us: FIFO empty
"""
SOC_POST = """
  movs r1, #2
  str r1, [r5]                 @ two-phase
  movw r1, #0xF800
  str r1, [r5, #0x2C]
  str r1, [r5, #0x2C]          @ two red pixels
  ldr r0, =1000
3: subs r0, #1
  bne 3b
  bkpt #0
"""


def run_image(body, until="0.4s"):
    with tempfile.TemporaryDirectory() as d:
        img, png = os.path.join(d, "t.img"), os.path.join(d, "t.png")
        with open(img, "wb") as f:
            f.write(mkfw.image(body))
        p = subprocess.run([*EMU, img, "--headless", "--until", until, "--dump-on-exit", png, "--no-tearing"], capture_output=True,
                           text=True, timeout=120)
        with open(png, "rb") as f:
            data = f.read()
    pos, idat, w = 8, b"", 0
    while pos < len(data):
        n, typ = struct.unpack(">I4s", data[pos:pos + 8])
        if typ == b"IHDR":
            w = struct.unpack(">I", data[pos + 8:pos + 12])[0]
        elif typ == b"IDAT":
            idat += data[pos + 8:pos + 8 + n]
        pos += 12 + n
    raw = zlib.decompress(idat)
    pixel = lambda x, y: tuple(raw[y * (1 + 3 * w) + 1 + 3 * x:y * (1 + 3 * w) + 4 + 3 * x])  # noqa: E731
    return p.stderr, pixel


@unittest.skipUnless(asm.TOOLS and HAVE_EMU, "binutils or build/ap30emu missing")
class VopPanel(unittest.TestCase):
    def test_correct_sequence(self):
        log, px = run_image(SOC_PRE + DRAIN + SOC_POST)
        self.assertNotIn("HARDWARE", log)
        self.assertEqual((px(0, 0), px(1, 0)), ((255, 0, 0), (255, 0, 0)))

    def test_mode_change_while_busy(self):
        log, px = run_image(SOC_PRE + SOC_POST)               # no drain before the CON write
        self.assertIn("vop-con-write-while-busy", log)

    def test_mode_change_after_command_on_bus(self):
        # RAMWR alone in the FIFO and already on the bus when CON goes two-phase (Aerogel's
        # panel_io_send_cmd): the command is in the output stage and is sent; pixels land
        ramwr = "  movs r1, #0x2C\n  str r1, [r5, #0x28]          @ RAMWR\n"
        assert SOC_PRE.endswith(ramwr)
        log, px = run_image(SOC_PRE[:-len(ramwr)] + DRAIN + ramwr + "  nop\n  nop\n  nop\n" + SOC_POST)
        self.assertNotIn("HARDWARE", log)
        self.assertEqual((px(0, 0), px(1, 0)), ((255, 0, 0), (255, 0, 0)))

    def test_mode_change_after_command_and_one_byte(self):
        # RAMWR on the bus and one data byte (0x00) queued behind it when CON goes two-phase: both go out (MUNIX T10
        # Q18), so the first pixel is 0x00 then red's first byte (0x00F8: blue); a second queued byte is dropped
        ramwr = "  movs r1, #0x2C\n  str r1, [r5, #0x28]          @ RAMWR\n"
        byte = "  movs r1, #0\n  str r1, [r5, #0x2C]\n"
        pre = SOC_PRE[:-len(ramwr)] + DRAIN + ramwr
        log, px = run_image(pre + byte + SOC_POST)
        self.assertNotIn("HARDWARE", log)
        self.assertEqual(px(0, 0)[0], 0)
        self.assertGreater(px(0, 0)[2], 150)
        log, px = run_image(pre + byte + byte + SOC_POST)
        self.assertIn("vop-con-write-while-busy", log)

    def test_command_in_split_mode(self):
        log, px = run_image(SOC_PRE + DRAIN + "  movs r1, #2\n  str r1, [r5]\n" + DRAIN +
                            "  movs r1, #0x2C\n  str r1, [r5, #0x28]\n" + SOC_POST)
        self.assertIn("vop-cmd-in-split-mode", log)
        self.assertNotEqual(px(0, 0), (255, 0, 0))            # the extra NOP ends RAMWR: nothing drawn (M4 R6)

    def test_fifo_holds_thirty_waiting_words(self):
        """MUNIX M4 R4: after a long four-phase burst STATUS's line field moves on by 60 pixels, two per word"""
        log, _ = run_image(SOC_PRE + DRAIN + """
  movs r1, #6
  str r1, [r5]                 @ four-phase
  ldr r1, =0x2102
  str r1, [r5, #0x08]          @ timing 2/8/2
  movs r0, #200
4:
  str r1, [r5, #0x2C]          @ faster than the bus: the FIFO fills
  subs r0, #1
  bne 4b
  ldr r2, [r5, #0x24]
  ldr r0, =4000
5: subs r0, #1
  bne 5b
  ldr r3, [r5, #0x24]
  subs r3, r3, r2
  ubfx r3, r3, #16, #9
  movs r1, #10
  udiv r2, r3, r1
  mls r3, r2, r1, r3
  adds r2, #'0'
  adds r3, #'0'
  ldr r4, =0x400B0000          @ UART1
  str r2, [r4]
  str r3, [r4]
  str r1, [r4]
  bkpt #0
""")
        m = re.search(r"uart1> (\d\d)", log)
        self.assertTrue(m, log)
        self.assertIn(int(m.group(1)), (60, 61, 62), log)    # and what is left of the word being sent

    def test_status_never_busy(self):
        body = SOC_PRE + DRAIN + "  movs r1, #2\n  str r1, [r5]\n" + DRAIN
        body += "  movw r1, #0xF800\n" + "  str r1, [r5, #0x2C]\n" * 40
        body += "  ldr r2, [r5, #0x24]\n  ldr r3, =0x7000\n  str r2, [r3]\n" + DRAIN + "  bkpt #0\n"
        log, px = run_image(body)
        self.assertNotIn("vop-read", log)                     # polling STATUS while draining is fine


WHEEL_DECODER = """
  ldr r4, =0x50030000          @ GPIO2
  ldr r5, =0x400B0000          @ UART1
  ldr r6, [r4, #0x50]          @ previous levels
1:
  ldr r7, [r4, #0x50]
  eor r0, r7, r6
  tst r0, #1                   @ A changed?
  beq 2f
  and r1, r7, #1               @ A
  lsr r2, r7, #9
  and r2, r2, #1               @ B
  cmp r1, r2
  ite eq
  moveq r3, #'U'               @ A == B after the edge: "volume up" (0x400)
  movne r3, #'D'
  str r3, [r5]
  movs r3, #10
  str r3, [r5]
2:
  mov r6, r7
  b 1b
"""


def run_script(image_body, script, until="3s", extra=()):
    with tempfile.TemporaryDirectory() as d:
        img, sc = os.path.join(d, "t.img"), os.path.join(d, "in.txt")
        with open(img, "wb") as f:
            f.write(mkfw.image(image_body))
        with open(sc, "w") as f:
            f.write(script)
        p = subprocess.run([*EMU, img, "--headless", "--until", until, "--input", sc] + list(extra),
                           capture_output=True, text=True, timeout=120)
    return p.returncode, p.stderr


# prints a RAM word and the Power key's level (PWR), adds 1 to the word, and lets go of POWERHOLD when Play is pressed
POWER_CYCLES = """
  ldr r5, =0x400B0000          @ UART1
  ldr r4, =0x03020000          @ a RAM word the image does not load
  ldr r0, [r4]
  adds r1, r0, #1
  str r1, [r4]
  adds r0, #'0'
  str r0, [r5]
  ldr r6, =0x50030000          @ GPIO2
  ldr r0, [r6, #0x50]
  ubfx r0, r0, #5, #1
  adds r0, #'0'
  str r0, [r5]
  movs r0, #10
  str r0, [r5]
  ldr r3, =0x400D0000          @ SAR-ADC, channel 1 (the key ladder)
1:
  movs r0, #0x19               @ start a conversion
  str r0, [r3, #0x08]
2:
  ldr r0, [r3, #0x04]
  lsls r0, r0, #31
  bne 2b
  mov r2, #2000
3:
  subs r2, #1
  bne 3b
  ldr r0, [r3]
  movs r1, #0
  str r1, [r3, #0x08]
  cmp r0, #900
  bhi 1b
  ldr r0, [r6]
  bic r0, r0, #0x40
  str r0, [r6]                 @ POWERHOLD low
  b .
"""


@unittest.skipUnless(asm.TOOLS and HAVE_EMU, "binutils or build/ap30emu missing")
class Power(unittest.TestCase):
    def lines(self, log):
        return re.findall(r"uart1> (\d\d)", log)

    def test_script_bluetooth_send_words(self):
        for word in ("CV1", "C\\x00\\xfF", "\\x43" * 48):
            rc, log = run_script(POWER_CYCLES, "0.1s bluetooth send %s\n" % word, "0.15s")
            self.assertEqual(rc, 0, log)
            self.assertIn("bluetooth: nothing sent: the module has no power", log)
        for word in ("", "C\\x0", "C\\", "C\\n", "C\\x+1", "C\\x1g", "C" * 49):
            rc, log = run_script(POWER_CYCLES, "0.1s bluetooth send %s\n" % word, "0.15s")
            self.assertIn("not understood", log, word)
            self.assertNotEqual(rc, 0, word)

    def test_two_firmware_slots(self):
        def image(name, size=0):                 # prints its name and the marker's digit (D FW1, C FW2, E FW1 after FW2 failed)
            img = bytearray(mkfw.image(SLOT_SWITCH.replace("NAME", str(ord(name)))))
            if size:
                struct.pack_into("<I", img, 0x1F4, size)
                img = img[:-0x200] + bytes(size + 0x200 - len(img)) + img[:0x200]
            return bytes(img)
        with tempfile.TemporaryDirectory() as d:
            def run(a, b, script, *extra):
                for n, body in (("a", a), ("b", b), ("s", script.encode())):
                    with open(os.path.join(d, n), "wb") as f:
                        f.write(body)
                p = subprocess.run([*EMU, os.path.join(d, "a"), "--fw2-image", os.path.join(d, "b"), "--headless", "--until",
                                    "0.3s", "--input", os.path.join(d, "s"), "--set", "loader.uart_tail=0", *extra], capture_output=True, text=True, timeout=120)
                return p.returncode, re.findall(r"uart1> (\w\w)$", p.stderr, re.M), p.stderr
            big, small, two = image("1", 0xDFC000), image("1"), image("2")
            self.assertEqual(run(big, two, "0.1s reset\n0.2s power_cut\n")[:2], (0, ["1D", "2C", "2C", "1D", "2C"]))
            rc, seen, log = run(small, two, "0.1s reset\n")
            self.assertEqual((rc, seen), (2, ["1D", "1E"]), log)     # FW2 out of the search's reach, then loader mode
            self.assertIn("FW2 asked for", log)
            self.assertIn("reboot-to-loader", log)
            self.assertEqual(run(small, two, "0.1s power_cut\n", "--fw2")[1], ["2C", "1D", "1E"])
            rc, _, log = run(small, b"no image" * 100, "")
            self.assertEqual(rc, 1)
            self.assertIn("--fw2-image", log)

    def test_script_reset_keeps_ram_and_power_cut_loses_it(self):
        rc, log = run_script(POWER_CYCLES, "0.1s reset\n0.2s reset\n0.3s power_cut\n0.4s reset\n", "0.5s")
        self.assertEqual(rc, 0, log)
        self.assertEqual(self.lines(log), ["00", "10", "20", "00", "10"], log)

    def test_uart1_starts_as_the_loader_leaves_it(self):
        body = """
  ldr r5, =0x400B0000          @ UART1
  ldr r6, [r5, #0x80]          @ characters waiting
  ldr r7, [r5, #0x0C]          @ LCR
1:ldr r0, [r5, #0x7C]          @ until the line is quiet
  tst r0, #1
  bne 1b
  add r6, r6, #'A'
  str r6, [r5]
  add r7, r7, #'0'
  str r7, [r5]
  movs r0, #10
  str r0, [r5]
  b .
"""
        for extra, text, at in (((), "T3", (0.0018, 0.0021)), (("--set", "loader.uart_tail=2.6ms"), "^3", (0.0027, 0.0030)),
                                (("--set", "loader.uart_tail=0"), "A0", (0, 0.0001))):
            _, log = run_script(body, "", "10ms", extra)
            m = re.search(r"\[ *([0-9.]+)\] info  uart1> (.*)", log)
            self.assertTrue(m, log)
            self.assertEqual(m[2], text, log)
            self.assertTrue(at[0] <= float(m[1]) <= at[1], log)

    def test_script_can_reset_as_the_firmware_does(self):
        rc, log = run_script(POWER_CYCLES, "0.1s reset firmware\n0.2s reset\n", "0.3s")
        self.assertEqual(rc, 0, log)
        self.assertEqual(self.lines(log), ["00", "10", "20"], log)
        self.assertEqual(log.count("this reset leaves as they were: CRU GRF GPIO timers watchdog"), 1, log)
        self.assertEqual(run_script(POWER_CYCLES, "0.1s reset now\n", "0.3s")[0], 1)

    def test_powered_off_ends_the_run(self):
        rc, log = run_script(POWER_CYCLES, "0.1s tap play\n", "0.5s")
        self.assertEqual(rc, 6, log)
        self.assertEqual(self.lines(log), ["00"], log)

    def test_power_and_usb_start_a_player_that_is_off(self):
        rc, log = run_script(POWER_CYCLES, "0.1s tap play 50ms\n0.2s reset\n0.3s press power\n0.35s release power\n"
                             "0.4s tap play 50ms\n0.6s vbus on\n", "0.7s")
        self.assertEqual(rc, 0, log)
        self.assertEqual(self.lines(log), ["00", "01", "00"], log)      # RAM lost each time; Power still held once
        self.assertIn("reset ignored, the player is off", log)
        self.assertIn("power-on reset (Power pressed)", log)
        self.assertIn("power-on reset (USB power connected)", log)


# a 1 ms SysTick at 48 MHz; then the PLL to 96 MHz in the order and with the reload value given
CLOCK_CHANGE = """
  cpsid i                      @ it counts on; no handler needed
  ldr r6, =0xE000E010          @ SysTick
  ldr r0, =47999
  str r0, [r6, #4]
  movs r0, #0
  str r0, [r6, #8]
  movs r0, #7
  str r0, [r6]
  ldr r4, =0x40180000          @ CRU
  ldr r5, =0x00010000          @ slow mode
  ldr r7, =0x00010001          @ normal mode
  ldr r1, =0x0FFF0040          @ twice the feedback divider
%s
  b .
  .ltorg
wait:
  ldr r0, [r4, #4]
  lsls r0, r0, #21
  bpl wait
  bx lr
"""


@unittest.skipUnless(asm.TOOLS and HAVE_EMU, "binutils or build/ap30emu missing")
class ClockChange(unittest.TestCase):
    SLOW, PLL, WAIT, NORMAL = "  str r5, [r4, #0x10]", "  str r1, [r4]", "  bl wait", "  str r7, [r4, #0x10]"
    RELOAD = "  ldr r0, =95999\n  str r0, [r6, #4]"

    def keys(self, *steps):
        rc, log = run_script(CLOCK_CHANGE % "\n".join(steps), "", "20ms")
        self.assertEqual(rc, 0, log)
        return {k for k in ("pll-changed-in-use", "pll-not-locked", "systick-old-reload-a") if k in log}, log

    def test_order_lock_and_systick(self):
        good = (self.SLOW, self.PLL, self.WAIT, self.NORMAL, self.RELOAD)
        for steps, want in ((good, set()), (good[:4], {"systick-old-reload-a"}), ((self.PLL, self.WAIT, self.RELOAD), {"pll-changed-in-use"}),
                            ((self.SLOW, self.PLL, self.NORMAL, self.RELOAD), {"pll-not-locked"})):
            with self.subTest(steps=steps):
                got, log = self.keys(*steps)
                self.assertEqual(got, want, log)
        self.assertIn("48.0 MHz, now 96.0 MHz): its period is 0.500 ms instead of 1.000 ms", self.keys(*good[:4])[1])


# switches the Bluetooth module on, prints each of its messages (in small letters, as the module hears them too) and
# answers the n-th with the n-th entry of a table: a length and that many bytes, or 0
BT_TALK = """
  ldr r5, =0x400B0000          @ UART1
  ldr r0, =0x50010000          @ GRF: GPIO2_16 / GPIO2_17 as UART1's pins
  ldr r1, =0x000F0005
  str r1, [r0, #0x48]
  ldr r6, =0x50030000          @ GPIO2_7: the module's power
  ldr r0, [r6, #0x04]
  orr r0, r0, #0x80
  str r0, [r6, #0x04]
  ldr r0, [r6]
  orr r0, r0, #0x80
  str r0, [r6]
  adr r4, table
1:movs r3, #0                  @ the message has begun
  mov r2, #0
2:ldr r0, [r5, #0x7C]
  tst r0, #8                   @ a byte has arrived
  bne 3f
  cmp r3, #0
  beq 2b
  adds r2, #1
  cmp r2, #0x4E00              @ silence: it is over
  blo 2b
  movs r0, #10
  bl put
  ldrb r7, [r4], #1
4:cmp r7, #0
  beq 1b
  ldrb r0, [r4], #1
  bl put
  subs r7, #1
  b 4b
3:ldr r0, [r5]
  orr r0, r0, #0x20
  bl put
  movs r3, #1
  mov r2, #0
  b 2b
put:
5:ldr r1, [r5, #0x7C]
  tst r1, #2
  beq 5b
  str r0, [r5]
  bx lr
  .align 2
table:
%s
  .align 2
"""


@unittest.skipUnless(asm.TOOLS and HAVE_EMU, "binutils or build/ap30emu missing")
class Bluetooth(unittest.TestCase):
    EAR = bytes.fromhex("024150333001")

    def talk(self, answers, script, until, *extra):
        table = "\n".join("  .byte " + ", ".join(str(b) for b in bytes([len(a)]) + a) for a in answers + [b""] * 8)
        rc, log = run_script(BT_TALK % table, script, until, extra)
        self.assertEqual(rc, 0, log)
        return [(float(t), w) for t, w in re.findall(r"\[ *([0-9.]+)\] info  uart1> .*?(c[a-z]+)", log)], log

    def test_what_it_answers_and_when(self):
        """as measured on an AP30 (MUNIX docs/t27.md, docs/t37.md)"""
        got, log = self.talk(
            [b"CS00\0", b"CQ00\0", b"", b"CP00\0", b"CL06" + self.EAR, b"", b"CY0\x14\0", b"CQ00\0", b"", b"", b"", b"CY0\0\0", b"", b"CT00\0",
             b"CH06" + self.EAR],
            "2.9s bluetooth play\n3s bluetooth next\n3.1s bluetooth previous\n3.4s bluetooth play\n", "5.5s", "--bluetooth", "Ear")
        self.assertEqual([w for _, w in got], ["cv", "ckkk", "cqsok", "cs", "ckkkcpok", "ckkk", "clok", "ckkkcyok", "cqo", "cpok", "cbok",
                                               "caok", "ckkkcyok", "ccok", "ctok", "ckkkch", "chok"], log)
        at = [t for t, _ in got]
        self.assertAlmostEqual(at[0], 1.3, delta=0.02)
        for i, after in ((1, 0.108), (2, 0.108), (4, 0.108), (5, 0.108), (6, 0.48), (7, 0.108), (8, 0.108), (12, 0.108), (14, 0.108), (15, 0.108),
                         (16, 1.5)):
            self.assertAlmostEqual(at[i] - at[i - 1], after, delta=0.015, msg=str((i, got)))
        self.assertAlmostEqual(at[3] - at[0], 0.34, delta=0.015)

    def test_a_command_right_behind_another_is_not_heard(self):
        got, log = self.talk([b"CS00\0", b"", b"CP00\0CL06" + self.EAR], "", "5s", "--bluetooth", "Ear")
        self.assertEqual([w for _, w in got], ["cv", "ckkk", "cs", "ckkkcpok"], log)

    def test_a_search_ends_by_itself(self):
        for who in ("Ear", "none of them"):
            extra = ("--bluetooth", who) if who == "Ear" else ()
            got, log = self.talk([b"CS00\0"], "", "4s", *extra, "--set", "bluetooth.scan=2s")
            self.assertEqual([w for _, w in got], ["cv", "ckkk", *["cs"] * len(extra[1:]), "csen"], log)
            self.assertAlmostEqual(got[-1][0] - got[0][0], 2, delta=0.02)

    def test_its_times_can_be_set(self):
        got, log = self.talk([b"CQ00\0"], "", "0.3s", "--bluetooth", "Ear", "--set", "bluetooth.start=100ms",
                             "--set", "bluetooth.answer=20ms")
        self.assertEqual([w for _, w in got], ["cv", "cqiok"], log)
        self.assertAlmostEqual(got[1][0] - got[0][0], 0.02, delta=0.01)


# prints NAME and the second digit of the loader's marker; started from FW1 as usual, it asks for FW2 and resets
SLOT_SWITCH = """
  ldr r5, =0x400B0000          @ UART1
  movs r0, #NAME
  str r0, [r5]
  ldr r4, =0x5002004C          @ PMU_SYS_REG3
  ldr r1, [r4]
  ubfx r0, r1, #4, #4
  adds r0, #'A' - 10
  str r0, [r5]
  movs r0, #10
  str r0, [r5]
  uxth r1, r1
  movw r2, #0x18DF
  cmp r1, r2
  bne 1f
  ldr r1, =0xFFFF18CF
  str r1, [r4]
  ldr r4, =0xE000ED0C          @ AIRCR
  ldr r1, =0x05FA0004          @ SYSRESETREQ
  str r1, [r4]
1:
  b 1b
"""

MAILBOX_HELD = """
  ldr r4, =0x40110000          @ mailbox
  ldr r5, =0x400B0000          @ UART1
  movs r0, #1
  str r0, [r4, #0x00]          @ A2B_INTEN ch0
  ldr r0, =0x1234
  str r0, [r4, #0x08]          @ A2B_CMD(0)
  str r0, [r4, #0x0C]          @ A2B_DAT(0): doorbell, but core B is held in reset
  ldr r1, [r4, #0x04]          @ A2B_STATUS
  adds r1, #'0'
  str r1, [r5]                 @ '0' expected (M3 device run)
  ldr r1, [r4, #0x08]
  cmp r1, r0
  ite eq
  moveq r1, #'K'               @ CMD keeps its value
  movne r1, #'X'
  str r1, [r5]
  movs r1, #10
  str r1, [r5]
  ldr r6, =0x50020000          @ PMU
  movs r0, #2
  str r0, [r6, #0x0C]          @ PD_HIGH power down
  ldr r0, =2000
1:subs r0, #1
  bne 1b
  ldr r1, [r4, #0x04]          @ mailbox access with PD_HIGH down: 0
  movs r1, #'!'
  str r1, [r5]
  movs r1, #10
  str r1, [r5]
  b .
"""


# starts the watchdog (shortest period), powers PD_HIGH down and reads the word at %d, which hangs
HUNG_BUS = """
  ldr r5, =0x400B0000          @ UART1
  movs r1, #'S'
  str r1, [r5]
  movs r1, #10
  str r1, [r5]
  ldr r4, =0x40120000          @ WDT
  movs r0, #0
  str r0, [r4, #0x04]
  movs r0, #0x76
  str r0, [r4, #0x0C]
  movs r0, #0x1F               @ on, interrupt first
  str r0, [r4]
  ldr r6, =0x50020000          @ PMU
  movs r0, #2
  str r0, [r6, #0x0C]          @ PD_HIGH power down
  ldr r0, =2000
1:subs r0, #1
  bne 1b
  ldr r4, =%d
  ldr r1, [r4]
  movs r1, #'!'
  str r1, [r5]
  movs r1, #10
  str r1, [r5]
  b .
"""


# a watchdog warning cleared by a restart of the counter (TRM fig. 20-2, note 5), then a reboot to the loader
WDT_THEN_LOADER = """
  cpsid i
  ldr r4, =0x40120000          @ WDT
  movs r0, #0
  str r0, [r4, #0x04]
  movs r0, #0x1F               @ on, interrupt first
  str r0, [r4]
1:ldr r0, [r4, #0x10]
  cmp r0, #0
  beq 1b
  movs r0, #0x76
  str r0, [r4, #0x0C]
  ldr r0, [r4, #0x10]
  cmp r0, #0
  bne .
  ldr r0, =0xE000E200          @ the line has dropped: the interrupt doesn't come back
  mov r1, #0x100
  str r1, [r0, #0x80]
  ldr r1, [r0]
  tst r1, #0x100
  bne .
  ldr r0, =0x5002004C          @ PMU_SYS_REG3
  ldr r1, =0xFFFF18AF
  str r1, [r0]
  ldr r0, =0xE000ED0C
  ldr r1, =0x05FA0004
  str r1, [r0]
  b .
"""


# sets GRF_UOC_CON2 bit 3 to %d, prints GINTSTS bit 0 (1 = the USB controller is a host), connects as a device and asks for the loader
USB_ROLE = """
  ldr r0, =0x500100B8          @ GRF_UOC_CON2
  ldr r1, =0x00080000 + 8 * %d
  str r1, [r0]
  dsb
  ldr r4, =0x60080000          @ USB controller
  ldr r0, [r4, #0x14]
  and r0, r0, #1
  adds r0, #0x30
  ldr r1, =0x400A0000          @ UART0
  str r0, [r1]
  movs r0, #10
  str r0, [r1]
  movs r0, #0
  ldr r1, =0x60080804          @ DCTL: connect
  str r0, [r1]
  ldr r0, =0x5002004C          @ PMU_SYS_REG3
  ldr r1, =0xFFFF18AF
  str r1, [r0]
  ldr r0, =0xE000ED0C          @ AIRCR
  ldr r1, =0x05FA0004
  str r1, [r0]
  b .
"""


# prints the watchdog's control register and counter; the first time it then switches it on (2^20 cycles) and restarts the chip by
# SYSRESETREQ; %d = 1: after a reset of the watchdog itself
WDT_OVER_RESTART = """
  ldr r4, =0x40120000          @ WDT
  ldr r5, =0x5002004C          @ PMU_SYS_REG3, free for a marker here
  ldr r6, =0x03080000          @ the count of starts: RAM keeps it
  ldr r7, [r4]
  ldr r1, =0x400A0000          @ UART0
  and r0, r7, #1
  adds r0, #0x30
  str r0, [r1]
  movs r0, #10
  str r0, [r1]
  ldr r0, [r6]
  ldr r2, =0x57445431
  cmp r0, r2
  beq .
  str r2, [r6]
  cmp r7, #0xA                 @ after a reset
  bne 9f
  ldr r0, [r4, #8]
  movw r2, #0xFFFF
  cmp r0, r2
  bne 9f
  movs r0, #4
  str r0, [r4, #4]
  movs r0, #0x1D
  str r0, [r4]
  ldr r0, =0x40180000          @ CRU
  ldr r1, =0x80008000          @ SOFTRST1 bit 15: the watchdog, on and off
  movs r2, #%d
  cbz r2, 1f
  str r1, [r0, #0xC4]
  movs r1, #0x80000000
  str r1, [r0, #0xC4]
1:dsb
  ldr r0, =0xE000ED0C          @ AIRCR
  ldr r1, =0x05FA0004
  str r1, [r0]
  b .
9:ldr r1, =0x400A0000
  movs r0, #0x58               @ X: wrong values
  str r0, [r1]
  movs r0, #10
  str r0, [r1]
  b .
"""


@unittest.skipUnless(asm.TOOLS and HAVE_EMU, "binutils or build/ap30emu missing")
class WatchdogOverRestart(unittest.TestCase):
    def test_it_runs_on_unless_it_is_reset_itself(self):
        for clean in (0, 1):
            with self.subTest(clean=clean):
                rc, log = run_script(WDT_OVER_RESTART % clean, "0.5s quit\n")
                self.assertNotIn("uart0> X", log)
                self.assertEqual("system reset (watchdog)" in log, not clean, log[-1500:])
                self.assertIn("uart0> %d" % (1 - clean), log)


@unittest.skipUnless(asm.TOOLS and HAVE_EMU, "binutils or build/ap30emu missing")
class UsbRole(unittest.TestCase):
    def test_the_id_line_decides(self):
        for bit in (1, 0):
            with self.subTest(bit=bit):
                rc, log = run_script(USB_ROLE % bit, "0.3s quit\n")
                self.assertIn("uart0> %d" % (1 - bit), log)
                for warning in ("connecting as a device", "reboot to the loader with GRF_UOC_CON2 bit 3"):
                    (self.assertNotIn if bit else self.assertIn)(warning, log)


@unittest.skipUnless(asm.TOOLS and HAVE_EMU, "binutils or build/ap30emu missing")
class WatchdogKick(unittest.TestCase):
    def test_a_restart_clears_the_interrupt(self):
        rc, log = run_script(WDT_THEN_LOADER, "0.3s quit\n")
        self.assertIn("reboot-to-loader requested", log)


@unittest.skipUnless(asm.TOOLS and HAVE_EMU, "binutils or build/ap30emu missing")
class Mailbox(unittest.TestCase):
    def test_held_core_and_pd_high_off(self):
        rc, log = run_script(MAILBOX_HELD, "0.3s quit\n")
        self.assertIn("uart1> 0K", log)
        self.assertIn("mailbox-pd-high-off", log)
        self.assertIn("uart1> !", log)           # it goes on (MUNIX T35)

    def test_without_power_it_reads_0(self):
        """as on an AP30 (MUNIX docs/t35.md): core B's memories and the mailbox, a store first"""
        body = HUNG_BUS.replace("  ldr r1, [r4]\n", "  ldr r1, =0xA5C33C5A\n  str r1, [r4]\n  ldr r1, [r4]\n").replace("  movs r1, #'!'\n",
                                                                                     "  add r1, r1, #'0'\n")
        for addr in (0x40110004, 0x01000000, 0x01020000):
            with self.subTest(addr=hex(addr)):
                rc, log = run_script(body % addr, "0.004s quit\n")
                self.assertIn("uart1> 0", log)
                self.assertIn("mailbox-pd-high-off" if addr >> 24 == 0x40 else "highram-no-power", log)
                self.assertNotIn("reset (watchdog)", log)

    def test_watchdog_and_a_hung_bus(self):
        """an access that hangs (--no-power hang) with the watchdog running: it ends it, or as --bus-hang says"""
        for addr, mode, resets in ((0x40110004, None, True), (0x01000000, None, True), (0x40110004, "watchdog", True),
                                   (0x01000000, "hold", False), (0x40110004, "hold", False)):
            with self.subTest(addr=hex(addr), mode=mode):
                rc, log = run_script(HUNG_BUS % addr, "0.3s quit\n", extra=["--no-power", "hang", *(["--bus-hang", mode] if mode else [])])
                self.assertIn("uart1> S", log)
                self.assertNotIn("uart1> !", log)
                self.assertEqual("system reset (watchdog)" in log, resets)
                self.assertEqual("the hung bus access holds it off" in log, not resets)
        rc, log = run_script(HUNG_BUS % 0x40110004, "0.1s reset\n0.3s quit\n", extra=["--no-power", "hang", "--bus-hang", "hold"])
        self.assertEqual(log.count("uart1> S"), 2)           # a reset from outside ends it
        self.assertEqual(log.count("the hung bus access holds it off"), 2)


# brings the microSD card up at 400 kHz, reads its first two sectors twice with CMD18, each time sending a line: the
# error bits of RINTSTS (EBE, SBE, DRTO, DCRC), the words received and their sum, in hexadecimal
SD_READS = """
  ldr r4, =0x60020000          @ SD/MMC host
  ldr r5, =0x400B0000          @ UART1
  ldr r0, =0x40180000          @ CRU: its clock from the 24 MHz oscillator
  ldr r1, =0x009F0080
  str r1, [r0, #0x30]
  movs r1, #1
  str r1, [r4, #0x04]          @ card power
  movs r1, #30
  str r1, [r4, #0x08]          @ / 60
  movs r1, #1
  str r1, [r4, #0x10]
  ldr r0, =0x80200000          @ take the clock settings over
  str r0, [r4, #0x2C]
1:ldr r1, [r4, #0x2C]
  cmp r1, #0
  bmi 1b
  mvn r1, #0
  str r1, [r4, #0x14]
  ldr r0, =0xA0008000          @ CMD0
  movs r1, #0
  bl cmd
  ldr r0, =0xA0002148          @ CMD8
  ldr r1, =0x1AA
  bl cmd
2:ldr r0, =0xA0002177          @ CMD55, ACMD41 until ready
  movs r1, #0
  bl cmd
  ldr r0, =0xA0002069
  ldr r1, =0x40300000
  bl cmd
  cmp r0, #0
  bpl 2b
  ldr r0, =0xA00021C2          @ CMD2
  movs r1, #0
  bl cmd
  ldr r0, =0xA0002143          @ CMD3
  movs r1, #0
  bl cmd
  lsrs r1, r0, #16
  lsls r1, r1, #16
  ldr r0, =0xA0002147          @ CMD7
  bl cmd
  movs r6, #2
3:mov r1, #512
  str r1, [r4, #0x1C]
  lsls r1, r1, #1
  str r1, [r4, #0x20]
  ldr r0, =0xA0002352          @ CMD18
  movs r1, #0
  bl cmd
  movs r7, #0                  @ words
  mov r8, #0                   @ sum
4:ldr r2, [r4, #0x44]
5:ldr r0, [r4, #0x48]          @ STATUS: words in the FIFO
  ubfx r0, r0, #17, #13
  cbz r0, 6f
  ldr r0, [r4, #0x200]
  add r8, r8, r0
  adds r7, #1
  b 5b
6:tst r2, #8                   @ data transfer over
  beq 4b
  movw r0, #0xA280
  and r0, r0, r2
  bl hex
  mov r0, r7
  bl hex
  mov r0, r8
  bl hex
  movs r0, #10
  str r0, [r5]
  ldr r0, =0xA000414C          @ CMD12
  movs r1, #0
  bl cmd
  subs r6, #1
  bne 3b
  b .
cmd:                           @ r0 = CMD, r1 = argument; r0 = first response word
  mvn r2, #0
  str r2, [r4, #0x44]
  str r1, [r4, #0x28]
  str r0, [r4, #0x2C]
7:ldr r2, [r4, #0x44]
  tst r2, #4
  beq 7b
  ldr r0, [r4, #0x30]
  bx lr
hex:                           @ r0 as 8 digits and a space
  movs r3, #8
8:lsrs r1, r0, #28
  cmp r1, #10
  ite lo
  addlo r1, #'0'
  addhs r1, #'A' - 10
  str r1, [r5]
  lsls r0, r0, #4
  subs r3, #1
  bne 8b
  movs r1, #' '
  str r1, [r5]
9:ldr r1, [r5, #0x7C]          @ USR: until sent
  tst r1, #1
  bne 9b
  bx lr
"""

# SD_WRITES with a CMD0 right after the last words instead of the wait for the programming: then whether the host still
# sees the card busy
def sd_abort(how):
    head, rest = SD_WRITES.split("  ldr r9, =0x400E0000\n", 1)
    return head + how + '''  ldr r0, [r4, #0x48]
  ubfx r0, r0, #9, #1
  bl hex
  movs r0, #10
  str r0, [r5]
  b .
''' + rest[rest.index("cmd:  "):]


# the same card, then six writes of 2 and 1 sectors in turn: the time from the empty FIFO to the end of the programming,
# in timer ticks
SD_WRITES = """
  ldr r4, =0x60020000          @ SD/MMC host
  ldr r5, =0x400B0000          @ UART1
  ldr r0, =0x40180000          @ CRU: its clock from the 24 MHz oscillator
  ldr r1, =0x009F0080
  str r1, [r0, #0x30]
  movs r1, #1
  str r1, [r4, #0x04]          @ card power
  movs r1, #30
  str r1, [r4, #0x08]          @ / 60
  movs r1, #1
  str r1, [r4, #0x10]
  ldr r0, =0x80200000          @ take the clock settings over
  str r0, [r4, #0x2C]
1:ldr r1, [r4, #0x2C]
  cmp r1, #0
  bmi 1b
  mvn r1, #0
  str r1, [r4, #0x14]
  ldr r0, =0xA0008000          @ CMD0
  movs r1, #0
  bl cmd
  ldr r0, =0xA0002148          @ CMD8
  ldr r1, =0x1AA
  bl cmd
2:ldr r0, =0xA0002177          @ CMD55, ACMD41 until ready
  movs r1, #0
  bl cmd
  ldr r0, =0xA0002069
  ldr r1, =0x40300000
  bl cmd
  cmp r0, #0
  bpl 2b
  ldr r0, =0xA00021C2          @ CMD2
  movs r1, #0
  bl cmd
  ldr r0, =0xA0002143          @ CMD3
  movs r1, #0
  bl cmd
  lsrs r1, r0, #16
  lsls r1, r1, #16
  ldr r0, =0xA0002147          @ CMD7
  bl cmd
  mov r1, #512
  str r1, [r4, #0x1C]
  ldr r0, =0x400E0000          @ TIMER channel 0, free running from the 24 MHz oscillator
  ldr r1, =0xFFFFFFFF
  str r1, [r0]
  movs r1, #1
  str r1, [r0, #0x10]
  movs r6, #6                  @ six writes of 1, 2, 1, 2 ... sectors
3:and r8, r6, #1
  rsb r8, r8, #2
  lsl r1, r8, #9
  str r1, [r4, #0x20]
  movs r7, #0
  lsl r8, r8, #7               @ words
  ldr r0, =0xA0002759          @ CMD25
  movs r1, #0
  bl cmd
4:ldr r0, [r4, #0x48]
  tst r0, #8                   @ FIFO full
  bne 4b
  str r7, [r4, #0x200]
  adds r7, #1
  cmp r7, r8
  bne 4b
5:ldr r0, [r4, #0x48]          @ until the FIFO is empty: the last words are on their way
  tst r0, #4
  beq 5b
  ldr r9, =0x400E0000
  ldr r9, [r9, #0x08]
6:ldr r0, [r4, #0x44]
  tst r0, #8                   @ data transfer over: the card has programmed
  beq 6b
  ldr r0, =0x400E0000
  ldr r0, [r0, #0x08]
  sub r0, r9, r0
  bl hex
  movs r0, #10
  str r0, [r5]
  ldr r0, =0xA000414C          @ CMD12
  movs r1, #0
  bl cmd
  subs r6, #1
  bne 3b
  b .
cmd:                           @ r0 = CMD, r1 = argument; r0 = first response word
  mvn r2, #0
  str r2, [r4, #0x44]
  str r1, [r4, #0x28]
  str r0, [r4, #0x2C]
7:ldr r2, [r4, #0x44]
  tst r2, #4
  beq 7b
  ldr r0, [r4, #0x30]
  bx lr
hex:                           @ r0 as 8 digits and a space
  movs r3, #8
8:lsrs r1, r0, #28
  cmp r1, #10
  ite lo
  addlo r1, #'0'
  addhs r1, #'A' - 10
  str r1, [r5]
  lsls r0, r0, #4
  subs r3, #1
  bne 8b
  movs r1, #' '
  str r1, [r5]
9:ldr r1, [r5, #0x7C]          @ USR: until sent
  tst r1, #1
  bne 9b
  bx lr
"""


@unittest.skipUnless(asm.TOOLS and HAVE_EMU, "binutils or build/ap30emu missing")
class SdFaults(unittest.TestCase):
    def reads(self, script):
        rc, log = run_script(SD_READS, script + "0.5s quit\n", "0.6s", ["--microsd"])
        self.assertNotIn("HARDWARE", log)
        r = [tuple(int(x, 16) for x in l.split()) for l in re.findall(r"uart1> ((?:[0-9A-F]{8} ?){3})", log)]
        self.assertEqual(len(r), 2, log)
        return r

    def test_damaged_and_missing_blocks(self):
        good = self.reads("")
        total = good[0][2]
        self.assertEqual(good, [(0, 256, total)] * 2)
        self.assertNotEqual(total, 0)
        bad = self.reads("0s microsd bad_crc\n")              # DCRC, all data there, some of it wrong
        self.assertEqual((bad[0][:2], bad[1]), ((0x80, 256), good[1]))
        self.assertNotEqual(bad[0][2], total)
        bad = self.reads("0s microsd bad_crc 3\n")            # both blocks of the first read, one of the second
        self.assertEqual([x[:2] for x in bad], [(0x80, 256)] * 2)
        self.assertEqual(self.reads("0s microsd no_start 1\n"), [(0x2000, 0, 0), good[1]])
        self.assertEqual(self.reads("0s microsd no_start 9\n0s microsd no_start 0\n"), good)

    def test_second_card(self):
        """`microsd swap` puts the --second-microsd card in, when the slot is empty; a saved state remembers which."""
        with tempfile.TemporaryDirectory() as d:
            a, b, st = (os.path.join(d, n) for n in ("a.img", "b.img", "s.state"))
            for path, byte in ((a, 1), (b, 2)):
                with open(path, "wb") as f:
                    f.write(bytes([byte]) * (1 << 20))
            both = ["--sd", a, "--second-microsd", b]
            swap = "0s microsd off\n0s microsd swap\n0s microsd on\n"
            word = lambda log: [int(x, 16) for x in re.findall(r"uart1> 00000000 00000100 ([0-9A-F]{8})", log)]
            one, two = [n * 0x01010101 * 256 & 0xFFFFFFFF for n in (1, 2)]
            self.assertEqual(word(run_script(SD_READS, "0.5s quit\n", "0.6s", both)[1]), [one] * 2)
            self.assertEqual(word(run_script(SD_READS, swap + "0.5s quit\n", "0.6s", both)[1]), [two] * 2)
            log = run_script(SD_READS, "0s microsd swap\n0.5s quit\n", "0.6s", both)[1]
            self.assertIn("microsd swap needs", log)          # a card is in
            self.assertEqual(word(log), [one] * 2)
            _, log = run_script(SD_READS, swap, "0.6s", both + ["--save-state", "0.001s:" + st])
            _, again = run_script(SD_READS, "0.5s quit\n", "0.6s", both + ["--load-state", st])
            self.assertEqual(word(again)[-1:], word(log)[-1:])
            self.assertEqual(word(log)[-1], two)

    def test_persist_folder(self):
        """--persist makes the folder; one that can't be used is refused before the run, not after it."""
        with tempfile.TemporaryDirectory() as d:
            new, taken = os.path.join(d, "a", "b"), os.path.join(d, "file")
            open(taken, "w").close()
            rc, log = run_script(SD_READS, "", "0.01s", ["--microsd", "--persist", new])
            self.assertEqual(rc, 0, log)
            self.assertIn("internal.cow", os.listdir(new))
            self.assertEqual(run_script(SD_READS, "", "0.01s", ["--microsd", "--persist", new])[0], 0)
            for bad in (taken, os.path.join(taken, "x")):
                rc, log = run_script(SD_READS, "", "0.01s", ["--persist", bad])
                self.assertEqual(rc, 1)
                self.assertIn("--persist: cannot use the folder", log)
                self.assertNotIn("coreA", log)

    def writes(self, *extra, script=""):
        """how long the card programs after each of SD_WRITES' writes, in us beyond the first run's shortest"""
        rc, log = run_script(SD_WRITES, script + "1.4s quit\n", "1.5s", ["--microsd", *extra])
        self.assertNotIn("HARDWARE", log)
        t = [int(x, 16) / 24 for x in re.findall(r"uart1> ([0-9A-F]{8})", log)]
        self.assertEqual(len(t), 6, log)
        return t

    def test_write_times(self):
        base = self.writes("--sd-write-busy", "0")
        def busy(*extra, script=""):
            return [round((x - y) / 10) * 10 for x, y in zip(self.writes(*extra, script=script), base)]
        self.assertEqual(busy(), [950] * 6)                   # the default, MUNIX T25
        self.assertEqual(busy("--sd-write-busy", "300+50"), [400, 350] * 3)
        self.assertEqual(busy("--sd-write-busy", "300:20000:3"), [300, 300, 20000] * 2)
        some = busy("--sd-write-busy", "300:20000:2:7")       # at random: repeats exactly, and not every second one
        self.assertEqual(some, busy("--sd-write-busy", "300:20000:2:7"))
        self.assertEqual(set(some), {300, 20000})
        self.assertNotIn(some, ([300, 20000] * 3, [20000, 300] * 3))
        self.assertEqual(busy(script="0s microsd write_pause 95ms\n"), [95000] + [950] * 5)
        self.assertEqual(busy(script="0s internal write_pause 95ms\n"), [950] * 6)

    def test_ending_a_write_early_warns_or_loses_the_data(self):
        wait = "  mov r0, #4000\n9:subs r0, #1\n  bne 9b\n"         # the last block has reached the card
        cmd0 = wait + "  ldr r0, =0xA0008000\n  movs r1, #0\n  bl cmd\n" + wait.replace("9", "5")
        off = wait + "  movs r0, #0\n  str r0, [r4, #0x04]\n"
        for how, name in (cmd0, "CMD0"), (off, "power off"):
            rc, log = run_script(sd_abort(how), "", "0.1s", ["--microsd"])
            self.assertIn("sdmmc: %s while the card still programs sectors 0 to 1" % name, log)
            self.assertIn("uart1> 00000000", log)               # the card let go of DAT0
            self.assertNotIn("can't be read", log)
            rc, log = run_script(sd_abort(how), "", "0.1s", ["--microsd", "--sd-write-abort", "lose"])
            self.assertIn("sectors 0 to 1 can't be read until they are written again", log)
            rc, log = run_script(sd_abort(how), "", "0.1s", ["--microsd", "--sd-write-busy", "0"])
            self.assertNotIn("still programs", log)
        self.assertIn("keep or lose", run_script(SD_WRITES, "", "0.01s", ["--sd-write-abort", "x"])[1])

    def test_bad_write_times_are_refused(self):
        for opt in ("--sd-write-busy", "--internal-write-busy"):
            for v in ("", "x", "-1", "300+", "300:", "300:5", "300:5:0", "300:5:2:0", "300:5:2:1:1", "1000001", "300x"):
                rc, log = run_script(SD_WRITES, "", "0.01s", [opt, v])
                self.assertEqual(rc, 1, v)
                self.assertIn(opt, log)
        for word in ("", "0ms", "x", "11s"):
            rc, log = run_script(SD_WRITES, "0s microsd write_pause %s\n" % word, "0.01s", ["--microsd"])
            self.assertNotEqual(rc, 0)
            self.assertIn("not understood", log)

    def test_unreadable_lost_and_read_only(self):
        rc, log = run_script(SD_READS, "0s microsd unreadable 1\n0s internal write_fails 2\n0s microsd read_only\n0s microsd read_only off\n", "0.2s", ["--microsd"])
        self.assertIn("sdmmc: sector 1 can't be read", log)
        self.assertIn("2 of the writes to the internal flash to fail never came", log)
        rc, log = run_script(SD_READS, "0s microsd unreadable next\n", "0.2s", ["--microsd"])
        self.assertIn("sdmmc: sector 0 can't be read", log)
        self.assertNotIn("never came", log)
        rc, log = run_script(SD_READS, "0s microsd read_fails\n0s internal read_fails 3\n", "0.2s", ["--microsd"])
        self.assertIn("sdmmc: sector 0 can't be read", log)
        self.assertIn("3 of the reads from the internal flash to fail never came", log)
        self.assertEqual(self.reads("0s microsd unreadable 0-9\n0s microsd unreadable next 5\n0s microsd unreadable none\n"), self.reads(""))
        for bad in ("unreadable", "unreadable 5-4", "unreadable 0-256", "unreadable x", "unreadable -1", "unreadable next x", "unreadable next 1 2",
                    "unreadable 5 6", "write_fails x", "write_fails 1 2", "read_fails x", "read_fails 1 2", "read_only on", "read_only off 1"):
            rc, log = run_script(SD_READS, "0s microsd %s\n" % bad, "0.01s", ["--microsd"])
            self.assertNotEqual(rc, 0, bad)
            self.assertIn("not understood", log)

    def test_bad_counts_are_refused(self):
        for word in ("x", "-1", "3x"):
            rc, log = run_script(SD_READS, "0s microsd bad_crc %s\n" % word, "0.01s", ["--microsd"])
            self.assertNotEqual(rc, 0)
            self.assertIn("not understood", log)


# a program whose picture depends on exactly how far it got: pixels from a running counter, read back through the
# TIMER (an APB peripheral with its own clock), in an endless RAMWR stream
STATE_DRAW = SOC_PRE + DRAIN + """
  movs r1, #2
  str r1, [r5]                 @ two-phase pixels
  ldr r4, =0x400E0000          @ TIMER channel 0
  ldr r1, =0xFFFFFFFF
  str r1, [r4]                 @ load count
  movs r1, #1
  str r1, [r4, #0x10]          @ enable, free running
  movs r6, #0
4:
  ldr r2, [r4, #0x08]          @ current value
  add r6, r6, r2, lsr #7
  adds r6, #1
  str r6, [r5, #0x2C]          @ one pixel
  b 4b
"""


@unittest.skipUnless(asm.TOOLS and HAVE_EMU, "binutils or build/ap30emu missing")
class SaveStates(unittest.TestCase):
    def test_load_continues_identically(self):
        with tempfile.TemporaryDirectory() as d:
            img, st = os.path.join(d, "t.img"), os.path.join(d, "s.state")
            with open(img, "wb") as f:
                f.write(mkfw.image(STATE_DRAW))
            def go(*args):
                png = os.path.join(d, "%d.png" % len(os.listdir(d)))
                p = subprocess.run([*EMU, img, "--headless", "--dump-on-exit", png] + list(args),
                                   capture_output=True, text=True, timeout=120)
                if not os.path.exists(png):
                    return p, None
                with open(png, "rb") as f:
                    return p, f.read()
            p1, a = go("--until", "0.3s", "--save-state", "0.15s:" + st)
            self.assertIn("state saved", p1.stderr)
            p2, b = go("--until", "0.15s", "--load-state", st)
            self.assertIn("state loaded", p2.stderr)
            self.assertEqual(a, b, "the picture after loading")
            counts = [re.findall(r"core[AB]: .* (\d+) instructions", p.stderr) for p in (p1, p2)]
            self.assertTrue(counts[0] and counts[0] == counts[1], counts)
            p3, _ = go("--until", "0.1s", "--load-state", os.path.join(d, "missing.state"))
            self.assertNotEqual(p3.returncode, 0)

    def test_gif_recording(self):
        with tempfile.TemporaryDirectory() as d:
            img, gif = os.path.join(d, "t.img"), os.path.join(d, "t.gif")
            with open(img, "wb") as f:
                f.write(mkfw.image(STATE_DRAW))
            p = subprocess.run([*EMU, img, "--headless", "--until", "0.2s", "--gif", gif], capture_output=True,
                               text=True, timeout=120)
            with open(gif, "rb") as f:
                data = f.read()
            self.assertEqual(p.returncode, 0, p.stderr)
            self.assertTrue(data.startswith(b"GIF89a") and data.endswith(b"\x3b"))
            # one graphic control extension + image descriptor per frame: 25 per emulated second from the start
            self.assertGreaterEqual(data.count(b"\x21\xf9\x04\x04"), 5)
            self.assertIn(": 6 frames", p.stderr)              # 0, 40, ... 200 ms


# the charger's status pin (GPIO2_3) and the USB status bits (GRF 0xE8), printed as two digits on UART1 at every change
CHARGER_PRINT = """
  ldr r0, =0x50030050
  ldr r1, =0x500100e8
  ldr r5, =0x400B0000
  mov r7, #-1
1:ldr r2, [r0]
  ubfx r2, r2, #3, #1
  ldr r3, [r1]
  and r3, r3, #15
  ldr r4, [r0]                 @ both from before or after a change
  ubfx r4, r4, #3, #1
  cmp r4, r2
  bne 1b
  orr r6, r2, r3, lsl #4
  cmp r6, r7
  beq 1b
  mov r7, r6
  adds r2, #'0'
  str r2, [r5]
  cmp r3, #10
  ite lo
  addlo r3, #'0'
  addhs r3, #('a' - 10)
  str r3, [r5]
  movs r3, #10
  str r3, [r5]
  b 1b
"""

# SAR-ADC channel 0 (battery), printed as three hex digits on UART1 whenever the code changes
BATTERY_PRINT = """
  ldr r4, =0x400D0000          @ SAR-ADC
  ldr r5, =0x400B0000          @ UART1
  ldr r7, =0xFFFF              @ last code printed
1:movs r1, #0x18
  str r1, [r4, #8]             @ channel 0, power, start
2:ldr r1, [r4, #4]
  lsls r1, r1, #31
  bne 2b                       @ busy
  ldr r6, [r4]
  cmp r6, r7
  beq 1b
  mov r7, r6
  movs r2, #8
3:lsr r1, r6, r2
  and r1, r1, #15
  cmp r1, #10
  ite lo
  addlo r1, #'0'
  addhs r1, #('a' - 10)
  str r1, [r5]
  subs r2, #4
  bpl 3b
  movs r1, #10
  str r1, [r5]
  b 1b
"""


# both cores spin for good: core B gets a vector table and a `b .` in HIGHRAM0 (its address 0) and is released
TWO_CORES_SPIN = """
  ldr r4, =0x01000000          @ HIGHRAM0 = core B's address 0
  ldr r1, =0x00010000
  str r1, [r4]                 @ initial SP
  ldr r1, =0x00000101
  str r1, [r4, #4]             @ reset vector: 0x100, Thumb
  ldr r1, =0xE7FEE7FE
  str r1, [r4, #0x100]         @ b .
  ldr r4, =0x40180000          @ CRU
  ldr r1, =0x00040000
  str r1, [r4, #0xCC]          @ SOFTRST3 bit 2 = 0: release core B
1:adds r0, #1
  b 1b
"""


# core B stores 0xAB at its address 0x40 (HIGHRAM0 through the alias at 0); core A writes a TIMER register
WATCH_ALIAS = """
  ldr r4, =0x01000000          @ HIGHRAM0 = core B's address 0
  ldr r1, =0x00010000
  str r1, [r4]                 @ initial SP
  ldr r1, =0x00000101
  str r1, [r4, #4]             @ reset vector: 0x100, Thumb
  ldr r1, =0x20AB2140          @ movs r1, #0x40 ; movs r0, #0xAB
  str r1, [r4, #0x100]
  ldr r1, =0xE7FE6008          @ str r0, [r1] ; b .
  str r1, [r4, #0x104]
  ldr r4, =0x40180000          @ CRU
  ldr r1, =0x00040000
  str r1, [r4, #0xCC]          @ SOFTRST3 bit 2 = 0: release core B
  ldr r4, =0x400E0000          @ TIMER channel 0
  ldr r1, =0x12345678
  str r1, [r4]                 @ load count
1:b 1b
"""


# loads of several registers with SYSRAM0's extra response cycle on
WATCH_TIMING = """
  ldr r4, =0x50010000          @ GRF
  ldr r1, =0x10001000
  str r1, [r4, #0xC4]          @ GRF_INTER_CON0 bit 12: one more response cycle for SYSRAM0
  ldr r0, =0x03020000
1:ldmia r0, {r1, r2, r3, r5}
  push {r1, r2, r3}
  pop {r1, r2, r3}
  ldmdb r0, {r1, r2}
  b 1b
"""


@unittest.skipUnless(asm.TOOLS and HAVE_EMU, "binutils or build/ap30emu missing")
class Watch(unittest.TestCase):
    def test_watching_does_not_change_the_timing(self):
        with tempfile.TemporaryDirectory() as d:
            img = os.path.join(d, "t.img")
            with open(img, "wb") as f:
                f.write(mkfw.image(WATCH_TIMING))
            counts = []
            for args in ([], ["--no-jit"], ["--watch", "0x03080000"], ["--watch", "0x03080000", "--no-jit"]):
                p = subprocess.run([*EMU, img, "--headless", "--until", "0.02s"] + args, capture_output=True, text=True,
                                   timeout=120)
                counts.append(re.findall(r"coreA: .* (\d+) instructions", p.stderr))
            self.assertTrue(counts[0] and all(c == counts[0] for c in counts), counts)

    def test_alias_store_and_device_register(self):
        with tempfile.TemporaryDirectory() as d:
            img = os.path.join(d, "t.img")
            with open(img, "wb") as f:
                f.write(mkfw.image(WATCH_ALIAS))
            for w in ("0x01000040", "0x40"):         # HIGHRAM0's own address, or core B's alias of it
                p = subprocess.run([*EMU, img, "--headless", "--until", "0.02s", "--watch", w + ",0x400E0000"],
                                   capture_output=True, text=True, timeout=120)
                self.assertRegex(p.stderr, r"coreB: watch 0x%08x: 0x00000000 -> 0x000000ab by pc 0x00000104 "
                                           r"lr 0x[0-9a-f]{8}( \(store at 0x00000040\))?\n" % int(w, 16))
                self.assertEqual(w == "0x01000040", "(store at 0x00000040)" in p.stderr)
                self.assertRegex(p.stderr, r"coreA: watch 0x400e0000: \S+ write32 of 0x12345678 at 0x400e0000 by pc")


@unittest.skipUnless(asm.TOOLS and HAVE_EMU, "binutils or build/ap30emu missing")
class Profile(unittest.TestCase):
    def test_samples_do_not_depend_on_the_quantum(self):
        # one sample per 997 cycles of running, whatever the slice length: with both cores running the default
        # quantum gives slices of ~50 cycles; a sample per slice once counted every core as busy ~20 times over
        counts = []
        with tempfile.TemporaryDirectory() as d:
            img, prof = os.path.join(d, "t.img"), os.path.join(d, "p.txt")
            with open(img, "wb") as f:
                f.write(mkfw.image(TWO_CORES_SPIN))
            for q in ([], ["--quantum", "100us"]):
                p = subprocess.run([*EMU, img, "--headless", "--until", "0.05s", "--profile", prof] + q,
                                   capture_output=True, text=True, timeout=120)
                self.assertIn("coreB: released from reset", p.stderr)
                with open(prof) as f:
                    cores = [line.split()[0] for line in f]
                counts.append((cores.count("0"), cores.count("1")))
        (a1, b1), (a2, b2) = counts
        self.assertGreater(b1, 1000, counts)
        for x, y in ((a1, a2), (b1, b2)):
            self.assertLess(abs(x - y), max(x, y) * 0.01 + 2, counts)


def c_body(path):
    """a C test firmware as the body of a test image: compiled to assembly, entered through main()"""
    r = subprocess.run(["arm-none-eabi-gcc", "-mcpu=cortex-m3", "-mthumb", "-Os", "-ffreestanding", "-fno-builtin",
                        "-fno-tree-loop-distribute-patterns", "-Wall", "-Wextra", "-Werror", "-S", "-o", "-", path],
                       capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError(r.stderr)
    return "  bl main\n  b .\n" + r.stdout


HAVE_GCC = shutil.which("arm-none-eabi-gcc") is not None


@unittest.skipUnless(asm.TOOLS and HAVE_GCC and HAVE_EMU, "arm-none-eabi-gcc or build/ap30emu missing")
class SoftResets(unittest.TestCase):
    def test_a_block_held_in_reset_loses_its_state_and_stores(self):
        # CRU SOFTRST: registers at their reset values while the bit is set, a store then is lost and logged,
        # the other timer channel runs on, a DMA copy stops for good, a channel on I2S1's request line waits for
        # DMACR.TDE; the same in a run from a state saved while the DMA controller was held
        body = c_body(os.path.join(os.path.dirname(os.path.abspath(__file__)), "softrst.c"))
        with tempfile.TemporaryDirectory() as d:
            img, st = os.path.join(d, "t.img"), os.path.join(d, "s.state")
            with open(img, "wb") as f:
                f.write(mkfw.image(body))
            def go(*args):
                p = subprocess.run([*EMU, img, "--headless", "--watch", "0x03080000"] + list(args), capture_output=True,
                                   text=True, timeout=120)
                self.assertEqual(p.returncode, 0, p.stderr[-2000:])
                results = re.findall(r"watch 0x03080000: 0x\w+ -> (0x\w+)", p.stderr)
                self.assertEqual(results[-1:], ["0x00000001"], p.stderr[-3000:])
                return p.stderr
            log = go("--until", "60ms", "--save-state", "10ms:" + st)
            for name in ("i2s0", "i2s1", "spi0", "uart1", "dmac1", "timer0", "timer1", "pwm0", "pwm1", "i2c0", "wdt",
                         "gpio1", "usb"):
                self.assertIn("%s: held in reset" % name, log)
            self.assertNotIn("HARDWARE", log)
            again = go("--until", "50ms", "--load-state", st)
            counts = [re.findall(r"coreA: .* (\d+) instructions", x) for x in (log, again)]
            self.assertTrue(counts[0] and counts[0] == counts[1], counts)


@unittest.skipUnless(asm.TOOLS and HAVE_GCC and HAVE_EMU, "arm-none-eabi-gcc or build/ap30emu missing")
class DmaStuck(unittest.TestCase):
    def run_emu(self, d, script, *args, firmware="dmastuck.c"):
        img, sc = os.path.join(d, "t.img"), os.path.join(d, "s.txt")
        with open(img, "wb") as f:
            f.write(mkfw.image(c_body(os.path.join(os.path.dirname(os.path.abspath(__file__)), firmware))))
        with open(sc, "w") as f:
            f.write(script)
        return subprocess.run([*EMU, img, "--headless", "--watch", "0x03080000", "--input", sc, *args], capture_output=True, text=True, timeout=60)

    def test_a_channel_that_does_not_stop(self):
        lines = "5ms dmac1 3 stuck suspend 5ms\n15ms dmac1 3 stuck disable 5ms\n25ms dmac1 3 stuck\n"
        with tempfile.TemporaryDirectory() as d:
            st = os.path.join(d, "s.state")
            for args in ["--until", "60ms", "--save-state", "17ms:" + st], ["--until", "43ms", "--load-state", st]:
                # after loading, script times count from the state's
                p = self.run_emu(d, lines if "--save-state" in args else "8ms dmac1 3 stuck both\n", *args)
                self.assertEqual(p.returncode, 0, p.stderr[-2000:])
                self.assertEqual(re.findall(r"watch 0x03080000: 0x\w+ -> (0x\w+)", p.stderr)[-1:], ["0x00000001"], p.stderr[-3000:])
                self.assertIn("dmac1 ch3: disabled, but it is stuck and runs on", p.stderr)

    def test_lost_and_false_interrupts_a_stall_and_a_silent_chip(self):
        lines = "5ms irq dmac1 lose 2\n11ms irq 6 raise\n15ms dmac1 0 stall 5ms\n25ms dmac1 0 stall\n35ms i2c0 nak 2\n39ms dmac1 0 stall 1us\n40ms irq dmac1 late 3ms 3\n"
        with tempfile.TemporaryDirectory() as d:
            st = os.path.join(d, "s.state")
            # saved between the two lost ones: the second gets lost after loading, too
            for script, *args in [lines, "--until", "60ms", "--save-state", "8ms:" + st], \
                    ["3ms irq dmac1 raise\n7ms dmac1 0 stall 5ms\n17ms dmac1 0 stall\n27ms i2c0 nak 2\n31ms dmac1 0 stall 1us\n32ms irq dmac1 late 3ms 3\n",
                     "--until", "52ms", "--load-state", st]:
                for engine in ["--no-jit"], ["--jit-hot", "1"]:
                    p = self.run_emu(d, script, *args, *engine, firmware="faults.c")
                    self.assertEqual(p.returncode, 0, p.stderr[-2000:])
                    self.assertEqual(re.findall(r"watch 0x03080000: 0x\w+ -> (0x\w+)", p.stderr)[-1:], ["0x00000001"], p.stderr[-3000:])
                    self.assertEqual(p.stderr.count("interrupt 6 lost"), 2 if "--save-state" in args else 1)
                    self.assertEqual(p.stderr.count("address 0x51 gets no answer"), 2)
                    self.assertEqual((p.stderr.count("3.000 ms late, as"), p.stderr.count("the late interrupt 6 arrives")), (3, 2))
            # saved while one is on its way
            self.run_emu(d, lines, "--until", "43ms", "--save-state", "42ms:" + st, firmware="faults.c")
            p = self.run_emu(d, "17ms quit\n", "--load-state", st, firmware="faults.c")
            self.assertEqual(re.findall(r"watch 0x03080000: 0x\w+ -> (0x\w+)", p.stderr)[-1:], ["0x00000001"], p.stderr[-3000:])
            self.assertEqual(p.stderr.count("the late interrupt 6 arrives"), 2)

    def test_hifiacc_stalls_once_or_always(self):
        want = {"0s hifiacc stall 3\n": "0x00000004", "0s hifiacc stall 3 always\n": "0x0000000c", "0s hifiacc stall 9\n": "0x00000000", "": "0x00000000"}
        with tempfile.TemporaryDirectory() as d:
            for script, stalled in want.items():
                for engine in ["--no-jit"], ["--jit-hot", "1"]:
                    p = self.run_emu(d, script, "--until", "10ms", *engine, firmware="hifistall.c")
                    self.assertEqual(p.returncode, 0, p.stderr[-2000:])
                    self.assertEqual(re.findall(r"watch 0x03080000: 0x\w+ -> (0x\w+)", p.stderr)[-1:], ["0x80000000"], p.stderr[-3000:])
                    self.assertEqual(re.findall(r"uart0> stalled (0x\w+)", p.stderr), [stalled], p.stderr[-3000:])
                    self.assertEqual("stall never came: there were 4" in p.stderr, "9" in script)
                    self.assertEqual(p.stderr.count("as the script asked"), 1 if "3" in script else 0)

    def test_a_fault_that_never_came_true_is_named(self):
        with tempfile.TemporaryDirectory() as d:
            p = self.run_emu(d, "1ms irq dmac1 lose 3\n1ms i2c1 nak 2\n1ms irq usb lose 1\n2ms irq usb lose 0\n1ms irq adc late 1ms\n"
                             "1ms dac pdn_done never\n1ms dac xtal_ready late 5ms\n2ms dac xtal_ready normal\n", "--until", "3ms")
            self.assertIn("3 of the interrupts 6 to lose never came: no core has it enabled now", p.stderr)
            self.assertIn("2 of the addresses on I2C1 to leave unanswered never came", p.stderr)
            self.assertNotIn("interrupts 5 to lose", p.stderr)
            self.assertIn("1 of the interrupts 20 to delay never came", p.stderr)
            self.assertIn("the DAC's PDN_DONE to hold back never came", p.stderr)
            self.assertNotIn("XTAL_READY to hold back never came", p.stderr)

    def test_refused(self):
        with tempfile.TemporaryDirectory() as d:
            for bad in "dmac1 6 stuck", "dmac2 2 stuck", "dmac1 3", "dmac1 3 stuck hard", "dmac1 3 stuck both 0ms", "dmac1 3 stuck both 5ms now", "dmac1 33 stuck", \
                    "dmac1 3 stall both", "dmac1 3 stall 0ms", "irq 64 lose", "irq dmac3 lose", "irq 6", "irq 6 lose x", "irq 6 lose 1 2", "irq 6 raise 2", \
                    "irq 6 late", "irq 6 late 0ms", "irq 6 late 5x", "irq 6 late 5ms x", "irq 6 late 5ms 1 2", \
                    "irq -1 lose", "i2c3 nak", "i2c0", "i2c0 nak -1", "i2c0 ack", \
                    "hifiacc", "hifiacc stall", "hifiacc stall 0", "hifiacc stall x", "hifiacc stall 3 never", "hifiacc stall 3 always now", "hifiacc stop 3", \
                    "dac", "dac pdn_done", "dac volume never", "dac pdn_done late", "dac pdn_done late 0ms", "dac pdn_done never 5ms", "dac pdn_done late 5ms x":
                self.assertEqual(self.run_emu(d, "5ms " + bad + "\n", "--until", "1ms").returncode, 1, bad)


@unittest.skipUnless(asm.TOOLS and HAVE_GCC and HAVE_EMU, "arm-none-eabi-gcc or build/ap30emu missing")
class KeySignal(unittest.TestCase):
    """what the firmware sees of keys and wheel: (time in s, ADC code, Power, wheel A, wheel B) at every change"""

    def seen(self, d, script, *args):
        img, sc = os.path.join(d, "t.img"), os.path.join(d, "in.txt")
        with open(img, "wb") as f:
            f.write(mkfw.image(c_body(os.path.join(os.path.dirname(os.path.abspath(__file__)), "keys.c"))))
        with open(sc, "w") as f:
            f.write(script)
        p = subprocess.run([*EMU, img, "--headless", "--input", sc, "--watch", "0x03080000", *args], capture_output=True, text=True, timeout=120)
        self.assertEqual(p.returncode, 0, p.stderr[-2000:])
        return [(float(t), int(v, 16) & 0x3FF, int(v, 16) >> 16 & 1, int(v, 16) >> 17 & 1, int(v, 16) >> 18 & 1)
                for t, v in re.findall(r"\[ *([\d.]+)\].*watch 0x03080000: 0x\w+ -> (0x\w+)", p.stderr)]

    def test_the_voltage_settles(self):
        # MUNIX M5: ms from below 950 to the key's own range (half way to the next key's code); M5B: codes 20 ms after the press
        with tempfile.TemporaryDirectory() as d:
            for key, code, above, ms in ("up", 120, 180, 5), ("left", 241, 303, 8), ("down", 365, 426, 11), ("function", 488, 549, 13), ("play", 610, 671, 13):
                s = self.seen(d, "5ms press %s\n150ms release %s\n250ms quit\n" % (key, key))
                start, there = (next(t for t, c, *_ in s if t > 0.005 and c < n) for n in (950, above))
                self.assertAlmostEqual((there - start) * 1e3, ms, delta=2, msg=key)
                self.assertEqual(min(c for t, c, *_ in s if t > 0.005), code)
                back = next(t for t, c, *_ in s if t > 0.15 and c >= 950)
                self.assertTrue(0.015 < back - 0.15 < 0.04, back)
                self.assertGreater(s[-1][1], 1010)
            s = self.seen(d, "5ms press up\n40ms quit\n", "--set", "input.key_settle=0")
            self.assertEqual({c for _, c, *_ in s if c}, {1023, 120})

    def test_bounce_and_noise(self):
        with tempfile.TemporaryDirectory() as d:
            script = "5ms press power\n15ms wheel +2\n70ms release power\n90ms quit\n"
            clean = self.seen(d, script)
            self.assertEqual([sum(a[i] != b[i] for a, b in zip(clean, clean[1:])) for i in (2, 3, 4)], [2, 2, 2])
            worn = "--set", "input.key_bounce=4ms", "--set", "input.wheel_bounce=1ms"
            s = self.seen(d, script, *worn)
            self.assertEqual(s, self.seen(d, script, *worn, "--no-jit"))
            for i, least in (2, 6), (3, 6), (4, 6):
                changes = [b[0] for a, b in zip(s, s[1:]) if a[i] != b[i]]
                self.assertGreater(len(changes), least)
                self.assertEqual(s[-1][i], clean[-1][i])
            power = [b[0] for a, b in zip(s, s[1:]) if a[2] != b[2]]
            self.assertTrue(all(0.005 <= t < 0.0091 or 0.07 <= t < 0.0741 for t in power), power)
            s = [c for t, c, *_ in self.seen(d, "5ms press down\n200ms quit\n", "--set", "input.key_noise=6") if t > 0.15]
            self.assertEqual((min(s), max(s)), (359, 371))

    def test_a_state_saved_while_a_key_bounces(self):
        with tempfile.TemporaryDirectory() as d:
            st, worn = os.path.join(d, "s.state"), ("--set", "input.key_bounce=8ms", "--set", "input.key_noise=3")
            whole = self.seen(d, "5ms press left\n60ms quit\n", *worn, "--save-state", "8ms:" + st)
            rest = self.seen(d, "52ms quit\n", *worn, "--load-state", st)
            self.assertEqual([v[1:] for v in whole if v[0] > 0.0081][-200:], [v[1:] for v in rest][-200:])


@unittest.skipUnless(asm.TOOLS and HAVE_GCC and HAVE_EMU, "arm-none-eabi-gcc or build/ap30emu missing")
class ClockGates(unittest.TestCase):
    def test_a_block_without_its_clock(self):
        # CRU CLKGATE: stores to a block without its bus clock are lost, with a hardware warning; timer, watchdog and
        # DMA copy stand still and go on, the ADC does not convert; the same from a state saved while a timer stands
        body = c_body(os.path.join(os.path.dirname(os.path.abspath(__file__)), "clkgate.c"))
        with tempfile.TemporaryDirectory() as d:
            img, st = os.path.join(d, "t.img"), os.path.join(d, "s.state")
            with open(img, "wb") as f:
                f.write(mkfw.image(body))
            logs = []
            for args in (["--until", "60ms", "--save-state", "3ms:" + st], ["--until", "57ms", "--load-state", st]):
                p = subprocess.run([*EMU, img, "--headless", "--watch", "0x03080000"] + args, capture_output=True,
                                   text=True, timeout=120)
                self.assertEqual(p.returncode, 0, p.stderr[-2000:])
                results = re.findall(r"watch 0x03080000: 0x\w+ -> (0x\w+)", p.stderr)
                self.assertEqual(results[-1:], ["0x00000001"], p.stderr[-3000:])
                self.assertNotIn("system reset", p.stderr)
                logs.append(p.stderr)
        self.assertIn("HARDWARE: pwm0: its bus clock is off (CRU CLKGATE9 bit 0): the store of 0x00000037 to +0x004 is lost", logs[0])
        self.assertIn("HARDWARE: saradc: conversion started with its clock off", logs[0])
        counts = [re.findall(r"coreA: .* (\d+) instructions", x) for x in logs]
        self.assertTrue(counts[0] and counts[0] == counts[1], counts)


@unittest.skipUnless(asm.TOOLS and HAVE_GCC and HAVE_EMU, "arm-none-eabi-gcc or build/ap30emu missing")
class RomWrite(unittest.TestCase):
    def test_stores_to_the_boot_rom_are_ignored_unless_asked(self):
        # as MUNIX T31 found on the device; reads past the ROM and accesses to an unmapped address fault either way
        body = c_body(os.path.join(os.path.dirname(os.path.abspath(__file__)), "romwrite.c"))
        with tempfile.TemporaryDirectory() as d:
            img = os.path.join(d, "t.img")
            with open(img, "wb") as f:
                f.write(mkfw.image(body))
            for mode, want in (([], 0x100), (["--rom-write", "ignore"], 0x100), (["--rom-write", "fault"], 0x100 + 180)):
                counts = set()
                for engine in (["--no-jit"], ["--jit-hot", "1"]):
                    p = subprocess.run([*EMU, img, "--headless", "--until", "50ms", "--watch", "0x03080000"] + mode + engine,
                                       capture_output=True, text=True, timeout=120)
                    self.assertEqual(p.returncode, 0, p.stderr[-2000:])
                    results = re.findall(r"watch 0x03080000: 0x\w+ -> (0x\w+)", p.stderr)
                    self.assertEqual(results[-1:], ["0x%08x" % want], p.stderr[-3000:])
                    self.assertEqual("store of 0x5a5a to the boot ROM at 0x0000008c is ignored" in p.stderr, want == 0x100)
                    self.assertLess(p.stderr.count("to the boot ROM"), 25)
                    counts.add(re.search(r"coreA: .* (\d+) instructions", p.stderr).group(1))
                self.assertEqual(len(counts), 1)
            p = subprocess.run([*EMU, img, "--headless", "--rom-write", "no"], capture_output=True, text=True, timeout=60)
            self.assertEqual(p.returncode, 1)


@unittest.skipUnless(asm.TOOLS and HAVE_GCC and HAVE_EMU, "arm-none-eabi-gcc or build/ap30emu missing")
class Watchpoints(unittest.TestCase):
    def test_watchpoints_and_late_bus_faults_as_on_the_device(self):
        # as MUNIX T32 found on the device: 3 and 6 instructions behind a buffered store; then every option
        body = c_body(os.path.join(os.path.dirname(os.path.abspath(__file__)), "dwt.c"))
        with tempfile.TemporaryDirectory() as d:
            img = os.path.join(d, "t.img")
            with open(img, "wb") as f:
                f.write(mkfw.image(body))
            for mode, want, behind in (([], 0x100, 0x00030006), (["--dwt-delay", "0"], 0x100, 0x00010006),
                                       (["--late-bus-faults", "9"], 0x100, 0x0003000A),
                                       (["--late-bus-faults", "off"], 0x101, 0x00030000), (["--dwt", "off"], 0x200, None)):
                counts = set()
                for engine in (["--no-jit"], ["--jit-hot", "1"], []):
                    p = subprocess.run([*EMU, img, "--headless", "--until", "100ms", "--watch", "0x03080000,0x03080004"] + mode + engine,
                                       capture_output=True, text=True, timeout=120)
                    self.assertEqual(p.returncode, 0, p.stderr[-2000:])
                    last = dict(re.findall(r"watch (0x0308000[04]): 0x\w+ -> (0x\w+)", p.stderr))
                    self.assertEqual(last.get("0x03080000"), "0x%08x" % want, (mode, engine, p.stderr[-3000:]))
                    if behind is not None:
                        self.assertEqual(last.get("0x03080004"), "0x%08x" % behind, (mode, engine))
                        self.assertIn("coreA: watchpoint 0: store at 0x00000000 by pc 0x", p.stderr)
                    counts.add(re.search(r"coreA: .* (\d+) instructions", p.stderr).group(1))
                self.assertEqual(len(counts), 1)
            p = subprocess.run([*EMU, img, "--headless", "--until", "100ms", "--rom-write", "stop"], capture_output=True, text=True, timeout=60)
            self.assertEqual(p.returncode, 3)
            self.assertIn("stopped (--rom-write stop)", p.stderr)
            for bad in (["--dwt", "no"], ["--dwt-delay", "x"], ["--late-bus-faults", "-3"]):
                p = subprocess.run([*EMU, img, "--headless", *bad], capture_output=True, text=True, timeout=60)
                self.assertEqual(p.returncode, 1)


@unittest.skipUnless(asm.TOOLS and HAVE_GCC and HAVE_EMU, "arm-none-eabi-gcc or build/ap30emu missing")
class Breakpoints(unittest.TestCase):
    def test_breakpoint_unit_and_rom_table(self):
        body = c_body(os.path.join(os.path.dirname(os.path.abspath(__file__)), "fpb.c"))
        with tempfile.TemporaryDirectory() as d:
            img = os.path.join(d, "t.img")
            with open(img, "wb") as f:
                f.write(mkfw.image(body))
            counts = set()
            for mode in (["--no-jit"], ["--jit-hot", "1"], [], ["--dwt", "off"]):
                p = subprocess.run([*EMU, img, "--headless", "--until", "100ms", "--watch", "0x03080000"] + mode,
                                   capture_output=True, text=True, timeout=120)
                self.assertEqual(p.returncode, 0, p.stderr[-2000:])
                last = dict(re.findall(r"watch (0x03080000): 0x\w+ -> (0x\w+)", p.stderr))
                self.assertEqual(last.get("0x03080000"), "0x00000100", (mode, p.stderr[-3000:]))
                self.assertIn("while DebugMonitor is off or can't interrupt", p.stderr)
                self.assertIn("where the AP30 has no memory", p.stderr)
                counts.add(re.search(r"coreA: .* (\d+) instructions", p.stderr).group(1))
            self.assertEqual(len(counts), 1)


@unittest.skipUnless(asm.TOOLS and HAVE_GCC and HAVE_EMU, "arm-none-eabi-gcc or build/ap30emu missing")
class WarmReset(unittest.TestCase):
    def test_restart_as_on_an_ap30(self):
        """MUNIX T39: a SYSRESETREQ keeps the blocks and core B runs on; stores right after the APB divider changed are lost"""
        with tempfile.TemporaryDirectory() as d:
            img = os.path.join(d, "t.img")
            with open(img, "wb") as f:
                f.write(mkfw.image(c_body(os.path.join(os.path.dirname(os.path.abspath(__file__)), "restart.c"))))
            # bits 0 I2C0, 1 UART0, 2 core B counts, 3 core B held. Lost: bits 0, 1 the two stores to the GRF, 2 I2C; with the clock's source, + DSB, the divider alone, + a pause
            for mode, want in (([], (0x7, 0x8, 0x0445)), (["--warm-reset", "clean"], (0x8, 0x8, 0x0445)), (["--set", "clock.apb_settle=0"], (0x7, 0x8, 0))):
                for engine in ([], ["--no-jit"]):
                    p = subprocess.run([*EMU, img, "--headless", "--until", "150ms", "--watch", "0x03080000,0x03080004,0x03080008", *mode, *engine],
                                       capture_output=True, text=True, timeout=60)
                    self.assertEqual(p.returncode, 0, p.stderr[-2000:])
                    last = dict(re.findall(r"watch (0x0308000[048]): 0x\w+ -> (0x0001\w+)", p.stderr))
                    self.assertEqual(tuple(int(last.get("0x0308000%d" % k, "0"), 16) & 0xFFFF for k in (0, 4, 8)), want, (mode, p.stderr[-3000:]))
                    self.assertEqual("the APB divider has just changed" in p.stderr, want[2] != 0)

    def test_divider_to_one_and_what_core_b_pays(self):
        """MUNIX T45: from 8 to 1 a store is lost, in the GRF always, elsewhere with the clock's source; a DSB saves I2C's. Core B at 24 MHz, APB 12:
        3 cycles for an empty loop, 6 with a store to its own RAM, 18 with a read of a timer"""
        with tempfile.TemporaryDirectory() as d:
            img = os.path.join(d, "t.img")
            with open(img, "wb") as f:
                f.write(mkfw.image(c_body(os.path.join(os.path.dirname(os.path.abspath(__file__)), "divider.c"))))
            for engine in ([], ["--jit-hot", "1"], ["--no-jit"]):
                p = subprocess.run([*EMU, img, "--headless", "--until", "150ms", "--watch", "0x03080000,0x03080004", *engine],
                                   capture_output=True, text=True, timeout=60)
                self.assertEqual(p.returncode, 0, p.stderr[-2000:])
                last = dict(re.findall(r"watch (0x0308000[04]): 0x\w+ -> (0x0[01][01]\w+)", p.stderr))
                self.assertEqual((last.get("0x03080000"), last.get("0x03080004")), ("0x00010075", "0x01120603"), (engine, p.stderr[-3000:]))

    def test_what_a_reset_by_the_firmware_keeps(self):
        # SYSRESETREQ: CRU (bits 0, 1), GRF (2, 3), GPIO (4), timers (5); the CRU's soft reset: GRF and GPIO. Bits 8-11: the loader's settings
        with tempfile.TemporaryDirectory() as d:
            img = os.path.join(d, "t.img")
            with open(img, "wb") as f:
                f.write(mkfw.image(c_body(os.path.join(os.path.dirname(os.path.abspath(__file__)), "warm.c"))))
            for mode, want in (([], (0xF3F, 0xF1C)), (["--warm-reset", "no-gpio"], (0xF2F, 0xF0C)), (["--warm-reset", "clean"], (0xF00, 0xF00))):
                p = subprocess.run([*EMU, img, "--headless", "--until", "100ms", "--watch", "0x03080000,0x03080004"] + mode,
                                   capture_output=True, text=True, timeout=60)
                self.assertEqual(p.returncode, 0, p.stderr[-2000:])
                last = dict(re.findall(r"watch (0x0308000[04]): 0x\w+ -> (0x0001\w+)", p.stderr))
                self.assertEqual(tuple(int(last.get("0x0308000%d" % k, "0"), 16) & 0xFFFF for k in (0, 4)), want, (mode, p.stderr[-3000:]))
            p = subprocess.run([*EMU, img, "--headless", "--warm-reset", "no"], capture_output=True, text=True, timeout=60)
            self.assertEqual(p.returncode, 1)


@unittest.skipUnless(asm.TOOLS and HAVE_GCC and HAVE_EMU, "arm-none-eabi-gcc or build/ap30emu missing")
class I2cTime(unittest.TestCase):
    def test_phases_receive_only_and_a_timer_of_zero(self):
        """MUNIX T43 at 375 kHz: START and STOP 4.13 us, one byte 29.8, six 156.3. Mode 2 reads FF from an empty bus without an address and without a NAK;
        a timer started with 0 never ends, one with 2400 does"""
        with tempfile.TemporaryDirectory() as d:
            img = os.path.join(d, "t.img")
            with open(img, "wb") as f:
                f.write(mkfw.image(c_body(os.path.join(os.path.dirname(os.path.abspath(__file__)), "i2ctime.c"))))
            p = subprocess.run([*EMU, img, "--headless", "--until", "100ms", "--watch", ",".join("0x%08x" % (0x03080000 + 4 * k) for k in range(5))],
                               capture_output=True, text=True, timeout=60)
        self.assertEqual(p.returncode, 0, p.stderr[-2000:])
        got = {int(a, 16) & 0xFF: int(v, 16) for a, v in re.findall(r"watch (0x030800[01]\w): 0x\w+ -> (0x\w+)", p.stderr)}
        for off, us in ((0, 4.13), (4, 29.8), (8, 156.3), (12, 4.13)):
            self.assertAlmostEqual(got.get(off, 0) / 24, us, delta=1.6, msg=p.stderr[-2000:])
        self.assertEqual(got.get(16), 0x120FF, p.stderr[-2000:])


@unittest.skipUnless(asm.TOOLS and HAVE_GCC and HAVE_EMU, "arm-none-eabi-gcc or build/ap30emu missing")
class DmaTime(unittest.TestCase):
    def test_a_copy_takes_three_cycles_a_word_on_one_master_or_in_one_ram(self):
        body = c_body(os.path.join(os.path.dirname(os.path.abspath(__file__)), "dmatime.c"))
        with tempfile.TemporaryDirectory() as d:
            img = os.path.join(d, "t.img")
            with open(img, "wb") as f:
                f.write(mkfw.image(body))
            p = subprocess.run([*EMU, img, "--headless", "--until", "100ms", "--watch", "0x03080000"], capture_output=True,
                               text=True, timeout=120)
        self.assertEqual(p.returncode, 0, p.stderr[-2000:])
        results = re.findall(r"watch 0x03080000: 0x\w+ -> (0x\w+)", p.stderr)
        self.assertEqual(results[-1:], ["0x00000001"], p.stderr[-3000:])


@unittest.skipUnless(asm.TOOLS and HAVE_GCC and HAVE_EMU, "arm-none-eabi-gcc or build/ap30emu missing")
class Usb(unittest.TestCase):
    def test_pc_enumerates_and_reads_a_mass_storage_device(self):
        body = c_body(os.path.join(os.path.dirname(os.path.abspath(__file__)), "usbdev.c"))
        with tempfile.TemporaryDirectory() as d:
            img = os.path.join(d, "t.img")
            with open(img, "wb") as f:
                f.write(mkfw.image(body))
            p = subprocess.run([*EMU, img, "--headless", "--until", "1s", "--vbus", "--usb", "pc"],
                               capture_output=True, text=True, timeout=120)
        log = p.stderr
        self.assertIn("uart1> usbdev up", log)
        self.assertIn("usb host: device 1209:0001 at high speed, USB 2.00, class 00, EP0 64 bytes", log)
        self.assertIn('usb host: manufacturer "ap30emu"', log)
        self.assertIn('usb host: product "USB test disk"', log)
        self.assertIn("usb host:   interface 0 alt 0: class 08/06/50 (mass storage, SCSI, bulk-only), 2 endpoint(s)", log)
        self.assertIn("uart1> configured", log)
        self.assertIn('usb host: LUN 0: "AP30EMU" "TEST DISK" "0.01", type 0, removable', log)
        self.assertIn("usb host: LUN 0: 64 blocks of 512 bytes", log)
        self.assertIn('usb host: LUN 0 block 0: FAT boot sector, volume label "TESTDISK   "', log)
        self.assertIn("usb host: mass storage probe done", log)
        self.assertNotIn("hardware warning", log.lower())

    def test_pc_reads_a_series(self):
        # --usb pc:read=: the sizes in turn, from a state saved in the middle too; a PC that asks less often is slower;
        # a size the disk doesn't have is left out with a word, a list that makes no sense is refused
        body = c_body(os.path.join(os.path.dirname(os.path.abspath(__file__)), "usbdev.c"))
        with tempfile.TemporaryDirectory() as d:
            img, st = os.path.join(d, "t.img"), os.path.join(d, "s.state")
            with open(img, "wb") as f:
                f.write(mkfw.image(body))
            go = lambda *args: subprocess.run([*EMU, img, "--headless", "--vbus"] + list(args), capture_output=True,
                                              text=True, timeout=120)
            line = r"^\[ *([0-9.]+)\] info  usb host: LUN 0: (\d+ reads of \d+ KiB): .* data (\d+) \(.*$"
            a = go("--until", "0.6s", "--usb", "pc:read=4,16x6")
            rows = re.findall(line, a.stderr, re.M)
            self.assertEqual([x[1] for x in rows], ["6 reads of 4 KiB", "6 reads of 16 KiB"], a.stderr[-2000:])
            self.assertLess(int(rows[0][2]), int(rows[1][2]))
            self.assertNotIn("hardware warning", a.stderr.lower())
            mid = float(rows[0][0]) + 0.002
            go("--until", "%gs" % (mid + 0.001), "--usb", "pc:read=4,16x6", "--save-state", "%gs:%s" % (mid, st))
            b = go("--until", "0.4s", "--usb", "pc:read=4,16x6", "--load-state", st)
            self.assertEqual(re.findall(line, b.stderr, re.M), rows[1:], b.stderr[-2000:])
            p = go("--until", "0.1s", "--usb", "pc", "--load-state", st)
            self.assertNotEqual(p.returncode, 0)
            self.assertIn("this run needs the same list", p.stderr)
            slow = go("--until", "1s", "--usb", "pc:read=4,16x6", "--set", "usb.pc_retry=900us")
            slow = re.findall(line, slow.stderr, re.M)
            self.assertGreater(int(slow[1][2]), int(rows[1][2]) * 1.2)
            c = go("--until", "0.4s", "--usb", "pc:read=64")
            self.assertIn("read series: the disk is smaller than 64 KiB", c.stderr)
            self.assertIn("mass storage probe done", c.stderr)
            for bad in ("", "0", "4,", "4x", "4x0", "129", "4k", "-4", "1,2,3,4,5,6,7,8,9"):
                p = go("--until", "0.01s", "--usb", "pc:read=" + bad)
                self.assertNotEqual(p.returncode, 0, bad)
                self.assertIn("--usb pc:read=", p.stderr)

    def test_data_lines_switched_to_the_audio_chip_and_back(self):
        """GPIO0_14 low hands the cable to the board's USB audio chip: the PC finds that, not the RKNanoD; high again and
        the RKNanoD's device comes up. The same from a state saved in between."""
        body = """
  .section .text.unlikely,"ax",%progbits      @ the linker puts it first, before main
  ldr r4, =0x40160000          @ GPIO0
  mov r1, #0x4000
  str r1, [r4, #4]             @ pin 14 an output, low
  ldr r0, =3200000
1: subs r0, #1
  bne 1b                       @ 200 ms (3 cycles a pass at 48 MHz)
  str r1, [r4]
  bl main
  .ltorg
  .text
""" + c_body(os.path.join(os.path.dirname(os.path.abspath(__file__)), "usbdev.c"))
        with tempfile.TemporaryDirectory() as d:
            img, st = os.path.join(d, "t.img"), os.path.join(d, "s.state")
            with open(img, "wb") as f:
                f.write(mkfw.image(body))
            go = lambda *args: subprocess.run([*EMU, img, "--headless", "--vbus", "--usb", "pc"] + list(args),
                                              capture_output=True, text=True, timeout=120).stderr
            a = go("--until", "0.6s", "--save-state", "0.1s:" + st)
            b = go("--until", "0.5s", "--load-state", st)
        order = ["the data lines go to the USB audio chip", 'device 0bda:4a35 at high speed, "Realtek" "AP30"',
                 "the data lines are back at the RKNanoD", "device 1209:0001 at high speed", "mass storage probe done"]
        at = [a.find("usb host: " + w) for w in order]
        self.assertTrue(-1 not in at and at == sorted(at), a)
        self.assertEqual(a.count("usb host: device "), 2, a)
        self.assertNotIn("hardware warning", a.lower())
        hosts = [re.findall(r"^\[ *[0-9.]+\] info  usb host: .*$", x, re.M) for x in (a, b)]
        self.assertEqual(hosts[0][-len(hosts[1]):], hosts[1])
        self.assertIn(order[1], hosts[1][0])

    def test_state_saved_mid_session_continues_identically(self):
        # the built-in PC is part of the state: saved during enumeration (string descriptors) and during the SCSI
        # probe, a loaded run logs the rest of the session and ends as the straight run does; a run without the PC
        # refuses the state
        body = c_body(os.path.join(os.path.dirname(os.path.abspath(__file__)), "usbdev.c"))
        with tempfile.TemporaryDirectory() as d:
            img, st = os.path.join(d, "t.img"), os.path.join(d, "s.state")
            with open(img, "wb") as f:
                f.write(mkfw.image(body))
            def go(*args):
                p = subprocess.run([*EMU, img, "--headless", "--vbus"] + list(args), capture_output=True, text=True,
                                   timeout=120)
                self.assertEqual(p.returncode, 0, p.stderr[-2000:])
                return p.stderr
            for t in (0.1621, 0.16245):
                a = go("--until", "0.3s", "--usb", "pc", "--save-state", "%gs:%s" % (t, st))
                b = go("--until", "%gs" % (0.3 - t), "--usb", "pc", "--load-state", st)
                after = lambda log: [x for x in re.findall(r"^\[ *([0-9.]+)\] info  (usb host: .*)$", log, re.M)
                                     if float(x[0]) >= t]
                self.assertTrue(after(b), b)
                self.assertEqual(after(a), after(b))
                self.assertIn("usb host: mass storage probe done", b)
                counts = [re.findall(r"core[AB]: .* (\d+) instructions", x) for x in (a, b)]
                self.assertTrue(counts[0] and counts[0] == counts[1], counts)
            p = subprocess.run([*EMU, img, "--headless", "--vbus", "--until", "0.1s", "--load-state", st],
                               capture_output=True, text=True, timeout=120)
            self.assertNotEqual(p.returncode, 0)
            self.assertIn("saved with --usb pc, this run has --usb charger", p.stderr)

    def test_usbip_export_plugs_in_again_after_a_load(self):
        # a USB/IP client can't be saved: after loading, the exporting host enumerates the device afresh
        body = c_body(os.path.join(os.path.dirname(os.path.abspath(__file__)), "usbdev.c"))
        with tempfile.TemporaryDirectory() as d:
            img, st = os.path.join(d, "t.img"), os.path.join(d, "s.state")
            with open(img, "wb") as f:
                f.write(mkfw.image(body))
            go = lambda *args: subprocess.run([*EMU, img, "--headless", "--vbus", "--usbip", "0"] + list(args),
                                              capture_output=True, text=True, timeout=120)
            a = go("--until", "0.21s", "--save-state", "0.2s:" + st)
            self.assertEqual(a.stderr.count("usb host: device 1209:0001"), 1, a.stderr)
            b = go("--until", "0.3s", "--load-state", st)
            self.assertEqual(b.returncode, 0, b.stderr[-2000:])
            self.assertEqual(b.stderr.count("usb host: device 1209:0001"), 1, b.stderr)
            self.assertNotIn("hardware warning", b.stderr.lower())


class UsbIpClient:
    """a minimal USB/IP client (protocol 1.1.1, as the Linux kernel's usbip documents it)"""
    def __init__(self, port):
        self.s = socket.create_connection(("127.0.0.1", port), timeout=10)
        self.seq = 0

    def recv(self, n):
        b = b""
        while len(b) < n:
            k = self.s.recv(n - len(b))
            if not k:
                raise EOFError("connection closed")
            b += k
        return b

    def devlist(self):
        self.s.sendall(struct.pack(">HHI", 0x0111, 0x8005, 0))
        _, code, status, n = struct.unpack(">HHII", self.recv(12))
        devs = []
        for _ in range(n):
            d = self.recv(312)
            vid, pid = struct.unpack(">HH", d[300:304])
            ifs = [self.recv(4)[:3] for _ in range(d[311])]
            devs.append((d[256:288].rstrip(b"\0").decode(), vid, pid, ifs))
        return devs

    def attach(self, busid="1-1"):
        self.s.sendall(struct.pack(">HHI", 0x0111, 0x8003, 0) + busid.encode().ljust(32, b"\0"))
        _, code, status = struct.unpack(">HHI", self.recv(8))
        if status == 0:
            self.recv(312)
        return status

    def submit(self, ep, din, length, setup=b"\0" * 8, data=b"", flags=0):
        self.seq += 1
        self.s.sendall(struct.pack(">IIIIIIIIII", 1, self.seq, 0x10001, din, ep, flags, length, 0, 0, 0) + setup + data)
        return self.seq

    def reply(self):
        h = self.recv(48)
        cmd, seq, _, _, _, status, actual = struct.unpack(">IIIIIiI", h[:28])
        return cmd, seq, status, actual

    def xfer(self, ep, din, length, setup=b"\0" * 8, data=b""):
        seq = self.submit(ep, din, length, setup, data)
        cmd, rseq, status, actual = self.reply()
        assert cmd == 3 and rseq == seq, (cmd, rseq, seq)
        return status, (self.recv(actual) if din and actual else b"")


def emu_with_usbip(img, extra=()):
    """start the emulator with --usbip on a free port; returns (process, port, log lines)"""
    p = subprocess.Popen([*EMU, img, "--headless", "--until", "30s", "--usbip", "0"] + list(extra),
                         stderr=subprocess.PIPE, text=True)
    lines = []
    port = None
    for line in p.stderr:
        lines.append(line)
        m = re.search(r"usbip: listening on 127\.0\.0\.1:(\d+)", line)
        if m:
            port = int(m.group(1))
        if "ready to attach" in line:
            break
    threading.Thread(target=lambda: lines.extend(p.stderr), daemon=True).start()
    return p, port, lines


@unittest.skipUnless(asm.TOOLS and HAVE_GCC and HAVE_EMU, "arm-none-eabi-gcc or build/ap30emu missing")
class UsbIp(unittest.TestCase):
    def test_a_client_attaches_and_uses_the_mass_storage_device(self):
        body = c_body(os.path.join(os.path.dirname(os.path.abspath(__file__)), "usbdev.c"))
        with tempfile.TemporaryDirectory() as d:
            img = os.path.join(d, "t.img")
            with open(img, "wb") as f:
                f.write(mkfw.image(body))
            p, port, lines = emu_with_usbip(img, ["--vbus"])
            try:
                self.assertIsNotNone(port, "".join(lines))
                c = UsbIpClient(port)
                self.assertEqual(c.devlist(), [("1-1", 0x1209, 0x0001, [b"\x08\x06\x50"])])
                c.s.close()
                c = UsbIpClient(port)
                self.assertEqual(c.attach("2-1"), 1)
                c.s.close()
                c = UsbIpClient(port)
                self.assertEqual(c.attach(), 0)
                st, dev = c.xfer(0, 1, 18, bytes([0x80, 6, 0, 1, 0, 0, 18, 0]))
                self.assertEqual((st, dev[8:12]), (0, bytes([0x09, 0x12, 0x01, 0x00])))
                self.assertEqual(c.xfer(0, 0, 0, bytes([0, 9, 1, 0, 0, 0, 0, 0]))[0], 0)

                def scsi(cb, length, din, data=b""):
                    cbw = struct.pack("<IIIBBB", 0x43425355, c.seq + 1, length, 0x80 if din else 0, 0, len(cb))
                    cbw += cb.ljust(16, b"\0")
                    self.assertEqual(c.xfer(2, 0, 31, data=cbw)[0], 0)
                    got = b""
                    if length and din:
                        st, got = c.xfer(1, 1, length)
                        self.assertEqual(st, 0)
                    elif length:
                        self.assertEqual(c.xfer(2, 0, length, data=data)[0], 0)
                    st, csw = c.xfer(1, 1, 13)
                    self.assertEqual((st, csw[:4], csw[12]), (0, b"USBS", 0))
                    return got

                self.assertEqual(scsi(bytes([0x12, 0, 0, 0, 36, 0]), 36, True)[8:24], b"AP30EMU TEST DIS")
                block = bytes(range(256)) * 2
                scsi(bytes([0x2A, 0, 0, 0, 0, 5, 0, 0, 1, 0]), 512, False, block)
                self.assertEqual(scsi(bytes([0x28, 0, 0, 0, 0, 5, 0, 0, 1, 0]), 512, True), block)
                # an IN URB with nothing to send waits (NAK); unlinking it cancels it
                seq = c.submit(1, 1, 13)
                time.sleep(0.05)
                c.s.sendall(struct.pack(">IIIII", 2, seq + 1, 0x10001, 0, 0) + struct.pack(">I", seq) + b"\0" * 24)
                cmd, rseq, status, _ = c.reply()
                self.assertEqual((cmd, rseq, status), (4, seq + 1, -104))
                c.s.close()
            finally:
                p.terminate()
                p.wait(timeout=10)
                p.stderr.close()
        log = "".join(lines)
        self.assertIn("usbip: device 1209:0001 attached by the client", log)
        self.assertNotIn("hardware warning", log.lower())


def exfat_tree(img, part_off):
    """an independent exFAT reader for the tests: {path: bytes or None for a folder}, checking every entry set's
    checksum and name hash on the way (exFAT specification 6.3.3, 7.6.4)"""
    f = open(img, "rb")

    def rd(off, n):
        f.seek(off)
        return f.read(n)
    v = part_off * 512
    b = rd(v, 512)
    assert b[3:11] == b"EXFAT   " and b[510:512] == b"\x55\xaa"
    fat_off, fat_len, heap, count, root = struct.unpack_from("<IIIII", b, 80)
    spc = 1 << b[109]
    cb = 512 * spc
    fat = rd(v + fat_off * 512, fat_len * 512)
    up = {}

    def data(first, size, nofat):
        out, c = b"", first
        while len(out) < size and c:
            out += rd(v + (heap + (c - 2) * spc) * 512, cb)
            c = c + 1 if nofat else struct.unpack_from("<I", fat, 4 * c)[0]
            if c >= 0xFFFFFFF7:
                c = 0
        return out[:size]

    def chain_bytes(first):
        out, c = b"", first
        while c and c < 0xFFFFFFF7:
            out += rd(v + (heap + (c - 2) * spc) * 512, cb)
            c = struct.unpack_from("<I", fat, 4 * c)[0]
        return out
    tree = {}

    def walk(raw, prefix):
        i = 0
        while i + 32 <= len(raw) and raw[i]:
            t = raw[i]
            if t == 0x82:                        # up-case table
                first, size = struct.unpack_from("<IQ", raw, i + 20)
                tbl = struct.unpack("<%dH" % (size // 2), data(first, size, False))
                k, c = 0, 0
                while k < len(tbl):
                    if tbl[k] == 0xFFFF and k + 1 < len(tbl):
                        c += tbl[k + 1]
                        k += 2
                        continue
                    up[c] = tbl[k]
                    c += 1
                    k += 1
            if t != 0x85:
                i += 32
                continue
            n = raw[i + 1] + 1
            es = raw[i:i + 32 * n]
            csum = 0
            for k, byte in enumerate(es):
                if k not in (2, 3):
                    csum = (((csum & 1) << 15) + (csum >> 1) + byte) & 0xFFFF
            assert csum == struct.unpack_from("<H", es, 2)[0], "set checksum"
            attr = struct.unpack_from("<H", es, 4)[0]
            flags, nlen, nhash = es[33], es[35], struct.unpack_from("<H", es, 36)[0]
            first, size = struct.unpack_from("<IQ", es, 52)
            name = b"".join(es[32 * k + 2:32 * k + 32] for k in range(2, n))[:2 * nlen]
            h = 0
            for ch in struct.unpack("<%dH" % nlen, name):
                c = up.get(ch, ch)
                for byte in (c & 0xFF, c >> 8):
                    h = (((h & 1) << 15) + (h >> 1) + byte) & 0xFFFF
            name = name.decode("utf-16-le")
            assert h == nhash, "name hash of " + name
            path = prefix + name
            if attr & 0x10:
                tree[path] = None
                walk(data(first, size, bool(flags & 2)), path + "/")
            else:
                tree[path] = data(first, size, bool(flags & 2))
            i += 32 * n
    walk(chain_bytes(root), "")
    f.close()
    return tree


def host_tree(d):
    out = {}
    for base, dirs, files in os.walk(d):
        rel = os.path.relpath(base, d)
        for x in dirs:
            out[os.path.normpath(os.path.join(rel, x)).lstrip("./") if rel != "." else x] = None
        for x in files:
            with open(os.path.join(base, x), "rb") as fh:
                out[os.path.join(rel, x) if rel != "." else x] = fh.read()
    return out


def fat_tree(path, start):
    """{path: bytes, or None for a folder} of the FAT16 / FAT32 volume at sector `start` of a raw image: a reader of its
    own, from the FAT specification"""
    with open(path, "rb") as fh:
        fh.seek(start * 512)
        img = fh.read()
    spc, rsvd, nfats, nroot, fat16, = img[13], *struct.unpack_from("<HBH", img, 14), struct.unpack_from("<H", img, 22)[0]
    size = struct.unpack_from("<I", img, 32)[0]
    fatsz = fat16 or struct.unpack_from("<I", img, 36)[0]
    root, data = rsvd + nfats * fatsz, rsvd + nfats * fatsz + nroot // 16
    count = (size - data) // spc
    assert (count >= 65525) == (not fat16) and count >= 4085, "cluster count and FAT type disagree"
    fat = struct.unpack_from("<%d%s" % (count + 2, "H" if fat16 else "I"), img, rsvd * 512)
    end = 0xFFF8 if fat16 else 0x0FFFFFF8

    def chain(c):
        out = b""
        while 2 <= c < end:
            out += img[(data + (c - 2) * spc) * 512:(data + (c - 1) * spc) * 512]
            c = fat[c]
        return out

    out = {}

    def walk(buf, prefix):
        name = b""
        for i in range(0, len(buf), 32):
            e = buf[i:i + 32]
            if not e[0]:
                break
            if e[11] == 0x0F:
                name = e[1:11] + e[14:26] + e[28:32] + name
                continue
            long, name = name.decode("utf-16-le").split("\0")[0], b""
            if e[11] & 8 or e[0] == 0x2E:
                continue
            c = struct.unpack_from("<H", e, 20)[0] << 16 | struct.unpack_from("<H", e, 26)[0]
            if e[11] & 0x10:
                out[prefix + long] = None
                walk(chain(c), prefix + long + "/")
            else:
                out[prefix + long] = chain(c)[:struct.unpack_from("<I", e, 28)[0]]

    walk(img[root * 512:data * 512] if fat16 else chain(struct.unpack_from("<I", img, 44)[0]), "")
    return out


@unittest.skipUnless(HAVE_EMU, "build/ap30emu missing")
class InternalDir(unittest.TestCase):
    def test_internal_dir_holds_the_folder(self):
        user = 0x84000                           # the user volume's first sector, its partition 0x40 further
        with tempfile.TemporaryDirectory() as d:
            src, img, flash = (os.path.join(d, n) for n in ("src", "t.img", "flash.img"))
            os.makedirs(os.path.join(src, "Music", "Many"))
            files = {"readme.txt": b"hello FAT\n", "empty.bin": b"", "Music/A\u00e7\u00e3o \u00e9.flac": bytes(range(256)) * 300,
                     "Music/" + "L" * 200 + ".txt": b"long name\n", "Music/\U00020bb7\u91ce \U0001f3b5.txt": b"pairs\n"}
            files.update(("Music/Many/track number %03d.txt" % i, b"%d" % i) for i in range(300))   # a folder of many clusters
            for name, data in files.items():
                with open(os.path.join(src, name), "wb") as fh:
                    fh.write(data)
            with open(img, "wb") as fh:
                fh.write(mkfw.image_of_code(jit_smoke.CODE))
            run = lambda *a: subprocess.run([*EMU, img, "--headless", "--until", "0.01s", *a],  # noqa: E731
                                            capture_output=True, text=True, errors="replace", timeout=120)
            for fs in ((), ("--internal-fs", "fat32:2K"), ("--internal-fs", "fat16"), ("--internal-fs", "fat16:32K")):
                p = run("--internal-dir", src, *fs, "--export-emmc", flash)
                self.assertIn("305 files from", p.stderr)
                self.assertEqual(fat_tree(flash, user + 0x40), host_tree(src), fs)
            for bad, why in ((("--internal-fs", "fat32:32K"), "FAT32 needs 65525"), (("--internal-fs", "fat16:64K"), "FAT16 needs 4085"),
                             (("--internal-fs", "exfat"), "--internal-fs"), (("--emmc", flash), "--emmc")):
                p = run("--internal-dir", src, *bad)
                self.assertNotEqual(p.returncode, 0)
                self.assertIn(why, p.stderr)


def timings(*args):
    """--list-timings with these options: {name: (the AP30's value, this command line's)}, or the error"""
    p = subprocess.run([*EMU, "--list-timings", *args], capture_output=True, text=True, timeout=30)
    if p.returncode:
        return p.stderr
    rows = [line.split() for line in p.stdout.split("\n\n")[0].splitlines()[1:]]
    return {r[0]: (r[1], r[1] if r[2] == "=" else r[2]) for r in rows}


@unittest.skipUnless(asm.TOOLS and HAVE_EMU, "binutils or build/ap30emu missing")
class Timings(unittest.TestCase):
    """the table of timings: --set, --timing, [timing], the script's `set`"""
    def changed(self, *args):
        t = timings(*args)
        self.assertIsInstance(t, dict, t)
        return {n: v[1] for n, v in t.items() if v[1] != v[0]}

    def test_names_and_values(self):
        self.assertEqual(self.changed(), {})
        w = "storage.microsd.write"
        for v, want in (("2ms", "2ms"), ("40us", "40us"), ("550ns", "550ns"), ("0.5s", "500ms"), ("0", "0"), ("x3", "2.85ms"), ("x0.5", "475us")):
            self.assertEqual(self.changed("--set", w + "=" + v), {w: want})
        self.assertEqual(self.changed("--set", w + "=2ms", "--set", w + "=default"), {})
        self.assertEqual(self.changed("--set", "cpu.bus_fault_delay=off"), {"cpu.bus_fault_delay": "off"})
        self.assertEqual(self.changed("--set", "screen=x2", "--set", "screen.scan=default"),
                         {"screen.sleep_out": "240ms", "screen.soft_reset": "10ms", "screen.backlight_min": "10us"})
        self.assertNotIn(w + "_pause_every", self.changed("--set", "storage=x2"))       # a count, not a time
        for bad in (w, w + "=", w + "=2", w + "=-1ms", w + "=2min", w + "=x", w + "=x-1", w + "=off", w + "=inf", w + "=0x10", w + "=nan",
                    w + "=9999s", "=2ms", "storage=2ms", "storage.=x2", "stor=x2", "storage.microsd.writ=2ms", "screen.scan=0",
                    "cpu.watch_delay=1.5", "cpu.watch_delay=2us"):
            self.assertIn("--set:", timings("--set", bad), bad)

    def test_presets_config_and_order(self):
        slow = self.changed("--timing", "slow-card")
        self.assertEqual(slow["storage.microsd.write"], "2.85ms")
        self.assertEqual(self.changed("--timing", "slow-card,ap30"), {})
        both = self.changed("--timing", "slow-card,flash-pauses")
        self.assertEqual(both, dict(slow, **{"storage.internal.write_pause_every": "18"}))
        self.assertEqual(set(self.changed("--timing", "ideal", "--set", "storage=default")), set())
        self.assertIn("--timing:", timings("--timing", "fast"))
        self.assertIn("--timing:", timings("--timing", "slow-card,"))
        with tempfile.TemporaryDirectory() as d:
            c = os.path.join(d, "c.toml")
            def conf(text):
                with open(c, "w") as f:
                    f.write("[timing]\n" + text)
                return "--config", c
            args = conf('preset = "flash-pauses"\nset = ["screen.scan=20ms", "storage.microsd.write=x2"]\n')
            self.assertEqual(self.changed(*args), {"storage.internal.write_pause_every": "18", "screen.scan": "20ms", "storage.microsd.write": "1.9ms"})
            self.assertEqual(self.changed(*args, "--timing", "ap30", "--set", "screen.scan=x2"), {"screen.scan": "33.38ms"})
            for bad in ('preset = "fast"', 'set = ["screen.scan=1"]', 'set = "screen.scan=20ms"', "speed = 2"):
                self.assertIn("[timing]", timings(*conf(bad + "\n")))

    def test_older_options_are_short_for_these(self):
        self.assertEqual(self.changed("--sd-write-busy", "300+5:20000:3:7"), {
            "storage.microsd.write": "300us", "storage.microsd.write_sector": "5us", "storage.microsd.write_pause": "20ms",
            "storage.microsd.write_pause_every": "3", "storage.microsd.write_pause_seed": "7"})
        self.assertEqual(self.changed("--internal-write-busy", "755:94600:18"), {
            "storage.internal.write": "755us", "storage.internal.write_sector": "0", "storage.internal.write_pause_every": "18",
            "storage.internal.tidy_after": "0"})
        self.assertEqual(self.changed("--sd-read-latency", "100"), {
            "storage.microsd.read": "100us", "storage.microsd.read_hs": "100us", "storage.microsd.read_clocks": "0",
            "storage.microsd.read_region": "0", "storage.microsd.read_wake": "0", "storage.microsd.read_again": "0",
            "storage.microsd.read_written": "0", "storage.microsd.read_written_low": "0"})
        self.assertEqual(self.changed("--dwt-delay", "7", "--late-bus-faults", "off"), {"cpu.watch_delay": "7", "cpu.bus_fault_delay": "off"})

    def writes(self, script="", *extra):
        rc, log = run_script(SD_WRITES, script + "0.9s quit\n", "1s", ["--microsd", *extra])
        self.assertEqual(rc, 0, log)
        return [int(x, 16) / 24 for x in re.findall(r"uart1> ([0-9A-F]{8})", log)], log

    def test_a_run_uses_and_names_them(self):
        base, log = self.writes()
        self.assertNotIn("timing:", log)
        slow, log = self.writes("", "--set", "storage.microsd.write=20ms")
        self.assertEqual([round(y - x, -1) for x, y in zip(base, slow)], [19050] * 6)
        self.assertIn("timing: this run: storage.microsd.write 20ms (AP30 950us)", log)
        self.assertIn("not on the AP30's timing", log)
        # half of the six writes at 50 ms, then a change in the middle of the run
        some, log = self.writes("0.2s set storage.microsd.write default\n", "--set", "storage.microsd.write=50ms")
        took = [round(y - x, -1) for x, y in zip(base, some)]
        self.assertEqual(took, sorted(took, reverse=True))
        self.assertEqual(set(took), {49050, 0})
        self.assertIn("timing: script: storage.microsd.write 950us (before 50ms)", log)
        for bad in ("storage.microsd.write", "nothing 2ms", "storage.microsd.write 2", "storage 2ms"):
            rc, log = run_script(SD_WRITES, "0s set %s\n" % bad, "0.01s")
            self.assertNotEqual(rc, 0, bad)

    def test_a_state_goes_on_with_this_runs_timings(self):
        with tempfile.TemporaryDirectory() as d:
            st = os.path.join(d, "s")
            quiet, _ = self.writes("", "--save-state", "0.01s:" + st)
            again, log = self.writes("", "--load-state", st)
            self.assertNotIn("other timings", log)
            other, log = self.writes("", "--load-state", st, "--set", "storage.microsd.write=20ms")
            self.assertIn("saved with other timings", log)
            self.assertIn("storage.microsd.write 20ms (before 950us)", log)
            self.assertEqual(other[-1] - again[-1] > 19000, True)


@unittest.skipUnless(HAVE_EMU, "build/ap30emu missing")
class ComputerCheck(unittest.TestCase):
    """--host-report and the window's count of falling behind (src/front/hostmon.c; its arithmetic: tests/hostmon_test.c)"""
    def image(self, d):
        img = os.path.join(d, "t.img")
        with open(img, "wb") as f:
            f.write(mkfw.image_of_code(jit_smoke.CODE))
        return img

    def test_without_a_window(self):
        with tempfile.TemporaryDirectory() as d:
            run = lambda *a: subprocess.run([*EMU, self.image(d), "--headless", "--until", "0.05s", *a],  # noqa: E731
                                            capture_output=True, text=True, timeout=60).stderr
            self.assertNotIn("computer:", run())
            log = run("--host-report")
            self.assertRegex(log, r"computer: 0\.\d s of the player's time in \d+\.\d s \(\d+ % of real time\)")
            self.assertNotIn("too slow", log)             # nobody asked for real time

    @unittest.skipIf(os.name == "nt", "ends the window with a signal")
    def test_window_too_slow(self):
        env = dict(os.environ, SDL_VIDEODRIVER="dummy", SDL_AUDIODRIVER="dummy", SDL_RENDER_DRIVER="software")
        with tempfile.TemporaryDirectory() as d:
            p = subprocess.Popen([*EMU, self.image(d), "--speed", "1000000", "--until", "1000000s"], stderr=subprocess.PIPE, text=True, env=env)
            time.sleep(2)
            p.terminate()
            log = p.communicate(timeout=30)[1]
        if "computer:" not in log and ("SDL_Init" in log or "window:" in log or p.returncode < 0):
            self.skipTest("no window in this build or on this machine")
        self.assertIn("computer: too slow for the speed asked for: fell behind 1 time,", log)
        self.assertIn("own times are right all the same", log)


@unittest.skipUnless(asm.TOOLS and HAVE_EMU, "binutils or build/ap30emu missing")
class GdbServer(unittest.TestCase):
    """--gdb (src/debug/gdb.c, src/cpu/debug.c): what stops where, and that a run with stops is the run without"""
    # the places have their addresses from the assembler: "marks" after a magic word
    CODE = """
      ldr r7, =0x01000100
      movs r6, #0
      ldr r5, =0x400B0000
    again:
      movs r0, #5
    down:
      subs r0, r0, #1
    down2:
      bne down
      bl work
      cmp r6, #3
      ite ne
    skipped:
      movne r1, #1
    last:
      moveq r1, #2
      cmp r6, #6
      bne again
      movs r0, #'E'
      str r0, [r5]
      movs r0, #10
      str r0, [r5]
    halt:
      bkpt #7
    after:
      adds r6, #1
    spin:
      b spin
    .thumb_func
    work:
      push {r4, lr}
      adds r6, #1
    store:
      str r6, [r7]
      ldr r4, [r7]
      cmp r4, #100
    itlast:
      it ne
    ret:
      popne {r4, pc}
      b spin
      .align 2
      .word 0x5AFEC0DE, down, down2, skipped, last, halt, after, work, store, ret, spin
    """
    NAMES = "down down2 skipped last halt after work store ret spin".split()

    def start(self, d, *extra, gdb=True, until="20ms"):
        img = os.path.join(d, "t.img")
        with open(img, "wb") as f:
            f.write(mkfw.image(self.CODE))
        with open(img, "rb") as f:
            data = f.read()
        at = data.index(struct.pack("<I", 0x5AFEC0DE)) + 4
        self.at = dict(zip(self.NAMES, (v & ~1 for v in struct.unpack_from("<10I", data, at))))
        self.p = subprocess.Popen([*EMU, img, "--headless", "--until", until, *(["--gdb", "0", "--gdb-wait"] if gdb else []), *extra],
                                  stdin=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
        self.addCleanup(self.p.stderr.close)
        self.addCleanup(self.p.wait)
        self.addCleanup(self.p.kill)
        self.log = ""
        while gdb:
            line = self.p.stderr.readline()
            self.log += line
            m = re.search(r"target remote 127\.0\.0\.1:(\d+)", line)
            if m:
                c = rsp.Client(int(m[1]))
                self.addCleanup(c.close)
                return c
            self.assertTrue(line, self.log)

    def finish(self):
        self.log += self.p.communicate(timeout=60)[1]
        return re.search(r"coreA: .*", self.log)[0]

    def test_stops(self):
        for mode in ("--no-jit",), ("--jit-hot", "1"):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as d:
                c = self.start(d, *mode, until="1000000s")   # the closing loop is skipped: it must still run at the Ctrl-C
                at = self.at
                self.assertEqual(c.cmd("qC"), "QC1")
                self.assertIn("core B", c.cmd("qXfer:threads:read::0,800"))
                self.assertIn("m-profile", c.cmd("qXfer:features:read:target.xml:0,3000"))
                self.assertEqual(len(c.cmd("g")), 23 * 8)
                # run it warm first, so that compiled code has to make room for the breakpoints
                c.cmd("Z0,%x,2" % at["work"])
                self.assertEqual(c.cmd("vCont;c"), "T05thread:1;")
                self.assertEqual(c.pc(), at["work"])
                c.cmd("z0,%x,2" % at["work"])
                for name, r6 in ("ret", 1), ("skipped", 1), ("last", 1), ("down2", 1), ("down2", 1), ("down", 1), ("store", 2):
                    c.cmd("Z1,%x,2" % at[name])
                    self.assertEqual(c.cmd("c")[:3], "T05")
                    self.assertEqual((name, c.pc(), c.reg(6)), (name, at[name], r6))
                    c.cmd("z1,%x,2" % at[name])
                # steps: the store, and the value it left
                self.assertEqual(c.read(0x01000100, 4), struct.pack("<I", 1))
                c.cmd("vCont;s:1")
                self.assertEqual((c.pc(), c.read(0x01000100, 4)), (at["store"] + 2, struct.pack("<I", 2)))
                # watchpoints: the instruction after the access
                for kind, reason, off in ("2", "watch", 2), ("3", "rwatch", 4), ("4", "awatch", 2):
                    c.cmd("Z%s,1000100,4" % kind)
                    self.assertEqual(c.cmd("c"), "T05thread:1;%s:1000100;" % reason)
                    self.assertEqual(c.pc(), at["store"] + off)
                    c.cmd("z%s,1000100,4" % kind)
                # memory and registers written; a range of steps; the BKPT, and on behind it
                self.assertEqual(c.reg(6), 4 if c.reg(6) == 4 else 5)
                c.set_reg(6, 5)
                c.cmd("vCont;r%x,%x:1" % (at["work"], at["ret"] - 2))
                self.assertFalse(at["work"] <= c.pc() < at["ret"] - 2)
                self.assertEqual(c.cmd("c"), "T05thread:1;")
                self.assertEqual(c.pc(), at["halt"])
                c.write(0x01000100, b"abcdef")
                self.assertEqual(c.read(0x01000101, 4), b"bcde")
                c.cmd("s")
                self.assertEqual(c.pc(), at["after"])
                self.assertEqual(c.cmd("m0fffffff,4")[0], "E")
                self.assertIn("coreA (thread 1): run", c.monitor("info"))
                # Ctrl-C, a reset, and a new start from the first instruction
                c.send("vCont;c")
                self.assertEqual(c.interrupt()[:3], "T02")
                self.assertEqual(c.pc(), at["spin"])
                self.assertEqual(c.monitor("reset halt"), "OK")
                self.assertEqual((c.reg(6), c.reg(14)), (0, 0xFFFFFFFF))
                c.cmd("Z0,%x,2" % at["halt"])
                self.assertEqual(c.cmd("c"), "T05thread:1;")
                self.assertEqual((c.pc(), c.reg(6)), (at["halt"], 6))
                c.send("k")
                self.finish()
                self.assertEqual(self.p.returncode, 0)

    def test_same_run(self):
        """breakpoints passed, steps and watchpoints: every count as without a debugger"""
        for mode in ("--no-jit",), ("--jit-hot", "1"):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as d:
                ends = []
                for busy in False, True:
                    c = self.start(d, *mode)
                    if busy:
                        for name in self.NAMES:
                            if name not in ("spin", "after"):
                                c.cmd("Z0,%x,2" % self.at[name])
                        c.cmd("Z4,1000100,4")
                        for k in range(400):
                            r = c.cmd("vCont;s:1" if k % 3 else "vCont;c")
                            if c.pc() == self.at["halt"]:
                                break
                        self.assertGreater(k, 50)
                        self.assertEqual(r[:3], "T05")
                    self.assertEqual(c.cmd("D"), "OK")
                    ends.append(self.finish().replace("held", "run"))
                self.assertEqual(ends[0], ends[1])

    def test_idle(self):
        """--gdb without a client changes nothing; --gdb-wait needs it; an address in use is said"""
        with tempfile.TemporaryDirectory() as d:
            self.start(d, gdb=False)
            a = self.finish()
            self.start(d, "--gdb", "0", gdb=False)
            self.assertEqual(a, self.finish())
            p = subprocess.run([*EMU, os.path.join(d, "t.img"), "--headless", "--gdb-wait"], capture_output=True, text=True, timeout=30)
            self.assertIn("--gdb-wait needs --gdb", p.stderr)


@unittest.skipUnless(asm.TOOLS and HAVE_EMU, "binutils or build/ap30emu missing")
class Symbols(unittest.TestCase):
    """--symbols (src/debug/symbols.c): names in the log, for code that is there, also of a module placed at run time"""
    MODULE = """
    .global mod_entry
    .type mod_entry, %function
    mod_entry:
      ldr r3, =mod_word
      movs r2, #77
      movs r2, #78
      movs r2, #79
      bx lr
      .ltorg
    .size mod_entry, . - mod_entry
    .type mod_word, %object
    mod_word: .word 5
    .size mod_word, 4
    """
    # copies the module to 0x01000201-1, adds the address to its pointer as a loader does, calls it, then loops
    CODE = """
    .type start, %%function
    start:
      ldr r0, =module
      ldr r1, =0x01000200
      movs r2, #%d
    copy:
      ldr r3, [r0], #4
      str r3, [r1], #4
      subs r2, r2, #4
      bne copy
      ldr r1, =0x01000200
      ldr r3, [r1, #%d]
      add r3, r1
      str r3, [r1, #%d]
      ldr r5, =0x01000201
      blx r5
      bl leaf
      ldr r1, =0x01000100
      movs r0, #9
      str r0, [r1]
    hang:
      b hang
      .ltorg
    .size start, . - start
    .type leaf, %%function
    leaf:
      bx lr
    .size leaf, . - leaf
      .align 2
    module:
      .word %s
    """

    def build(self, d, name, src, at):
        s, o, e = (os.path.join(d, name + x) for x in (".s", ".o", ".elf"))
        with open(s, "w") as f:
            f.write(".syntax unified\n.cpu cortex-m3\n.thumb\n.text\n" + src)
        subprocess.run(["arm-none-eabi-as", "-mcpu=cortex-m3", "-o", o, s], check=True)
        subprocess.run(["arm-none-eabi-ld", "-q", "-e", "0", "-Ttext=0x%x" % at, "-o", e, o], check=True)
        b = os.path.join(d, name + ".bin")
        subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", e, b], check=True)
        with open(b, "rb") as f:
            return e, f.read()

    def setUp(self):
        t = tempfile.TemporaryDirectory()
        self.addCleanup(t.cleanup)
        self.d = d = t.name
        self.mod, m = self.build(d, "mod", self.MODULE, 0)
        m += bytes(-len(m) % 4)
        w = struct.unpack("<%dI" % (len(m) // 4), m)
        lit = 4 * w.index(len(m) - 4)                    # the literal with mod_word's address
        self.main, code = self.build(d, "main", self.CODE % (len(m), lit, lit, ",".join(map(hex, w))), mkfw.CODE_PA)
        self.img = os.path.join(d, "t.img")
        with open(self.img, "wb") as f:
            f.write(mkfw.image_of_code(code))

    def run_emu(self, *extra):
        p = subprocess.run([*EMU, self.img, "--headless", "--until", "5ms", *extra], capture_output=True, text=True, timeout=60,
                           stdin=subprocess.DEVNULL)
        return p.returncode, p.stderr

    def test_names(self):
        prof = os.path.join(self.d, "p")
        rc, log = self.run_emu("--symbols", self.main, "--symbols", self.mod, "--trace-pc", "leaf,0x01000204,start+2",
                               "--watch", "0x01000100", "--profile", prof)
        self.assertEqual(rc, 0, log)
        self.assertRegex(log, r"at 0x[0-9a-f]{8} <leaf> .* lr [0-9a-f]{8} <start\+0x")
        self.assertRegex(log, r"at 0x01000204 <mod_entry\+0x4> ")
        self.assertRegex(log, r"at 0x[0-9a-f]{8} <start\+0x2> ")
        self.assertRegex(log, r"watch 0x01000100: 0x00000000 -> 0x00000009 by pc 0x[0-9a-f]{8} <start\+0x")
        self.assertRegex(log, r"coreA: run, pc 0x[0-9a-f]{8} <start\+0x")
        self.assertRegex(log, r"profile: +100\.0 % +start")
        # the samples are the same without a trace, and the run is the same without names
        with open(prof) as f:
            samples = f.read()
        self.assertGreater(samples.count("\n"), 100)
        plain = self.run_emu("--profile", prof)[1]
        with open(prof) as f:
            self.assertEqual(samples, f.read())
        self.assertNotIn("<", plain)
        self.assertEqual(re.findall(r"coreA: .* (\d+) instr", log), re.findall(r"coreA: .* (\d+) instr", plain))

    def test_other_build(self):
        """the ELF file of another build gives no names, and the log says so"""
        other, _ = self.build(self.d, "other", ".type wrong, %function\nwrong:\n.rept 40\nadds r0, #3\n.endr\n.size wrong, . - wrong\n",
                              mkfw.CODE_PA)
        rc, log = self.run_emu("--symbols", other)
        self.assertEqual(rc, 0)
        self.assertNotIn("<wrong", log)
        self.assertIn("from another build?", log)

    def test_refused(self):
        for args, say in ((["--trace-pc", "leaf"], "needs --symbols"), (["--symbols", self.main, "--watch", "nothing"], "no nothing in"),
                          (["--symbols", self.main, "--trace-pc", "leaf+x"], "is not an address"), (["--trace-pc", "0x12q"], "is not an address"),
                          (["--symbols", self.mod, "--trace-pc", "mod_entry"], "gets its address when it is loaded"),
                          (["--symbols", self.img], "not a 32-bit ARM ELF file"), (["--symbols", self.d + "/none"], "No such file")):
            rc, log = self.run_emu(*args)
            self.assertNotEqual(rc, 0, args)
            self.assertIn(say, log)
        self.assertRegex(self.run_emu("--symbols", self.mod + "@0x01000200", "--trace-pc", "mod_entry")[1], "at 0x01000200 <mod_entry>")
        stripped = os.path.join(self.d, "s.elf")
        subprocess.run(["arm-none-eabi-objcopy", "--strip-all", self.main, stripped], check=True)
        self.assertIn("stripped?", self.run_emu("--symbols", stripped)[1])

    def test_module_not_loaded(self):
        """a module that isn't in memory isn't searched for at every line of a trace"""
        absent, _ = self.build(self.d, "absent", ".type gone, %function\ngone:\n.rept 200\nadds r0, #3\n.endr\n.size gone, . - gone\n", 0)
        t = time.monotonic()
        rc, log = self.run_emu("--symbols", absent, "--trace-pc", "0x0305002a")
        self.assertGreater(log.count(" at 0x0305002a "), 20000)
        self.assertLess(time.monotonic() - t, 20)


@unittest.skipUnless(asm.TOOLS and HAVE_EMU, "arm-none-eabi-binutils or build/ap30emu missing")
class Loader(unittest.TestCase):
    """--loader: the boot ROM starts the code in the flash's loader area, at every start; a damaged copy is passed over"""
    SRC = """.syntax unified
.cpu cortex-m3
.thumb
.text
.word 0x03090000
.word go + 1
go: ldr r5, =0x400B0000
  movs r0, #'%s'
  str r0, [r5]
  ldr r1, =0x5002004C
  ldr r2, [r1]
  ldr r3, =0x18CF
  uxth r2, r2
  cmp r2, r3
  ite eq
  moveq r0, #'2'
  movne r0, #'1'
  str r0, [r5]
  movs r0, #10
  str r0, [r5]
  cmp r2, r3
  beq .
  str r3, [r1]
  ldr r0, =3000
1: subs r0, #1
  bne 1b
  ldr r0, =0xE000ED0C
  ldr r1, =0x05FA0004
  str r1, [r0]
  b .
.ltorg
"""

    def test_loader(self):
        with tempfile.TemporaryDirectory() as d:
            fw, code, out, bad, none = (os.path.join(d, n) for n in ("fw", "code", "out", "bad", "none"))
            with open(fw, "wb") as f:
                f.write(mkfw.image("  b .\n"))
            with open(code, "wb") as f:
                f.write(mkfw.assemble_at(self.SRC % "L", 0x03000000))
            def go(*a):
                p = subprocess.run([*EMU, fw, "--headless", "--until", "0.05s", "--set", "loader.boot_rom=0", *a], capture_output=True, text=True, timeout=120)
                return p.returncode, re.findall(r"uart1> (\w+)", p.stderr), p.stderr
            rc, said, log = go("--loader", code, "--export-emmc", out)
            self.assertEqual((rc, said), (0, ["L1", "L2"]), log)      # it runs again after its own soft reset
            p = subprocess.run([*EMU, fw, "--headless", "--until", "0.1s", "--loader", code], capture_output=True, text=True, timeout=120)
            at = [float(t) for t in re.findall(r"\[ *([\d.]+)\] info  uart1> L\d", p.stderr)]
            self.assertEqual([round(t / 0.041) for t in at], [1, 2], p.stderr)   # each start after the boot ROM's 41 ms
            self.assertEqual(go("--loader", code, "--fw2")[1], ["L2"])
            self.assertEqual(go("--loader", "builtin")[1], [])
            rc, said, log = go("--emmc", out, "--loader", "flash")
            self.assertEqual(said, ["L1", "L2"])
            self.assertNotIn("starts the firmware in the dump", log)  # it is the same firmware
            with open(out, "r+b") as f:
                f.seek(0x2000 * 512 + 100)
                was = f.read(1)
                f.seek(-1, 1)
                f.write(bytes([was[0] ^ 1]))
            self.assertIn("starts the firmware in the dump, NOT", go("--emmc", out, "--loader", "flash")[2])
            with open(out, "r+b") as f:                               # the first copy is damaged: the second starts
                f.seek(0x40 * 512)
                f.write(b"\xff" * 512)
            rc, said, log = go("--emmc", out, "--loader", "flash")
            self.assertEqual(said, ["L1", "L2"])
            self.assertIn("copy 1", log)
            with open(out, "r+b") as f:
                for k in range(5):
                    f.seek((0x40 + 0x400 * k) * 512)
                    f.write(b"\xff" * 512)
            rc, said, log = go("--emmc", out, "--loader", "flash")
            self.assertEqual((rc, said), (2, []))
            self.assertIn("no good copy of the loader", log)
            cfg, st, again = (os.path.join(d, n) for n in ("c.toml", "st", "again"))
            with open(cfg, "w") as f:
                f.write('[boot]\nloader = "code"\n')                  # from the configuration's own folder
            with open(again, "w") as f:
                f.write("60ms reset firmware\n")
            self.assertEqual(go("--config", cfg, "--save-state", "40ms:" + st)[1], ["L1", "L2"])
            self.assertEqual(go("--config", cfg, "--loader", "builtin")[1], [])
            rc, said, log = go("--load-state", st, "--input", again, "--until", "0.1s")
            self.assertEqual((rc, said), (0, ["L2"]), log)            # a saved state brings its loader
            self.assertEqual(go("--load-state", st, "--loader", "flash")[0], 1)
            with open(bad, "wb") as f:
                f.write(b"no loader" * 100)
            for name in (bad, none):
                rc, _, log = go("--loader", name)
                self.assertEqual(rc, 1)
                self.assertIn("--loader", log)

    @unittest.skipUnless(os.environ.get("AP30_LOADER"), "AP30_LOADER (a dump of a player's loader area) not set")
    def test_players_own(self):
        """the loader of a real player, from a dump that stays outside: starts, starts again, and its USB mode answers a PC"""
        with tempfile.TemporaryDirectory() as d:
            fw, keys = os.path.join(d, "fw"), os.path.join(d, "keys")
            with open(fw, "wb") as f:
                f.write(mkfw.image("  b .\n"))
            def go(script, *a):
                with open(keys, "w") as f:
                    f.write(script)
                p = subprocess.run([*EMU, fw, "--headless", "--loader", os.environ["AP30_LOADER"], "--input", keys, *a],
                                   capture_output=True, text=True, timeout=120)
                return p.stderr
            log = go("1s reset firmware\n", "--until", "2s")
            self.assertEqual(len(re.findall(r"uart1> Start system", log)), 2)
            self.assertEqual(len(re.findall(r"uart1> CpuFreq=48 MHZ", log)), 2)
            self.assertNotIn("HARDWARE", log)
            log = go("0s press right\n", "--until", "2s", "--vbus", "--usb", "pc")
            self.assertNotIn("Start system", log)
            self.assertIn("FW upgrade mode", log)
            self.assertIn("2207:262d", log)
            self.assertRegex(log, r"usb host: configured")

    @unittest.skipUnless(os.environ.get("AP30_LOADER"), "AP30_LOADER (a dump of a player's loader area) not set")
    def test_players_own_over_usb(self):
        """the answers a real player's loader gives (hidizs-ap30-docs, firmware/boot_loader.md, "Commands seen to work")"""
        with tempfile.TemporaryDirectory() as d:
            fw, keys = os.path.join(d, "fw"), os.path.join(d, "keys")
            with open(fw, "wb") as f:
                f.write(mkfw.image("  b .\n"))
            with open(keys, "w") as f:
                f.write("0s press right\n900ms release right\n")
            p, port, lines = emu_with_usbip(fw, ["--vbus", "--loader", os.environ["AP30_LOADER"], "--input", keys])
            try:
                c = UsbIpClient(port)
                self.assertEqual(c.devlist()[0][1:], (0x2207, 0x262D, [b"\xff\x06\x05"]))
                c.s.close()

                def attach():
                    c = UsbIpClient(port)
                    self.assertEqual(c.attach(), 0)
                    self.assertEqual(c.xfer(0, 0, 0, bytes([0, 9, 1, 0, 0, 0, 0, 0]))[0], 0)
                    return c

                def wait_for(text, times):
                    deadline = time.time() + 20
                    while time.time() < deadline and sum(text in x for x in lines) < times:
                        time.sleep(0.02)
                    self.assertEqual(sum(text in x for x in lines), times, "".join(lines[-15:]))
                c = attach()

                def cmd(op, length, lba=0, n=0, data=b""):
                    cb = struct.pack(">BBIBHB", op, 0, lba, 0, n, 0)
                    cbw = struct.pack("<IIIBBB", 0x43425355, c.seq + 1, length, 0 if data else 0x80, 0, 10) + cb.ljust(16, b"\0")
                    self.assertEqual(c.xfer(1, 0, 31, data=cbw)[0], 0)
                    got = b""
                    if data:
                        self.assertEqual(c.xfer(1, 0, length, data=data)[0], 0)
                    elif length:
                        got = c.xfer(1, 1, length)[1]
                        if len(got) == 13 and got[:4] == b"USBS":      # only its status: refused
                            return None
                    csw = c.xfer(1, 1, 13)[1]
                    self.assertEqual((csw[:4], csw[12]), (b"USBS", 0))
                    return got
                cmd(0x00, 0)
                self.assertEqual(cmd(0x01, 5)[:4], b"EMMC")
                self.assertEqual(cmd(0x1B, 16)[:4], b"C262")          # the player had USBC behind it: probably left in the buffer
                self.assertIsNone(cmd(0xAA, 64))
                with open(fw, "rb") as f:
                    im = f.read(16 * 512).ljust(16 * 512, b"\0")
                self.assertEqual(cmd(0x14, 16 * 512, 0, 16), im)
                self.assertEqual(cmd(0x04, 528, 0x1FC0, 1)[:512], im[:512])
                block = bytes(range(256)) * 32
                cmd(0x15, len(block), 0xF100, 16, block)
                self.assertEqual(cmd(0x14, len(block), 0xF100, 16), block)
                # measured: after the button the first reset leads back here, the next one into the firmware
                for text, times in (("ready to attach", 2), ("Start system", 1)):
                    try:
                        cmd(0xFF, 0)
                    except (EOFError, ConnectionError, AssertionError):
                        pass
                    wait_for(text, times)
                    c.s.close()
                    if "attach" in text:
                        self.assertFalse(any("Start system" in x for x in lines))
                        c = attach()
            finally:
                p.kill()
                p.wait()


@unittest.skipUnless(asm.TOOLS and HAVE_EMU, "binutils or build/ap30emu missing")
class Install(unittest.TestCase):
    """--install: another image over FW1; what else is on the flash stays, and so does the installation with --persist"""
    def test_install(self):
        say = "  ldr r5, =0x400B0000\n  movs r0, #'%s'\n  str r0, [r5]\n  movs r0, #10\n  str r0, [r5]\n  b .\n"
        with tempfile.TemporaryDirectory() as d:
            old, new, dump, out, keep, src = (os.path.join(d, n) for n in ("old", "new", "dump", "out", "keep", "src"))
            for path, c in ((old, "O"), (new, "N")):
                with open(path, "wb") as f:
                    f.write(mkfw.image(say % c))
            os.mkdir(src)
            with open(os.path.join(src, "song.txt"), "w") as f:
                f.write("mine")
            def go(*a):
                p = subprocess.run([*EMU, old, "--headless", "--until", "0.01s", *a], capture_output=True, text=True, timeout=120)
                return p.returncode, re.findall(r"uart1> (\w)", p.stderr), p.stderr
            self.assertEqual(go("--internal-dir", src, "--export-emmc", dump)[1], ["O"])
            self.assertEqual(go("--emmc", dump, "--install", new, "--export-emmc", out)[1], ["N"])
            self.assertEqual(fat_tree(out, 0x84040), host_tree(src))
            other = os.path.join(d, "other")                           # a dump with another firmware: the one given starts, from its slot
            p = subprocess.run([*EMU, new, "--headless", "--until", "0.01s", "--emmc", dump, "--export-emmc", other],
                               capture_output=True, text=True, timeout=120)
            self.assertEqual(re.findall(r"uart1> (\w)", p.stderr), ["N"])
            self.assertIn("the dump holds another firmware", p.stderr)
            with open(other, "rb") as a, open(out, "rb") as b:
                self.assertEqual(a.read(0x84040 * 512), b.read(0x84040 * 512))
            self.assertNotIn("another firmware", go("--emmc", dump)[2])
            with open(dump, "rb") as a, open(out, "rb") as b, open(new, "rb") as n:
                x, y, im = a.read(0x84040 * 512), b.read(0x84040 * 512), n.read()
            im += bytes(-len(im) % 512)
            fw1 = 0x2000 * 512
            self.assertEqual(y, x[:fw1] + im + x[fw1 + len(im):])      # nothing but the slot changed
            self.assertEqual(go("--persist", keep)[1], ["O"])
            self.assertEqual(go("--persist", keep, "--install", new)[1], ["N"])
            self.assertEqual(go("--persist", keep)[1], ["N"])
            self.assertEqual(go("--persist", keep, "--install", old)[1], ["O"])
            self.assertEqual(go()[1], ["O"])
            for bad, why in ((("--install", os.path.join(d, "none")), "--install"), (("--install", os.path.join(src, "song.txt")), "--install"),
                             (("--install", new, "--load-state", "x"), "--load-state")):
                rc, _, log = go(*bad)
                self.assertEqual(rc, 1)
                self.assertIn(why, log)


class CompareSound(unittest.TestCase):
    """tools/compare_sound.py"""
    def test_compare(self):
        tool = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools", "compare_sound.py")
        with tempfile.TemporaryDirectory() as d:
            def wav(name, frames, rate=48000, length=None):
                data = b"".join(struct.pack("<ii", *f) for f in frames)
                n = len(data) if length is None else length
                with open(os.path.join(d, name), "wb") as f:
                    f.write(b"RIFF" + struct.pack("<I", 36 + n) + b"WAVEfmt " + struct.pack("<IHHIIHH", 16, 1, 2, rate, rate * 8, 8, 32) +
                            b"data" + struct.pack("<I", n) + data)
                return os.path.join(d, name)
            def go(*a):
                p = subprocess.run([sys.executable, "-I", tool, *a], capture_output=True, text=True, timeout=60)
                return p.returncode, p.stdout + p.stderr
            tone = [(k * 7919 % 100003 + 1, -k) for k in range(70000)]       # more than one block of the tool
            quiet = [(0, 0)]
            a = wav("a", quiet * 66000 + tone)
            self.assertEqual(go(a, a)[0], 0)
            later = wav("b", quiet * 5 + tone[:69000], length=0)              # starts and ends elsewhere, header never finished
            rc, out = go(a, later)
            self.assertEqual(rc, 0, out)
            self.assertIn("same: 69000 samples", out)
            self.assertEqual(go(a, later, "--min", "2")[0], 2)
            self.assertEqual(go(a, later, "--from-start")[0], 1)
            for bad in (tone[:69000] + [(0, 0)] + tone[69000:], tone[:69000] + tone[69001:], tone[:69000] + [(1, 1)] + tone[69001:]):
                rc, out = go(a, wav("c", bad))                               # a gap, a lost sample, a wrong one
                self.assertEqual(rc, 1)
                self.assertIn("after 69000 equal samples", out)
            self.assertEqual(go(a, wav("e", tone, 44100))[0], 1)
            self.assertEqual(go(a, wav("f", quiet * 10))[0], 2)
            with open(os.path.join(d, "g"), "wb") as f:
                f.write(b"no sound")
            self.assertEqual(go(a, os.path.join(d, "g"))[0], 2)
            self.assertEqual(go(a, os.path.join(d, "none"))[0], 2)


@unittest.skipUnless(HAVE_EMU, "build/ap30emu missing")
class SdExfat(unittest.TestCase):
    def test_sd_dir_as_exfat_holds_the_folder(self):
        with tempfile.TemporaryDirectory() as d:
            src = os.path.join(d, "src")
            for sub in ("Music/Album One", "Empty", "Deep/a/b/c"):
                os.makedirs(os.path.join(src, sub))
            files = {"readme.txt": b"hello exFAT\n", "empty.bin": b"", "Music/A\u00e7\u00e3o \u00e9.txt": b"utf-8\n",
                     "Deep/a/b/c/" + "L" * 200 + ".txt": b"long name\n", "Music/\U00020bb7\u91ce \U0001f3b5.txt": b"pairs\n"}
            for name, size in (("Music/Album One/01.flac", 32768), ("Music/Album One/02.flac", 32769),
                               ("Music/Album One/cover.jpg", 1234567)):
                files[name] = bytes((i * 7 + len(name)) & 255 for i in range(size))
            for name, data in files.items():
                with open(os.path.join(src, name), "wb") as fh:
                    fh.write(data)
            img = os.path.join(d, "t.img")
            with open(img, "wb") as fh:
                fh.write(mkfw.image_of_code(jit_smoke.CODE))
            card = os.path.join(d, "card.img")
            for fs in ("exfat", "exfat:4K", "exfat:128K"):
                p = subprocess.run([*EMU, img, "--headless", "--until", "0.01s", "--sd-dir", src, "--sd-fs", fs,
                                    "--export-sd", card], capture_output=True, text=True, timeout=120)
                self.assertIn("8 files from", p.stderr)
                self.assertEqual(exfat_tree(card, 8192), host_tree(src), fs)
                if shutil.which("fsck.exfat"):
                    part = os.path.join(d, "part.img")
                    with open(card, "rb") as a, open(part, "wb") as b:
                        a.seek(8192 * 512)
                        shutil.copyfileobj(a, b)
                    r = subprocess.run(["fsck.exfat", "-n", part], capture_output=True, text=True)
                    self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
            p = subprocess.run([*EMU, img, "--headless", "--until", "0.01s", "--sd-fs", "exfat:3K"],
                               capture_output=True, text=True, timeout=120)
            self.assertNotEqual(p.returncode, 0)



import check_official  # noqa: E402


def write_wav(path, frames, ch, fs=44100, bits=16):
    n = bits // 8
    data = b"".join(v.to_bytes(n, "little", signed=True) for f in frames for v in f)
    with open(path, "wb") as fh:
        fh.write(b"RIFF" + struct.pack("<I", 36 + len(data)) + b"WAVEfmt " +
                 struct.pack("<IHHIIHH", 16, 1, ch, fs, fs * n * ch, n * ch, bits) + b"data" +
                 struct.pack("<I", len(data)) + data)
    return data


@unittest.skipUnless(shutil.which("cc") and shutil.which("ffmpeg"), "cc or ffmpeg missing")
class ApeEncoder(unittest.TestCase):
    """tests/apeenc.c makes the APE files of check_official's HIFIACC checks: ffmpeg must decode them exactly"""

    def test_every_level_and_version_decodes_exactly(self):
        with tempfile.TemporaryDirectory() as d:
            enc = check_official.build_apeenc(d)
            self.assertTrue(enc)
            x, frames = 7, []
            for i in range(30000):                 # tones, noise, and a clipped loud stretch
                x = (x * 1103515245 + 12345) & 0x7FFFFFFF
                nz = ((x >> 8) & 0x7FF) - 1024
                v = 9000 * math.sin(i * 0.0627) + 4000 * math.sin(i * 0.31) + nz
                v *= 4 if 12000 <= i < 15000 else 1
                frames.append(tuple(max(-32768, min(32767, int(v * (1 + c) / 2 + c * nz))) for c in range(2)))
            frames24 = [tuple(max(-(1 << 23), v * 256 + ((i * 37 + c * 11) % 511) - 255) for c, v in enumerate(f))
                        for i, f in enumerate(frames)]
            for ch, bits in ((2, 16), (1, 16), (2, 24)):
                wav = os.path.join(d, "in%d-%d.wav" % (ch, bits))
                pcm = write_wav(wav, [f[:ch] for f in (frames24 if bits == 24 else frames)], ch, bits=bits)
                for version, levels in ((3990, (1000, 2000, 3000, 4000, 5000)), (3970, (2000, 3000, 4000))):
                    for level in levels:
                        ape = os.path.join(d, "t.ape")
                        subprocess.run([enc, "-l", str(level), "-v", str(version)] +
                                       (["-b", "8192"] if version >= 3980 else []) + [wav, ape], check=True)
                        out = subprocess.run(["ffmpeg", "-loglevel", "error", "-err_detect", "crccheck+explode", "-i",
                                              ape, "-f", "s%dle" % bits, "-"], capture_output=True, timeout=120)
                        self.assertEqual(out.returncode, 0, out.stderr)
                        self.assertTrue(out.stdout == pcm, "%d ch, %d bit, version %d, level %d"
                                        % (ch, bits, version, level))


import jit_loops  # noqa: E402
import jit_smoke  # noqa: E402


class JitSmoke(unittest.TestCase):
    @unittest.skipUnless(asm.TOOLS, "binutils missing")
    def test_code_is_the_assembled_source(self):
        self.assertEqual(mkfw.assemble(jit_smoke.SOURCE), jit_smoke.CODE)

    def test_smoke_checksum_is_the_programs(self):
        n = 2000
        s = bytearray(n)
        p = 2
        while p * p < n:
            if not s[p]:
                for q in range(p * p, n, p):
                    s[q] = 1
            p += 1
        r0, m = 0, 0xFFFFFFFF
        for k in range(2, n):
            if not s[k]:
                r0 ^= ((k >> 3) * k) & m
            r0 = ((r0 << 1) | (r0 >> 31)) & m
        for w in struct.unpack("<32I", bytes(s[:128])):
            r0 = ((r0 + w) * 33) & m
        self.assertEqual("%08x" % r0, jit_smoke.CHECKSUM)

    @unittest.skipUnless(HAVE_EMU, "build/ap30emu missing")
    def test_jit_runs_match_the_interpreter(self):
        with tempfile.TemporaryDirectory() as d:
            img = os.path.join(d, "s.img")
            with open(img, "wb") as f:
                f.write(mkfw.image_of_code(jit_smoke.CODE))
            runs = [jit_smoke.run(EMU, img, *x) for x in (("--jit-hot", "1"), (), ("--no-jit",))]
        self.assertTrue(all(r[0] == jit_smoke.CHECKSUM and r[1] == runs[2][1] and r[3] == 0 for r in runs), runs)

    @unittest.skipUnless(HAVE_EMU, "build/ap30emu missing")
    def test_trace_pc_inside_blocks_and_past_eight(self):
        # --trace-pc fires at every arrival, also mid-block and at return addresses with the JIT compiling at once;
        # the addresses that count are 9th to 12th (earlier builds kept 8 and dropped the rest without a word)
        unused = ["0x%x" % (0x03050100 + 4 * k) for k in range(8)]          # past the program: never reached
        hits = {0x0305000C: 2001, 0x03050026: 3004, 0x03050040: 1998, 0x03050076: 32}  # mid-block, IT, after a BL
        arg = ",".join(unused + ["0x%x" % a for a in hits])
        with tempfile.TemporaryDirectory() as d:
            img = os.path.join(d, "s.img")
            with open(img, "wb") as f:
                f.write(mkfw.image_of_code(jit_smoke.CODE))
            for extra in (["--jit-hot", "1"], ["--no-jit"]):
                p = subprocess.run(EMU + [img, "--headless", "--until", "0.2s", "--trace-pc", arg] + extra,
                                   capture_output=True, text=True, timeout=600)
                self.assertEqual(p.returncode, 0, p.stderr[-2000:])
                seen = collections.Counter(int(x, 16) for x in re.findall(r"coreA: at (0x[0-9a-f]{8})", p.stderr))
                self.assertEqual(dict(seen), hits, extra)
            p = subprocess.run(EMU + [img, "--headless", "--until", "0.1s",
                                      "--trace-pc", ",".join("0x%x" % (0x03050100 + 4 * k) for k in range(33))],
                               capture_output=True, text=True, timeout=600)
            self.assertNotEqual(p.returncode, 0)
            self.assertIn("--trace-pc: at most 32 addresses", p.stderr)


@unittest.skipUnless(asm.TOOLS and HAVE_EMU, "binutils or build/ap30emu missing")
def png(path, w, h, rows, ctype, depth=8, extra=b"", interlace=0, level=9, filters=False):
    """rows: packed bytes per line; filters: a different filter type on every line"""
    def chunk(k, b):
        return struct.pack(">I", len(b)) + k + b + struct.pack(">I", zlib.crc32(k + b))
    bpp = max(1, {0: 1, 2: 3, 3: 1, 4: 2, 6: 4}[ctype] * depth // 8)
    raw, up = b"", bytes(len(rows[0]))
    for y, r in enumerate(rows):
        f, out = y % 5 if filters else 0, bytearray()
        for i, v in enumerate(r):
            a, b, c = (r[i - bpp] if i >= bpp else 0), up[i], (up[i - bpp] if i >= bpp else 0)
            q = a + b - c
            pa, pb, pc = abs(q - a), abs(q - b), abs(q - c)
            pre = (0, a, b, (a + b) // 2, a if pa <= pb and pa <= pc else b if pb <= pc else c)[f]
            out.append((v - pre) & 255)
        raw += bytes([f]) + out
        up = r
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, depth, ctype, 0, 0, interlace)) + extra +
                chunk(b"IDAT", zlib.compress(raw, level)) + chunk(b"IEND", b""))


class PngReader(unittest.TestCase):
    """src/util/png_read.c: every kind of picture an editor may write"""
    W, H = 37, 23

    def read(self, path):
        import ctypes
        import cpulib
        f = ctypes.CDLL(cpulib._LIB).png_read
        f.restype, f.argtypes = ctypes.c_char_p, [ctypes.c_char_p, ctypes.c_void_p, ctypes.c_uint, ctypes.c_uint]
        out = (ctypes.c_uint32 * (self.W * self.H))()
        return f(path.encode(), out, self.W, self.H), list(out)

    def test_kinds(self):
        import random
        rnd = random.Random(5)
        W, H = self.W, self.H
        chunk = lambda k, b: struct.pack(">I", len(b)) + k + b + struct.pack(">I", zlib.crc32(k + b))  # noqa: E731
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "a.png")
            for filters in False, True:
                for level in 0, 1, 9:
                    for ctype, n in (0, 1), (2, 3), (4, 2), (6, 4):
                        # few colours in runs, so that there is something to repeat
                        px = [[tuple(rnd.choice((0, 7, 200, 255)) for _ in range(n)) if x % 3 == 0 or not x else None for x in range(W)] for _ in range(H)]
                        for r in px:
                            for x in range(W):
                                r[x] = r[x] or r[x - 1]
                        png(p, W, H, [bytes(v for q in r for v in q) for r in px], ctype, level=level, filters=filters)
                        want = [(q[-1] if n in (2, 4) else 255) << 24 | ((q[0] << 16 | q[1] << 8 | q[2]) if n > 2 else q[0] * 0x10101)
                                for r in px for q in r]
                        self.assertEqual(self.read(p), (None, want), (ctype, filters, level))
            for depth in 1, 2, 4, 8:             # palette with transparency, and grey
                top = (1 << depth) - 1
                px = [[rnd.randint(0, top) for _ in range(W)] for _ in range(H)]
                rows = []
                for r in px:
                    v = 0
                    for x in r:
                        v = v << depth | x
                    pad = -W * depth % 8
                    rows.append((v << pad).to_bytes((W * depth + pad) // 8, "big"))
                pal = [(i * 5 & 255, 255 - i, i) for i in range(top + 1)]
                png(p, W, H, rows, 3, depth, chunk(b"PLTE", bytes(v for c in pal for v in c)) + chunk(b"tRNS", b"\0"))
                want = [(0 if i == 0 else 255) << 24 | pal[i][0] << 16 | pal[i][1] << 8 | pal[i][2] for r in px for i in r]
                self.assertEqual(self.read(p), (None, want), depth)
                png(p, W, H, rows, 0, depth)
                self.assertEqual(self.read(p), (None, [255 << 24 | i * 255 // top * 0x10101 for r in px for i in r]), depth)

    def test_refused(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "a.png")
            rows = [bytes(3 * self.W)] * self.H
            png(p, self.W + 1, self.H, [r + b"abc" for r in rows], 2)
            self.assertIn(b"not 296x240", self.read(p)[0])
            png(p, self.W, self.H, rows, 2, interlace=1)
            self.assertIn(b"isn't supported", self.read(p)[0])
            png(p, self.W, self.H, rows[1:], 2)
            self.assertEqual(self.read(p)[0], b"damaged")
            with open(p, "wb") as f:
                f.write(b"GIF89a" + bytes(50))
            self.assertEqual(self.read(p)[0], b"not a PNG picture")
            self.assertEqual(self.read(p + "x")[0], b"cannot open")


# sends "up", then "go" and an unfinished "pro#mpt" when Right is pressed
TALKER = """
  ldr r5, =0x400B0000          @ UART1
  movs r0, #'u'
  str r0, [r5]
  movs r0, #'p'
  str r0, [r5]
  movs r0, #10
  str r0, [r5]
  ldr r4, =0x400D0000          @ SAR-ADC
1:movs r1, #0x19
  str r1, [r4, #8]             @ channel 1 (the keys), power, start
5:ldr r1, [r4, #4]
  lsls r1, r1, #31
  bne 5b                       @ busy
  ldr r0, [r4]
  cmp r0, #100                 @ Right is code 0, no key is 1023
  bhs 1b
  adr r1, 3f
2:
  ldrb r0, [r1], #1
  cbz r0, 4f
  str r0, [r5]
  b 2b
4:
  b 4b
  .align 2
3:
  .asciz "go\\npro#mpt"
  .align 2
"""


class Waits(unittest.TestCase):
    """input scripts that wait, --expect-text and --fail-text"""
    def test_text(self):
        rc, log = run_script(TALKER, 'wait uart "up" 1s\n+100ms tap right\nwait uart1 "o" 1s\nwait uart "pro#mpt" 1s   # not a comment\n'
                             '+50ms quit\n')
        self.assertEqual(rc, 0, log)
        self.assertIn("verdict: passed (3 of 3 waits, 0 expected texts)", log)
        self.assertLess(float(re.search(r"line 3: uart \"o\", ([0-9.]+) s after the last key", log)[1]), 0.02)
        # another port; text from before the last wait; nothing
        for wait in 'wait uart2 "up" 50ms', 'wait uart "up" 50ms\nwait uart "up" 50ms', 'wait uart "x" 50ms':
            rc, log = run_script(TALKER, wait + "\n")
            self.assertEqual(rc, 7, log)
            self.assertIn("in vain", log)
            self.assertIn("verdict: FAILED", log)

    def test_expectations(self):
        for extra, want in ((["--expect-text", "up"], 0), (["--expect-text", "up", "--expect-text", "go"], 7), (["--fail-text", "up"], 7),
                            (["--fail-text", "go", "--expect-text", "up"], 0)):
            rc, log = run_script(TALKER, "0.1s quit\n", extra=extra)
            self.assertEqual(rc, want, log)
        self.assertIn("1 expected texts", log)

    def test_picture_and_light(self):
        with tempfile.TemporaryDirectory() as d:
            p, q = os.path.join(d, "p.png"), os.path.join(d, "q.png")
            script = "0.1s dump %s\nwait screen %s 1s\nwait still 200ms 1s\nwait dark 0s\nwait silence 100ms 1s\n" % (p, p)
            rc, log = run_script(TALKER, script)
            self.assertEqual(rc, 0, log)
            self.assertIn("the screen is dark: this is the panel's memory", log)
            a = run_script(TALKER, "wait change 100ms\n")
            self.assertEqual(a[0], 7)
            self.assertIn("the screen is dark", a[1])
            self.assertEqual(run_script(TALKER, "wait lit 100ms\n")[0], 7)
            self.assertEqual(run_script(TALKER, "wait sound 100ms\n")[0], 7)
            # one pixel of another colour, then the same one transparent
            with open(p, "rb") as f:
                raw = zlib.decompress(b"".join(re.findall(rb"IDAT(.*)....\0\0\0\0IEND", f.read(), re.S)))
            rows = [bytearray(v for x in range(296) for v in (*raw[y * 889 + 1 + 3 * x:y * 889 + 4 + 3 * x], 255)) for y in range(240)]
            rows[7][4 * 5] ^= 0x55
            png(q, 296, 240, [bytes(r) for r in rows], 6)
            rc, log = run_script(TALKER, "wait screen %s 100ms\n" % q)
            self.assertEqual(rc, 7)
            self.assertIn("1 pixels differ, in x 5 to 5, y 7 to 7", log)
            rows[7][4 * 5 + 3] = 0
            png(q, 296, 240, [bytes(r) for r in rows], 6)
            self.assertEqual(run_script(TALKER, "wait screen %s 100ms\n" % q)[0], 0)

    def test_end(self):
        with tempfile.TemporaryDirectory() as d:
            img, sc = os.path.join(d, "t.img"), os.path.join(d, "in.txt")
            with open(img, "wb") as f:
                f.write(mkfw.image(TALKER))
            with open(sc, "w") as f:
                f.write('wait uart "up" 1s\n+30s tap a\n')
            p = subprocess.run([*EMU, img, "--headless", "--input", sc], capture_output=True, text=True, timeout=60)
        self.assertEqual(p.returncode, 0, p.stderr)      # without --until: up to the last line
        self.assertIn("[  30.1", p.stderr)
        rc, log = run_script(TALKER, 'wait uart "x" 50s\n', until="100ms")
        self.assertEqual(rc, 7)
        self.assertIn("the run ended before the wait in line 1", log)

    def test_refused(self):
        for script, say in (('wait uart "up"\n', "needs a limit"), ('1s wait lit 5s\n', "no time of its own"), ("wait lit 5s\n6s tap a\n", "write +200ms"),
                            ("wait still 5s 1s\n", "limit is shorter"), ("wait screen none.png 1s\n", "none.png: cannot open"), ("wait for it 1s\n", "not understood"),
                            ('wait uart up 1s\n', "not understood"), ("wait lit soon\n", "not understood")):
            rc, log = run_script(TALKER, script)
            self.assertEqual(rc, 1, script)
            self.assertIn(say, log)

    def test_same_moment_in_file_order(self):
        rc, log = run_script(WHEEL_DECODER, "0.5s wheel +1\n0.6s battery 3000\n0.6s battery 3500\n0.6s battery 3700\n0.7s quit\n")
        self.assertEqual(re.findall(r"battery (\d+) mV", log), ["3000", "3500", "3700"])


class Report(unittest.TestCase):
    """--report and --expect (src/front/report.c)"""
    def run_emu(self, body, *extra, script=None):
        with tempfile.TemporaryDirectory() as d:
            img, out, sc = (os.path.join(d, n) for n in ("t.img", "r.json", "s"))
            with open(img, "wb") as f:
                f.write(mkfw.image(body))
            if script:
                with open(sc, "w") as f:
                    f.write(script)
            p = subprocess.run([*EMU, img, "--headless", "--until", "100ms", "--report", out, *(["--input", sc] if script else []), *extra],
                               capture_output=True, text=True, timeout=60)
            rep = None
            if os.path.exists(out):
                with open(out) as f:
                    rep = json.load(f)
        return p.returncode, p.stderr, rep

    def test_figures(self):
        rc, log, rep = self.run_emu("b .", script="50ms tap a\n")
        f = rep["figures"]
        self.assertEqual((rc, rep["exit_status"], rep["image"], rep["ap30_timing"]), (0, 0, "t.img", True))
        self.assertAlmostEqual(f["run.time"], 0.1, 6)
        self.assertGreater(f["core_a.load"], 99.9)
        self.assertEqual(f["core_b.load"], 0)
        # nothing of this happened; a key with the screen dark isn't counted
        self.assertEqual([f[k] for k in ("screen.first_light", "key.median", "sound.first", "sound.longest_gap", "microsd.slowest_write")], [None] * 5)
        self.assertEqual((f["key.count"], f["sound.gaps"], f["microsd.commands"]), (0, 0, 0))
        rc, log, rep = self.run_emu("cpsid i\n1:\nwfi\nb 1b", "--set", "storage=x2")
        self.assertLess(rep["figures"]["core_a.load"], 0.1)
        self.assertFalse(rep["ap30_timing"])

    def test_expectations(self):
        rc, log, rep = self.run_emu("b .", "--expect", "sound.gaps == 0", "--expect", "core_a.load>=99%", "--expect", "run.time < 100001us")
        self.assertEqual(rc, 0, log)
        self.assertIn("verdict: passed (0 of 0 waits, 0 expected texts, 3 of 3 figures)", log)
        # not so; and what never happened meets nothing
        for bad in "core_a.load < 50", "sound.first < 5s", "sound.first != 5s", "key.slowest > 0s":
            rc, log, rep = self.run_emu("b .", "--expect", bad, "--expect", "run.resets==0")
            self.assertEqual((rc, rep["exit_status"]), (7, 7), bad)
            self.assertIn("NOT met", log)
            self.assertIn("1 of 2 figures", log)

    def test_timings_used(self):
        rc, log, rep = self.run_emu("b .", "--timing-report")
        self.assertEqual((rc, rep["timings"]), (0, {}))
        self.assertIn("timing report: shares are of the whole run", log)
        self.assertNotIn("guessed:", log)

    @unittest.skipUnless(HAVE_GCC, "arm-none-eabi-gcc missing")
    def test_timings_used_by_an_adc(self):
        body = c_body(os.path.join(os.path.dirname(os.path.abspath(__file__)), "adcuse.c"))
        rc, log, rep = self.run_emu(body, "--timing-report", "--set", "input.adc_conversion=20us")
        used = rep["timings"]["input.adc_conversion"]
        self.assertEqual((used["known"], used["changed"], used["uses"]), ("documented", True, 3))
        self.assertAlmostEqual(used["time"], 60e-6, 7)
        self.assertRegex(log, r"timing report:   input.adc_conversion 20us +3 x +0.060 ms +0.06 %  .changed")
        # the third begins and the run ends during it: only what lay inside counts
        rc, log, rep = self.run_emu(body, "--timing-report", "--set", "input.adc_conversion=40ms")
        used = rep["timings"]["input.adc_conversion"]
        self.assertEqual(used["uses"], 3)
        self.assertAlmostEqual(used["time"], 0.1, 3)

    @unittest.skipUnless(HAVE_GCC, "arm-none-eabi-gcc missing")
    def test_sound_gaps(self):
        rc, log, rep = self.run_emu(c_body(os.path.join(os.path.dirname(os.path.abspath(__file__)), "soundgap.c")), "--log-level", "3")
        f = rep["figures"]
        self.assertEqual((f["sound.gaps"], f["sound.underruns"]), (2, 3), log[-3000:])
        self.assertAlmostEqual(f["sound.longest_gap"], 0.005, 4)
        at = [float(x) for x in re.findall(r"underrun (?:starts|ends) at ([\d.]+)", log)]
        self.assertAlmostEqual(f["sound.longest_gap"], at[3] - at[2], 5)

    def test_refused(self):
        for bad, say in (("speed < 3", "no figure"), ("run.time < 3", "give s, ms or us"), ("run.time 3s", "not understood"), ("run.resets < 3 ms", "not understood"),
                         ("run.resets =! 3", "not understood"), ("run.resets < 3 or so", "not understood"), ("run.time < nan s", "not understood")):
            rc, log, _ = self.run_emu("b .", "--expect", bad)
            self.assertEqual(rc, 1, bad)
            self.assertIn(say, log)
        self.assertIn("key.slowest", subprocess.run([*EMU, "--expect", "list"], capture_output=True, text=True).stdout)


class Experiment(unittest.TestCase):
    """tools/experiment.py, on a firmware that makes three ADC conversions and then starts I2S1"""
    BODY = """
      ldr r4, =0x400D0000
      movs r5, #3
    1:
      movs r1, #0
      str r1, [r4, #8]
      movs r1, #0x18
      str r1, [r4, #8]
    2:
      ldr r1, [r4, #4]
      lsls r1, r1, #31
      bne 2b
      subs r5, #1
      bne 1b
      ldr r0, =0x40180020
      ldr r1, =0xFFFF0200
      str r1, [r0]
      ldr r0, =0x40030000
      ldr r1, =0x0003003F
      str r1, [r0, #8]
      movs r1, #1
      str r1, [r0, #0x1C]
      b .
      .ltorg
    """
    DONE = ("--expect", "sound.underruns == 1")      # I2S1 runs, with nothing to play

    def tool(self, *args, extra=DONE):
        with tempfile.TemporaryDirectory() as d:
            img = os.path.join(d, "t.img")
            with open(img, "wb") as f:
                f.write(mkfw.image(self.BODY))
            tool = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools", "experiment.py")
            return subprocess.run([sys.executable, tool, *args, "--", *EMU, img, "--headless", "--until", "10ms", *extra],
                                  capture_output=True, text=True, timeout=120)

    def test_sweep_and_guesses(self):
        p = self.tool("sweep", "input.adc_conversion", "13us", "1ms", "4ms", "--show", "run.time", "--jobs", "2")
        self.assertEqual((p.returncode, p.stdout.count(" ok "), p.stdout.count(" FAILS ")), (0, 3, 1), p.stdout + p.stderr)
        self.assertIn("the verdict changes between 1ms and 4ms", p.stdout)
        p = self.tool("guesses")
        self.assertEqual((p.returncode, p.stdout.strip()), (0, "the run uses no guessed timing"), p.stderr)
        p = self.tool("sweep", "input.adc_conversion", "x1", "x10000", "x0.00001")          # no exponents for the emulator
        self.assertEqual((p.returncode, p.stdout.count(" ok "), p.stdout.count(" FAILS ")), (0, 3, 1), p.stdout + p.stderr)

    def test_limit(self):
        # I2S1 must start 1 ms before the end for its first look at the empty FIFO: 9 ms for three conversions
        p = self.tool("limit", "input.adc_conversion", "1ms", "9ms", "--within", "2")
        self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
        m = re.search(r"passes at ([\d.]+)ms, fails at ([\d.]+)ms", p.stdout)
        self.assertTrue(2.93 < float(m[1]) < 3.0 <= float(m[2]) < 3.07, p.stdout)
        self.assertIn("the AP30's: 13us, so it passes at 2", p.stdout)
        p = self.tool("limit", "input.adc_conversion", "x1", "x2")
        self.assertEqual(p.returncode, 1)
        self.assertIn("nothing to search between", p.stdout)

    def test_suspects(self):
        p = self.tool("suspects")
        self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
        self.assertIn("none of these changes the verdict", p.stdout)
        p = self.tool("suspects", "--factor", "500")
        self.assertEqual(p.returncode, 7, p.stdout + p.stderr)
        self.assertIn("input.adc_conversion=x500 changes the verdict", p.stdout)

    def test_refused(self):
        for args, extra in ((("sweep", "no.such", "1ms"), ()), (("limit", "input.adc_conversion", "x1", "5ms"), ()),
                            (("sweep", "input.adc_conversion", "1ms", "--show", "speed"), ()), (("guesses",), ("--no-such-option",))):
            p = self.tool(*args, extra=extra)
            self.assertEqual(p.returncode, 1, p.stdout)
            self.assertIn("experiment.py: ", p.stderr)

    def test_faults(self):
        # the DAC's I2C bus is never used, a hung ADC conversion isn't in the list; the firmware's three conversions take 39 us
        with tempfile.TemporaryDirectory() as d:
            sc = os.path.join(d, "in.txt")
            for script, code, says in (("1ms FAULT  # here\n9ms quit\n", 7, "3 faults: 0 passed, 1 failed, 1 left no trace, 1 not tried"),
                                       ("9ms quit\n", 1, "TIME FAULT"), ("1ms FAULT\n2ms FAULT\n", 1, "TIME FAULT"),
                                       ("1ms no such line\n1ms FAULT\n", 1, "exit status 1")):
                with open(sc, "w") as f:
                    f.write(script)
                p = self.tool("faults", "--only", "^(i2c1 nak|dmac1 5 stall 100ms)$", "--add", "reset", "--jobs", "2",
                              extra=("--input", sc, "--expect", "run.resets == 0"))
                self.assertEqual(p.returncode, code, p.stdout + p.stderr)
                self.assertIn(says, p.stdout + p.stderr)
                with open(sc) as f:
                    self.assertEqual(f.read(), script)
            p = self.tool("faults", extra=())
            self.assertEqual((p.returncode, "needs an --input script" in p.stderr), (1, True), p.stderr)
            p = self.tool("faults", "--only", "xyz", extra=("--input", sc))
            self.assertEqual(p.returncode, 1, p.stdout)


    def test_random_keys(self):
        # a firmware that switches the player off when Right is pressed (key code 0): one key of the many is enough
        with tempfile.TemporaryDirectory() as d:
            img, sc, out = os.path.join(d, "t.img"), os.path.join(d, "in.txt"), os.path.join(d, "keys-3.txt")
            with open(img, "wb") as f:
                f.write(mkfw.image(POWER_CYCLES.replace("cmp r0, #900", "cmp r0, #60")))
            with open(sc, "w") as f:
                f.write("10ms KEYS\n")
            tool = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools", "experiment.py")

            def go(*args):
                return subprocess.run([sys.executable, tool, "keys", "--time", "10s", "--no-alive", "--out", d, *args, "--", *EMU, img, "--headless", "--input", sc],
                                      capture_output=True, text=True, timeout=120)
            p = go("--seeds", "3")
            self.assertEqual(p.returncode, 7, p.stdout + p.stderr)
            self.assertIn("the player switched itself off", p.stdout)
            self.assertEqual(go("--seeds", "3", "--off-ok").returncode, 0)
            self.assertRegex(p.stdout, r"seed 3: 1 of its \d+ lines are enough")
            with open(out) as f:
                lines = f.read().split("\n")
            self.assertRegex(lines[0], r"^\d+ms tap right \d+ms$")
            self.assertEqual(len(lines), 3)
            self.assertEqual(subprocess.run([*EMU, img, "--headless", "--input", out], capture_output=True, timeout=60).returncode, 6)
            p = go("--seeds", "3-4", "--keys", "up,down,left")
            self.assertEqual((p.returncode, p.stdout.count(" ok ")), (0, 2), p.stdout + p.stderr)
            # with plugs and faults, all of which the emulator has to understand; the whole script is saved
            p = go("--seeds", "5", "--time", "60s", "--plugs", "--faults", "--shrink", "0")
            self.assertEqual(p.returncode, 7, p.stdout + p.stderr)
            with open(os.path.join(d, "keys-5.txt")) as f:
                mixed = f.read()
            for word in "vbus", "microsd o", "headphone_", "irq ", "tap ", "wheel ":
                self.assertIn(word, mixed)
            for bad in (("--seeds", "x"), ("--seeds", "4-3"), ("--time", "5")):
                self.assertEqual(go(*bad).returncode, 1, bad)
            with open(sc, "a") as f:
                f.write("20ms tap a\n")
            self.assertEqual(go().returncode, 1)


class Recorded(unittest.TestCase):
    """--record and S in the window (src/front/session.c): the script repeats the run exactly"""
    # sends every change of the keys' ADC value and of the wheel's and plugs' pins, so that both differ if a key comes at another moment
    CODE = """
  ldr r4, =0x400D0000          @ SAR-ADC
  ldr r5, =0x400B0000          @ UART1
  mov r7, #-1
  movs r3, #0                  @ turns of the loop: a time stamp
1:movs r1, #0x19
  str r1, [r4, #8]
2:ldr r1, [r4, #4]
  lsls r1, r1, #31
  bne 2b
  adds r3, #1
  ldr r6, [r4]
  cmp r6, r7
  beq 1b
  mov r7, r6
  eor r1, r3, r6
  and r1, r1, #15
  add r1, r1, #'A'
  str r1, [r5]
  movs r1, #10
  str r1, [r5]
  b 1b
"""

    @unittest.skipIf(os.name == "nt" or not shutil.which("cc"), "needs LD_PRELOAD and a compiler")
    def test_same_run(self):
        env = dict(os.environ, SDL_VIDEODRIVER="dummy", SDL_AUDIODRIVER="dummy", SDL_RENDER_DRIVER="software")
        with tempfile.TemporaryDirectory() as d:
            here = os.path.dirname(os.path.abspath(__file__))
            so, img, rec = (os.path.join(d, n) for n in ("keys.so", "a b's.img", "rec.txt"))
            if subprocess.run(["cc", "-shared", "-fPIC", "-o", so, os.path.join(here, "window_keys.c"), "-ldl"], capture_output=True).returncode:
                self.skipTest("no SDL3 headers")
            with open(img, "wb") as f:
                f.write(mkfw.image(self.CODE))
            emu = [os.path.abspath(EMU[0]), *EMU[1:]]
            p = subprocess.Popen([*emu, img, "--record", rec, "--set", "storage=x2"], stderr=subprocess.PIPE, text=True, cwd=d,
                                 env=dict(env, LD_PRELOAD=so), stdin=subprocess.DEVNULL)
            try:
                log = p.communicate(timeout=20)[1]
            except subprocess.TimeoutExpired:
                p.kill()
                log = p.communicate()[1]
                self.skipTest("the keys don't reach the window (SDL linked statically?)")
            if "SDL_Init" in log or "window:" in log or "no window" in log or not os.path.exists(rec):
                self.skipTest("no window in this build or on this machine")
            with open(rec) as f:
                text = f.read()
            self.assertGreater(len(text.splitlines()), 15, text)
            cmd = re.search(r"^#   ap30emu(.*)$", text, re.M)[1]
            self.assertIn("--set storage=x2", cmd)
            # as written, through a shell; and what S saved
            q = subprocess.run([" ".join(map(shlex.quote, emu)) + cmd], shell=True, capture_output=True, text=True, cwd=d, timeout=60)
            self.assertEqual(q.returncode, 0, q.stderr)
            what = lambda s: re.findall(r"\] info  (?:uart1>|coreA:) .*", s)  # noqa: E731
            self.assertGreater(len(what(log)), 10)
            self.assertEqual(what(log), what(q.stderr))
            with open(os.path.join(d, "ap30emu-000.txt")) as f:
                saved = f.read()
            lines = lambda s: [x for x in s.splitlines() if not x.startswith("#")]  # noqa: E731
            self.assertEqual(lines(saved)[:-1], lines(text)[:len(lines(saved)) - 1])
            self.assertTrue(lines(saved)[-1].endswith("s quit"))

    def test_refused(self):
        with tempfile.TemporaryDirectory() as d:
            img = os.path.join(d, "t.img")
            with open(img, "wb") as f:
                f.write(mkfw.image(self.CODE))
            p = subprocess.run([*EMU, img, "--headless", "--record", os.path.join(d, "r")], capture_output=True, text=True, timeout=30)
            self.assertEqual(p.returncode, 1)
            self.assertIn("there is none here", p.stderr)

    def test_quit_beyond_the_default_end(self):
        """without --until a script that says quit runs until then, not only 10 s"""
        with tempfile.TemporaryDirectory() as d:
            img, sc = os.path.join(d, "t.img"), os.path.join(d, "s")
            with open(img, "wb") as f:
                f.write(mkfw.image("wfi\nb ."))
            with open(sc, "w") as f:
                f.write("12s quit\n")
            p = subprocess.run([*EMU, img, "--headless", "--input", sc], capture_output=True, text=True, timeout=60)
            self.assertEqual(p.returncode, 0)
            self.assertIn("[  12.000000] info  coreA", p.stderr)


class Inputs(unittest.TestCase):
    def test_wheel_steps(self):
        rc, log = run_script(WHEEL_DECODER, "0.5s wheel +3\n1s wheel -2\n1.5s quit\n")
        steps = re.findall(r"uart1> ([UD])$", log, re.M)
        self.assertEqual("".join(steps), "UUUDD")
        self.assertEqual(rc, 0)

    def test_wheel_time_per_detent(self):
        # `wheel N TIME`: TIME per detent; a later plain `wheel` is back to 20 ms per detent
        rc, log = run_script(WHEEL_DECODER, "0.5s wheel +2 200ms\n1.2s wheel -2\n1.5s quit\n")
        t = [float(x) for x in re.findall(r"^\[ *([0-9.]+)\] info  uart1> [UD]$", log, re.M)]
        self.assertEqual(re.findall(r"uart1> ([UD])$", log, re.M), ["U", "U", "D", "D"], log)
        self.assertAlmostEqual(t[1] - t[0], 0.2, delta=0.002)
        self.assertAlmostEqual(t[3] - t[2], 0.02, delta=0.002)
        self.assertEqual(rc, 0)

    def test_battery_step_and_ramp(self):
        # SAR-ADC channel 0 printed in hex whenever it changes: 3950 mV at start (code 808), a step to 3000 mV
        # (614), then a 100 ms ramp to 4000 mV (819) in 10 ms steps
        rc, log = run_script(BATTERY_PRINT, "0.1s battery 3000\n0.2s battery 4000 100ms\n0.4s quit\n", until="1s")
        codes = [int(x, 16) for x in re.findall(r"uart1> ([0-9a-f]{3})$", log, re.M)]
        self.assertEqual(codes[:2], [808, 614], log)
        self.assertEqual(codes[-1], 819, log)
        ramp = codes[2:]
        self.assertGreaterEqual(len(ramp), 8, codes)
        self.assertEqual(ramp, sorted(ramp), codes)
        self.assertIn("input: battery 3000 -> 4000 mV over 0.100 s", log)

    def test_charger_pin_and_usb_status_follow_the_cable(self):
        # MUNIX M5: status 0xE and pin 0 with the cable in, 0 and 1 without; with the cable and a full battery the pin is 1 too
        rc, log = run_script(CHARGER_PRINT, "0.1s vbus on\n0.2s charger done\n0.3s vbus off\n0.4s vbus on\n0.5s charger charging\n0.6s reset\n0.7s quit\n")
        self.assertEqual(rc, 0, log)
        self.assertEqual(re.findall(r"uart1> ([0-9a-f]{2})$", log, re.M), ["10", "0e", "1e", "10", "1e", "0e", "0e"], log)
        self.assertIn("input: charger done", log)
        rc, log = run_script(CHARGER_PRINT, "0.1s charger full\n")
        self.assertEqual(rc, 1)

    def test_systick_reads_lose_no_ticks(self):
        # SysTick on the core clock across 20000 passes that read SYST_CSR (each read brings the counter up to date)
        # and across 20000 identical passes that read SYST_RVR instead: both count the same ticks. A read used to
        # drop the part of a tick in progress (MUNIX T0 measured 47 MHz once a pass took 51 cycles).
        body = """
  ldr r5, =0x400B0000          @ UART1
  ldr r3, =0xE000E010          @ SYST_CSR
  ldr r1, =0x00FFFFFF
  str r1, [r3, #4]
  movs r1, #0
  str r1, [r3, #8]
  movs r1, #5
  str r1, [r3]                 @ enabled, core clock
  movs r6, #0                  @ 0: CSR reads, 4: RVR reads
3:
  ldr r4, [r3, #8]
  ldr r0, =20000
1:
  ldr r2, [r3, r6]
PAD  subs r0, #1
  bne 1b
  ldr r1, [r3, #8]
  subs r1, r4, r1
  movs r2, #8
4:
  lsr r7, r1, #28
  cmp r7, #10
  ite lt
  addlt r7, r7, #'0'
  addge r7, r7, #('A' - 10)
  str r7, [r5]
  lsl r1, r1, #4
  subs r2, #1
  bne 4b
  movs r7, #10
  str r7, [r5]
  adds r6, #4
  cmp r6, #8
  bne 3b
2:
  b 2b
"""
        for pad in ("", "  nop\n"):              # passes of two lengths: at least one is not a whole number of ps
            rc, log = run_script(body.replace("PAD", pad), "0.1s quit\n")
            n = [int(x, 16) for x in re.findall(r"uart1> ([0-9A-F]{8})$", log, re.M)]
            self.assertEqual(len(n), 2, log)
            self.assertGreater(n[1], 40000)
            # each count also holds the way into its loop, whose fetches differ by a cycle or two, however many passes
            self.assertLessEqual(abs(n[0] - n[1]), 2, (pad, n))

    def test_ram_init(self):
        # a word of SYSRAM0 the program never writes: 0 by default, noise with --ram-init random, the same per seed
        body = """
  ldr r5, =0x400B0000          @ UART1
  ldr r0, =0x03040000
  ldr r1, [r0]
  movs r2, #8
1:
  lsr r3, r1, #28
  cmp r3, #10
  ite lt
  addlt r3, r3, #'0'
  addge r3, r3, #('A' - 10)
  str r3, [r5]
  lsl r1, r1, #4
  subs r2, #1
  bne 1b
  movs r3, #10
  str r3, [r5]
2:
  b 2b
"""
        words = {}
        for mode in ("zero", "random", "random:7", "random:7"):
            rc, log = run_script(body, "0.1s quit\n", extra=["--ram-init", mode])
            words.setdefault(mode, []).append(re.findall(r"uart1> ([0-9A-F]{8})$", log, re.M))
        self.assertEqual(words["zero"][0], ["00000000"])
        self.assertNotEqual(words["random"][0], ["00000000"])
        self.assertNotEqual(words["random"][0], words["random:7"][0])
        self.assertEqual(words["random:7"][0], words["random:7"][1])

    def test_script_errors(self):
        rc, log = run_script("  b .\n", "1s press nothing\n")
        self.assertEqual(rc, 1)
        self.assertIn("not understood", log)

    def test_many_dump_frames(self):
        with tempfile.TemporaryDirectory() as d:
            names = [os.path.join(d, "%02d.png" % i) for i in range(40)]
            extra = [x for i, n in enumerate(names) for x in ("--dump-frame", "%dms:%s" % (i + 1, n))]
            run_script("  b .\n", "0.05s quit\n", extra=extra)
            self.assertEqual([n for n in names if not os.path.exists(n)], [])

    def test_config_roundtrip_and_errors(self):
        with tempfile.TemporaryDirectory() as d:
            out = subprocess.run([*EMU, "--print-config"], capture_output=True, text=True).stdout
            cfg = os.path.join(d, "c.toml")
            with open(cfg, "w") as f:
                f.write(out.replace('a             = ["X"]', 'a             = ["K", "L"]'))
            again = subprocess.run([*EMU, "--config", cfg, "--print-config"], capture_output=True, text=True).stdout
            self.assertIn('a             = ["K", "L"]', again)
            with open(cfg, "w") as f:
                f.write("[keys]\nfly = \"F\"\n")
            p = subprocess.run([*EMU, "--config", cfg, "--print-config"], capture_output=True, text=True)
            self.assertEqual(p.returncode, 1)
            self.assertIn("unknown action", p.stderr)


class TestLibrary(unittest.TestCase):
    """tools/testlibrary.py: the same files every time, healthy ones that are healthy, and a card can hold them"""
    TOOL = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools", "testlibrary.py")

    def make(self, d, *args):
        p = subprocess.run([sys.executable, self.TOOL, d, "--songs", "12", "--seconds", "0.5", *args], capture_output=True, text=True, timeout=120)
        self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
        return host_tree(d)

    def test_same_again(self):
        with tempfile.TemporaryDirectory() as d:
            a, b = (self.make(os.path.join(d, n)) for n in "ab")
            self.assertEqual(a, b)
            other = self.make(os.path.join(d, "c"), "--seed", "2", "--only", "good")
            self.assertNotEqual({k for k in a if k.startswith("Music")}, set(other))
            tags = self.make(os.path.join(d, "t"), "--only", "tags")
            self.assertEqual(tags, {k: v for k, v in a.items() if k == "Tags" or k.startswith("Tags/")})     # a group doesn't depend on the others
            p = subprocess.run([sys.executable, self.TOOL, os.path.join(d, "a")], capture_output=True, text=True)
            self.assertEqual(p.returncode, 2)
            self.assertIn("not an empty folder", p.stderr)

    @unittest.skipUnless(shutil.which("flac"), "no flac")
    def test_healthy_flac(self):
        with tempfile.TemporaryDirectory() as d:
            self.make(d, "--only", "good", "--songs", "30")
            songs = [os.path.join(b, f) for b, _, fs in os.walk(d) for f in fs if f.endswith(".flac")]
            self.assertTrue(songs)
            p = subprocess.run(["flac", "-t", "-s", "-w", *songs], capture_output=True, text=True)
            self.assertEqual(p.returncode, 0, p.stderr)

    def test_on_a_card(self):
        with tempfile.TemporaryDirectory() as d:
            src, img, card = (os.path.join(d, n) for n in ("lib", "t.img", "card.img"))
            tree = self.make(src)
            with open(img, "wb") as f:
                f.write(mkfw.image("b ."))
            p = subprocess.run([*EMU, img, "--headless", "--until", "0.01s", "--sd-dir", src, "--sd-fs", "exfat", "--export-sd", card],
                               capture_output=True, text=True, timeout=120)
            self.assertEqual(p.returncode, 0, p.stderr)
            self.assertNotIn("skipped", p.stderr)
            self.assertEqual(exfat_tree(card, 8192), tree)


class DamagedCard(unittest.TestCase):
    """tools/damagecard.py: each damage is there, and everything else on the card is as it was"""
    TOOL = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools", "damagecard.py")

    def tool(self, *args):
        return subprocess.run([sys.executable, self.TOOL, *args], capture_output=True, text=True, timeout=120)

    def card(self, d, fs):
        src, img, card = (os.path.join(d, n) for n in ("src", "t.img", fs + ".img"))
        if not os.path.exists(src):
            for i in range(9):
                os.makedirs(os.path.join(src, "Artist %d" % i, "An album"))
                for k in range(3):
                    with open(os.path.join(src, "Artist %d" % i, "An album", "Song number %d.wav" % k), "wb") as f:
                        f.write(bytes([i * 3 + k + 1]) * (200000 + i))
            with open(img, "wb") as f:
                f.write(mkfw.image("b ."))
        p = subprocess.run([*EMU, img, "--headless", "--until", "0.01s", "--sd-dir", src, "--sd-fs", fs, "--export-sd", card], capture_output=True, text=True, timeout=120)
        self.assertEqual(p.returncode, 0, p.stderr)
        return card

    def test_files_and_folders(self):
        sys.path.insert(0, os.path.dirname(self.TOOL))
        try:
            import damagecard
        finally:
            sys.path.pop(0)
        for fs in ("fat32", "exfat"):
            with self.subTest(fs), tempfile.TemporaryDirectory() as d:
                card, bad, again, lst = self.card(d, fs), *(os.path.join(d, n) for n in ("bad.img", "again.img", "list"))
                before = os.stat(card)
                for out in (bad, again):
                    p = self.tool(card, out, "--list", lst)
                    self.assertEqual((p.returncode, p.stderr), (0, ""), p.stdout)
                self.assertEqual(os.stat(card).st_mtime_ns, before.st_mtime_ns)
                with open(bad, "rb") as a, open(again, "rb") as b:
                    self.assertEqual(a.read(24 << 20), b.read(24 << 20))
                with open(lst, encoding="utf-8") as f:
                    done = {k: (path, text) for k, path, text in (x.split("\t") for x in f.read().splitlines())}
                self.assertEqual(set(done), set(damagecard.FILE_KINDS) | set(damagecard.DIR_KINDS))
                with open(card, "rb") as f, open(bad, "rb") as g:
                    v, w = damagecard.Volume(f), damagecard.Volume(g)
                    old = {e.path: e for e in v.walk()}
                    new = {}
                    for e in w.walk():
                        new.setdefault(e.path, e)
                    hit = [path for path, _ in done.values()]
                    # all that isn't named is there with its contents
                    for path, e in old.items():
                        if e.is_dir or any(path == h or path.startswith(h + "/") for h in hit):
                            continue
                        self.assertIn(path, new)
                        got = b"".join(w.get(w.where(c), w.csize) for c in w.of(new[path]))[:e.size]
                        self.assertEqual(got, bytes([got[0]]) * e.size, path)
                        self.assertEqual(new[path].size, e.size)
                    need = lambda e: (e.size + v.csize - 1) // v.csize    # noqa: E731
                    at = lambda k: new[done[k][0]]                        # noqa: E731
                    ends = {"loop": at("loop").first, "endless": at("endless").first, "short": w.eoc, "free": 0, "bad": w.badmark, "outside": w.clusters + 1000}
                    for k, to in ends.items():
                        c = w.of(at(k))
                        self.assertLess(len(c), need(old[done[k][0]]), k)
                        self.assertEqual(w.next(c[-1]), to, k)
                    self.assertEqual(at("endless").size, 1 << 40 if fs == "exfat" else 0xFFFFFFFF)
                    other = done["crossed"][1].split("the clusters of ")[1].rstrip(")")
                    self.assertTrue(set(w.of(at("crossed"))) & set(w.of(new[other])))
                    self.assertEqual(at("first-zero").first, 0)
                    self.assertEqual(at("first-outside").first, w.clusters + 1000)
                    self.assertTrue(at("file-as-dir").is_dir)
                    c = w.of(at("dir-loop"))
                    self.assertEqual(w.next(c[-1]), c[0])
                    self.assertTrue(all(b[0] for _, b in w.slots(c)))
                    e = at("dir-self")
                    self.assertEqual(e.first, e.parent.first if e.parent else w.root)

    @unittest.skipUnless(shutil.which("fsck.exfat"), "no fsck.exfat")
    def test_only_what_is_asked(self):
        """a checksum made right again: the standard tool finds nothing but the damage asked for"""
        with tempfile.TemporaryDirectory() as d:
            card = self.card(d, "exfat")
            for kind, words in ((None, "clean"), ("short", "less clusters"), ("bad", "BAD cluster"), ("checksum", "checksum")):
                img, vol = os.path.join(d, "x%s.img" % kind), os.path.join(d, "vol")
                if kind:
                    self.assertEqual(self.tool(card, img, "--only", kind).returncode, 0)
                with open(img if kind else card, "rb") as f, open(vol, "wb") as g:
                    f.seek(8192 * 512)
                    g.write(f.read(64 << 20))
                    g.truncate(os.path.getsize(card) - 8192 * 512)
                p = subprocess.run(["fsck.exfat", "-n", vol], capture_output=True, text=True, timeout=60)
                self.assertIn(words, p.stdout + p.stderr)
                self.assertEqual(p.returncode == 0, kind is None)

    def test_whole_and_errors(self):
        with tempfile.TemporaryDirectory() as d:
            for fs in ("fat32", "exfat"):
                card = self.card(d, fs)
                seen = set()
                for kind in ("boot-none", "boot-cluster0", "boot-huge", "fat-noise", "root-noise"):
                    out = os.path.join(d, fs + kind)
                    p = self.tool(card, out, "--whole", kind)
                    self.assertEqual(p.returncode, 0, p.stderr)
                    with open(out, "rb") as f:
                        seen.add(f.read(24 << 20))
                self.assertEqual(len(seen), 5)
            p = self.tool(os.path.join(d, "fat32boot-none"), os.path.join(d, "n"))
            self.assertEqual(p.returncode, 1)
            self.assertIn("neither FAT32 nor exFAT", p.stderr)
            self.assertIn("exists already", self.tool(card, out).stderr)
            self.assertIn("unknown kind 'lop'", self.tool(card, os.path.join(d, "m"), "--only", "lop").stderr)


class BlinkTrace(unittest.TestCase):
    def test_decode(self):
        import tempfile
        lines, t = [], 0.0

        def on(d):
            nonlocal t
            lines.append("%.6f 2_4 1" % t)
            t += d
            lines.append("%.6f 2_4 0" % t)

        def off(d):
            nonlocal t
            t += d
        for value in ("1A", "0"):
            on(2.0); off(1.0)
            for i, nib in enumerate(value):
                for _ in range(int(nib, 16) + 1):
                    on(0.15); off(0.25)
                off(1.0)
        off(4.0)
        on(2.0)
        with tempfile.NamedTemporaryFile("w", suffix=".trace", delete=False) as f:
            f.write("\n".join(lines) + "\n")
        try:
            self.assertEqual(blinktrace.decode(blinktrace.pulses(f.name, "2_4")), [["1A", "0"]])
        finally:
            os.unlink(f.name)


if __name__ == "__main__":
    unittest.main(verbosity=1)
