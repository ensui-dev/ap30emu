# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
"""ap30emu tests: CPU programs (IT blocks, branches, exception model, NVIC) assembled with
arm-none-eabi binutils and run on the interpreter alone, plus host-side tool tests.
Run with `make test`. CPU program tests are skipped when binutils are missing."""
import os
import re
import struct
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools"))
import asm  # noqa: E402
from cpulib import Machine  # noqa: E402
import blinktrace  # noqa: E402
import mkfw  # noqa: E402
import subprocess  # noqa: E402
import tempfile  # noqa: E402
import zlib  # noqa: E402

EMU = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "build", "ap30emu")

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


def run(body, handlers=None, steps=200000, pre=None):
    m = Machine()
    img = asm.program(LOG_MACRO + body, handlers)
    m.write(LOG, b"\0" * 0x100)
    if pre:
        pre(m)
    m.boot(img)
    n, state = m.run(steps)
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
""", pre=(lambda m: m.jit(1)) if jit else None)
        self.assertEqual((st, bkpt_imm(m)), ("held", 0))
        self.assertEqual((m.reg(4), m.reg(5), m.reg(6), m.reg(7)), (1, 1, 2, 3))

    def test_code_rewritten_after_running_jit(self):
        # the same with the JIT compiling at the first arrival: compiled blocks must be dropped too
        self.test_code_rewritten_after_running(jit=True)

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
""", pre=(lambda m: m.jit(1)) if jit else None)
            self.assertEqual((st, bkpt_imm(m)), ("held", 0))
            self.assertEqual((m.reg(4), m.reg(5)), (1, 2), "jit" if jit else "interpreter")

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
  ldr r0, =1600000
1: subs r0, #1
  bne 1b                       @ ~130 ms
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
        p = subprocess.run([EMU, img, "--headless", "--until", until, "--dump-on-exit", png, "--no-tearing"], capture_output=True,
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


@unittest.skipUnless(asm.TOOLS and os.path.exists(EMU), "binutils or build/ap30emu missing")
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

    def test_command_in_split_mode(self):
        log, px = run_image(SOC_PRE + DRAIN + "  movs r1, #2\n  str r1, [r5]\n" + DRAIN +
                            "  movs r1, #0x2C\n  str r1, [r5, #0x28]\n" + SOC_POST)
        self.assertIn("vop-cmd-in-split-mode", log)
        self.assertNotEqual(px(0, 0), (255, 0, 0))            # the extra NOP ends RAMWR: nothing drawn (M4 R6)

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
        p = subprocess.run([EMU, img, "--headless", "--until", until, "--input", sc] + list(extra),
                           capture_output=True, text=True, timeout=120)
    return p.returncode, p.stderr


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
  ldr r1, [r4, #0x04]          @ mailbox access with PD_HIGH down: hangs
  movs r1, #'!'
  str r1, [r5]
  b .
"""


@unittest.skipUnless(asm.TOOLS and os.path.exists(EMU), "binutils or build/ap30emu missing")
class Mailbox(unittest.TestCase):
    def test_held_core_and_pd_high_off(self):
        rc, log = run_script(MAILBOX_HELD, "0.3s quit\n")
        self.assertIn("uart1> 0K", log)
        self.assertIn("mailbox-pd-high-off", log)
        self.assertNotIn("uart1> !", log)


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


@unittest.skipUnless(asm.TOOLS and os.path.exists(EMU), "binutils or build/ap30emu missing")
class SaveStates(unittest.TestCase):
    def test_load_continues_identically(self):
        with tempfile.TemporaryDirectory() as d:
            img, st = os.path.join(d, "t.img"), os.path.join(d, "s.state")
            with open(img, "wb") as f:
                f.write(mkfw.image(STATE_DRAW))
            def go(*args):
                png = os.path.join(d, "%d.png" % len(os.listdir(d)))
                p = subprocess.run([EMU, img, "--headless", "--dump-on-exit", png] + list(args),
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


@unittest.skipUnless(asm.TOOLS and os.path.exists(EMU), "binutils or build/ap30emu missing")
class Inputs(unittest.TestCase):
    def test_wheel_steps(self):
        rc, log = run_script(WHEEL_DECODER, "0.5s wheel +3\n1s wheel -2\n1.5s quit\n")
        steps = re.findall(r"uart1> ([UD])$", log, re.M)
        self.assertEqual("".join(steps), "UUUDD")
        self.assertEqual(rc, 0)

    def test_script_errors(self):
        rc, log = run_script("  b .\n", "1s press nothing\n")
        self.assertEqual(rc, 1)
        self.assertIn("not understood", log)

    def test_config_roundtrip_and_errors(self):
        with tempfile.TemporaryDirectory() as d:
            out = subprocess.run([EMU, "--print-config"], capture_output=True, text=True).stdout
            cfg = os.path.join(d, "c.toml")
            with open(cfg, "w") as f:
                f.write(out.replace('a             = ["X"]', 'a             = ["K", "L"]'))
            again = subprocess.run([EMU, "--config", cfg, "--print-config"], capture_output=True, text=True).stdout
            self.assertIn('a             = ["K", "L"]', again)
            with open(cfg, "w") as f:
                f.write("[keys]\nfly = \"F\"\n")
            p = subprocess.run([EMU, "--config", cfg, "--print-config"], capture_output=True, text=True)
            self.assertEqual(p.returncode, 1)
            self.assertIn("unknown action", p.stderr)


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
