# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
"""Interpreter speed: millions of instructions per second on a mixed ALU / load / store / branch loop."""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import asm  # noqa: E402
from cpulib import Machine  # noqa: E402

BODY = """
  ldr r4, =0x7000
  movs r0, #0
  ldr r1, =10000000
loop:
  ldr r2, [r4]
  adds r2, r2, r0
  eor r3, r2, r0, lsl #3
  str r3, [r4, #4]
  add.w r0, r0, #1
  cmp r0, r1
  bne loop
  bkpt #0
"""

m = Machine()
m.boot(asm.program(BODY))
t0 = time.perf_counter()
n, st = m.run(200_000_000)
dt = time.perf_counter() - t0
print("%d instructions in %.2f s: %.1f MIPS (%s)" % (n, dt, n / dt / 1e6, st))
