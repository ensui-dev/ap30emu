# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
"""JIT smoke test that needs neither binutils nor firmware images (the macOS and Windows release builds run it): a small Thumb
program (own code: a prime sieve, a checksum loop with IT blocks, LDM / STM, BL / PUSH / POP {pc}) runs with the JIT
compiling at the first arrival, with the default threshold and without the JIT. Each run must print the checksum the
program's own arithmetic gives (df890260, recomputed in Python by test_smoke_checksum_is_the_programs) and all three
must execute the same number of instructions.

Usage: python3 tests/jit_smoke.py [--need-jit] [EMULATOR]   (default build/ap30emu, or the command in $AP30EMU)
--need-jit: also fail when no block was compiled (for hosts that have a JIT)
"""
import os
import re
import shlex
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import mkfw  # noqa: E402

CHECKSUM = "df890260"

SOURCE = """\
  ldr r7, =0x400B0000          @ UART1
  ldr r6, =0x03020000          @ work area in SYSRAM
  @ sieve of Eratosthenes over 2000 bytes
  movs r0, #0
  ldr r1, =2000
1:strb r0, [r6, r1]
  subs r1, #1
  bpl 1b
  movs r2, #2
2:ldrb r3, [r6, r2]
  cbnz r3, 4f
  mul r4, r2, r2
  ldr r5, =2000
  cmp r4, r5
  bge 5f
3:movs r3, #1
  strb r3, [r6, r4]
  add r4, r2
  cmp r4, r5
  blt 3b
4:adds r2, #1
  b 2b
5:@ checksum of the primes below 2000: sum of p * (p >> 3) ^ p, with IT blocks
  movs r0, #0                  @ checksum
  movs r2, #2
6:ldrb r3, [r6, r2]
  cmp r3, #0
  itt eq
  lsreq r4, r2, #3
  muleq r4, r4, r2
  it eq
  eoreq r0, r0, r4
  ror r0, r0, #31
  adds r2, #1
  cmp r2, r5
  blt 6b
  @ copy 64 words with LDM / STM and fold them in
  add r1, r6, #0x1000
  mov r2, r6
  movs r3, #8
7:ldmia r2!, {r4, r5, r8, r9}
  stmia r1!, {r4, r5, r8, r9}
  ldmia r2!, {r4, r5, r8, r9}
  stmia r1!, {r4, r5, r8, r9}
  subs r3, #1
  bne 7b
  add r1, r6, #0x1000
  movs r3, #32
8:ldr r4, [r1], #4
  bl fold
  subs r3, #1
  bne 8b
  bl hex
  movs r1, #10
  str r1, [r7]
9:b 9b

fold:                          @ r0 = (r0 + r4) * 33
  push {r4, lr}
  add r0, r4
  add r0, r0, r0, lsl #5
  pop {r4, pc}

hex:                           @ print r0 as 8 hex digits
  push {r4, r5, lr}
  movs r4, #28
1:lsr r5, r0, r4
  and r5, r5, #15
  cmp r5, #10
  ite lo
  addlo r5, #'0'
  addhs r5, #('a' - 10)
  str r5, [r7]
  subs r4, #4
  bpl 1b
  pop {r4, r5, pc}
"""

# SOURCE assembled by mkfw.assemble (linked at 0x03050000); run_tests.py checks that the two agree
CODE = bytes.fromhex("""
2a4f2b4e00204ff4fa6170540139fcd50222b35c53b902fb02f44ff4fa65ac4206da012333551444ac42fadb0132f0e70020
0222b35c002b04bfd408544308bf60404feaf0700132aa42f3db06f5805132460823b2e83003a1e83003b2e83003a1e83003
013bf5d106f58051202351f8044b00f007f8013bf9d100f008f80a213960fee710b5204400eb401010bd30b51c2420fa04f5
05f00f050a2d34bf303557353d60043cf4d530bd000000000b4000000203
""".replace("\n", ""))


def run(emu, img, *extra):
    p = subprocess.run(emu + [img, "--headless", "--until", "0.2s", "--log-level", "3"] + list(extra),
                       capture_output=True, text=True, timeout=600)
    out = re.findall(r"uart1> ([0-9a-f]{8})", p.stderr)
    count = re.search(r"coreA: \S+, pc \S+ lr \S+ sp \S+ (\d+) instructions", p.stderr)
    blocks = re.search(r"JIT: (\d+) blocks compiled", p.stderr)
    return (out[0] if out else None, int(count.group(1)) if count else None, int(blocks.group(1)) if blocks else 0,
            p.returncode)


def main():
    need_jit = "--need-jit" in sys.argv[1:2]
    args = sys.argv[1 + need_jit:]
    if args:                                     # Windows starts a relative path only with its own separators
        emu = [os.path.abspath(args[0]) if os.path.exists(args[0]) else args[0]] + args[1:]
    elif os.environ.get("AP30EMU"):
        emu = shlex.split(os.environ["AP30EMU"])
    else:
        emu = [os.path.join(HERE, "..", "build", "ap30emu")]
    with tempfile.TemporaryDirectory() as d:
        img = os.path.join(d, "smoke.img")
        with open(img, "wb") as f:
            f.write(mkfw.image_of_code(CODE))
        runs = {"JIT, first arrival": run(emu, img, "--jit-hot", "1"), "JIT, default": run(emu, img),
                "interpreter": run(emu, img, "--no-jit")}
    ok = True
    for name, (out, count, blocks, rc) in runs.items():
        good = rc == 0 and out == CHECKSUM and count == runs["interpreter"][1]
        ok &= good
        print("%s  %-20s checksum %s, %s instructions, %d blocks compiled" % ("PASS" if good else "FAIL", name, out,
                                                                           count, blocks))
    if not runs["JIT, first arrival"][2]:
        print("%s  no blocks were compiled: this host has no JIT (the interpreter ran everything)" % (
            "FAIL" if need_jit else "note"))
        ok = ok and not need_jit
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
