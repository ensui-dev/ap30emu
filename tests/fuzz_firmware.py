# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
"""Firmware that misbehaves must not bring the emulator down.

    python3 -I tests/fuzz_firmware.py [--runs N] [--seed S] [--jobs J] [--keep DIR] [IMAGE...]

Two kinds of run, all repeatable from the seed:
  registers   a small program (needs arm-none-eabi binutils) that does 3000 random reads and writes, of 1, 2 and 4 bytes,
              to the registers of every peripheral and of the core, skipping those that fault
  damaged     with IMAGE (MUNIX test images; nothing is written to them): the image with some of its code or data replaced
              by random values, run with a card and a few key presses

A run fails if the emulator is ended by a signal, reports a sanitizer error or does not finish in time. Most useful with
    CFLAGS="-O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer" make HEADLESS=1 BUILD=build-asan build-asan/ap30emu
and AP30EMU=build-asan/ap30emu."""
import argparse
import concurrent.futures
import os
import random
import re
import shlex
import struct
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import mkfw  # noqa: E402

EMU = shlex.split(os.environ.get("AP30EMU", os.path.join(HERE, "..", "build", "ap30emu")))
BLOCKS = [0x40000000 + 0x10000 * i for i in range(25)] + [0x50000000 + 0x10000 * i for i in range(5)] + \
         [0x60000000 + 0x10000 * i for i in range(12)] + [0x01060000, 0x01070000, 0xE000E000]
CRU = 0x40180000
RAM = [(0x03010000, 0x40000), (0x03090000, 0x10000), (0x01000000, 0x60000)]

PROGRAM = """
  ldr r0, =0x03004008       @ vectors: faults skip the access, interrupts are turned off
  ldr r1, =fault + 1
  movs r2, #5
1: str r1, [r0], #4
  subs r2, #1
  bne 1b
  ldr r1, =irq + 1
  movs r2, #90
2: str r1, [r0], #4
  subs r2, #1
  bne 2b
  ldr r4, =table
  ldr r5, =tend
loop:
  cmp r4, r5
  bhs done
  ldmia r4!, {r0, r1, r2}
  tbb [pc, r0]
jt: .byte (w4 - jt) / 2, (w2 - jt) / 2, (w1 - jt) / 2, (r4_ - jt) / 2, (r2_ - jt) / 2, (r1_ - jt) / 2, (wait - jt) / 2, 0
w4: str.w r2, [r1]
  b loop
w2: strh.w r2, [r1]
  b loop
w1: strb.w r2, [r1]
  b loop
r4_: ldr.w r2, [r1]
  b loop
r2_: ldrh.w r2, [r1]
  b loop
r1_: ldrb.w r2, [r1]
  b loop
wait: subs r2, #1
  bne wait
  b loop
done: b done
.balign 4
fault:                      @ every access above is a 4-byte instruction
  ldr r0, [sp, #24]
  adds r0, #4
  str r0, [sp, #24]
  bx lr
irq:
  ldr r0, =0xE000E180
  mov r1, #-1
  str r1, [r0]
  str r1, [r0, #4]
  str r1, [r0, #8]
  bx lr
.ltorg
.balign 4
table:
%s
tend:
"""


def value(rng):
    k = rng.randrange(6)
    if k == 0:
        return rng.getrandbits(32)
    if k == 1:
        return rng.randrange(256)
    if k == 2:
        return 1 << rng.randrange(32)
    if k == 3:
        return 0xFFFFFFFF
    if k == 4:                                   # an address, for the DMA controllers
        base, size = rng.choice(RAM)
        return base + rng.randrange(size) // 4 * 4
    return rng.getrandbits(32) & rng.getrandbits(32) & rng.getrandbits(32)


def registers(rng, _):
    few = rng.sample(BLOCKS, rng.choice((1, 2, 4, len(BLOCKS))))     # often a few devices, so that they get somewhere
    rows = []
    if rng.random() < 0.5:                       # every clock on and every reset released (CRU CLKGATE, SOFTRST), core B's too
        rows = [".word 0, 0x%x, 0xffff0000" % a for a in (*range(CRU + 0x80, CRU + 0xA8, 4), *range(CRU + 0xC0, CRU + 0xD0, 4))]
    for _ in range(3000):
        kind = rng.choices(range(7), (60, 6, 6, 20, 2, 2, 4))[0]
        off = rng.randrange(0x1000 if rng.random() < 0.3 else 0x100)
        off &= ~(3 if kind in (0, 3) else 1 if kind in (1, 4) else 0) if rng.random() < 0.98 else ~0
        rows.append(".word %d, 0x%x, 0x%x" % (kind, rng.choice(few) + off, rng.randrange(1, 4000) if kind == 6 else value(rng)))
    return mkfw.image(PROGRAM % "\n".join(rows)), "0.2s"


def damaged(rng, path):
    with open(path, "rb") as f:
        img = bytearray(f.read())
    end = struct.unpack_from("<I", img, 0x70)[0] + 0x200
    for _ in range(rng.choice((1, 4, 16, 64))):
        at = rng.randrange(0x400, min(end, len(img) - 0x400)) & ~1
        if rng.random() < 0.5:
            img[at] ^= 1 << rng.randrange(8)
        else:
            struct.pack_into("<H", img, at, rng.getrandbits(16))
    return bytes(img), "2.5s"


def one(seed, kind, path, card, keep):
    rng = random.Random("%d %s %s" % (seed, kind.__name__, os.path.basename(path or "")))
    img, until = kind(rng, path)
    keys = "".join("%.2fs tap %s\n" % (0.4 + 0.2 * i, rng.choice("a b up down left right play function power".split()))
                   for i in range(9))
    what = "seed %d %s %s" % (seed, kind.__name__, os.path.basename(path or ""))
    with tempfile.TemporaryDirectory() as d:
        fw, sc = os.path.join(d, "fw.img"), os.path.join(d, "in.txt")
        with open(fw, "wb") as f:
            f.write(img)
        with open(sc, "w") as f:
            f.write(keys)
        cmd = [*EMU, fw, "--headless", "--until", until, "--log-level", "0", "--input", sc, "--sd-dir", card] + \
            rng.choice(([], [], ["--no-jit"], ["--jit-hot", "1"]))
        why, err = "", b""
        with open(os.path.join(d, "err"), "w+b") as log:
            try:
                rc = subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=log, timeout=300).returncode
                if rc < 0 or rc > 128:
                    why = "ended by signal %d" % (-rc if rc < 0 else rc - 128)
            except subprocess.TimeoutExpired:
                why = "not finished after 300 s"
            log.seek(0)
            err = log.read(4 << 20)
        m = re.search(rb"(runtime error:[^\n]*|ERROR: AddressSanitizer[^\n]*)", err)
        if m:
            where = re.search(rb"([^\n]*)runtime error", err)
            why = ((where.group(1).decode(errors="replace") if where else "") + m.group(1).decode(errors="replace"))
        if why and keep:
            os.makedirs(keep, exist_ok=True)
            name = os.path.join(keep, what.replace(" ", "_"))
            with open(name + ".img", "wb") as f:
                f.write(img)
            with open(name + ".txt", "wb") as f:
                f.write((" ".join(cmd) + "\n" + keys).encode() + err[-20000:])
    return what, why


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=int, default=100, help="runs of each kind (damaged: of each image)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--keep", help="folder for the images and logs of failed runs")
    ap.add_argument("image", nargs="*")
    a = ap.parse_args()
    failed = n = 0
    with tempfile.TemporaryDirectory() as card, concurrent.futures.ThreadPoolExecutor(a.jobs) as pool:
        os.makedirs(os.path.join(card, "Music"))
        with open(os.path.join(card, "Music", "a.wav"), "wb") as f:
            f.write(b"RIFF" + struct.pack("<I", 36 + 400000) + b"WAVEfmt " +
                    struct.pack("<IHHIIHH", 16, 1, 2, 44100, 176400, 4, 16) + b"data" + struct.pack("<I", 400000) + bytes(400000))
        jobs = [pool.submit(one, a.seed + i, k, p, card, a.keep) for i in range(a.runs)
                for k, p in [(registers, None)] * bool(mkfw.shutil.which("arm-none-eabi-as")) + [(damaged, p) for p in a.image]]
        for j in concurrent.futures.as_completed(jobs):
            what, why = j.result()
            n += 1
            if why:
                failed += 1
                print("FAIL  %s: %s" % (what, why), flush=True)
    print("%d runs, %d failed" % (n, failed))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
