# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
"""Assemble small Cortex-M3 test programs with arm-none-eabi binutils (needed only for the tests)."""
import os
import shutil
import subprocess
import tempfile

TOOLS = all(shutil.which(t) for t in ("arm-none-eabi-as", "arm-none-eabi-ld", "arm-none-eabi-objcopy"))
NEXC = 16 + 8          # system exceptions + 8 IRQ lines in the test vector table


def program(body, handlers=None, sp=0x8000):
    """body: assembly placed at label 'reset'. handlers: {exception number: label}.
    Unlisted vectors point to a stub that executes BKPT #<exception number>."""
    handlers = handlers or {}
    lines = [".syntax unified", ".cpu cortex-m3", ".thumb", ".text", ".align 2", "vectors:",
             ".word 0x%x" % sp, ".word reset + 1"]
    for n in range(2, NEXC):
        lines.append(".word %s + 1" % handlers.get(n, "dflt_%d" % n))
    lines.append(".thumb_func")
    lines.append("reset:")
    lines += body.strip("\n").split("\n")
    for n in range(2, NEXC):
        if n not in handlers:
            lines += [".thumb_func", "dflt_%d:" % n, "  bkpt #%d" % n]
    return assemble("\n".join(lines) + "\n")


def assemble(src):
    d = tempfile.mkdtemp(prefix="ap30emu-asm-")
    try:
        s, o, e, b = (os.path.join(d, n) for n in ("t.s", "t.o", "t.elf", "t.bin"))
        with open(s, "w") as f:
            f.write(src)
        subprocess.run(["arm-none-eabi-as", "-mcpu=cortex-m3", "-mthumb", "-o", o, s], check=True,
                       capture_output=True, text=True)
        subprocess.run(["arm-none-eabi-ld", "-Ttext=0", "-o", e, o], check=True, capture_output=True, text=True)
        subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", e, b], check=True, capture_output=True, text=True)
        with open(b, "rb") as f:
            return f.read()
    except subprocess.CalledProcessError as ex:
        raise RuntimeError("assembly failed:\n" + ex.stderr + "\n" + src) from None
    finally:
        shutil.rmtree(d, ignore_errors=True)
