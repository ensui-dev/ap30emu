# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
"""Build minimal RKnanoFW images for tests: one section (code at 0x03050000, vector table at the start of
the data section, 0x03004000), the header copy at header.size, as the boot loader checks them.
Container layout: hidizs-ap30-docs formats/rknanofw_container.md and stage3_sections.md."""
import os
import shutil
import struct
import subprocess
import tempfile

CODE_PA, DATA_PA, BASE = 0x03050000, 0x03004000, 0x03050000


def assemble_at(src, addr):
    d = tempfile.mkdtemp(prefix="ap30emu-fw-")
    try:
        s, o, e, b = (os.path.join(d, n) for n in ("t.s", "t.o", "t.elf", "t.bin"))
        with open(s, "w") as f:
            f.write(src)
        for cmd in (["arm-none-eabi-as", "-mcpu=cortex-m3", "-mthumb", "-o", o, s],
                    ["arm-none-eabi-ld", "-Ttext=0x%x" % addr, "-o", e, o],
                    ["arm-none-eabi-objcopy", "-O", "binary", e, b]):
            r = subprocess.run(cmd, capture_output=True, text=True)
            if r.returncode:
                raise RuntimeError(r.stderr + "\n" + src)
        with open(b, "rb") as f:
            return f.read()
    finally:
        shutil.rmtree(d, ignore_errors=True)


def assemble(body):
    """body: assembly run from the reset vector (Thumb); the machine code, linked at CODE_PA"""
    return assemble_at(".syntax unified\n.cpu cortex-m3\n.thumb\n.text\n.thumb_func\nreset:\n" + body + "\n", CODE_PA)


def image(body):
    """body: assembly run from the reset vector (Thumb). Returns the RKnanoFW image bytes."""
    return image_of_code(assemble(body))


def image_of_code(code):
    """machine code linked at CODE_PA (entered at its first byte, Thumb) as an RKnanoFW image; no binutils needed"""
    vectors = struct.pack("<II", DATA_PA, CODE_PA | 1) + struct.pack("<I", CODE_PA | 1) * 14
    table_len = 8 + 32
    code_off = 0x100
    data_off = code_off + ((len(code) + 3) & ~3)
    stage3 = bytearray(data_off + len(vectors))
    struct.pack_into("<II", stage3, 0, BASE, 1)
    struct.pack_into("<8I", stage3, 8, BASE + code_off, CODE_PA, len(code), BASE + data_off, DATA_PA, len(vectors), 0, 0)
    stage3[code_off:code_off + len(code)] = code
    stage3[data_off:data_off + len(vectors)] = vectors
    hdr = bytearray(0x200)
    hdr[0x10:0x18] = b"ap30emu "
    hdr[0x30:0x34] = b"test"
    struct.pack_into("<I", hdr, 0x50, 4)
    for i in range(3):
        struct.pack_into("<II", hdr, 0x54 + 8 * i, 0x200, 0)
    struct.pack_into("<II", hdr, 0x6C, 0x200, len(stage3))
    size = (0x200 + len(stage3) + 0x1FFF) & ~0x1FFF
    struct.pack_into("<I", hdr, 0x1F4, size)
    hdr[0x1F8:0x200] = b"RKnanoFW"
    img = bytearray(size + 0x200)
    img[0:0x200] = hdr
    img[0x200:0x200 + len(stage3)] = stage3
    img[size:size + 0x200] = hdr
    return bytes(img)
