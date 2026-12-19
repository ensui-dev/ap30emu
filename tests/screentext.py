# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
"""Read the text MUNIX test images draw on the panel, from an emulator screen dump.

MUNIX draws text with one console font: 5x7 glyphs in 6x8 cells, scaled by a whole number, each cell painted in full
in a foreground and a background colour; row 7 and column 5 of a cell are always background. The glyph table is read
at run time from the MUNIX checkout (ui/console/font5x7.c); nothing of it is copied here. Matching is exact (the
emulator's frame is pixel-exact), so the text comes back character for character.

    lines = read_text(png_path, munix_dir)       # [(y, x, scale, "TEXT"), ...] top to bottom
    text = screen_text(png_path, munix_dir)      # the lines joined with newlines
"""
import os
import re
import struct
import zlib

_FONTS = {}


def load_font(munix):
    """{7-row bit tuple: character} from MUNIX's ui/console/font5x7.c."""
    path = os.path.join(munix, "ui", "console", "font5x7.c")
    if path not in _FONTS:
        glyphs = {}
        with open(path) as f:
            for m in re.finditer(r"\{\s*((?:0x[0-9A-Fa-f]{2},?\s*){7})\},\s*/\* 0x([0-9A-Fa-f]{2})", f.read()):
                rows = tuple(int(v, 16) for v in re.findall(r"0x([0-9A-Fa-f]{2})", m.group(1)))
                glyphs.setdefault(rows, chr(int(m.group(2), 16)))
        if len(glyphs) < 90:
            raise ValueError("%s: only %d glyphs found" % (path, len(glyphs)))
        _FONTS[path] = glyphs
    return _FONTS[path]


def read_png(path):
    """(width, height, rows of packed 0xRRGGBB) from an 8-bit RGB PNG as ap30emu writes it."""
    with open(path, "rb") as f:
        data = f.read()
    pos, idat, w, h = 8, b"", 0, 0
    while pos < len(data):
        n, typ = struct.unpack(">I4s", data[pos:pos + 8])
        if typ == b"IHDR":
            w, h = struct.unpack(">II", data[pos + 8:pos + 16])
        elif typ == b"IDAT":
            idat += data[pos + 8:pos + 8 + n]
        pos += 12 + n
    raw = zlib.decompress(idat)
    stride = 1 + 3 * w
    rows = []
    for y in range(h):
        line = raw[y * stride + 1:(y + 1) * stride]
        rows.append([(line[3 * x] << 16) | (line[3 * x + 1] << 8) | line[3 * x + 2] for x in range(w)])
    return w, h, rows


def _cell(rows, x, y, s, font):
    """The character drawn in the 6x8 cell at (x, y) with scale s, or None."""
    bottom = rows[y + 7 * s]
    bg = bottom[x]
    col5 = x + 5 * s
    for py in range(y, y + 8 * s):               # column 5 is background
        if rows[py][col5] != bg:
            return None
    if bottom[x:x + 6 * s].count(bg) != 6 * s:   # so is row 7
        return None
    fg = None
    bits = []
    for r in range(7):
        v = 0
        row = rows[y + r * s]
        for c in range(5):
            px = row[x + c * s]
            if px != bg:
                if fg is None:
                    fg = px
                elif px != fg:
                    return None
                v |= 1 << (4 - c)
        bits.append(v)
    ch = font.get(tuple(bits))
    if ch is None or s == 1:
        return ch
    for r in range(7):                           # scaled: every pixel of each dot is the same as its corner
        for dy in range(s):
            row, top = rows[y + r * s + dy], rows[y + r * s]
            for c in range(5):
                px = top[x + c * s]
                for dx in range(s):
                    if row[x + c * s + dx] != px:
                        return None
    return ch


def read_text(png, munix, scales=(1,)):
    """Every text line on the screen: [(y, x, scale, text)], sorted top to bottom, left to right. MUNIX test images
    draw at scale 1; larger scales cost about 5 s each in pure Python, so ask for them only where needed."""
    font = load_font(munix)
    w, h, rows = read_png(png)
    found = []
    for s in scales:
        cw, ch = 6 * s, 8 * s
        used = set()
        for y in range(0, h - ch + 1):
            x = 0
            while x <= w - cw:
                c = (x, y) not in used and _cell(rows, x, y, s, font)
                if not c or c == " ":
                    x += 1
                    continue
                left = x                         # an anchor: extend over neighbouring cells, spaces included
                while left - cw >= 0 and _cell(rows, left - cw, y, s, font):
                    left -= cw
                chars, k = [], left
                while k <= w - cw:
                    c = _cell(rows, k, y, s, font)
                    if not c:
                        break
                    chars.append(c)
                    used.add((k, y))
                    k += cw
                text = "".join(chars).strip()
                if text:
                    found.append((y, left + (len("".join(chars)) - len("".join(chars).lstrip())) * cw, s, text))
                x = k
    # a partial match inside another line's glyphs (a lone ' or . at a shifted row) overlaps a longer line: drop it
    found.sort(key=lambda t: -len(t[3]) * t[2])
    kept = []
    for y, x, s, t in found:
        box = (x, y, x + 6 * s * len(t), y + 8 * s)
        if all(box[2] <= k[0] or k[2] <= box[0] or box[3] <= k[1] or k[3] <= box[1] for k, _ in kept):
            kept.append((box, (y, x, s, t)))
    return sorted(v for _, v in kept)


def screen_text(png, munix):
    return "\n".join(t for _, _, _, t in read_text(png, munix))


if __name__ == "__main__":
    import sys
    for y, x, s, t in read_text(sys.argv[1], sys.argv[2]):
        print("%3d %3d x%d  %s" % (y, x, s, t))
