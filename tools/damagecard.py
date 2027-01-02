#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
"""Damage the file system in a card image: chains that loop, files that share clusters, folders inside themselves.

    ap30emu ANY.IMG --headless --until 1ms --sd-dir lib --export-sd card.img       # a card image from a folder
    damagecard.py card.img bad.img [--only loop,dir-loop] [--skip dir-noise] [--times 1] [--seed 1] [--list FILE]
    damagecard.py card.img bad.img --whole boot-none                               # the volume itself instead

Writes a new image (card.img stays as it is) for ap30emu's --sd. FAT32 and exFAT, with or without a partition table. Every damage has a
file or folder of its own, so all others must still work; --list names them. The same image and options give the same damage."""
import argparse
import os
import random
import struct
import sys

FILE_KINDS = {
    "loop": "the cluster chain goes back to its start in the middle of the file",
    "endless": "as loop, and the size says 4 GB (exFAT: 1 TB)",
    "short": "the chain ends in the middle of the file",
    "free": "the chain runs into a free cluster",
    "bad": "the chain runs into a cluster marked as bad",
    "outside": "the chain points past the end of the card",
    "crossed": "from its middle on the file uses another file's clusters",
    "first-zero": "the file has a size, but no first cluster",
    "first-outside": "the first cluster lies past the end of the card",
    "checksum": "the checksum over the long name is wrong",
    "file-as-dir": "a song marked as a folder",
}
DIR_KINDS = {
    "dir-loop": "the folder's chain goes back to its start, without an end mark: it never ends",
    "dir-self": "the folder's contents are those of the folder it is in: it contains itself",
    "dir-noise": "the folder's first cluster is noise",
    "dir-outside": "the folder's cluster lies past the end of the card",
}
WHOLE = {
    "boot-none": "no boot sector",
    "boot-cluster0": "a cluster size of 0 sectors (exFAT: 2^255)",
    "boot-huge": "the volume is 16 times as large as the card",
    "fat-noise": "the first 64 sectors of the file allocation table are noise",
    "root-noise": "the root folder's first cluster is noise",
}
SECTOR = 512


class Bad(Exception):
    pass


class Entry:
    def __init__(self, path, at, is_dir, first, size, contiguous, parent):
        self.path, self.at, self.is_dir, self.first, self.size, self.contiguous, self.parent = path, at, is_dir, first, size, contiguous, parent


class Volume:
    def __init__(self, f):
        self.f = f
        b = self.get(0, SECTOR)
        self.base = 0
        if not self.known(b):
            if b[510:512] != b"\x55\xaa":
                raise Bad("no boot sector and no partition table")
            self.base = struct.unpack_from("<I", b, 446 + 8)[0] * SECTOR
            b = self.get(self.base, SECTOR)
            if not self.known(b):
                raise Bad("neither FAT32 nor exFAT")
        self.ex = b[3:11] == b"EXFAT   "
        if self.ex:
            fat, _, heap, self.clusters, self.root = struct.unpack_from("<5I", b, 80)
            self.nfat, sec = 1, 1 << b[108]
            self.csize = sec << b[109]
            self.fat, self.heap = self.base + fat * sec, self.base + heap * sec
            self.fatsize = struct.unpack_from("<I", b, 84)[0] * sec
        else:
            sec, spc, res, self.nfat = struct.unpack_from("<HBHB", b, 11)
            total, per = struct.unpack_from("<II", b, 32)
            self.root = struct.unpack_from("<I", b, 44)[0]
            self.csize, self.fatsize = sec * spc, per * sec
            self.fat = self.base + res * sec
            self.heap = self.fat + self.nfat * self.fatsize
            self.clusters = (total * sec - (self.heap - self.base)) // self.csize
        self.eoc, self.badmark = (0xFFFFFFFF, 0xFFFFFFF7) if self.ex else (0x0FFFFFFF, 0x0FFFFFF7)

    @staticmethod
    def known(b):
        return b[3:11] == b"EXFAT   " or b[82:87] == b"FAT32"

    def get(self, at, n):
        self.f.seek(at)
        b = self.f.read(n)
        return b + b"\0" * (n - len(b))

    def put(self, at, b):
        self.f.seek(at)
        self.f.write(b)

    def where(self, c):
        return self.heap + (c - 2) * self.csize

    def next(self, c):
        return struct.unpack("<I", self.get(self.fat + 4 * c, 4))[0] & self.eoc

    def link(self, c, to):
        for k in range(self.nfat):
            self.put(self.fat + k * self.fatsize + 4 * c, struct.pack("<I", to))

    def chain(self, first, size=None, contiguous=False):
        if contiguous:
            return list(range(first, first + (size + self.csize - 1) // self.csize))
        out, seen = [], set()
        while 2 <= first < self.clusters + 2 and first not in seen:
            out.append(first)
            seen.add(first)
            first = self.next(first)
        return out

    def of(self, e):
        return self.chain(e.first, e.size, e.contiguous)

    # --- folders
    def slots(self, clusters):
        for c in clusters:
            b = self.get(self.where(c), self.csize)
            for i in range(0, self.csize, 32):
                yield self.where(c) + i, b[i:i + 32]

    def walk(self):
        """every file and folder, a folder before what is in it"""
        todo, seen = [(None, "", self.chain(self.root))], {self.root}
        while todo:
            parent, path, clusters = todo.pop(0)
            for e in (self.read_ex if self.ex else self.read_fat)(path, clusters, parent):
                yield e
                if e.is_dir and e.first not in seen and e.first >= 2:
                    seen.add(e.first)
                    todo.append((e, e.path + "/", self.of(e)))

    def read_fat(self, path, clusters, parent):
        at, name = [], {}
        for pos, b in self.slots(clusters):
            if b[0] == 0:
                return
            if b[0] == 0xE5:
                at, name = [], {}
            elif b[11] == 0x0F:
                at.append(pos)
                name[b[0] & 0x1F] = b[1:11] + b[14:26] + b[28:32]
            else:
                if not b[11] & 8 and b[:2] not in (b". ", b".."):
                    long = b"".join(name[k] for k in sorted(name)).decode("utf-16-le", "replace").split("\0")[0]
                    short = b[:8].decode("latin-1").rstrip() + ("." + b[8:11].decode("latin-1").rstrip()).rstrip(".")
                    first = struct.unpack_from("<H", b, 20)[0] << 16 | struct.unpack_from("<H", b, 26)[0]
                    yield Entry(path + (long or short), at + [pos], bool(b[11] & 16), first, struct.unpack_from("<I", b, 28)[0], False, parent)
                at, name = [], {}

    def read_ex(self, path, clusters, parent):
        slots = list(self.slots(clusters))
        i = 0
        while i < len(slots) and slots[i][1][0]:
            b = slots[i][1]
            n = b[1] + 1 if b[0] == 0x85 else 1
            if b[0] == 0x85 and i + n <= len(slots) and slots[i + 1][1][0] == 0xC0:
                s = slots[i + 1][1]
                name = b"".join(x[1][2:] for x in slots[i + 2:i + n] if x[1][0] == 0xC1)[:2 * s[3]].decode("utf-16-le", "replace")
                yield Entry(path + name, [x[0] for x in slots[i:i + n]], bool(b[4] & 16), *struct.unpack_from("<IQ", s, 20), bool(s[1] & 2), parent)
            i += n

    # --- changing an entry
    def rewrite(self, e, first=None, size=None, contiguous=None, as_dir=False, wrong_sum=False):
        b = [bytearray(self.get(a, 32)) for a in e.at]
        if self.ex:
            s = b[1]
            if first is not None:
                struct.pack_into("<I", s, 20, first)
            if size is not None:
                struct.pack_into("<Q", s, 24, size)
                struct.pack_into("<Q", s, 8, size)
            if contiguous is not None:
                s[1] = (s[1] & ~2) | (2 if contiguous else 0)
            if as_dir:
                b[0][4] |= 16
            total = 0
            for i, v in enumerate(b"".join(b)):
                if i not in (2, 3):
                    total = ((total >> 1 | total << 15) + v) & 0xFFFF
            struct.pack_into("<H", b[0], 2, total ^ (0x5A5A if wrong_sum else 0))
        else:
            s = b[-1]
            if first is not None:
                struct.pack_into("<H", s, 20, first >> 16)
                struct.pack_into("<H", s, 26, first & 0xFFFF)
            if size is not None:
                struct.pack_into("<I", s, 28, size)
            if as_dir:
                s[11] |= 16
                struct.pack_into("<I", s, 28, 0)
            if wrong_sum:
                for x in b[:-1]:
                    x[13] ^= 0x5A
        for a, x in zip(e.at, b):
            self.put(a, bytes(x))

    def chained(self, e):
        """its clusters, now certainly linked in the FAT (exFAT keeps none for a contiguous file)"""
        c = self.of(e)
        if e.contiguous:
            for a, to in zip(c, c[1:] + [self.eoc]):
                self.link(a, to)
            self.rewrite(e, contiguous=False)
            e.contiguous = False
        return c


def damage_file(v, kind, e, other):
    c = v.chained(e)
    mid = len(c) // 2
    if kind in ("loop", "endless"):
        v.link(c[mid], c[0])
        if kind == "endless":
            v.rewrite(e, size=1 << 40 if v.ex else 0xFFFFFFFF)
    elif kind == "short":
        v.link(c[mid], v.eoc)
    elif kind == "free":
        v.link(c[mid], 0)
    elif kind == "bad":
        v.link(c[mid], v.badmark)
    elif kind == "outside":
        v.link(c[mid], v.clusters + 1000)
    elif kind == "crossed":
        v.link(c[mid], v.chained(other)[1])
        return " (uses the clusters of %s)" % other.path
    elif kind == "first-zero":
        v.rewrite(e, first=0)
    elif kind == "first-outside":
        v.rewrite(e, first=v.clusters + 1000)
    elif kind == "checksum":
        v.rewrite(e, wrong_sum=True)
    elif kind == "file-as-dir":
        v.rewrite(e, as_dir=True)
    return ""


def damage_dir(v, kind, e, rnd):
    if kind == "dir-loop":
        c = v.chained(e)
        gone = (b"\x05" if v.ex else b"\xe5") + b"\0" * 31
        for at, b in v.slots(c):
            if b[0] == 0:                        # no end mark is left
                v.put(at, gone)
        v.link(c[-1], c[0])
    elif kind == "dir-self":
        p = e.parent
        first = p.first if p else v.root
        v.rewrite(e, first=first, size=(p.size if p else len(v.chain(v.root)) * v.csize) if v.ex else None, contiguous=p.contiguous if p else False)
    elif kind == "dir-noise":
        v.put(v.where(e.first), rnd.randbytes(v.csize))
    elif kind == "dir-outside":
        v.rewrite(e, first=v.clusters + 1000)


def damage_whole(v, kind, rnd):
    if kind == "fat-noise":
        for k in range(v.nfat):
            v.put(v.fat + k * v.fatsize, rnd.randbytes(min(64 * SECTOR, v.fatsize)))
        return
    if kind == "root-noise":
        v.put(v.where(v.root), rnd.randbytes(v.csize))
        return
    for copy in (0, 12 if v.ex else 6):          # the backup too, or a reader may simply take that
        at = v.base + copy * SECTOR
        b = bytearray(v.get(at, SECTOR))
        if not v.known(b):
            continue
        if kind == "boot-none":
            b = bytearray(SECTOR)
        elif kind == "boot-cluster0":
            b[109 if v.ex else 13] = 255 if v.ex else 0
        elif v.ex:
            struct.pack_into("<Q", b, 72, struct.unpack_from("<Q", b, 72)[0] * 16)
            struct.pack_into("<I", b, 92, min(struct.unpack_from("<I", b, 92)[0] * 16, 0xFFFFFFF5))
        else:
            struct.pack_into("<I", b, 32, min(struct.unpack_from("<I", b, 32)[0] * 16, 0xFFFFFFFF))
        v.put(at, bytes(b))
        if v.ex:                                 # a right checksum, so that the damage itself is what the firmware meets
            total = 0
            for i, x in enumerate(v.get(at, 11 * SECTOR)):
                if i not in (106, 107, 112):
                    total = ((total >> 1 | total << 31) + x) & 0xFFFFFFFF
            v.put(at + 11 * SECTOR, struct.pack("<I", total) * (SECTOR // 4))


def copy_sparse(src, dst):
    with open(src, "rb") as a, open(dst, "xb") as b:
        size, at = os.fstat(a.fileno()).st_size, 0
        zero = bytes(1 << 20)
        while at < size:
            try:
                at = os.lseek(a.fileno(), at, os.SEEK_DATA)
            except (AttributeError, OSError):    # no such call here, or only a hole is left
                if getattr(os, "SEEK_DATA", None) is not None:
                    break
            a.seek(at)
            x = a.read(1 << 20)
            if x != zero[:len(x)]:
                b.seek(at)
                b.write(x)
            at += len(x)
        b.truncate(size)


def choose(v, kinds, times, rnd):
    """(kind, entry, other file or None) for each damage; nothing is used twice, and no damage lies inside another's folder"""
    every = list(v.walk())
    used, closed, out = set(), set(), []

    def inside(e):
        while e:
            if e.path in closed:
                return True
            e = e.parent
        return False

    dirs = [e for e in every if e.is_dir and e.first >= 2]
    files = [e for e in every if not e.is_dir and len(v.of(e)) >= 4]
    rnd.shuffle(dirs)
    rnd.shuffle(files)
    dirs.sort(key=lambda d: sum(e.path.startswith(d.path + "/") for e in every))     # small folders first: most songs stay healthy
    for kind in [k for k in kinds if k in DIR_KINDS] * times:
        # a folder with something in it, without a damaged one around or inside it
        d = next((d for d in dirs if d.path not in used and not inside(d) and any(e.parent is d for e in every)
                  and not any(p.startswith(d.path + "/") for p in used)), None)
        if d:
            used.add(d.path)
            closed.add(d.path)
        out.append((kind, d, None))
    for kind in [k for k in kinds if k in FILE_KINDS] * times:
        free = [e for e in files if e.path not in used and not inside(e)]
        need = 2 if kind == "crossed" else 1
        got = free[:need] if len(free) >= need else [None, None]
        used.update(e.path for e in got if e)
        out.append((kind, got[0], got[1] if need == 2 else None))
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter,
                                epilog="\n".join("  %-14s %s" % kv for d in (FILE_KINDS, DIR_KINDS, WHOLE) for kv in d.items()))
    p.add_argument("image")
    p.add_argument("out", help="the damaged image; must not exist yet")
    p.add_argument("--only", metavar="KINDS", help="only these, such as loop,dir-self")
    p.add_argument("--skip", default="", metavar="KINDS", help="all but these")
    p.add_argument("--whole", choices=sorted(WHOLE), help="damage the volume instead of files and folders")
    p.add_argument("--times", type=int, default=1, help="how often each kind (default 1)")
    p.add_argument("--seed", type=int, default=1, help="another number, other files (default 1)")
    p.add_argument("--list", metavar="FILE", help="write what was done, one damage per line")
    a = p.parse_args()
    every = list(FILE_KINDS) + list(DIR_KINDS)
    only, skip = a.only.split(",") if a.only else every, a.skip.split(",") if a.skip else []
    for k in only + skip:
        if k not in every:
            p.error("unknown kind '%s'; there are: %s" % (k, ", ".join(every)))
    rnd = random.Random(a.seed)
    if os.path.exists(a.out):
        p.error("'%s' exists already" % a.out)
    try:
        with open(a.image, "rb") as f:
            Volume(f)
        copy_sparse(a.image, a.out)
        lines, missing = [], []
        with open(a.out, "r+b") as f:
            v = Volume(f)
            if a.whole:
                damage_whole(v, a.whole, rnd)
                lines.append("%s\t-\t%s" % (a.whole, WHOLE[a.whole]))
            else:
                for kind, e, other in choose(v, [k for k in only if k not in skip], a.times, rnd):
                    if not e:
                        missing.append(kind)
                        continue
                    more = damage_file(v, kind, e, other) if kind in FILE_KINDS else damage_dir(v, kind, e, rnd)
                    lines.append("%s\t%s\t%s%s" % (kind, e.path, {**FILE_KINDS, **DIR_KINDS}[kind], more or ""))
            fs = "exFAT" if v.ex else "FAT32"
    except (OSError, Bad) as e:
        sys.exit("damagecard.py: %s: %s" % (a.image, e))
    if a.list:
        with open(a.list, "w", encoding="utf-8") as f:
            f.write("\n".join(lines) + "\n")
    print("%s: %s, %d damages" % (a.out, fs, len(lines)))
    if missing:
        print("not done, for want of a file of 4 clusters or a folder with something in it: " + ", ".join(missing))
    return 0 if lines else 1


if __name__ == "__main__":
    sys.exit(main())
