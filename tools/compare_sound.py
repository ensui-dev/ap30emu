#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
"""Compare the sound of two runs, sample by sample.

    compare_sound.py A.wav B.wav [--from-start] [--min SECONDS]

For recordings made with --i2s-wav (or --wav). Each file is taken from its first sample that isn't silent, so the music may
start at different times; --from-start compares from the beginning instead. The comparison ends with the shorter file.
--min: fail if less than that could be compared. Prints one line. Exit 0 = same, 1 = different, 2 = nothing to compare."""
import argparse
import os
import struct
import sys

BLOCK = 1 << 16                                  # frames


class Wav:
    def __init__(self, path):
        self.path = path
        self.f = open(path, "rb")
        size = os.path.getsize(path)
        h = self.f.read(12)
        if len(h) < 12 or h[:4] != b"RIFF" or h[8:] != b"WAVE":
            raise ValueError("%s: not a WAV file" % path)
        self.fmt = None
        while True:
            h = self.f.read(8)
            if len(h) < 8:
                raise ValueError("%s: no sound data" % path)
            tag, n = h[:4], struct.unpack("<I", h[4:])[0]
            if tag == b"data":
                break
            body = self.f.read(n + (n & 1))
            if tag == b"fmt ":
                if len(body) < 16:
                    raise ValueError("%s: damaged header" % path)
                kind, channels, self.rate, _, self.frame, bits = struct.unpack("<HHIIHH", body[:16])
                self.fmt = (kind, channels, bits, self.rate)
        if not self.fmt or not self.frame:
            raise ValueError("%s: damaged header" % path)
        self.start = self.f.tell()
        room = size - self.start
        self.frames = (min(n, room) if n else room) // self.frame   # a run that was cut off left the length at 0
        self.first = 0

    def read(self, at, n):
        self.f.seek(self.start + at * self.frame)
        return self.f.read(max(0, min(n, self.frames - at)) * self.frame)

    def skip_silence(self):
        while self.first < self.frames:
            b = self.read(self.first, BLOCK)
            left = len(b) - len(b.lstrip(b"\0"))
            self.first += left // self.frame
            if left < len(b):
                return True
        return False


def compare(a, b):
    """(frames compared, index of the first different one or None)"""
    n = min(a.frames - a.first, b.frames - b.first)
    for at in range(0, n, BLOCK):
        k = min(BLOCK, n - at)
        x, y = a.read(a.first + at, k), b.read(b.first + at, k)
        if x != y:
            f = a.frame
            return n, at + next(i for i in range(k) if x[i * f:(i + 1) * f] != y[i * f:(i + 1) * f])
    return n, None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("a")
    ap.add_argument("b")
    ap.add_argument("--from-start", action="store_true")
    ap.add_argument("--min", type=float, default=0, metavar="SECONDS")
    o = ap.parse_args()
    try:
        a, b = Wav(o.a), Wav(o.b)
    except (OSError, ValueError) as e:
        print("compare_sound: %s" % e, file=sys.stderr)
        return 2
    if a.fmt != b.fmt:
        print("different: %d Hz, %d bit, %d channels against %d Hz, %d bit, %d channels" % (
            a.rate, a.fmt[2], a.fmt[1], b.rate, b.fmt[2], b.fmt[1]))
        return 1
    if not o.from_start:
        silent = [w.path for w in (a, b) if not w.skip_silence()]
        if silent:
            print("compare_sound: only silence in %s" % " and ".join(silent), file=sys.stderr)
            return 2
    n, at = compare(a, b)
    if at is not None:
        va, vb = a.read(a.first + at, 1), b.read(b.first + at, 1)
        print("different: after %d equal samples (%.6f s), at %.6f s in %s (%s) and %.6f s in %s (%s)" % (
            at, at / a.rate, (a.first + at) / a.rate, a.path, va.hex(" ", a.frame // a.fmt[1]),
            (b.first + at) / b.rate, b.path, vb.hex(" ", b.frame // b.fmt[1])))
        return 1
    if n == 0 or n / a.rate < o.min:
        print("compare_sound: only %.3f s to compare" % (n / a.rate), file=sys.stderr)
        return 2
    rest = (a.frames - a.first) - (b.frames - b.first)
    print("same: %d samples (%.3f s)%s" % (n, n / a.rate, "" if not rest else "; %s goes on for %.3f s" % (
        (a if rest > 0 else b).path, abs(rest) / a.rate)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
