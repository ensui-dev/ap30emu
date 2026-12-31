#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
"""Is it my code or the player? Run a firmware many times with other timings and see what changes.

    experiment.py sweep NAME VALUE VALUE ...  [options] -- ap30emu FW.IMG --headless ... --expect "sound.gaps == 0"
    experiment.py limit NAME GOOD BAD         [options] -- ...    where between these does it start to fail?
    experiment.py suspects [--factor 3]       [options] -- ...    each timing the run uses, slower, one at a time
    experiment.py guesses                     [options] -- ...    does the result depend on a value nobody has measured?

NAME and VALUE as for ap30emu --set (storage.microsd.read, 5ms, x3). A run passes if ap30emu ends with exit status 0 and fails
with 7: a missed `wait`, --expect, --expect-text or --fail-text. Any other status stops the experiment.
Exit status: 0 = done, 1 = something went wrong, 7 = suspects or guesses found a timing that changes the verdict."""
import argparse
import concurrent.futures
import json
import os
import re
import shlex
import subprocess
import sys
import tempfile

SHOW = ["key.slowest", "sound.gaps", "sound.first"]
# what a guess could be instead, where a multiple of it says nothing (0, or a count)
OTHER = {
    "storage.internal.write_sector": ["20us", "200us"],
    "storage.internal.write_pause_every": ["18", "200"],
    "storage.microsd.write_pause_every": ["0", "200"],
    "storage.internal.write_pause_seed": [],
    "storage.microsd.write_pause_seed": [],
}
UNITS = {"ns": 1e-9, "us": 1e-6, "ms": 1e-3, "s": 1.0}


class Trouble(Exception):
    pass


class Result:
    def __init__(self, sets, status, report):
        self.sets, self.ok, self.figures, self.timings = sets, status == 0, report["figures"], report["timings"]


def number(text):
    """'x3' -> (3.0, 'x'), '5ms' -> (0.005, 's'), '18' -> (18.0, '')"""
    m = re.fullmatch(r"(x?)(\d+(?:\.\d+)?|\.\d+)(ns|us|ms|s|)", text)
    if not m or (m[1] and m[3]):
        raise Trouble("not a value: %s" % text)
    return (float(m[2]), "x") if m[1] else (float(m[2]) * UNITS[m[3]], "s") if m[3] else (float(m[2]), "")


def text(value, kind):
    if kind == "x":
        return "x%.4g" % value
    if kind == "":
        return "%d" % round(value)
    for unit, size in ("s", 1.0), ("ms", 1e-3), ("us", 1e-6):
        if value >= size:
            return "%.4g%s" % (value / size, unit)
    return "%.4gns" % (value / 1e-9)


class Bench:
    def __init__(self, command, jobs, timeout):
        self.command, self.jobs, self.timeout = command, jobs, timeout

    def line(self, sets):
        return self.command + [a for s in sets for a in ("--set", s)]

    def run(self, sets):
        fd, path = tempfile.mkstemp(suffix=".json")
        os.close(fd)
        try:
            try:
                p = subprocess.run(self.line(sets) + ["--report", path], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                   stderr=subprocess.PIPE, text=True, errors="replace", timeout=self.timeout)
            except subprocess.TimeoutExpired:
                raise Trouble("no end after %g s: %s" % (self.timeout, shlex.join(self.line(sets)))) from None
            if p.returncode not in (0, 7):
                raise Trouble("exit status %d: %s\n%s" % (p.returncode, shlex.join(self.line(sets)), p.stderr[-1500:]))
            with open(path) as f:
                return Result(sets, p.returncode, json.load(f))
        finally:
            os.unlink(path)

    def runs(self, many):
        """results in order, as they come"""
        with concurrent.futures.ThreadPoolExecutor(self.jobs) as pool:
            todo = [pool.submit(self.run, sets) for sets in many]
            try:
                for t in todo:
                    yield t.result()
            finally:
                for t in todo:
                    t.cancel()


def shown(name, v):
    if v is None:
        return "-"
    if name.startswith(("key.", "sound.", "screen.", "run.time")) or name.endswith("slowest_write"):
        if not name.endswith((".count", ".unanswered", ".gaps", ".underruns")):
            return "%.4g ms" % (v * 1e3) if v < 1 else "%.4g s" % v
    return "%.4g" % v


def header(show, width):
    print("%-*s %-6s %s" % (width, "", "", " ".join("%-14s" % s for s in show)))


def row(label, r, show, width):
    print("%-*s %-6s %s" % (width, label, "ok" if r.ok else "FAILS", " ".join("%-14s" % shown(s, r.figures[s]) for s in show)), flush=True)


def ap30(bench):
    """the AP30's own values, {name: value}, from --list-timings"""
    p = subprocess.run([bench.command[0], "--list-timings"], capture_output=True, text=True, timeout=60)
    return {f[0]: f[1] for f in map(str.split, p.stdout.splitlines()) if len(f) > 3 and "." in f[0]}


def sweep(bench, a):
    width = max(len(v) for v in a.values + ["as is"]) + 1
    print(a.name)
    header(a.show, width)
    row("as is", bench.run([]), a.show, width)
    before = None
    for v, r in zip(a.values, bench.runs([["%s=%s" % (a.name, v)] for v in a.values])):
        row(v, r, a.show, width)
        if before is not None and before[1].ok != r.ok:
            print("%*s ^ the verdict changes between %s and %s" % (width, "", before[0], v))
        before = (v, r)
    return 0


def limit(bench, a):
    (good, kind), (bad, kind2) = number(a.good), number(a.bad)
    if kind != kind2 or good == bad:
        raise Trouble("GOOD and BAD must be two different values of one kind: x1 x50, or 1ms 50ms")
    header(a.show, 12)
    for v, want in (good, True), (bad, False):
        r = bench.run(["%s=%s" % (a.name, text(v, kind))])
        row(text(v, kind), r, a.show, 12)
        if r.ok != want:
            print("%s=%s should have %s: nothing to search between" % (a.name, text(v, kind), "passed" if want else "failed"))
            return 1
    for _ in range(40):
        low, high = min(good, bad), max(good, bad)
        if high - low <= a.within / 100 * high or (kind == "" and high - low <= 1):
            break
        mid = (low * high) ** 0.5 if low > 0 and high > 4 * low else (low + high) / 2
        said = text(mid, kind)
        mid = number(said)[0]
        if mid in (good, bad):
            break
        r = bench.run(["%s=%s" % (a.name, said)])
        row(said, r, a.show, 12)
        if r.ok:
            good = mid
        else:
            bad = mid
    print("\n%s: passes at %s, fails at %s" % (a.name, text(good, kind), text(bad, kind)))
    own = ap30(bench).get(a.name)
    if own:
        try:
            v, k = number(own)
            if kind == "x":
                print("the AP30's: %s, so it passes at %.3g times that" % (own, good))
            elif v > 0:
                print("the AP30's: %s, so it passes at %.3g times that" % (own, good / v))
            else:
                print("the AP30's: %s" % own)
        except Trouble:
            pass
    print("Between the two ends only one change was looked for; a firmware can pass, fail and pass again.")
    print("Repeat the failure: %s" % shlex.join(bench.line(["%s=%s" % (a.name, text(bad, kind))])))
    return 0


def one_by_one(bench, a, base, tries, nothing):
    if not tries:
        print(nothing)
        return 0
    width = max(len(s) for s in tries) + 1
    header(a.show, width)
    row("as is", base, a.show, width)
    found = []
    for s, r in zip(tries, bench.runs([[s] for s in tries])):
        row(s, r, a.show, width)
        if r.ok != base.ok:
            found.append(s)
    print()
    for s in found:
        print("%s changes the verdict. Repeat it: %s" % (s, shlex.join(bench.line([s]))))
    if not found:
        print("none of these changes the verdict")
    return 7 if found else 0


def suspects(bench, a):
    base = bench.run([])
    own = ap30(bench)
    zero = {n for n in base.timings if own.get(n, "0") in ("0", "off")}
    tries = ["%s=x%g" % (n, a.factor) for n in base.timings if n not in zero and not n.endswith(("_every", "_seed"))]
    return one_by_one(bench, a, base, tries, "the run uses none of the timings in the table")


def guesses(bench, a):
    base = bench.run([])
    tries = []
    for n, t in base.timings.items():
        if t["known"] == "guessed":
            tries += ["%s=%s" % (n, v) for v in OTHER.get(n, ["x0.25", "x4"])]
    code = one_by_one(bench, a, base, tries, "the run uses no guessed timing")
    if code:
        print("The result rests on a guess: only a measurement on a player can settle it.")
    return code


def main():
    argv = sys.argv[1:]
    command = []
    if "--" in argv:
        i = argv.index("--")
        argv, command = argv[:i], argv[i + 1:]
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--show", action="append", metavar="FIGURE", help="a figure to print (ap30emu --expect list), repeatable; default: " + ", ".join(SHOW))
    common.add_argument("--jobs", type=int, default=1, help="runs at the same time (default 1)")
    common.add_argument("--timeout", type=float, default=600, help="seconds one run may take (default 600)")
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="what", required=True)
    s = sub.add_parser("sweep", parents=[common])
    s.add_argument("name")
    s.add_argument("values", nargs="+")
    s = sub.add_parser("limit", parents=[common])
    s.add_argument("name")
    s.add_argument("good")
    s.add_argument("bad")
    s.add_argument("--within", type=float, default=5, metavar="PERCENT", help="how close (default 5)")
    s = sub.add_parser("suspects", parents=[common])
    s.add_argument("--factor", type=float, default=3)
    sub.add_parser("guesses", parents=[common])
    a = p.parse_args(argv)
    if not command:
        p.error("the ap30emu command goes behind --")
    if a.jobs < 1:
        p.error("--jobs: at least 1")
    a.show = a.show or SHOW
    bench = Bench(command, a.jobs, a.timeout)
    try:
        listed = subprocess.run([command[0], "--expect", "list"], capture_output=True, text=True, timeout=60).stdout
        for f in a.show:
            if not re.search(r"^  %s " % re.escape(f), listed, re.M):
                raise Trouble("no figure %s; ap30emu --expect list shows them" % f)
        return {"sweep": sweep, "limit": limit, "suspects": suspects, "guesses": guesses}[a.what](bench, a)
    except (Trouble, OSError) as e:
        print("experiment.py: %s" % e, file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
