#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
"""Is it my code or the player? Run a firmware many times with other timings and see what changes.

    experiment.py sweep NAME VALUE VALUE ...  [options] -- ap30emu FW.IMG --headless ... --expect "sound.gaps == 0"
    experiment.py limit NAME GOOD BAD         [options] -- ...    where between these does it start to fail?
    experiment.py suspects [--factor 3]       [options] -- ...    each timing the run uses, slower, one at a time
    experiment.py guesses                     [options] -- ...    does the result depend on a value nobody has measured?
    experiment.py faults                      [options] -- ...    one hardware fault at a time, where the --input script says FAULT
    experiment.py keys [--seeds 1-20]         [options] -- ...    random key presses, where the --input script says KEYS

NAME and VALUE as for ap30emu --set (storage.microsd.read, 5ms, x3). A run passes if ap30emu ends with exit status 0 and fails
with 7: a missed `wait`, --expect, --expect-text or --fail-text. Any other status stops the experiment, except when a fault causes it.
Exit status: 0 = done, 1 = something went wrong, 7 = suspects, guesses, faults or keys found something that changes the verdict."""
import argparse
import concurrent.futures
import json
import os
import random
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
SHOW_FAULTS = ["sound.gaps", "sound.time", "run.resets", "run.hardware_warnings"]
SHOW_KEYS = ["run.resets", "run.hardware_warnings", "key.unanswered", "key.slowest"]
PLUGS = ["headphone_35 off", "headphone_35 on", "headphone_44 off", "headphone_44 on", "vbus on", "vbus off", "microsd off", "microsd on"]
LINES = ["dmac1", "dmac2", "microsd", "internal", "usb", "adc", "i2s1"]
FAULTS = (["irq %s %s" % (n, w) for n in LINES for w in ("lose", "late 100ms", "raise")] + ["dmac1 %d stall 100ms" % c for c in range(6)] +
          ["dmac2 %d stall 100ms" % c for c in range(2)] + ["i2c0 nak", "i2c1 nak", "dac pdn_done never", "dac xtal_ready never", "microsd bad_crc", "microsd no_start", "microsd read_only"] +
          ["%s %s" % (n, w) for n in ("microsd", "internal") for w in ("unreadable next", "read_fails", "write_fails")])
UNITS = {"ns": 1e-9, "us": 1e-6, "ms": 1e-3, "s": 1.0}


class Trouble(Exception):
    pass


class Result:
    def __init__(self, sets, status, report, log=""):
        self.sets, self.status, self.ok, self.log = sets, status, status == 0, log
        self.figures, self.timings = report.get("figures", {}), report.get("timings", {})


def number(text):
    """'x3' -> (3.0, 'x'), '5ms' -> (0.005, 's'), '18' -> (18.0, '')"""
    m = re.fullmatch(r"(x?)(\d+(?:\.\d+)?|\.\d+)(ns|us|ms|s|)", text)
    if not m or (m[1] and m[3]):
        raise Trouble("not a value: %s" % text)
    return (float(m[2]), "x") if m[1] else (float(m[2]) * UNITS[m[3]], "s") if m[3] else (float(m[2]), "")


def digits(v):
    """four digits, never with an exponent: the emulator doesn't read 1e+04"""
    return "%.0f" % v if abs(v) >= 9999.5 else "%.4g" % v if abs(v) >= 1e-4 or not v else ("%.9f" % v).rstrip("0")


def text(value, kind):
    if kind == "x":
        return "x" + digits(value)
    if kind == "":
        return "%d" % round(value)
    for unit, size in ("s", 1.0), ("ms", 1e-3), ("us", 1e-6):
        if value >= size:
            return digits(value / size) + unit
    return digits(value / 1e-9) + "ns"


class Bench:
    def __init__(self, command, jobs, timeout):
        self.command, self.jobs, self.timeout = command, jobs, timeout

    def line(self, sets):
        return self.command + [a for s in sets for a in ("--set", s)]

    def run(self, sets, any_status=False):
        fd, path = tempfile.mkstemp(suffix=".json")
        os.close(fd)
        try:
            try:
                p = subprocess.run(self.line(sets) + ["--report", path], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                   stderr=subprocess.PIPE, text=True, errors="replace", timeout=self.timeout)
            except subprocess.TimeoutExpired:
                raise Trouble("no end after %g s: %s" % (self.timeout, shlex.join(self.line(sets)))) from None
            if any_status and p.returncode > 1:       # 1: the command itself is wrong
                with open(path) as f:
                    said = f.read()
                return Result(sets, p.returncode, json.loads(said) if said else {}, p.stderr)
            if p.returncode not in (0, 7):
                raise Trouble("exit status %d: %s\n%s" % (p.returncode, shlex.join(self.line(sets)), p.stderr[-1500:]))
            with open(path) as f:
                return Result(sets, p.returncode, json.load(f), p.stderr)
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


def row(label, r, show, width, verdict=None, note=""):
    cells = " ".join("%-*s" % (max(14, len(s)), shown(s, r.figures.get(s))) for s in show)
    print(("%-*s %-6s %s %s" % (width, label, verdict or ("ok" if r.ok else "FAILS"), cells, note)).rstrip(), flush=True)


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
    tries = ["%s=x%s" % (n, digits(a.factor)) for n in base.timings if n not in zero and not n.endswith(("_every", "_seed"))]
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


def marked(bench, a, word):
    """the --input script: its place in the command, its lines, the marked line's number and time"""
    where = [i + 1 for i, v in enumerate(bench.command[:-1]) if v == "--input"]
    if len(where) != 1:
        raise Trouble("%s needs an --input script in the command" % a.what)
    with open(bench.command[where[0]]) as f:
        script = f.read().splitlines()
    marks = [i for i, s in enumerate(script) if s.split("#")[0].split()[1:] == [word]]
    if len(marks) != 1:
        raise Trouble("%s: one line has to be `TIME %s` or `+TIME %s`" % (bench.command[where[0]], word, word))
    return where[0], script, marks[0], script[marks[0]].split()[0]


def faults(bench, a):
    where, script, mark, when = marked(bench, a, "FAULT")
    try:
        tries = [s for s in FAULTS if re.search(a.only, s)] + (a.add or [])
    except re.error as e:
        raise Trouble("--only: %s" % e) from None
    if not tries:
        raise Trouble("--only %s leaves no fault" % a.only)

    with tempfile.TemporaryDirectory() as d:
        def one(i, fault):
            path = os.path.join(d, "%d.txt" % i)
            with open(path, "w") as f:
                f.write("\n".join(script[:mark] + ["%s %s" % (when, fault)] + script[mark + 1:]) + "\n")
            command = list(bench.command)
            command[where] = path
            return Bench(command, 1, bench.timeout).run([], any_status=i > 0)

        width = max(len(s) for s in tries) + 1
        header(a.show, width)
        base = one(0, "irq dmac1 lose 0")            # changes nothing, but keeps the script's times
        row("no fault", base, a.show, width)
        if not base.ok:
            raise Trouble("the run fails without a fault, too")
        bad, idle, same = [], 0, 0
        with concurrent.futures.ThreadPoolExecutor(bench.jobs) as pool:
            todo = [pool.submit(one, i + 1, s) for i, s in enumerate(tries)]
            try:
                for s, t in zip(tries, todo):
                    r = t.result()
                    missed = ("never came" in r.log and "as the script asked" not in r.log) or "without a cause: no core" in r.log
                    if r.ok and missed:
                        idle += 1
                        row(s, r, a.show, width, "-", "not tried: it never came")
                    elif r.ok:
                        same += r.figures == base.figures
                        row(s, r, a.show, width, note="no trace: perhaps nothing was there to hit" if r.figures == base.figures else "")
                    else:
                        bad.append(s)
                        row(s, r, a.show, width, "FAILS" if r.status == 7 else "exit %d" % r.status)
            finally:
                for t in todo:
                    t.cancel()
    print("\n%d faults: %d passed, %d failed, %d left no trace, %d not tried" %
          (len(tries), len(tries) - len(bad) - idle - same, len(bad), same, idle))
    for s in bad:
        print("fails with: %s %s" % (when, s))
    if bad:
        print("Repeat one: put its line into the script in place of FAULT.")
    return 7 if bad else 0


def random_keys(seed, start, plus, length, names, others):
    """lines of taps and wheel steps, one in 12 from a list of `others`; the keys share one wire, so one is up for 100 ms before the next goes down"""
    rnd, t, lines = random.Random(seed), 0.0, []
    while t < length:
        at = "%s%dms" % (plus, round((start + t) * 1e3))
        if others and rnd.random() < 1 / 12:
            lines.append("%s %s" % (at, rnd.choice(rnd.choice(others))))
        elif rnd.random() < 0.1:
            lines.append("%s wheel %+d" % (at, rnd.choice((-5, -2, -1, 1, 2, 5))))
            t += 0.2
        else:
            hold = 0.7 if rnd.random() < 0.1 else rnd.choice((0.05, 0.1, 0.2))
            lines.append("%s tap %s %dms" % (at, rnd.choice(names), round(hold * 1e3)))
            t += hold
        t += rnd.choice((0.1, 0.15, 0.3, 0.3, 0.6, 1.5))
    return lines, t


def keys(bench, a):
    where, script, mark, when = marked(bench, a, "KEYS")
    if any(s.split("#")[0].strip() for s in script[mark + 1:]):
        raise Trouble("the KEYS line has to be the script's last one")
    m = re.fullmatch(r"(\d+)(?:-(\d+))?", a.seeds)
    if not m or int(m[2] or m[1]) < int(m[1]):
        raise Trouble("--seeds: 7 or 1-20")
    seeds = list(range(int(m[1]), int(m[2] or m[1]) + 1))
    plus = "+" if when[0] == "+" else ""
    (start, k1), (length, k2) = number(when.lstrip("+")), number(a.time)
    if k1 != "s" or k2 != "s" or not length:
        raise Trouble("the KEYS line and --time need times, such as 60s")
    if number(a.react)[1] != "s":
        raise Trouble("--react needs a time, such as 3s")
    names = a.keys.split(",")
    others = [PLUGS] * a.plugs + [FAULTS] * a.faults
    calm = 3.0 if a.plugs else 0.0                   # at the end: cable out, card in, and time to settle

    with tempfile.TemporaryDirectory() as d:
        def text_of(lines, end):
            back = ["%s%dms %s" % (plus, round((start + end + 0.5) * 1e3), s) for s in ("vbus off", "microsd on") if a.plugs]
            end += calm
            tail = ["%s%dms wheel -2" % (plus, round((start + end + 1) * 1e3)), "%s%dms wheel +2" % (plus, round((start + end + 1.5) * 1e3)),
                    "wait change %s" % a.react] if a.alive else ["%s%dms quit" % (plus, round((start + end + 1) * 1e3))]
            return "\n".join(script[:mark] + lines + back + tail) + "\n"

        def one(name, lines, end):
            path = os.path.join(d, "%s.txt" % name)
            with open(path, "w") as f:
                f.write(text_of(lines, end))
            command = list(bench.command)
            command[where] = path
            return Bench(command + ["--expect", "run.resets == 0"], 1, bench.timeout).run([], any_status=True)

        def kind(r):
            return r.status, bool(r.figures.get("run.resets"))

        def why(r):
            said = [s.split("] ", 1)[-1] for s in r.log.splitlines() if "] error" in s] if r.log else []
            return said[0][:150] if said else ""

        header(a.show, 10)
        made = {s: random_keys(s, start, plus, length, names, others) for s in seeds}
        bad = []
        with concurrent.futures.ThreadPoolExecutor(bench.jobs) as pool:
            todo = [pool.submit(one, "seed%d" % s, *made[s]) for s in seeds]
            try:
                for s, t in zip(seeds, todo):
                    r = t.result()
                    off = r.status == 6
                    row("seed %d" % s, r, a.show, 10, "off" if off else None if r.status in (0, 7) else "exit %d" % r.status,
                        "the player switched itself off" if off else why(r))
                    if not r.ok and not (off and a.off_ok):
                        bad.append((s, r))
            finally:
                for t in todo:
                    t.cancel()
        print("\n%d runs of %s with random keys: %d passed, %d failed" % (len(seeds), a.time, len(seeds) - len(bad), len(bad)))
        if any(r.status == 6 for s, r in bad):
            print("Switched off: perhaps the keys chose that in a menu. --off-ok lets it pass.")
        for s, r in bad:
            lines, end = made[s]
            want, runs, step = kind(r), 0, max(1, len(lines) // 2)
            before = len(lines)
            while runs < a.shrink and lines:       # leave out half, a quarter ... of the keys as long as it still fails the same way
                i, less = 0, False
                while i < len(lines) and runs < a.shrink:
                    fewer = lines[:i] + lines[i + step:]
                    runs += 1
                    if kind(one("less", fewer, end)) == want:
                        lines, less = fewer, True
                    else:
                        i += step
                if step == 1 and not less:
                    break
                step = max(1, step // 2)
            out = os.path.join(a.out, "keys-%d.txt" % s)
            with open(out, "w") as f:
                f.write(text_of(lines, end))
            command = list(bench.command)
            command[where] = out
            print("seed %d: %d of its %d lines are enough: %s" % (s, len(lines), before, shlex.join(command + ["--expect", "run.resets == 0"])))
    return 7 if bad else 0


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
    s = sub.add_parser("faults", parents=[common])
    s.add_argument("--only", default="", metavar="REGEX", help="only the faults that match, such as 'dmac1|i2c'")
    s.add_argument("--add", action="append", metavar="LINE", help="one more, as in a script without its time: 'irq dmac1 lose 5'; repeatable")
    s = sub.add_parser("keys", parents=[common])
    s.add_argument("--seeds", default="1-20", metavar="A-B", help="one run for each number; the same number gives the same keys (default 1-20)")
    s.add_argument("--time", default="60s", help="how long keys are pressed, in emulated time (default 60s)")
    s.add_argument("--keys", default="right,up,left,down,function,play,b,a", help="which (default: all but power)")
    s.add_argument("--no-alive", dest="alive", action="store_false", help="don't turn the wheel at the end to see whether the picture still changes")
    s.add_argument("--react", default="3s", metavar="TIME", help="how long the picture may take to change then (default 3s)")
    s.add_argument("--plugs", action="store_true", help="also headphones, USB power and the microSD card in and out")
    s.add_argument("--faults", action="store_true", help="also the hardware faults of `faults`")
    s.add_argument("--off-ok", action="store_true", help="the player may switch itself off, as from a menu")
    s.add_argument("--shrink", type=int, default=60, metavar="RUNS", help="runs to spend on shortening a failing script (default 60)")
    s.add_argument("--out", default=".", metavar="DIR", help="where failing scripts go, as keys-SEED.txt (default: here)")
    a = p.parse_args(argv)
    if not command:
        p.error("the ap30emu command goes behind --")
    if a.jobs < 1:
        p.error("--jobs: at least 1")
    a.show = a.show or ({"faults": SHOW_FAULTS, "keys": SHOW_KEYS}.get(a.what, SHOW))
    bench = Bench(command, a.jobs, a.timeout)
    try:
        listed = subprocess.run([command[0], "--expect", "list"], capture_output=True, text=True, timeout=60).stdout
        for f in a.show:
            if not re.search(r"^  %s " % re.escape(f), listed, re.M):
                raise Trouble("no figure %s; ap30emu --expect list shows them" % f)
        return {"sweep": sweep, "limit": limit, "suspects": suspects, "guesses": guesses, "faults": faults, "keys": keys}[a.what](bench, a)
    except (Trouble, OSError) as e:
        print("experiment.py: %s" % e, file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
