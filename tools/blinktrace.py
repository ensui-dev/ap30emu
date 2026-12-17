# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
"""Decode a MUNIX test image's backlight blink code from an ap30emu GPIO trace.

The blink protocol (MUNIX docs/t0.md "What you see"): per value a ~2 s steady flash, then per
hex nibble (most significant first) nibble+1 short flashes (~150 ms on / ~250 ms off), ~1 s dark
between nibbles, ~4 s dark after the list. The trace comes from `ap30emu --gpio-trace FILE`;
the backlight is GPIO2_4.

    python3 -I tools/blinktrace.py TRACE [--pin 2_4] [--json]
"""
import argparse
import json
import sys


def pulses(path, pin):
    """[(start, end, level)] runs of the pin's level, from the trace lines '<t> <bank>_<pin> <lv>'."""
    runs, last_t, last_lv = [], None, None
    with open(path) as f:
        for line in f:
            parts = line.split()
            if len(parts) != 3 or parts[1] != pin:
                continue
            t, lv = float(parts[0]), parts[2] == "1"
            if last_t is not None and lv != last_lv:
                runs.append((last_t, t, last_lv))
            if last_lv is None or lv != last_lv:
                last_t, last_lv = t, lv
    return runs


def decode(runs):
    """List of rounds; each round is a list of hex strings (one per value)."""
    rounds, values, nibbles, count = [], None, [], 0

    def end_nibble():
        nonlocal count
        if count:
            nibbles.append("%X" % min(count - 1, 15))
            count = 0

    def end_value():
        end_nibble()
        if values is not None and nibbles:
            values.append("".join(nibbles))
        nibbles.clear()

    for start, end, on in runs:
        dur = end - start
        if on:
            if dur >= 1.4:                       # value start
                end_value()
                if values is None:
                    values = []
            elif dur <= 0.5 and values is not None:
                count += 1
        else:
            if dur >= 3.0:                       # end of the list
                end_value()
                if values:
                    rounds.append(values)
                values = None
            elif dur >= 0.7:                     # between nibbles
                end_nibble()
    return rounds


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("trace")
    ap.add_argument("--pin", default="2_4")
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args()
    rounds = decode(pulses(a.trace, a.pin))
    if a.json:
        print(json.dumps(rounds))
    else:
        for i, r in enumerate(rounds):
            print("round %d: %s" % (i + 1, " ".join(r)))
    return 0 if rounds else 1


if __name__ == "__main__":
    sys.exit(main())
