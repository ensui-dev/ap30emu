# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
"""Run the built MUNIX test images headless and check their results (`make check MUNIX=../munix`).

T0: the UART report (first round, ~0.1 s) must show the values the device reported in its
recorded run. M2: blink code from the GPIO trace, checked against MUNIX docs/m2.md's pass criteria.
Images the emulator cannot run yet are reported as not supported. Images that are not built are
skipped. MUNIX is GPL-2.0: this script only runs its images and reads its records as data.
"""
import argparse
import array
import hashlib
import math
import os
import shlex
import re
import subprocess
import sys
import struct
import tempfile
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
# the emulator: build/ap30emu, or the command in $AP30EMU (e.g. "qemu-aarch64-static /path/ap30emu" to run
# another host's build); a list, so call sites use [*EMU, ...]
for _v in ("XDG_CONFIG_HOME", "APPDATA"):      # not with the settings of whoever runs this
    os.environ[_v] = os.path.join(os.path.dirname(os.path.abspath(__file__)), "no-configuration")
EMU = shlex.split(os.environ["AP30EMU"]) if os.environ.get("AP30EMU") else [os.path.join(HERE, "..", "build", "ap30emu")]
HAVE_EMU = bool(os.environ.get("AP30EMU")) or os.path.exists(EMU[0])
sys.path.insert(0, os.path.join(HERE, "..", "tools"))
sys.path.insert(0, HERE)
import blinktrace  # noqa: E402
import screentext  # noqa: E402


def run(image, until, trace=None, extra=()):
    cmd = [*EMU, image, "--headless", "--until", until, "--log-level", "2"] + list(extra)
    if trace:
        cmd += ["--gpio-trace", trace]
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=900)
    return p.returncode, p.stderr


def check_t0(munix):
    rc, log = run(os.path.join(munix, "build/t0/T0.IMG"), "0.7s")      # the report takes its time on the serial line
    vals = dict(re.findall(r"uart1> T0 (\w+)=(0x[0-9A-F]+)", log))
    want = {"MPU_DREGION": 0x00, "ICTR": 0x7, "NVIC_IPR_READBACK": 0xF8, "CPUID": 0x412FC230,
            "PMU_SYS_REG3": 0x18DF, "CORE_MHZ": 0x30}      # as reported by the device (MUNIX tests/results)
    bad = ["%s=%s (device %#x)" % (k, vals.get(k), v) for k, v in want.items()
           if k not in vals or int(vals[k], 16) != v]
    return not bad, "; ".join(bad) or "UART report matches the device's recorded values (%d lines)" % len(vals)


def check_t0_keys(munix):
    """T0 key actions through an input script: Function (left pill) -> bit-band test, Up -> SYSRESETREQ,
    and the next boot reports the action as surviving in PMU_SYS_REG0 (MUNIX docs/t0.md § Keys)."""
    with tempfile.TemporaryDirectory() as d:
        sc = os.path.join(d, "keys.txt")
        with open(sc, "w") as f:
            f.write("6s tap function 400ms\n9s tap up 400ms\n11s quit\n")
        rc, log = run(os.path.join(munix, "build/t0/T0.IMG"), "20s", extra=["--input", sc])
    want = ["T0 KEY=SELECT", "T0 KEY=UP", "T0 ACTION=SYSRESETREQ", "system reset (AIRCR.SYSRESETREQ)",
            "T0 PREV_LAST_ACTION=0x00000001", "T0 REG0_ACTION=0x00000001"]
    missing = [w for w in want if w not in log]
    return not missing and rc == 0, ("missing: " + "; ".join(missing)) if missing else \
        "Function and Up via script; SYSRESETREQ; the action survives in PMU_SYS_REG0"


def check_m2(munix):
    with tempfile.TemporaryDirectory() as d:
        tr = os.path.join(d, "m2.trace")
        rc, log = run(os.path.join(munix, "build/m2/M2.IMG"), "400s", tr)
        rounds = blinktrace.decode(blinktrace.pulses(tr, "2_4"))
    if len(rounds) < 3:
        return False, "only %d report rounds decoded" % len(rounds)
    problems, boots = [], []
    for r in rounds:
        if len(r) != 6:
            problems.append("round with %d values" % len(r))
            continue
        rec, boot, ipc_min, ipc_avg, notify, late = (int(x, 16) for x in r)
        boots.append((rec, boot))
        if rec >> 4 not in (0, 1):
            problems.append("boot record %02x" % rec)
        if not (ipc_min <= ipc_avg <= 2400):
            problems.append("IPC %d / %d ticks" % (ipc_min, ipc_avg))
        if not notify < ipc_min:
            problems.append("notify %d not below IPC %d" % (notify, ipc_min))
        if late > 2400:
            problems.append("timer lateness %d" % late)
    wd = [i for i, (rec, boot) in enumerate(boots) if rec == 0x13]
    if not wd or wd[0] == 0 or boots[wd[0]][1] != boots[wd[0] - 1][1] + 1:
        problems.append("watchdog test not seen (records %s)" % boots)
    return not problems, "; ".join(problems) or "rounds %s" % " | ".join(" ".join(r) for r in rounds[:3])


def read_png(path):
    """(w, h, rows of (r, g, b)) from an 8-bit RGB PNG (as ap30emu writes them)."""
    with open(path, "rb") as f:
        data = f.read()
    pos, idat = 8, b""
    w = h = 0
    while pos < len(data):
        n, typ = struct.unpack(">I4s", data[pos:pos + 8])
        body = data[pos + 8:pos + 8 + n]
        if typ == b"IHDR":
            w, h = struct.unpack(">II", body[:8])
        elif typ == b"IDAT":
            idat += body
        pos += 12 + n
    raw = zlib.decompress(idat)
    rows = []
    for y in range(h):
        line = raw[y * (1 + 3 * w) + 1:(y + 1) * (1 + 3 * w)]
        rows.append([tuple(line[3 * x:3 * x + 3]) for x in range(w)])
    return w, h, rows


def check_m3(munix):
    """M3 (core B): blink report checked against MUNIX docs/m3.md's pass criteria, and the 'answer' values
    against the device's recorded run (mailbox probe bits, HIGHRAM retention, exclusives)."""
    with tempfile.TemporaryDirectory() as d:
        tr = os.path.join(d, "m3.trace")
        rc, log = run(os.path.join(munix, "build/m3/M3.IMG"), "600s", tr)
        rounds = blinktrace.decode(blinktrace.pulses(tr, "2_4"))
    rounds = [r for r in rounds if len(r) == 22]
    if not rounds:
        return False, "no complete 22-value report round decoded"
    v = [int(x, 16) for x in rounds[0]]
    prev, fstat, hang, _, skipped = v[0], v[1], v[2], v[3], v[4]
    problems = []
    if prev != 0: problems.append("previous boot record %02x" % prev)
    if hang != 0 or skipped != 0: problems.append("hang point %02x / skipped %02x" % (hang, skipped))
    if fstat >> 4: problems.append("failed step %X" % (fstat >> 4))
    if fstat & 4: problems.append("core B locked up")
    if (v[12] & 0xFF0FFFF0) != 0x410FC230: problems.append("core B CPUID %08x" % v[12])
    if v[13] not in (0, 8): problems.append("MPU DREGION %d" % v[13])
    if v[14] >> 4 != 1: problems.append("core B GRF_CPU_ID %d" % (v[14] >> 4))
    if v[15] >= 0xFFFF or v[21] >= 0xFFFF: problems.append("start / restart not under 2.7 ms")
    if not 900 <= v[16] <= 1100: problems.append("heartbeat %d" % v[16])
    if not (v[17] <= v[18] <= 2400): problems.append("echo %d / %d ticks" % (v[17], v[18]))
    if not v[19] & 1: problems.append("exclusives control run failed")
    if v[20] != 6: problems.append("fault exception %d" % v[20])
    device = {1: 0x02, 7: 0x44, 10: 0xFFF, 11: 0x000, 19: 0x01}    # MUNIX tests/results/2026-11-25-m3-ap30.toml
    diffs = ["value %d = %X (device %X)" % (k + 1, v[k], dv) for k, dv in device.items() if v[k] != dv]
    if diffs: problems.append("differs from the device: " + ", ".join(diffs))
    same = device_ran(munix, "build/m3/M3.IMG", "74a3a66d9cc4bee4")
    note = "" if same else ", measured with image 74a3a66d: this build differs, times not comparable"
    times = "pass; READY %.1f us, echo %.1f / %.1f us, restart %.1f us (device 36.2 / 42.2 / 42.9 / 295.2%s)" % (
        v[15] / 24, v[17] / 24, v[18] / 24, v[21] / 24, note)
    return not problems, "; ".join(problems) or times


def device_ran(munix, image, sha):
    """whether this is the very image the device ran (its times say nothing exact about another build)"""
    with open(os.path.join(munix, image), "rb") as f:
        return hashlib.sha256(f.read()).hexdigest().startswith(sha)


def check_m4(munix):
    """M4 R11's result screen at 4 s: write-mode bands, half-word blocks, edge frame (MUNIX docs/m4.md)."""
    with tempfile.TemporaryDirectory() as d:
        png = os.path.join(d, "m4.png")
        rc, log = run(os.path.join(munix, "build/m4/M4.IMG"), "4.1s", extra=["--strict", "--dump-frame", "4s:" + png])
        if rc not in (0,):
            return False, "exit %d (hardware warning or fault):\n%s" % (rc, log[-600:])
        w, h, px = read_png(png)
    red, green, blue, white = (255, 0, 0), (0, 255, 0), (0, 0, 255), (255, 255, 255)
    want = []
    for band_y in (20, 54, 88, 122):                       # bands A, B, C and the byte reference R
        for x, c in ((80, red), (140, green), (200, blue), (260, white)):
            want.append((x, band_y, c))
    want += [(242, 191, blue), (274, 191, red)]            # half-word blocks: B blue, C red (as on the device)
    want += [(150, 0, white), (150, 239, white), (0, 120, white), (295, 120, white)]   # edge frame
    bad = ["(%d,%d) %s want %s" % (x, y, px[y][x], c) for x, y, c in want if px[y][x] != c]
    return not bad, "; ".join(bad) or "bands A/B/C/R, half-word blocks B blue / C red, edge frame: as on the device"


def check_m4d(munix):
    """M4D's result screen (MUNIX docs/m4d.md): write-mode bands flushed by DMA in three modes, the five
    200 MHz patch rows; no hardware warning (strict); the nine full-frame times against the device's (MUNIX
    tests/results/2026-11-25-m4d-ap30.toml), within 0.1 %."""
    device = {"1/1/1": 19281, "1/2/1": 22245, "1/4/1": 28172, "1/8/1": 40028,      # 48 MHz
              "1/01/1": 4650, "1/02/1": 5366, "1/04/1": 6796, "2/08/2": 11089, "4/16/4": 19675}      # 200 MHz
    with tempfile.TemporaryDirectory() as d:
        png = os.path.join(d, "m4d.png")
        rc, log = run(os.path.join(munix, "build/m4d/M4D.IMG"), "30s", extra=["--strict", "--dump-frame", "29s:" + png])
        if rc != 0:
            return False, "exit %d:\n%s" % (rc, log[-600:])
        w, h, px = read_png(png)
        text = screentext.screen_text(png, munix)
    red, green, blue, white = (255, 0, 0), (0, 255, 0), (0, 0, 255), (255, 255, 255)
    want = []
    for band_y in (20, 38, 56):                            # bands A HWS, B STK, C W16
        for x, c in ((90, red), (140, green), (190, blue), (240, white)):
            want.append((x, band_y, c))
    for k in range(5):                                     # patch rows at the 200 MHz timings
        y = 156 + 10 * k + 4
        for x, c in ((145, red), (175, green), (205, blue), (235, white)):
            want.append((x, y, c))
    bad = ["(%d,%d) %s want %s" % (x, y, px[y][x], c) for x, y, c in want if px[y][x] != c]
    got = {k: int(v) for k, v in re.findall(r"^(\d/\d+/\d) +(\d{6})\b", text, re.M)}
    bad += ["frame at %s: %s us (device %d)" % (k, got.get(k, "?"), v) for k, v in device.items()
            if abs(got.get(k, 0) - v) > v * 0.001]
    return not bad, "; ".join(bad) or ("DMA bands A/B/C and the five 200 MHz patches drawn, no hardware warning; nine frame "
                                       "times within %d us of the device's" % max(abs(got[k] - v) for k, v in device.items()))


def bar_split(w, h, px):
    """M4N slow-beat frame: None if no 24-px bar in every column (label screen, bar at the edge), else the split
    position as a fraction of the width from the right edge (scan order), or -1 for a whole bar"""
    starts = []
    for x in range(2, w - 2, 4):
        col = [sum(px[y][x]) for y in range(h)]
        med = sorted(col)[h // 2]
        bright = [y for y in range(h) if col[y] > med + 150]
        if len(bright) < 16 or bright[-1] - bright[0] > 30:
            return None
        starts.append((x, bright[0]))
    split = -1
    for (x, a), (_, b) in zip(starts, starts[1:]):
        if a != b:
            split = (w - 1 - x) / w
    return split


def check_m4n(munix):
    """M4N R2 slow beat (MUNIX docs/m4n.md): with frames taken at the end of each panel scan pass, the bar written
    with the scan every 16.66 ms must split and the split must drift at the device's rate (0.19 screen widths/s
    in R2; the model gives about 0.17). The sign is not compared (the device record has no convention)."""
    with tempfile.TemporaryDirectory() as d:
        rc, log = run(os.path.join(munix, "build/m4n/M4N.IMG"), "32.5s",
                      extra=["--strict", "--dump-every", "scan:" + os.path.join(d, "f")])
        if rc != 0:
            return False, "exit %d:\n%s" % (rc, log[-600:])
        frames = []
        for f in sorted(os.listdir(d)):
            w, h, px = read_png(os.path.join(d, f))
            frames.append(bar_split(w, h, px))
    # segments are separated by 1 s label screens: runs of >= 30 frames without a bar
    segs, cur, gap = [], [], 0
    for k, sp in enumerate(frames):
        if sp is None:
            gap += 1
            if gap == 30 and cur:
                segs.append(cur)
                cur = []
            continue
        gap = 0
        cur.append((k, sp))
    if len(segs) < 2:
        return False, "found %d beat segments, want the 16.60 and 16.66 ms ones" % len(segs)
    seg = segs[1]                                          # 16.66 ms, with the scan
    period = 16.69e-3
    d = [(b[1] - a[1]) / ((b[0] - a[0]) * period) for a, b in zip(seg, seg[1:])
         if b[0] - a[0] == 1 and a[1] >= 0 and b[1] >= 0 and abs(b[1] - a[1]) < 0.2]
    if len(d) < 50:
        return False, "16.66 ms: only %d tracked split steps" % len(d)
    drift = abs(sum(d) / len(d))
    ok = 0.12 < drift < 0.26
    return ok, "16.66 ms beat: tear drifts %.2f screen widths/s (device 0.19), split in %d of %d passes" % (
        drift, sum(1 for _, sp in seg if sp >= 0), len(seg))


def check_m6b(munix):
    """M6b: partition map, both volumes, PIO vs DMA reads and a file CRC (MUNIX docs/m6b.md). With --strict any
    FIFO under/overrun or other hardware warning fails the run; the DMA reads must come from both host FIFOs
    through DMAC1's hardware handshake (16 x 256 sectors each at least, no PIO fallback)."""
    with tempfile.TemporaryDirectory() as d:
        sd = os.path.join(d, "sd")
        os.mkdir(sd)
        x, out = 1, bytearray()
        for _ in range(3000000 // 4):                      # deterministic 3 MB file, read through its cluster runs
            x = (x * 1103515245 + 12345) & 0xFFFFFFFF
            out += struct.pack("<I", x)
        with open(os.path.join(sd, "big.bin"), "wb") as f:
            f.write(out)
        with open(os.path.join(sd, "readme.txt"), "w") as f:
            f.write("m6b\n")
        rc, log = run(os.path.join(munix, "build/m6b/M6B.IMG"), "45s",
                      extra=["--strict", "--log-level", "3", "--sd-dir", sd])
    if rc != 0:
        return False, "exit %d (hardware warning or fault):\n%s" % (rc, log[-600:])
    sdmmc = len(re.findall(r"dmac1 ch\d: start 0x60020200 ", log))
    emmc = len(re.findall(r"dmac1 ch\d: start 0x60030200 ", log))
    ok = sdmmc >= 16 and emmc >= 16
    return ok, "DMA reads through DMAC1 requests 12 / 13: %d microSD, %d internal transfers, no hardware warning" % (
        sdmmc, emmc)


def check_m7a(munix):
    """M7a: silent CS43198 bring-up (MUNIX docs/m7a.md). The ID read before the audio lines NAKs (DAC unpowered), the
    driver resets the I2C block after it; the stock line order GPIO2_1, GPIO2_14, 2 ms, GPIO2_2, 1 ms, GPIO1_4
    powers the DAC; the line test's GPIO2_2 low NAKs once more; the run reaches the headphone-detect part (only after
    an ID and a marker read back). --strict: a transfer after a NAK without the block reset fails the run."""
    with tempfile.TemporaryDirectory() as d:
        tr = os.path.join(d, "m7a.trace")
        rc, log = run(os.path.join(munix, "build/m7a/M7A.IMG"), "3s", trace=tr,
                      extra=["--strict", "--log-level", "3"])
        with open(tr) as f:
            ev = [(float(t), pin, lv) for t, pin, lv in (l.split() for l in f)]
    if rc != 0:
        return False, "exit %d (hardware warning or fault):\n%s" % (rc, log[-600:])
    naks = len(re.findall(r"i2c1: NAK", log))
    resets = len(re.findall(r"i2c1: block reset", log))
    first = {}
    for t, pin, lv in ev:
        if lv == "1" and pin in ("2_1", "2_14", "2_2", "1_4") and pin not in first:
            first[pin] = t
    bad = []
    if naks != 2:
        bad.append("%d NAKs (want 2: before the lines, GPIO2_2 low)" % naks)
    if resets < naks:
        bad.append("%d block resets for %d NAKs" % (resets, naks))
    if "cs43198: headphone detect on" not in log:
        bad.append("headphone-detect part not reached")
    if len(first) != 4:
        bad.append("audio lines not all driven high: %s" % sorted(first))
    else:
        g = first["2_2"] - first["2_14"], first["1_4"] - first["2_2"]
        if not (first["2_1"] <= first["2_14"] and 0.0019 < g[0] < 0.003 and 0.0009 < g[1] < 0.002):
            bad.append("line order / gaps %s" % (first,))
    return not bad, "; ".join(bad) or ("DAC NAKs unpowered (%d NAKs, %d block resets), stock line order powers it, "
                                       "headphone-detect part reached, no hardware warning" % (naks, resets))


def wav_tone(path):
    """(header rate, frames, zero-crossing Hz and peak of the left channel over 0.5 s, 1 s after the sound starts)"""
    d = open(path, "rb").read()
    rate, n = struct.unpack("<I", d[24:28])[0], (len(d) - 44) // 8
    left = struct.unpack("<%df" % (2 * n), d[44:44 + 8 * n])[0::2]
    start = next((i for i in range(n) if abs(left[i]) > 1e-5), None)
    if start is None or start + rate * 3 // 2 > n:
        return rate, n, 0.0, 0.0
    seg = left[start + rate:start + rate + rate // 2]
    return rate, n, sum(1 for a, b in zip(seg, seg[1:]) if a < 0 <= b) / 0.5, max(map(abs, seg))


def check_m7b(munix):
    """M7b: first sound (MUNIX docs/m7b.md). Up steps 48 -> 88.2 -> 96 -> 176.4 -> 192 -> 44.1 kHz, 3 s each; per rate
    one WAV with the image's tone (1000 Hz in the 48 k family, 1102.5 Hz in the 44.1 k family) at -49.1 dBFS
    (-6 dBFS tone, -40 dB volume, 1.41 V gain). 176.4 kHz runs +0.68 % as on the device (M7b R1: 177606.1 Hz),
    so its tone is sharp by the same amount. No underrun; the only hardware warning is that PLL setting. From MUNIX
    8e4d7b4 on the PLL stays in its range: 176389 Hz, no warning. 8e4d7b4 itself sets CKR.MDIV to 0 there by mistake:
    twice the rate, which ap30emu reports as dac-wrong-rate."""
    with tempfile.TemporaryDirectory() as d:
        sc = os.path.join(d, "in.txt")
        with open(sc, "w") as f:
            f.write("6s tap up\n9s tap up\n12s tap up\n15s tap up\n18s tap up\n")
        rc, log = run(os.path.join(munix, "build/m7b/M7B.IMG"), "21.5s",
                      extra=["--log-level", "3", "--input", sc, "--wav", os.path.join(d, "o.wav")])
        names = ["o.wav"] + ["o-%d.wav" % k for k in range(2, 7)]
        got = [wav_tone(os.path.join(d, n)) if os.path.exists(os.path.join(d, n)) else None for n in names]
    warns = set(re.findall(r"^\[[^]]*\] warn    (\S+) +x\d+", log, re.M))
    high = (352778, 2204.9) if "dac-wrong-rate" in warns else (177606, 1102.5 * 1.006837) if warns else (176389, 1102.4)
    want = [(48000, 1000.0), (88200, 1102.5), (96000, 1000.0), high, (192000, 1000.0), (44100, 1102.5)]
    bad = []
    for (rate, hz), g in zip(want, got):
        if g is None:
            bad.append("no WAV for %d Hz" % rate)
            continue
        r, n, h, peak = g
        db = 20 * math.log10(peak) if peak > 0 else -999
        if abs(r - rate) > 2 or abs(h - hz) > 4 or abs(db + 49.1) > 0.5:
            bad.append("%d Hz: WAV %d Hz, tone %.1f Hz, %.1f dBFS" % (rate, r, h, db))
    if warns - {"acodec-pll-vco-range", "dac-wrong-rate"}:
        bad.append("hardware warnings %s (want at most acodec-pll-vco-range or dac-wrong-rate)" % sorted(warns))
    if "underrun" in log:
        bad.append("underrun")
    return not bad, "; ".join(bad) or ("six rates, tone and level as on the device, 176.4 kHz at %d Hz, no underrun" % got[3][0])


def wav_left(path):
    d = open(path, "rb").read()
    rate, n = struct.unpack("<I", d[24:28])[0], (len(d) - 44) // 8
    return rate, struct.unpack("<%df" % (2 * n), d[44:44 + 8 * n])[0::2]


def check_m7c(munix):
    """M7c: soak, power cycle, mic probe (MUNIX docs/m7c.md, emulator pre-check). The tone (1000 Hz, -49.1 dBFS at
    48 kHz) plays until B (PCM_MUTE_A / _B) silences it; A steps the probe through its six settings, reading I2S0 RX
    (the ADC stand-in); Play long powers the path down (DAC supply off, then a NAK) and up again (supply on, TX
    restarts, muted from its first frame: the image writes the mute before the output lines since 95c71233);
    Up / Down step to 88.2 kHz and back. No reset, no hardware warning, no underrun."""
    with tempfile.TemporaryDirectory() as d:
        sc = os.path.join(d, "in.txt")
        with open(sc, "w") as f:
            f.write("3s tap b\n4s tap a\n6s tap a\n8s tap a\n10s tap a\n12s tap a\n14s tap a\n"
                    "17s tap play 1200ms\n21s tap play 1200ms\n25s tap up\n28s tap down\n")
        rc, log = run(os.path.join(munix, "build/m7c/M7C.IMG"), "36s",
                      extra=["--log-level", "3", "--input", sc, "--wav", os.path.join(d, "o.wav")])
        wavs = {n: wav_left(os.path.join(d, n)) for n in ("o.wav", "o-2.wav", "o-3.wav")
                if os.path.exists(os.path.join(d, n))}
    bad = []
    if rc != 0:
        bad.append("exit %d" % rc)
    warns = set(re.findall(r"^\[[^]]*\] warn    (\S+) +x\d+", log, re.M))
    if warns:
        bad.append("hardware warnings %s" % sorted(warns))
    if "system reset" in log or "underrun" in log:
        bad.append("reset or underrun")
    ev = [(float(t), m) for t, m in re.findall(r"^\[ *([\d.]+)\] debug (cs43198: supply o\w+|i2c1: NAK|I2S1: TX start)",
                                               log, re.M)]
    off = next((t for t, m in ev if m == "cs43198: supply off"), None)
    nak = off is not None and any(m == "i2c1: NAK" and off < t < off + 0.1 for t, m in ev)
    on = off is not None and next((t for t, m in ev if m == "cs43198: supply on" and t > off), None)
    restart = on and any(m == "I2S1: TX start" and on < t < on + 0.5 for t, m in ev)
    if not (16 < (off or 0) < 19 and nak and restart):
        bad.append("power cycle: supply off %s, NAK after it %s, supply on %s, TX restart %s" % (off, nak, on, restart))
    if set(wavs) != {"o.wav", "o-2.wav", "o-3.wav"} or [wavs[n][0] for n in sorted(wavs)] != [88200, 48000, 48000]:
        bad.append("WAVs %s (want 48 kHz, 88.2 kHz, 48 kHz)" % {n: w[0] for n, w in wavs.items()})
    else:
        rate, left = wavs["o.wav"]
        tone = left[int(1.0 * rate):int(2.5 * rate)]
        hz = sum(1 for a, b in zip(tone, tone[1:]) if a < 0 <= b) / 1.5
        db = 20 * math.log10(max(map(abs, tone)) or 1e-12)
        if abs(hz - 1000) > 4 or abs(db + 49.1) > 0.5:
            bad.append("tone %.1f Hz %.1f dBFS (want 1000 Hz, -49.1)" % (hz, db))
        quiet = max(map(abs, left[int(3.0 * rate):]), default=1)     # after B, through the power cycle
        if quiet > 1e-6 or any(max(map(abs, w[1]), default=0) > 1e-6 for n, w in wavs.items() if n != "o.wav"):
            bad.append("not silent after B (or after the power-up / rate steps)")
    m = re.search(r"I2S0: (\d+) words read \((\d+) non-zero", log)
    if not m or int(m.group(1)) < 100000 or int(m.group(2)) < 0.95 * int(m.group(1)):
        bad.append("I2S0 receive: %s" % (m.group(0) if m else "no words read"))
    return not bad, "; ".join(bad) or ("tone until B, silent after; power cycle: supply off %.2f s, NAK, on, TX "
                                       "restart; 88.2 kHz and back; I2S0 %s words read; no warning, reset or underrun"
                                       % (off, m.group(1)))


def wav_runs(path, period, fade=0.15):
    """Runs of sound in a recorded WAV (left channel), split at silences longer than one tone period. Per run: start
    and length in s, zero-crossing Hz, peak dBFS, and the samples that differ from the one a period earlier (0 for an
    unbroken tone with a whole number of frames per period: any gap, repeat or glitch shows), counted between the
    first and the last `fade` seconds of the run: the DAC fades in after an unmute and out at a mute (soft ramp,
    about 1 dB/ms)."""
    d = open(path, "rb").read()
    rate = struct.unpack("<I", d[24:28])[0]
    a = array.array("f", d[44:44 + ((len(d) - 44) // 8) * 8])
    left = a[0::2]
    runs, i, n = [], 0, len(left)
    while i < n:
        while i < n and abs(left[i]) <= 1e-6:
            i += 1
        if i >= n:
            break
        s, quiet = i, 0
        while i < n and quiet <= period:
            quiet = quiet + 1 if abs(left[i]) <= 1e-6 else 0
            i += 1
        e = i - quiet
        seg = left[s:e]
        zc = sum(1 for x, y in zip(seg, seg[1:]) if x < 0 <= y)
        peak = max(abs(x) for x in seg[::3]) if seg else 0.0
        edge = max(period, int(fade * rate))
        brk = sum(1 for k in range(s + edge, e - edge) if abs(left[k] - left[k - period]) > 1e-6)
        runs.append(dict(start=s / rate, secs=(e - s) / rate, hz=zc * rate / max(1, e - s),
                         db=20 * math.log10(peak) if peak > 0 else -999.0, breaks=brk))
    return rate, runs


def check_m5(munix):
    """M5: live input and power monitor (MUNIX docs/m5.md, emulator pre-check), read off the screen's log. All eight
    keys named with their ladder codes; the wheel: 3 detents one way = 6 x4 counts with 3 edges per phase, B first,
    2 back = 4 counts, A first (2 counts per detent as measured); a Power tap; USB power on; hold B 3 s with USB in:
    power-off requested, still on 1 s later. A second run without USB: hold B powers the player off (POWERHOLD low).
    No ADC timeout, no invalid wheel sample, no hardware warning."""
    img = os.path.join(munix, "build/m5/M5.IMG")
    with tempfile.TemporaryDirectory() as d:
        sc, png0, png = (os.path.join(d, n) for n in ("in.txt", "s0.png", "s.png"))
        with open(sc, "w") as f:
            f.write("3s tap right\n3.5s tap up\n4s tap left\n4.5s tap down\n5s tap function\n5.5s tap play\n"
                    "6s tap b\n6.5s tap a\n7s wheel +3\n8s wheel -2\n9s tap power\n9.9s dump %s\n10s vbus on\n12s press b\n"
                    "15.5s release b\n16.9s dump %s\n" % (png0, png))
        rc, log = run(img, "17s", extra=["--input", sc])
        # the first key's line has left the screen by the end
        text = "\n".join(screentext.screen_text(p, munix) for p in (png0, png) if os.path.exists(p))
        with open(sc, "w") as f:
            f.write("3s press b\n6.5s release b\n")
        rc2, log2 = run(img, "10s", extra=["--input", sc])
    bad = []
    keys = [("RIGHT", 0, 0), ("UP", 120, 5), ("LEFT", 241, 8), ("DOWN", 365, 11), ("SELECT", 488, 13), ("START", 610, 13), ("B", 733, 6),
            ("A", 855, 0)]                       # and the ms until the key is known on the AP30 (M5, R2)
    for name, code, ms in keys:
        m = re.search(r"\d{4}\.\d %s T(\d+) B\d+ (\d+)-\d+ H" % name, text)
        if not m or not 0 <= int(m[2]) - code <= 1 or abs(int(m[1]) - ms) > 2:
            bad.append("%s (%d, known after %d ms): %s" % (name, code, ms, m[0] if m else "not seen"))
    for want in ("WHL -006 A003 B003 1ST B", "WHL +004 A002 B002 1ST A", "INVALID 0", "ADC TO 0 FLAG 0",
                 "PWR 0, HIGH FOR 100 MS", "USB 0>E", "CHG FULL 1>0", "POWER OFF, USB 1", "STILL ON 1S LATER, USB 1"):
        if want not in text:
            bad.append("screen lacks '%s'" % want)
    if "HARDWARE" in log or "HARDWARE" in log2:
        bad.append("hardware warning")
    if rc2 != 6 or "POWERHOLD driven low" not in log2:
        bad.append("without USB, hold B did not power off (exit %d)" % rc2)
    return not bad, "; ".join(bad) or ("8 keys at their ladder codes, known as fast as on the AP30, wheel 2 counts per detent both ways, Power, USB, "
                                       "power-off held by USB, powers off without it; no warning")


def check_m5b(munix):
    """M5b: input service, power-off and charge screen (MUNIX docs/m5b.md, emulator pre-check), read off the screen.
    Without USB: short presses, Up held into LONG and REPEATs, wheel +3 / -2 moving the volume, a Power tap, then
    Power held: POWERHOLD low. With USB from boot: the charge screen; a wheel tap opens the monitor, a 2.5 s hold
    returns to the charge screen, unplugging powers off about 2 s later. No dropped event, glitch or hardware warning."""
    img = os.path.join(munix, "build/m5b/M5B.IMG")
    with tempfile.TemporaryDirectory() as d:
        sc = os.path.join(d, "in.txt")
        p0, p1, c1, c2 = (os.path.join(d, n) for n in ("s0.png", "s1.png", "c1.png", "c2.png"))
        with open(sc, "w") as f:
            f.write("3s tap right\n3.5s tap a\n4s tap b\n4.4s dump %s\n4.5s press up\n6s release up\n7s wheel +3\n8s wheel -2\n"
                    "9s tap power\n11.9s dump %s\n12s press power\n15.5s release power\n" % (p0, p1))
        rc1, log1 = run(img, "17s", extra=["--input", sc])
        # the first keys' lines have left the screen by the end
        t1 = "\n".join(screentext.screen_text(p, munix) for p in (p0, p1) if os.path.exists(p))
        with open(sc, "w") as f:
            f.write("2.9s dump %s\n3s tap power\n4s dump %s\n5s press power\n7.5s release power\n9s vbus off\n"
                    % (c1, c2))
        rc2, log2 = run(img, "14s", extra=["--vbus", "--input", sc])
        tc1, tc2 = ("\n".join(t for _, _, _, t in screentext.read_text(p, munix, (1, 2, 3))) if os.path.exists(p)
                    else "" for p in (c1, c2))           # the charge screen's title is drawn large
    bad = []
    for want in ("RIGHT SHORT REL", "A SHORT REL", "B SHORT REL", "UP LONG", "UP LONG REL", "WHEEL +03 TOTAL +003 VOL 53",
                 "WHEEL -02 TOTAL +001 VOL 51", "POWER SHORT REL 100 MS", "INVALID 0", "DROP 0 GLITCH 0 ADC ERR 0"):
        if want not in t1:
            bad.append("monitor lacks '%s'" % want)
    m = re.search(r"UP PRESS (\d+)", t1)
    if not m or not 130 <= int(m[1]) <= 144:     # 136-138 on the AP30: the voltage is still falling
        bad.append("Up pressed at code %s" % (m[1] if m else "-"))
    if t1.count("UP REPEAT") < 5:
        bad.append("%d Up repeats" % t1.count("UP REPEAT"))
    if rc1 != 6 or "POWERHOLD driven low" not in log1:
        bad.append("Power hold did not power off (exit %d)" % rc1)
    if "CHARGING" not in tc1 or "M5B INPUT" not in tc2 or "USB E" not in tc2:
        bad.append("charge screen / monitor with USB not as expected")
    m = re.search(r"\[\s*([\d.]+)\] info  board: POWERHOLD driven low", log2)
    if rc2 != 6 or not m or not 10.5 <= float(m.group(1)) <= 12.5:
        bad.append("unplugging did not power off about 2 s later (exit %d, %s)" % (rc2, m.group(1) if m else "-"))
    if "HARDWARE" in log1 or "HARDWARE" in log2:
        bad.append("hardware warning")
    return not bad, "; ".join(bad) or ("short / long / repeat, wheel volume, Power tap; Power hold powers off; charge "
                                       "screen, monitor and back with USB, off %.1f s after unplugging; no warning" %
                                       (float(m.group(1)) - 9))


def check_m6a(munix):
    """M6a: storage, read-only (MUNIX docs/m6a.md, emulator pre-check), read off the screen: both cards identified, all
    steps done, nothing refused; the internal chip as measured on the device (SD 2.0 standard capacity, OCR 0x80FF8000,
    byte addressing); the CRC32s of FW1's first MiB and of FW2 equal the host's for the image (the whole read path
    bit-exact); nothing written, no hardware warning."""
    img = os.path.join(munix, "build/m6a/M6A.IMG")
    with tempfile.TemporaryDirectory() as d:
        sc = os.path.join(d, "in.txt")
        pages = {1: os.path.join(d, "p1.png"), 2: os.path.join(d, "p2.png"), 7: os.path.join(d, "p7.png")}
        with open(sc, "w") as f:
            f.write("39.8s dump %s\n40s tap right\n40.8s dump %s\n" % (pages[1], pages[2]))
            f.write("".join("%ds tap right\n" % t for t in (41, 42, 43, 44, 45)) + "45.8s dump %s\n" % pages[7])
        rc, log = run(img, "46s", extra=["--microsd", "--input", sc])
        text = {k: screentext.screen_text(v, munix) if os.path.exists(v) else "" for k, v in pages.items()}
    with open(img, "rb") as f:
        data = f.read()
    fw1 = "%08X" % zlib.crc32(data[:1 << 20])
    n = 0xE000 * 512
    fw2 = "%08X" % zlib.crc32(data[:n] + bytes(max(0, n - len(data))))
    bad = []
    for page, want in ((1, "DONE REFUSED 0"), (1, "INT IDENT OK SD 480 MIB"), (1, "SD IDENT OK"),
                       (1, "DONE: BOTH CARDS IDLE"), (2, "OCR 80FF8000"), (2, "BYTE ADDR"), (2, "SECTORS 983040"),
                       (7, "FW1 0x2000 +0x800:   " + fw1), (7, "FW2 0x11000 +0xE000: " + fw2)):
        if want not in text[page]:
            bad.append("page %d lacks '%s'" % (page, want))
    if "HARDWARE" in log or re.search(r"sectors read, [1-9]\d* written", log):
        bad.append("hardware warning or a write")
    return not bad, "; ".join(bad) or ("both cards identified, nothing refused; internal chip SDSC byte-addressed as "
                                       "on the device; FW1 %s and FW2 %s CRCs equal the host's; nothing written" %
                                       (fw1, fw2))


def check_m3b(munix):
    """M3b: DMA reach, core-B interrupt routing, PCM ring placement (MUNIX docs/m3b.md, emulator pre-check). The M7
    tone ring plays at 48 kHz from HIGHRAM1 (core B's memory load switched on mid-run, A), then PMU-SRAM and SYSRAM0
    (Right), then 88.2 kHz (Up): each placement's tone unbroken (1000 Hz = 48 frames, 1102.5 Hz = 80 frames per period),
    -49.1 dBFS; no hardware warning, no underrun (a reset would break the runs). Page 5: the time of each 4 KiB copy against
    the device's (R2: SYSRAM0 <-> PMU-SRAM 47-50 us with two AHB masters, 63-67 with one; within SYSRAM0 66-73, and
    more now and then, as its audio ran at 192 kHz)."""
    with tempfile.TemporaryDirectory() as d:
        sc = os.path.join(d, "in.txt")
        with open(sc, "w") as f:
            q = [os.path.join(d, "p%d.png" % k) for k in (2, 3, 4, 5)]
            f.write("5s tap a\n8s tap right\n11s tap right\n17s tap up\n20s tap function\n21s dump %s\n"
                    "21.5s tap function\n22.5s dump %s\n23s tap function\n24s dump %s\n"
                    "24.2s tap function\n25.2s dump %s\n" % tuple(q))
        rc, log = run(os.path.join(munix, "build/m3b/M3B.IMG"), "25.5s",
                      extra=["--input", sc, "--wav", os.path.join(d, "o.wav")])
        pages = [screentext.screen_text(p, munix) if os.path.exists(p) else "" for p in q]
        r48 = wav_runs(os.path.join(d, "o.wav"), 48) if os.path.exists(os.path.join(d, "o.wav")) else (0, [])
        r88 = wav_runs(os.path.join(d, "o-2.wav"), 80) if os.path.exists(os.path.join(d, "o-2.wav")) else (0, [])
    bad = []
    if r48[0] != 48000 or [round(r["secs"]) for r in r48[1]] != [7, 3, 6]:
        bad.append("48 kHz runs %s (want HIGHRAM1 ~7 s, PMU-SRAM 3 s, SYSRAM0 6 s)" %
                   [round(r["secs"], 2) for r in r48[1]])
    if r88[0] != 88200 or len(r88[1]) != 1 or r88[1][0]["secs"] < 5.5:
        bad.append("88.2 kHz runs %s" % [round(r["secs"], 2) for r in r88[1]])
    for name, r, hz in [("48 k", x, 1000.0) for x in r48[1]] + [("88.2 k", x, 1102.5) for x in r88[1]]:
        if r["breaks"] or abs(r["hz"] - hz) > 2 or abs(r["db"] + 49.1) > 0.5:
            bad.append("%s run at %.2f s: %.1f Hz, %.1f dBFS, %d breaks" % (name, r["start"], r["hz"], r["db"],
                                                                         r["breaks"]))
    if "HARDWARE" in log or "underrun" in log:
        bad.append("log: " + "; ".join(l for l in log.splitlines() if "HARDWARE" in l or "underrun" in l)[:200])
    # page 2: every DMA reach cell answered OK (as on the device)
    cells = re.findall(r"^(?:SYSRAM0|HIGHRAM0|HIGHRAM1|PMUSRAM) +((?:\S\S +){7}\S\S)$", pages[0], re.M)
    if len(cells) != 8 or any(set(c.split()) != {"OK"} for c in cells):
        bad.append("DMA reach: %d rows, %s" % (len(cells), [c for c in cells if set(c.split()) != {"OK"}]))
    # page 3: interrupt routing as the model wires it (TRM table 2-1 lines; core B's view)
    for want in ("NEW ON B: 6", "NEW ON B: 11", "NEW ON B: 12", "BASELINE     00180000"):
        if want not in pages[1]:
            bad.append("routing lacks '%s'" % want)
    if pages[1].count("NEW ON B: NONE") != 2:
        bad.append("routing: B->A channels should add nothing on core B")
    for want in ("CORE B READY", "DMA REACH DONE (IDLE + LOAD)", "IRQ ROUTING DONE", "DAC SETUP OK"):
        if want not in pages[2]:
            bad.append("log lacks '%s'" % want)
    # page 5: masters source / destination 11 12 21 22, to the region and from it, core B idle and loading its memory
    times = re.findall(r"^(SYSRAM0|PMUSRAM) +((?:\d+ +){7}\d+)$", pages[3], re.M)
    if len(times) != 4:
        bad.append("copy times: %d rows" % len(times))
    for name, row in times:
        for k, us in enumerate(int(x) for x in row.split()):
            lo, hi = (44, 52) if name == "PMUSRAM" and k % 4 in (1, 2) else (62, 74)
            if not lo <= us <= hi:
                bad.append("copy %s, masters %s: %d us (want %d-%d)" % (name, ("11", "12", "21", "22")[k % 4], us, lo, hi))
    # core B's code is in HIGHRAM0: its load loop holds copies there up (R2: 66-82 us more, as medians of the row 75)
    rows = [[int(x) for x in r.split()] for r in re.findall(r"^HIGHRAM0 +((?:\d+ +){7}\d+)$", pages[3], re.M)]
    more = sorted(b - a for a, b in zip(*rows)) if len(rows) == 2 else []
    if len(more) != 8 or not 60 <= (more[3] + more[4]) / 2 <= 90:
        bad.append("copies with HIGHRAM0 under core B's load: %s us more (want about 75)" % more)
    return not bad, "; ".join(bad) or ("tone unbroken from HIGHRAM1 (with core B's load), PMU-SRAM and SYSRAM0, 48 and "
                                       "88.2 kHz; DMA reach all OK, routing lines 6 / 11 / 12 on core B; copy times "
                                       "as on the device; no warning or underrun")


def check_m7d(munix):
    """M7d: microphone probe (MUNIX docs/m7d.md, emulator pre-check), read off the screen. Page 1 after B: the tone
    plays muted with no underrun or DAC error; page 4 after A through all six input settings: LICFG4 found at its
    reset value 0x33 (mic amps and input muxes off, as measured on the device), each setting measured, no overrun,
    the ADC at about 48 kHz. No hardware warning. (The ADC data is the emulator's stand-in, not a microphone.)"""
    img = os.path.join(munix, "build/m7d/M7D.IMG")
    with tempfile.TemporaryDirectory() as d:
        sc, p1, p4 = os.path.join(d, "in.txt"), os.path.join(d, "p1.png"), os.path.join(d, "p4.png")
        with open(sc, "w") as f:
            f.write("3s tap b\n3.9s dump %s\n4s tap right\n4.5s tap right\n5s tap right\n" % p1)
            f.write("".join("%ds tap a\n" % t for t in (6, 8, 10, 12, 14, 16)) + "19.9s dump %s\n" % p4)
        rc, log = run(img, "20s", extra=["--input", sc])
        t1, t4 = (screentext.screen_text(p, munix) if os.path.exists(p) else "" for p in (p1, p4))
    bad = []
    for want in ("UNDERRUNS 0 RING STOPS 0", "DAC ASP ERR BITS 00", "MUTED"):
        if want not in t1:
            bad.append("page 1 lacks '%s'" % want)
    for want in ("L4 WAS 33", "OVR 0", "1 MIC DIF +20", "2 MIC DIF +30", "3 MIC SE +20", "4 MIC SE +20 3V3",
                 "5 LINE 1", "6 LINE 2"):
        if want not in t4:
            bad.append("page 4 lacks '%s'" % want)
    m = re.search(r"ADC RATE \(ROUGH\) (\d+)", t4)
    if not m or abs(int(m.group(1)) - 48000) > 100:
        bad.append("ADC rate %s" % (m.group(1) if m else "missing"))
    if "HARDWARE" in log:
        bad.append("hardware warning")
    return not bad, "; ".join(bad) or ("muted tone, no underrun; LICFG4 0x33 at reset as on the device, six settings "
                                       "probed, no overrun, ADC %s Hz; no warning" % m.group(1))


def m8_check(munix, name):
    """M8a / M8b: WAV playback from the microSD (MUNIX docs/m8a.md, m8b.md, emulator pre-check), the mkwav.py test set.
    One pass through the folder: the 441 Hz tone 60 s unbroken across files 01-03 (gapless, 100 frames per period),
    04-07 10 s each at 48 / 88.2 / 96 / 192 kHz and their pitch, 09-11 refused (no output), 08 (44.1 k mono) joining
    01 again with no gap; no hardware warning, no underrun."""
    folder = name.upper()
    with tempfile.TemporaryDirectory() as d:
        card = os.path.join(d, "card")
        subprocess.run([sys.executable, "-I", os.path.join(munix, "tests/images/m8a/mkwav.py"), card, folder],
                       capture_output=True, check=True, timeout=300)
        # each page taken at three moments: a dump can catch the page half redrawn; the fullest reading counts
        q = {(k, j): os.path.join(d, "q%d_%d.png" % (k, j)) for k in (1, 2, 3) for j in range(3)}
        sc = os.path.join(d, "in.txt")
        with open(sc, "w") as f:
            f.write("".join("%.2fs dump %s\n" % (117.6 + 0.4 * j, q[1, j]) for j in range(3)) + "118.8s tap function\n")
            f.write("".join("%.2fs dump %s\n" % (118.9 + 0.15 * j, q[2, j]) for j in range(3)) + "119.3s tap function\n")
            f.write("".join("%.2fs dump %s\n" % (119.4 + 0.2 * j, q[3, j]) for j in range(3)))
        rc, log = run(os.path.join(munix, "build/%s/%s.IMG" % (name, folder)), "120s",
                      extra=["--sd-dir", card, "--wav", os.path.join(d, "o.wav"), "--input", sc])
        pages = []
        for k in (1, 2, 3):
            reads = [screentext.screen_text(q[k, j], munix) for j in range(3) if os.path.exists(q[k, j])]
            # the fullest reading, the latest of equally full ones (a full log page scrolls without growing); lines
            # without a letter or digit don't count: a dump taken mid-redraw reads leftover pixels as junk lines
            text_lines = lambda t: sum(1 for l in t.splitlines() if re.search(r"[A-Z0-9]", l))  # noqa: E731
            pages.append(max(enumerate(reads), key=lambda jt: (text_lines(jt[1]), jt[0]))[1] if reads else "")
        files = ["o.wav"] + ["o-%d.wav" % k for k in range(2, 7)]
        got = []
        for f, per in zip(files, (100, 48, 100, 96, 192, 100)):
            p = os.path.join(d, f)
            got.append(wav_runs(p, per) if os.path.exists(p) else (0, []))
    want = [(44100, 441.0, 60.0), (48000, 1000.0, 10.0), (88200, 882.0, 10.0), (96000, 1000.0, 10.0),
            (192000, 1000.0, 10.0), (44100, 441.0, None)]
    bad = []
    for (rate, hz, secs), (r, runs) in zip(want, got):
        if r != rate or len(runs) != 1:
            bad.append("%d Hz: WAV %d Hz with %d runs" % (rate, r, len(runs)))
            continue
        x = runs[0]
        if abs(x["hz"] - hz) > 1 or (secs and abs(x["secs"] - secs) > 0.15) or (not secs and x["secs"] < 15) or \
                (rate == 44100 and x["breaks"]):
            bad.append("%d Hz: %.3f s of %.1f Hz, %d breaks" % (rate, x["secs"], x["hz"], x["breaks"]))
    if "HARDWARE" in log or "underrun" in log:
        bad.append("log: " + "; ".join(l for l in log.splitlines() if "HARDWARE" in l or "underrun" in l)[:200])
    # the screen: counters (page 1), the folder with each file's format or the reason it was refused (page 3)
    if not re.search(r"UNDERRUNS (A )?0\+0( B 0)? STOPS 0 GAPS 0", pages[0]) or not re.search(r"\bERR 0\b", pages[0]) \
            or "RECLOCKS 5" not in pages[0] or not re.search(r"ASP (ERR BITS )?00", pages[0]):
        bad.append("page 1 counters: %s" % " | ".join(l for l in pages[0].splitlines()
                                                         if re.search("UNDERRUN|ERR|RECLOCK|ASP", l)))
    reasons = {"m8a": ("FLOAT: NOT YET", "NOT RIFF WAVE", "RATE"),
               "m8b": ("FORMAT NOT SUPPORTED", "FORMAT NOT SUPPORTED", "RATE")}[name]
    rows = [("01_GAPLESS_A.WAV", "441/16"), ("02_GAPLESS_B.WAV", "441/16"), ("03_GAPLESS_C.WAV", "441/16"),
            ("04_48K24_EXT.WAV", "480/24"), ("05_88K32.WAV", "882/32"), ("06_96K24.WAV", "960/24"),
            ("07_192K24.WAV", "1920/24"), ("08_44K16_MONO.WAV", "441/16 M"), ("09_FLOAT.WAV", reasons[0]),
            ("10_BROKEN.WAV", reasons[1]), ("11_22K.WAV", reasons[2])]
    for fname, what in rows:
        # M8b since MUNIX 23d4dd9 (256 tracks a folder) keeps the format of the track being played only
        if not re.search(r"%s +%s$" % (re.escape(fname), re.escape(what)), pages[2], re.M) and not (
                name == "m8b" and what not in reasons and re.search(r"^\d\d %s$" % re.escape(fname), pages[2], re.M)):
            bad.append("page 3: %s not shown as '%s'" % (fname, what))
    if name == "m8a":
        for f2 in ("02_GAPLESS_B", "03_GAPLESS_C", "01_GAPLESS_A"):
            if "NEXT %s.WAV NO GAP" % f2 not in pages[1]:
                bad.append("log lacks 'NEXT %s.WAV NO GAP'" % f2)
    return not bad, "; ".join(bad) or ("60 s tone unbroken across 01-03, 48 / 88.2 / 96 / 192 kHz 10 s each at pitch, "
                                       "08 -> 01 gapless; screen: the files, the 3 refusals with their reasons, "
                                       "counters clean; no warning or underrun")


def check_m12b(munix):
    """M12b: the settings store in the last MiB of part 1 (MUNIX docs/m12b.md, pass criteria), across emulated power
    cuts (--power-cut, bytes of write data from the run start; every commit is 2 sectors = 1024 bytes): one inside
    the first boot commit's record (+10: the store must open fresh and see the torn slot), one inside a loop commit's
    record (+16: open OK, the torn slot seen, THEME and COUNTER kept), one at a commit boundary (+0: open OK, nothing
    torn). Every boot: never IO ERROR / READ-ONLY, BOOTS counting, COUNTER never going back, BELOW / ABOVE SAME; then
    the guard probe refused with the sector the same; every write inside the area, no hardware warning.
    Then 100 timed commits with --internal-write-busy set to the times of the device's flash (measured on 2026-12-27:
    fastest 1.13-1.14 ms, longest 94.6-95.3 ms, average 5.3 ms over 100 commits, 6.2-6.5 ms over 200-1370)."""
    img = os.path.join(munix, "build/m12b/M12B.IMG")
    a = 10                                       # inside the first boot commit
    b = a + 1024 + 1024 + 300 * 1024 + 16        # boot commit, the theme commit (A), 300 loop commits, +16
    c = b + 1024 + 300 * 1024                    # boot commit, 300 loop commits, at the boundary
    with tempfile.TemporaryDirectory() as d:
        sc, wl = os.path.join(d, "in.txt"), os.path.join(d, "wl.txt")
        with open(sc, "w") as f:
            f.write("2s tap a\n3s tap up\n9s tap up\n16s tap b\n17s tap left\n18s dump %s\n" % os.path.join(d, "end.png"))
        rc, log = run(img, "18.5s", extra=["--input", sc, "--write-log", wl, "--dump-every", "0.5s:" + os.path.join(d, "f"),
                                           ] + [v for x in (a, b, c) for v in ("--power-cut", "internal:%db" % x)])
        cuts = [float(t) for t in re.findall(r"\[\s*([\d.]+)\] info  power cut \(", log)]
        frames = sorted(n for n in os.listdir(d) if re.match(r"f\d+\.png$", n))
        text = {n: screentext.screen_text(os.path.join(d, n), munix) for n in frames}
        end = screentext.screen_text(os.path.join(d, "end.png"), munix) if os.path.exists(os.path.join(d, "end.png")) else ""
        with open(wl) as f:
            runs = [l.split() for l in f if not l.startswith("#") and len(l.split()) == 4]
        with open(sc, "w") as f:
            f.write("2s tap down\n6s dump %s\n" % os.path.join(d, "busy.png"))
        rc2, log2 = run(img, "6.1s", extra=["--input", sc, "--internal-write-busy", "755:94600:18"])
        busy = screentext.screen_text(os.path.join(d, "busy.png"), munix) if os.path.exists(os.path.join(d, "busy.png")) else ""
    after = lambda t: text.get("f%06d.png" % (int(t / 0.5) + 4), "")    # noqa: E731  (~2 s after the reboot)
    before = lambda t: text.get("f%06d.png" % (int(t / 0.5) - 1), "")   # noqa: E731
    bad = []
    if len(cuts) != 3:
        bad.append("%d of 3 power cuts happened" % len(cuts))
    else:
        want = [("OPEN FRESH", "TORN/BAD SLOTS 1", "BOOTS 1"), ("OPEN OK", "TORN/BAD SLOTS 1", "BOOTS 2"),
                ("OPEN OK", "TORN/BAD SLOTS 0", "BOOTS 3")]
        for i, (t, w) in enumerate(zip(cuts, want)):
            for s in w:
                if s not in after(t):
                    bad.append("after cut %d lacks '%s'" % (i + 1, s))
        theme = re.search(r"THEME (\w+)", before(cuts[1]))
        if not theme or "THEME " + theme.group(1) not in after(cuts[1]):
            bad.append("THEME not kept across cut 2")
    counters = [int(m.group(1)) for n in frames for m in [re.search(r"COUNTER (\d+)", text[n])] if m]
    if any(y < x for x, y in zip(counters, counters[1:])):
        bad.append("COUNTER went back")
    if any("IO ERROR" in s or "READ-ONLY" in s or "CHANGED" in s for s in text.values()):
        bad.append("IO ERROR / READ-ONLY / CHANGED on screen")
    for s in ("GUARD (B) REFUSED, SECTOR SAME", "BELOW", "ABOVE"):
        if s not in end:
            bad.append("the end screen lacks '%s'" % s)
    outside = [r for r in runs if r[1] != "internal" or not (0x83800 <= int(r[2], 16) and int(r[2], 16) + int(r[3]) <= 0x83840)]
    if outside or "HARDWARE" in log:
        bad.append("%d writes outside 0x83800-0x8383F%s" % (len(outside), ", hardware warning" if "HARDWARE" in log else ""))
    m = re.search(r"COMMIT US MIN (\d+) AVG (\d+) MAX (\d+) N 100", busy)
    us = tuple(int(x) for x in m.groups()) if m else (0, 0, 0)
    if not (1100 <= us[0] <= 1170 and 5000 <= us[1] <= 6500 and 94300 <= us[2] <= 95600) or "HARDWARE" in log2:
        bad.append("with the device's write times: commits of %d / %d / %d us (min / average / max)" % us)
    return not bad, "; ".join(bad) or ("3 power cuts (in the boot commit, inside a record, at a boundary): fresh then OK "
                                       "opens, torn slots seen, BOOTS 1-3, THEME and COUNTER kept; guard refused; "
                                       "%d write commands, all inside the area; with the device's write times "
                                       "commits of %d / %d / %d us" % ((len(runs),) + us))


def check_t10(munix):
    """T10's cost table (cycles per operation at 48 / 200 MHz) against the device's three runs: MUNIX
    tests/results/2026-12-21-t10-ap30.toml and 2026-12-22-t10-ap30.toml, and R3 of 2026-12-26 (J, page 6). Rows still off have
    a wider margin."""
    device = {
        "A": (4.12, 15.51), "B1": (1.24, 2.26), "B2": (1.11, 1.25), "B3": (1.87, 3.48), "C1": (25.99, 28.98),
        "C2": (21.00, 25.98), "D": (29.99, 36.98), "E1": (1.99, 3.99), "E2": (1.99, 4.25), "E3": (1.99, 4.01),
        "E4": (2.87, 5.98), "F1": (8.37, 12.50), "F2": (7.76, 11.75), "F3": (9.37, 14.49), "F4": (8.75, 13.76),
        "G0": (1.25, 1.25), "G1": (9.41, 7.26), "G2": (8.65, 5.76), "G3": (12.41, 12.12), "G4": (8.70, 7.63),
        "H1": (1.00, 1.99), "H2": (2.99, 3.98), "H3": (2.99, 3.02), "H4": (3.25, 4.22), "H5": (1.00, 1.99),
        "H5I": (2.99, 3.98), "H5M": (1.00, 2.01), "H6": (1.00, 2.00), "H6R": (1.00, 1.98), "H6C": (3.00, 3.13),
        "H7": (2.25, 2.75), "H8": (3.62, 15.50), "H9": (19.99, 20.99), "H10": (5.87, 6.86),
        "J1": (1.24, 2.26), "J2": (1.12, 1.26), "J3": (1.87, 3.50), "J4": (1.87, 3.52), "J5": (2.25, 2.75),
        "J6": (4.12, 5.90), "J7": (1.24, 2.26), "J8": (1.12, 1.26), "J9": (1.25, 2.26), "J10": (1.12, 1.26),
        "J11": (2.99, 3.97),
    }
    margin = {"A": .06, "B3": .08, "C1": .05, "C2": .23, "D": .17, "F1": .07, "F2": .05, "F3": .06, "F4": .05,
              "G1": .03, "G2": .07, "G3": .19, "G4": .21, "H6C": .05, "H7": .12, "J3": .08, "J4": .08, "J5": .12, "J6": .04}
    with tempfile.TemporaryDirectory() as d:
        sc, p1, p5, p6 = (os.path.join(d, n) for n in ("t10.txt", "1.png", "5.png", "6.png"))
        with open(sc, "w") as f:
            f.write("15.8s dump %s\n16s tap function\n16.4s tap function\n16.8s tap function\n17.4s tap function\n"
                    "17.8s dump %s\n18s tap function\n18.8s dump %s\n19s quit\n" % (p1, p5, p6))
        rc, log = run(os.path.join(munix, "build/t10/T10.IMG"), "60s", extra=["--input", sc])
        if not all(os.path.exists(p) for p in (p1, p5, p6)):
            return False, "no result pages (exit %d)" % rc
        text = "\n".join(screentext.screen_text(p, munix) for p in (p1, p5, p6))
    got = {m[1]: (float(m[2]), float(m[3]))
           for m in re.finditer(r"^([A-J]\d*[A-Z]?) .*?(\d+\.\d+) +(\d+\.\d+)$", text, re.M)}
    bad = ["%s %s" % (k, "%.2f / %.2f (device %.2f / %.2f)" % (got[k] + v) if k in got else "missing")
           for k, v in device.items()
           if k not in got or any(abs(g - w) > max(0.07, w * margin.get(k, 0)) for g, w in zip(got[k], v))]
    return not bad, "; ".join(bad) or "%d rows; %d of them within 0.07 cycles of the device" % (
        len(device), sum(all(abs(g - w) <= 0.07 for g, w in zip(got[k], v)) for k, v in device.items()))


def check_t11(munix):
    """T11: read rates of both storage devices by command size (KiB/s) against the device's run (MUNIX
    tests/results/2026-12-21-t11-ap30.toml). The last row, spinning, is the plain transfer time: 1 %. In
    the others the task sleeps while a transfer runs. The device's driver did so in steps of 200 us, so its small reads
    landed on whole steps: at most 12 % slower. Later drivers wake with the transfer's end and are quicker, but never
    quicker than spinning. On the device each of its microSD commands took about 0.6 ms more than T22 and T38 measured since, on the
    same card (not explained: another place on it, or how the test ran), so it runs with the card's times as T11 gave them."""
    device = {"INTERNAL": (8000, 16000, 18287, 19350, 19696), "MICROSD": (4007, 11173, 17262, 19722, 19940)}
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, "p.png")
        rc, log = run(os.path.join(munix, "build/t11/T11.IMG"), "56s", extra=["--microsd", "--dump-frame", "55s:" + p, "--set", "storage.microsd.read_hs=650us",
                                                                          "--set", "storage.microsd.read_region=0", "--set", "storage.microsd.read_wake=0", "--set", "storage.microsd.read_again=0"])
        text = screentext.screen_text(p, munix) if os.path.exists(p) else ""
    bad = [] if "TUNING  DONE" in text else ["not done"]
    for name, want in device.items():
        part = text[text.find(name):] if name in text else ""
        rows = [int(m) for m in re.findall(r"^\d+ SECT.* (\d+)$", part, re.M)[:5]]
        if len(rows) != 5 or abs(rows[4] - want[4]) > want[4] * 0.01 or \
                any(not w * 0.88 <= g <= rows[4] * 1.01 for g, w in zip(rows[:4], want)):
            bad.append("%s %s (device %s)" % (name, rows, list(want)))
        else:
            device[name] = rows
    if "HARDWARE" in log:
        bad.append("hardware warning")
    return not bad, "; ".join(bad) or "8 / 32 / 128 / 256 sectors, 256 spinning: internal %s, microSD %s KiB/s" % tuple(
        " / ".join(map(str, device[k])) for k in ("INTERNAL", "MICROSD"))


def check_t12(munix):
    """T12: wake-ups at rest in both input modes as on the device (2002 / 202 task switches, 10000 / 0 wheel samples
    per second, 100 slow ticks), and a turn of 12 detents each way counted in LOW-WAKE without one lost. From MUNIX
    0347766 on the input task sleeps through each ADC conversion, two switches more for each: 1000 / 100 of the key
    ladder and 20 of the battery a second make 4042 / 442."""
    with tempfile.TemporaryDirectory() as d:
        sc, p = os.path.join(d, "in.txt"), [os.path.join(d, "%d.png" % i) for i in range(4)]
        with open(sc, "w") as f:
            f.write("5s dump %s\n5.2s tap a\n9s dump %s\n9.2s wheel +12\n11.5s dump %s\n12s wheel -12\n14.5s dump %s\n" % tuple(p))
        rc, log = run(os.path.join(munix, "build/t12/T12.IMG"), "15s", extra=["--input", sc])
        text = [screentext.screen_text(x, munix) if os.path.exists(x) else "" for x in p]
    bad, new = [], "TASK SWITCHES/S 4042" in text[0]
    for i, want in enumerate((("MODE FIXED", "TASK SWITCHES/S %d" % (4042 if new else 2002), "WHEEL SAMPLES/S 10000", "EDGE IRQS/S     0"),
                              ("MODE LOW-WAKE", "TASK SWITCHES/S %d" % (442 if new else 202), "WHEEL SAMPLES/S 0", "SLOW TICKS/S    100"),
                              ("WHEEL DETENTS 12  INVALID 0",), ("WHEEL DETENTS 0  INVALID 0",))):
        bad += ["page %d lacks '%s'" % (i + 1, w) for w in want if w not in text[i]]
    switches = "4042 / 442 task switches (the ADC reads sleep; no device run yet)" if new else \
        "2002 / 202 task switches as on the device,"
    return not bad, "; ".join(bad) or ("at rest %s and 10000 / 0 wheel samples per second; 12 detents each way, none lost" %
                                       switches)


def check_t13(munix):
    """T13: the display service (full frames by DMA from a frame buffer) and direct drawing, one frame per panel period
    each. The device (MUNIX tests/results/2026-12-21-t13-ap30.toml): 60 fps in both, no flush over 4867 us. Later versions
    of the display service are quicker, down to the time the panel's bus needs for a frame (76,800 pixels, 4.6 ms). FREE,
    the rounds of an idle-priority loop, depends on the version too: only the order of the two modes is checked."""
    with tempfile.TemporaryDirectory() as d:
        sc, p = os.path.join(d, "in.txt"), [os.path.join(d, n) for n in ("service.png", "direct.png")]
        with open(sc, "w") as f:
            f.write("7s dump %s\n8s tap a\n14s dump %s\n14.2s quit\n" % tuple(p))
        rc, log = run(os.path.join(munix, "build/t13/T13.IMG"), "15s", extra=["--input", sc])
        text = [screentext.screen_text(x, munix) if os.path.exists(x) else "" for x in p]
    bad, free = [], []
    for name, mode, t in zip(("service", "direct"), ("FRAME BUFFER + DMA", "DIRECT"), text):
        m = re.search(r"FPS (\d+) +FREE (\d+)K", t)
        rows = re.findall(r"^ROW (\d\d) VALUE (\d{8})$", t, re.M)
        free.append(int(m[2]) if m else 0)
        if mode not in t or not m or not 59 <= int(m[1]) <= 61:
            bad.append("%s: %s" % (name, m[0] if m else "no page"))
        if [int(r) for r, _ in rows] != list(range(12)) or len({int(b[1]) - int(a[1]) for a, b in zip(rows, rows[1:])}) != 1:
            bad.append("%s: the rows of numbers are wrong" % name)
    m = re.search(r"MAX (\d+) US", text[0])
    if not m or not 4600 <= int(m[1]) <= 4900:
        bad.append("longest flush %s us (device 4867)" % (m[1] if m else "?"))
    if not free[0] > free[1]:
        bad.append("the service leaves no more CPU than direct drawing (%d / %d)" % tuple(free))
    if "HARDWARE" in log:
        bad.append("hardware warning")
    return not bad, "; ".join(bad) or ("60 fps in both modes, longest flush %s us (device 4867), %d %% more CPU left by the "
                                       "service" % (m[1], round(100 * free[0] / free[1] - 100)))


def check_t16(munix):
    """T16: JPEG covers decoded from a card made by MUNIX's own mkcovers.py (needs Pillow). Sizes, scales and the two
    refusals as on the device, and the times against its run (MUNIX tests/results/2026-12-22-t16-ap30.toml): ordinary
    compiled code, which the emulator still runs 3-10 % too fast: 12 %. Another build may be faster (MUNIX speeds the
    decoder up), but not 12 % slower."""
    device = {1: ("150X150 /1 -> 150X150", 96), 2: ("500X500 /2 -> 176X176", 215), 3: ("1400X1400 /4 -> 176X176", 526),
              4: ("800X300 /4 -> 176X66", 154), 5: ("300X300 /1 -> 176X176", 123), 6: ("PROGRESSIVE: NOT YET", None),
              7: ("600X600 /2 -> 176X176", 287), 8: ("1000X1000 /4 -> 176X176", 321), 9: ("UNSUPPORTED", None)}
    with tempfile.TemporaryDirectory() as d:
        mk = subprocess.run([sys.executable, os.path.join(munix, "tests/images/t16/mkcovers.py"), d], capture_output=True,
                            text=True)
        if "PIL" in mk.stderr:
            return None, "not run: the test covers need Pillow"
        if mk.returncode:
            return False, "mkcovers.py failed: " + mk.stderr[-300:]
        png = {i: os.path.join(d, "%d.png" % i) for i in device}
        sc = os.path.join(d, "in.txt")
        with open(sc, "w") as f:
            for i in device:
                f.write("%gs dump %s\n%gs tap right\n" % (2 + 2.5 * i, png[i], 2.5 + 2.5 * i))
        rc, log = run(os.path.join(munix, "build/t16/T16.IMG"), "25s", extra=["--input", sc, "--sd-dir", d])
        text = {i: screentext.screen_text(p, munix) if os.path.exists(p) else "" for i, p in png.items()}
    bad, off, same = [], [], device_ran(munix, "build/t16/T16.IMG", "515204b28ee13d0d")
    for i, (want, ms) in device.items():
        m = re.search(r"OK (\d+) MS", text[i])
        if "%d/9" % i not in text[i] or want not in text[i] or bool(m) != bool(ms):
            bad.append("cover %d lacks '%s'" % (i, want))
        elif ms:
            off.append(100 * int(m[1]) / ms - 100)
            if off[-1] > 12 or same and off[-1] < -12:
                bad.append("cover %d: %s ms (device %d)" % (i, m[1], ms))
    if "HARDWARE" in log:
        bad.append("hardware warning")
    return not bad, "; ".join(bad) or ("seven covers decoded, two refused as on the device; times %+.0f to %+.0f %% of the "
                                       "device's%s" % (min(off), max(off), "" if same else ", measured with image 515204b2: this "
                                                      "build differs, times not comparable"))


def check_m13a(munix):
    """M13a: the player as a read-only USB disk at a PC. The controller's registers as the device showed them (MUNIX
    docs/m13a.md R1, tests/results/2026-12-22-m13a-ap30.toml), both disks found and read, a second enumeration after the
    cable was out; in images with the PULL row, a cable pull as on the device (R3: USB power reads 0 after 36.0 ms,
    no suspend, no session end). The rate is not compared: the device needs 3-4
    times as long per packet, for a reason not known."""
    with tempfile.TemporaryDirectory() as d:
        sc, p, q = (os.path.join(d, x) for x in ("in.txt", "p.png", "q.png"))
        with open(sc, "w") as f:
            f.write("3s vbus off\n4s vbus on\n6s dump %s\n6.1s tap down\n6.5s vbus off\n7.5s dump %s\n" % (p, q))
        rc, log = run(os.path.join(munix, "build/m13a/M13A.IMG"), "7.6s",
                      extra=["--usb", "pc", "--vbus", "--microsd", "--input", sc])
        text, pulled = (screentext.screen_text(x, munix) if os.path.exists(x) else "" for x in (p, q))
    bad = ["the page lacks '%s'" % w for w in (
        "CONFIGURED HIGH", "ENUMS 2", "STALLS 0 INFAIL 0", "READ ERR 0 WRITES REFUSED 0", "SNPSID 4F54291A RXF 00000093",
        "NPTXSTS 00020080", "NPTXF 00800093 TXF1-3 00100113", "HWCFG 00000040 0820CC42", "01340480 09E04061")
        if w not in text]
    bad += ["the PC saw '%s' %d times, not 2" % (w, log.count(w)) for w in (
        "device 1209:0001 at high speed", "LUN 0: 442368 blocks of 512 bytes", "LUN 0: blocks 0-127 (64 KiB) in one READ",
        "LUN 1: blocks 0-127 (64 KiB) in one READ", "mass storage probe done") if log.count(w) != 2]
    pull = re.search(r"PULL.*", pulled)
    m = re.search(r"SUSP - SESEND - VBUS (\d+) US", pull.group(0)) if pull else None
    if pull and not (m and 35000 <= int(m[1]) <= 38000):         # read once a millisecond
        bad.append("cable pull: '%s', not USB power gone after 36 ms and nothing else" % pull.group(0))
    if "HARDWARE" in log:
        bad.append("hardware warning")
    return not bad, "; ".join(bad) or ("the controller's registers as on the device; both disks read by the PC, again after "
                                       "the cable was out")


def check_m10a(munix):
    """M10a: unprivileged tasks, every mode in turn (MUNIX docs/m10a.md, pass criteria; the device: 13 of 13, no
    reset, lateness 45-55 us at rest and through the modes)."""
    with tempfile.TemporaryDirectory() as d:
        sc, p = os.path.join(d, "in.txt"), os.path.join(d, "p.png")
        with open(sc, "w") as f:
            f.write("2s tap play\n19s dump %s\n" % p)
        rc, log = run(os.path.join(munix, "build/m10a/M10A.IMG"), "20s", extra=["--input", sc])
        text = screentext.screen_text(p, munix) if os.path.exists(p) else ""
    late = re.search(r"LATE (\d+)", text)
    bad = ["the page lacks '%s'" % w for w in ("PREV 00", "BOOT 1") if w not in text]
    done = re.search(r"PASS (\d+) OF (\d+)", text)          # 13 modes at first, 19 from MUNIX 8e4d7b4 on
    if not done or done[1] != done[2] or int(done[2]) < 13:
        bad.append("the page says '%s'" % (done[0] if done else "no PASS"))
    if "system reset" in log:
        bad.append("the image reset itself")
    if not late or int(late.group(1)) > 1000:
        bad.append("heartbeat %s us late" % (late.group(1) if late else "?"))
    return not bad, "; ".join(bad) or "%s modes end as expected, no reset; heartbeat %s us late at worst" % (done[2], late.group(1))


def check_m10b(munix):
    """M10b: apps from the card (MUNIX docs/m10b.md): the list and its refusals, the first five crash tests with the
    causes the device showed, each at an instruction of that kind in the app's listing (it is placed at 0x03020080), and the load times (device, at 200 MHz with music: read 672-883 us,
    placed 3.8-4.0 ms. Most of the placing is clearing the app's memory: a loop in those images, whose
    speed depends on its alignment, 3.3-3.7 ms here; memset in MUNIX after 395c802, 1.8 ms here, not yet timed on a device)."""
    apps = os.path.join(munix, "build/m10b/apps")
    with tempfile.TemporaryDirectory() as d:
        card, sc = os.path.join(d, "card"), os.path.join(d, "in.txt")
        p1, p2 = os.path.join(d, "1.png"), os.path.join(d, "2.png")
        subprocess.run([sys.executable, "-I", os.path.join(munix, "tools/m10b_card.py"), card, "--apps", apps],
                       capture_output=True, check=True, timeout=60)
        with open(sc, "w") as f:
            f.write("3s tap a\n4s tap a\n5.5s dump %s\n" % p1)
            for k in range(1, 5):                # start the crash test again, pick test k
                f.write("%ds tap a\n" % (3 * k + 3))
                f.write("".join("%d.%ds tap down 40ms\n" % (3 * k + 3, 5 + j) for j in range(k)))
                f.write("%d.5s tap a\n" % (3 * k + 4))
            f.write("19s tap function\n20s dump %s\n" % p2)
        rc, log = run(os.path.join(munix, "build/m10b/M10B.IMG"), "21s", extra=["--sd-dir", card, "--input", sc])
        t1, t2 = (screentext.screen_text(p, munix) if os.path.exists(p) else "" for p in (p1, p2))
    bad = ["page 1 lacks '%s'" % w for w in ("PREV 00", "BOOT 1", "NOT AN APP", "WRONG ABI")
           if w not in t1]
    with open(os.path.join(apps, "crash.lst")) as f:
        code = {int(a, 16): op for a, op in re.findall(r"^\s*([0-9a-f]+):\t[0-9a-f ]+\t(\w+)", f.read(), re.M)}
    for page, cause, ops in ((t1, "PRECISERR", r"str"), (t2, "UNDEFINSTR", r"udf"), (t2, "DIVBYZERO", r"[us]div")):
        at = re.search(r"FAULT PC ([0-9A-F]{8}) %s" % cause, page)
        op = code.get(int(at.group(1), 16) - 0x03020080, "no instruction") if at else "no such fault"
        if not re.match(ops, op):
            bad.append("%s: %s at %s" % (cause, op, at.group(1) if at else "-"))
    bad += ["the log lacks '%s'" % w for w in ("FAULT PC 00000000 INVSTATE", "CRASH TEST: STACK", "RDERR 0") if w not in t2]
    loads = [(int(a), int(b)) for a, b in re.findall(r"READ (\d+) PLACE (\d+)", t1 + "\n" + t2)]
    if not loads or any(not 200 <= r <= 1100 or not (1600 <= q <= 2200 or 3000 <= q <= 4200) for r, q in loads):
        bad.append("load times %s" % loads)
    if "HARDWARE" in log or "system reset" in log:
        bad.append("hardware warning or a reset")
    return not bad, "; ".join(bad) or ("list and refusals; five crash tests end with the device's causes, at the right instructions; "
                                       "loads read in %d-%d us, placed in %.1f-%.1f ms" % (
                                           min(r for r, q in loads), max(r for r, q in loads),
                                           min(q for r, q in loads) / 1000, max(q for r, q in loads) / 1000))


class Keys:
    """builds an input script: taps one after the other, with a time to wait after each"""
    def __init__(self, t):
        self.t, self.lines = t, []

    def tap(self, key, wait=0.12):
        self.lines.append("%.2fs tap %s 40ms" % (self.t, key))
        self.t += wait

    def add(self, what, wait=0.0):
        self.lines.append("%.2fs %s" % (self.t, what))
        self.t += wait


def app_card(munix, name, d):
    """a card folder with an M11 image's apps and the M8 test tones"""
    card = os.path.join(d, "card")
    for cmd in (["tools/m10b_card.py", card, "--apps", os.path.join(munix, "build/%s/apps" % name)],
                ["tests/images/m8a/mkwav.py", card, "MUSIC"]):
        subprocess.run([sys.executable, "-I", os.path.join(munix, cmd[0])] + cmd[1:], capture_output=True, check=True, timeout=300)
    return card


def run_app_image(munix, name, keys, pages, d):
    """run an M11 image with the script; the screen text of each dumped page"""
    sc = os.path.join(d, "in.txt")
    with open(sc, "w") as f:
        f.write("\n".join(keys.lines) + "\n")
    rc, log = run(os.path.join(munix, "build/%s/%s.IMG" % (name, name.upper())), "%.2fs" % (keys.t + 0.1),
                  extra=["--sd-dir", app_card(munix, name, d), "--input", sc])
    return log, {k: screentext.screen_text(p, munix) if os.path.exists(p) else "" for k, p in pages.items()}


def check_m11a(munix):
    """M11a: an app that corrupts memory (MUNIX docs/m11a.md): the seven cases end as on the device: guard zones seen
    (0, 1), a reboot with the reason and the music back (2-4), the two the design doesn't see (5, 6)."""
    want = {0: ("CORRUPT TEST: GUARD",), 1: ("CORRUPT TEST: GUARD",), 5: ("EXIT 0",), 6: ("EXIT 0",),
            2: ("REBOOTED: MEMORY 030", "PREV 42", "BOOT 2", "PLAY 0"), 3: ("REBOOTED: TASK STRUCT 0300", "PREV 41", "BOOT 3", "PLAY 0"),
            4: ("REBOOTED: MEMORY 03004000 CHANGED", "PREV 42", "BOOT 4", "PLAY 0")}
    with tempfile.TemporaryDirectory() as d:
        k, pages = Keys(3.0), {n: os.path.join(d, "%d.png" % n) for n in want}
        for n in (0, 1, 5, 6, 2, 3, 4):
            k.tap("a", 1.0)
            for _ in range(n):
                k.tap("down")
            k.tap("a", 1.3 if n < 2 else 4.0)
            k.add("dump " + pages[n], 0.2)
        log, text = run_app_image(munix, "m11a", k, pages, d)
    bad = ["case %d lacks '%s'" % (n, w) for n, ws in want.items() for w in ws + ("UNDERRUNS 0+0 B 0 GAPS 0",) if w not in text[n]]
    if log.count("system reset") != 3 or "HARDWARE" in log:
        bad.append("%d resets (3 expected) or a hardware warning" % log.count("system reset"))
    return not bad, "; ".join(bad) or "seven cases end as on the device: guard, guard, three reboots with the music back, two unseen"


def check_m11b(munix):
    """M11b: WebAssembly apps (MUNIX docs/m11b.md): the ten test cases' exits, as on the device, the kill chord's time
    and the start of a VM app (device: read 10.4-12.3 ms, placed 1.1 ms)."""
    ends = ("EXIT 121", "EXIT 121", "EXIT 121", "EXIT 125", "EXIT 124", "EXIT 122", "EXIT 120", "EXIT 0", "KILLED", "EXIT 5")
    with tempfile.TemporaryDirectory() as d:
        k, pages = Keys(3.0), {n: os.path.join(d, "%d.png" % n) for n in range(10)}
        for _ in range(8):
            k.tap("down")
        for n in range(10):
            k.tap("a", 1.2)
            for _ in range(n):
                k.tap("down")
            k.tap("a", 1.5)
            if n == 7:
                k.tap("b", 1.0)
            if n == 8:
                k.add("press power", 0.05)
                k.add("press b", 1.4)
                k.add("release b")
                k.add("release power", 0.8)
            k.add("dump " + pages[n], 0.2)
        log, text = run_app_image(munix, "m11b", k, pages, d)
    bad = ["case %d lacks '%s'" % (n, w) for n in range(10)
           for w in ("END VM TEST: " + ends[n], "PREV 00", "BOOT 1", "UNDERRUNS 0+0 B 0 GAPS 0") if w not in text[n]]
    held = re.search(r"KILL CHORD HELD (\d+) MS", text[8])
    if not held or abs(int(held.group(1)) - 1001) > 5:
        bad.append("kill chord %s ms (device 1001)" % (held.group(1) if held else "?"))
    loads = [(int(a), int(b)) for t in text.values() for a, b in re.findall(r"READ (\d+) PLACE (\d+)", t)]
    same = device_ran(munix, "build/m11b/M11B.IMG", "b6a5bea2c212f11f")   # another build may load faster
    place = sorted(q for r, q in loads)          # the device's 1.1 ms is the usual one; the music can interrupt a load
    if not loads or any(not (9000 if same else 5000) <= r <= 12500 for r, q in loads) or place[-1] > 2500 or \
            not (900 if same else 300) <= place[len(place) // 2] <= 1200:
        bad.append("load times %s" % loads)
    if "HARDWARE" in log or "system reset" in log:
        bad.append("hardware warning or a reset")
    return not bad, "; ".join(bad) or "ten cases end as on the device; a VM app starts in %.1f-%.1f ms (device 10.4-12.3)" % (
        min(r for r, q in loads) / 1000, max(r for r, q in loads) / 1000)


FOLDERS = ("3s tap down\n", "")                  # to Home's row Folders: the first one from MUNIX 8e4d7b4 on


def check_player(munix):
    """The AP30 player preset (MUNIX docs/ap30-player.md): it plays a folder; paused, reset and started again
    with Play it goes on at the same place (the resume point, kept in PMU-SRAM). A power cut loses that RAM: a player
    without settings in the flash stays silent then; from MUNIX 0c29d6c on it plays again by itself, from the place written
    last, which can be earlier in the file (the script's last Play then pauses it). The file's pitch rises every half second,
    so the recording shows which part of it played.
    From the microSD card and, if the player lists both volumes, from the internal one without a card."""
    keys = ("3.5s tap a\n5s tap a\n6.5s tap a\n", "3.5s tap a\n4.5s tap a\n5.5s tap a\n6.5s tap a\n")
    # Folders, the folder, the track; from MUNIX a4a6cb0 on Folders lists the volumes first (microSD, internal)
    for first in FOLDERS:
        ok, what = player_run(munix, "--sd-dir", first + keys[0])
        if what is not None:                     # an older player: no list, the card only
            return ok, what
        ok, what = player_run(munix, "--sd-dir", first + keys[1])
        if what is not None:
            break
    if what is None:
        return False, "no sound: the player never started the track"
    if not ok:
        return False, what
    ok, internal = player_run(munix, "--internal-dir", first + keys[0])      # one volume: no list
    if not ok:
        return False, "internal storage: " + (internal or "no sound: the player never started the track")
    return True, what + "; the same from the internal storage without a card"


def steps_file(folder, halves):
    """STEPS.WAV in `folder`: its pitch rises every half second, so a recording shows which part of it played"""
    fs, step = 44100, 22050
    os.makedirs(folder)
    pcm, ph = array.array("h"), 0.0
    for i in range(halves * step):
        ph += 2 * math.pi * (400 + 50 * (i // step)) / fs
        pcm += array.array("h", [int(16000 * math.sin(ph))] * 2)
    with open(os.path.join(folder, "STEPS.WAV"), "wb") as f:
        f.write(struct.pack("<4sI4s4sIHHIIHH4sI", b"RIFF", 36 + 2 * len(pcm), b"WAVE", b"fmt ", 16, 1, 2, fs, 4 * fs, 4, 16,
                            b"data", 2 * len(pcm)) + pcm.tobytes())


def steps_heard(wav):
    """The half seconds of STEPS.WAV in a recording, one per 50 ms (unclear ones left out), the places where they
    jump, and the 50 ms pieces of silence after the first sound; None without any sound."""
    raw = b""
    if os.path.exists(wav):
        with open(wav, "rb") as f:
            raw = f.read()
    at, fs = raw.find(b"data"), 44100
    x = array.array("f", raw[at + 8:] if at >= 0 else b"")[0::2]
    if not len(x) or max(x) <= 1e-4:
        return None
    seen, n, silent = [], fs // 20, 0
    for i in range(0, len(x) - n, n):
        w = x[i:i + n]
        up = [j + w[j] / (w[j] - w[j + 1]) for j in range(n - 1) if w[j] < 0 <= w[j + 1]]
        if max(w) > 1e-4 and len(up) > 10:
            seen.append((fs * (len(up) - 1) / (up[-1] - up[0]) - 400) / 50)
        elif seen and max(w) <= 1e-4:
            silent += 1
    steps = [round(v) for v in seen if abs(v - round(v)) < 0.1]
    return steps, [(a, b) for a, b in zip(steps, steps[1:]) if b not in (a, a + 1)], silent


def player_run(munix, where, keys):
    """One run of check_player with the file in the volume `where`: (passed, text), text None without any sound."""
    with tempfile.TemporaryDirectory() as d:
        card, sc, wav = os.path.join(d, "card"), os.path.join(d, "in.txt"), os.path.join(d, "o.wav")
        steps_file(os.path.join(card, "STEPS"), 40)
        with open(sc, "w") as f:
            f.write(keys + "10s tap play\n11s reset\n15s tap play\n18s power_cut\n22s tap play\n")
        rc, log = run(os.path.join(munix, "build/ap30-player/AP30PLAY.IMG"), "24s",
                      extra=[where, card, "--input", sc, "--wav", wav])
        heard = steps_heard(wav)
    if not heard:
        return False, None
    steps, jumps, _ = heard
    bad, cut = [], None
    if len(jumps) == 1 and jumps[0][1] < jumps[0][0]:        # back once: after the power cut, the place in the flash
        k = next(i for i, (a, b) in enumerate(zip(steps, steps[1:])) if (a, b) == jumps[0]) + 1
        if len(steps) - k <= 80:                 # (from the start after the cut to that Play: 4 s, a piece per 50 ms)
            cut, steps, jumps = steps[k], steps[:k], []
    if jumps:
        bad.append("the file's half seconds jump: %s" % jumps)
    if not steps or steps[0] != 0 or not 9 <= steps[-1] <= 12:
        bad.append("half seconds %s to %s heard (0 to 9-12 expected)" % ((steps[0], steps[-1]) if steps else ("-", "-")))
    if log.count("system reset (script") != 1 or log.count("power-on reset") != 1 or "HARDWARE" in log:
        bad.append("another reset, or a hardware warning")
    return not bad, "; ".join(bad) or ("plays; paused and reset, it goes on at the same place (%d half seconds heard in "
                                       "order); %s" % (steps[-1] + 1, "silent after a power cut" if cut is None else
                                                               "after a power cut from half second %d" % cut))


def check_player_card(munix):
    """The AP30 player with a card that fails (from MUNIX 15d1559 on; its docs/design_review.md S4, S5). Sound: three
    blocks without a start bit and a card that is silent for 0.1 s while a file plays: nothing of the file is lost or
    repeated, one short pause. Folders: the card falls silent, or is pulled, just as a folder is opened, with a paused
    track: the screen is in the end the one of a run without the fault, or the one before the key. How the real card
    behaves in these cases isn't measured."""
    img, bad = os.path.join(munix, "build/ap30-player/AP30PLAY.IMG"), []
    first, start = FOLDERS[0], "3.5s tap a\n4.5s tap a\n5.5s tap a\n6.5s tap a\n"
    with tempfile.TemporaryDirectory() as d:
        card, sc, wav = os.path.join(d, "card"), os.path.join(d, "in.txt"), os.path.join(d, "o.wav")
        steps_file(os.path.join(card, "MUSIC", "STEPS"), 30)

        def go(script, until, extra=()):
            with open(sc, "w") as f:
                f.write(first + start + script)
            rc, log = run(img, until, extra=["--sd-dir", card, "--input", sc, *extra])
            if "system reset" in log or "HARDWARE" in log:
                bad.append("a reset or a hardware warning")

        sound = "7.5s tap a\n10s microsd no_start 3\n13s microsd hang\n13.1s microsd ok\n"
        go(sound, "18s", ["--wav", wav])
        heard = steps_heard(wav)
        if not heard:
            first = FOLDERS[1]
            go(sound, "18s", ["--wav", wav])
            heard = steps_heard(wav)
        steps, jumps, silent = heard or ([], [], 0)
        if jumps or not steps or steps[0] != 0 or steps[-1] < 17:
            bad.append("half seconds %s heard, jumps %s" % ("%d to %d" % (steps[0], steps[-1]) if steps else "none", jumps))
        if silent > 30:
            bad.append("%.1f s of silence" % (silent / 20))
        shot = {}
        for name, fault in (("no fault", ""), ("silent", "11.97s microsd hang\n12.06s microsd ok\n"),
                            ("pulled", "11.97s microsd off\n12.5s microsd on\n")):
            p, q = os.path.join(d, "p.png"), os.path.join(d, "q.png")
            go("7.5s tap a\n9s tap play\n10s tap b\n11s tap b\n11.9s dump %s\n12s tap a\n%s14s dump %s\n" % (p, fault, q),
               "14.1s")
            shot[name] = [open(x, "rb").read() if os.path.exists(x) else b"" for x in (p, q)]
    before, inside = shot["no fault"]
    if not before or before == inside:
        bad.append("the folder never opened")
    if shot["silent"][1] != inside:
        bad.append("card silent as a folder opens: another screen than without it")
    if shot["pulled"][1] != before:
        bad.append("card pulled as a folder opens: not back at the same place")
    return not bad, "; ".join(bad) or ("half seconds 0 to %d heard in order through three missing blocks and a silent card, "
                                       "%.2f s of silence; the folder is back after both faults" % (steps[-1], silent / 20))


def light(png):
    """How much of a dumped frame is lit (0..1): the pixels brighter than a dark background."""
    w, h, rows = read_png(png)
    return sum(max(p) > 40 for row in rows for p in row) / (w * h)


def tone_card(d, secs=40):
    """A card folder with /M8B/01.WAV, a 441 Hz tone."""
    os.makedirs(os.path.join(d, "M8B"))
    one = array.array("h", [v for i in range(100) for v in [int(8000 * math.sin(2 * math.pi * i / 100))] * 2])
    pcm = (one * (441 * secs)).tobytes()
    with open(os.path.join(d, "M8B", "01.WAV"), "wb") as f:
        f.write(struct.pack("<4sI4s4sIHHIIHH4sI", b"RIFF", 36 + len(pcm), b"WAVE", b"fmt ", 16, 1, 2, 44100, 176400, 4, 16,
                            b"data", len(pcm)) + pcm)


def run_pages(munix, name, until, keys, frames, sound=False):
    """Run a test image with the tone card: the frames dumped at the given times as (lit share, text), and what is
    wrong whatever the image does: a reset, a hardware warning other than the known PLL one, sound that breaks off."""
    with tempfile.TemporaryDirectory() as d:
        card, sc = os.path.join(d, "card"), os.path.join(d, "in.txt")
        tone_card(card)
        pngs = [os.path.join(d, "%d.png" % i) for i in range(len(frames))]
        ev = [(t, "tap " + k) for t, k in keys] + [(t, "dump " + p) for t, p in zip(frames, pngs)]
        with open(sc, "w") as f:
            f.write("".join("%ss %s\n" % e for e in sorted(ev, key=lambda e: e[0])))
        rc, log = run(os.path.join(munix, "build/%s/%s.IMG" % (name, name.upper())), until,
                      extra=["--sd-dir", card, "--input", sc])
        out = [(light(p), screentext.screen_text(p, munix)) if os.path.exists(p) else (0, "") for p in pngs]
    bad = ["exit code %d" % rc] if rc else []
    if "system reset" in log or "power-on reset" in log:
        bad.append("the image reset itself")
    warn = set(re.findall(r"warn    (\S+) +x\d", log)) - {"acodec-pll-vco-range"}
    if warn:
        bad.append("hardware warnings: " + ", ".join(sorted(warn)))
    m = re.search(r"audio: \d+ frames from I2S1, (\d+) audible", log)
    if sound and (not m or int(m.group(1)) < 44100 * (float(until[:-1]) - 2)):
        bad.append("the tone does not play throughout (%s audible frames)" % (m.group(1) if m else "no"))
    cut = re.search(r"(\d+) cut off sound", log)
    if cut and int(cut.group(1)):
        bad.append("%s underruns cut off sound" % cut.group(1))
    return out, bad


def check_t14(munix):
    """T14: core A at 200, 100, 50 and 200 MHz while the music plays (MUNIX docs/t14.md)."""
    out, bad = run_pages(munix, "t14", "20s", [(6, "a"), (10, "a"), (14, "a")], [5, 9, 13, 18], sound=True)
    free = [int(m.group(1)) if m else 0 for m in (re.search(r"FREE (\d+)K", t) for _, t in out)]
    if not free[0] > free[1] > free[2] > 0 or abs(free[3] - free[0]) > free[0] / 10:
        bad.append("free time does not follow the clock")
    return not bad, "; ".join(bad) or "the tone plays on through four clock settings; FREE %s K" % " / ".join(map(str, free))


def check_t15(munix):
    """T15: the screen goes off after 15 s without a key and Power brings it back; the music plays on
    (MUNIX docs/t15.md)."""
    out, bad = run_pages(munix, "t15", "24s", [(21, "power")], [10, 19, 23], sound=True)
    lit = [round(v, 3) for v, _ in out]
    if not (lit[0] > 0.01 and lit[1] == 0 and lit[2] > 0.01):
        bad.append("lit share of the screen %s (on, off, on expected)" % lit)
    return not bad, "; ".join(bad) or "the screen goes off after 15 s, Power brings it back, the tone plays on"


def check_pages(name, until, keys, frames, words=()):
    """A check for images whose result is what they show: every frame drawn, the words on the last one."""
    def fn(munix):
        out, bad = run_pages(munix, name, until, keys, frames)
        bad += ["frame %d is blank" % (i + 1) for i, (v, _) in enumerate(out) if v < 0.005]
        bad += ["the page lacks '%s'" % w for w in words if w not in out[-1][1]]
        return not bad, "; ".join(bad) or "runs, %s; no hardware warning" % \
            ("the page shows " + ", ".join("'%s'" % w for w in words) if words else "%d screens drawn" % len(out))
    return fn


CHECKS = [
    ("t0", "build/t0/T0.IMG", check_t0),
    ("t0k", "build/t0/T0.IMG", check_t0_keys),
    ("m2", "build/m2/M2.IMG", check_m2),
    ("m3", "build/m3/M3.IMG", check_m3),
    ("m3b", "build/m3b/M3B.IMG", check_m3b),
    ("m4", "build/m4/M4.IMG", check_m4),
    ("m4d", "build/m4d/M4D.IMG", check_m4d),
    ("m4n", "build/m4n/M4N.IMG", check_m4n),
    ("m5", "build/m5/M5.IMG", check_m5),
    ("m5b", "build/m5b/M5B.IMG", check_m5b),
    ("m6a", "build/m6a/M6A.IMG", check_m6a),
    ("m6b", "build/m6b/M6B.IMG", check_m6b),
    ("m7a", "build/m7a/M7A.IMG", check_m7a),
    ("m7b", "build/m7b/M7B.IMG", check_m7b),
    ("m7c", "build/m7c/M7C.IMG", check_m7c),
    ("m7d", "build/m7d/M7D.IMG", check_m7d),
    ("m8a", "build/m8a/M8A.IMG", lambda m: m8_check(m, "m8a")),
    ("m8b", "build/m8b/M8B.IMG", lambda m: m8_check(m, "m8b")),
    ("m10a", "build/m10a/M10A.IMG", check_m10a),
    ("m10b", "build/m10b/M10B.IMG", check_m10b),
    ("m11a", "build/m11a/M11A.IMG", check_m11a),
    ("m11b", "build/m11b/M11B.IMG", check_m11b),
    ("t10", "build/t10/T10.IMG", check_t10),
    ("t11", "build/t11/T11.IMG", check_t11),
    ("t12", "build/t12/T12.IMG", check_t12),
    ("t13", "build/t13/T13.IMG", check_t13),
    ("t14", "build/t14/T14.IMG", check_t14),
    ("t15", "build/t15/T15.IMG", check_t15),
    ("t16", "build/t16/T16.IMG", check_t16),
    ("t17", "build/t17/T17.IMG", check_pages("t17", "8s", [(3, "a"), (5, "b")], [2.5, 4.5, 7])),
    ("t18", "build/t18/T18.IMG", check_pages("t18", "9s", [(3, "right"), (5, "right"), (7, "a")], [2.5, 4.5, 6.5, 8.5])),
    ("t19", "build/t19/T19.IMG", check_pages("t19", "8s", [(3, "down"), (5, "a")], [2.5, 4.5, 7])),
    ("t20", "build/t20/T20.IMG", check_pages("t20", "45s", [], [44], ["115200", "921600"])),
    ("t21", "build/t21/T21.IMG", check_pages("t21", "22s", [], [21], ["SCROLL", "SCENE RAM"])),
    ("t22", "build/t22/T22.IMG", check_pages("t22", "42s", [(40, "function")], [39, 41.5], ["K ROWS", "DONE"])),
    ("t23", "build/t23/T23.IMG", check_pages("t23", "9s", [(5, "a"), (7, "down")], [4, 6.5, 8.5])),
    ("m12b", "build/m12b/M12B.IMG", check_m12b),
    ("m13a", "build/m13a/M13A.IMG", check_m13a),
    ("player", "build/ap30-player/AP30PLAY.IMG", check_player),
    ("card", "build/ap30-player/AP30PLAY.IMG", check_player_card),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--munix", default=os.path.join(HERE, "..", "..", "munix"))
    a = ap.parse_args()
    v = subprocess.run([*EMU, "--version"], capture_output=True, text=True).stdout.strip()
    print("%s (%s)" % (v, " ".join(EMU)), file=sys.stderr)
    failed = 0
    for name, path, fn in CHECKS:
        img = os.path.join(a.munix, path)
        if not os.path.exists(img):
            print("%-4s SKIP  (not built: %s)" % (name, path))
            continue
        if fn is None:
            print("%-4s TODO  (not supported by the emulator yet)" % name)
            continue
        ok, msg = fn(a.munix)
        print("%-4s %s  %s" % (name, "SKIP" if ok is None else "PASS" if ok else "FAIL", msg))
        failed += ok is False
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
