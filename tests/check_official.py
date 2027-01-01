#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
"""Optional check with the user's own copy of an official AP30 firmware image (never stored in the repo).

    python3 -I tests/check_official.py /path/to/HIFIYF18.IMG

First boot from an image-built internal flash: the firmware formats the user volume, shows its language list,
takes D-pad Down x2 + A, and reaches its main menu; then a second boot from the saved overlay goes straight past
the language list. Builds dated before 2026-08-19 (HIFIYF26, 2026-07-23) have no first-boot language list and open
on the main menu (the trigger code is absent from that build), so the language-list checks are skipped there; they also
clock the microSD above 50 MHz (confirmed in its code), so the warning checks accept sd-clock-too-fast there. A third boot plays a generated tone from a microSD card and the recorded output is analysed.
With the flac, ffmpeg and lame tools installed, four more boots run in parallel: a generated noisy three-tone
signal as WAV, FLAC and ALAC (core B's HIFIACC filters, LPC orders >= 3), whose decoded output must be identical
sample for sample, and the tone as MP3 (IMDCT36 and SYNTH). With a C compiler, two more: the signal as APE (HIFIACC's
APE filters; files from tests/apeenc.c) at level 5000 over three frames, and as 24-bit at level 4000 in file version
3970 against the 24-bit WAV. Frames are compared in memory only (nothing is written
outside a temporary directory, nothing printed but pass / fail and counts)."""
import math
import os
import shlex
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
# the emulator: build/ap30emu, or the command in $AP30EMU (e.g. "qemu-aarch64-static /path/ap30emu" to run
# another host's build); a list, so call sites use [*EMU, ...]
for _v in ("XDG_CONFIG_HOME", "APPDATA"):      # not with the settings of whoever runs this
    os.environ[_v] = os.path.join(os.path.dirname(os.path.abspath(__file__)), "no-configuration")
EMU = shlex.split(os.environ["AP30EMU"]) if os.environ.get("AP30EMU") else [os.path.join(HERE, "..", "build", "ap30emu")]
HAVE_EMU = bool(os.environ.get("AP30EMU")) or os.path.exists(EMU[0])


def pixels(path):
    data = open(path, "rb").read()
    pos, idat, w = 8, b"", 0
    while pos < len(data):
        n, typ = struct.unpack(">I4s", data[pos:pos + 8])
        if typ == b"IHDR":
            w = struct.unpack(">I", data[pos + 8:pos + 12])[0]
        elif typ == b"IDAT":
            idat += data[pos + 8:pos + 8 + n]
        pos += 12 + n
    raw = zlib.decompress(idat)
    return [raw[y * (1 + 3 * w) + 1:(y + 1) * (1 + 3 * w)] for y in range(len(raw) // (1 + 3 * w))]


def differs(a, b):
    return sum(x != y for ra, rb in zip(a, b) for x, y in zip(ra, rb)) / (len(a) * len(a[0]))


def write_tone(path, fs=44100, seconds=5):
    data = b"".join(struct.pack("<hh", int(12000 * math.sin(2 * math.pi * 440 * i / fs)),
                                int(12000 * math.sin(2 * math.pi * 660 * i / fs))) for i in range(fs * seconds))
    with open(path, "wb") as f:
        f.write(b"RIFF" + struct.pack("<I", 36 + len(data)) + b"WAVEfmt " +
                struct.pack("<IHHIIHH", 16, 1, 2, fs, fs * 4, 4, 16) + b"data" + struct.pack("<I", len(data)) + data)


def write_mix(path, fs=44100, seconds=5):
    """three tones per channel plus deterministic noise: FLAC and ALAC need predictors of order >= 3"""
    x, frames = 12345, []
    for i in range(fs * seconds):
        x = (x * 1103515245 + 12345) & 0x7FFFFFFF
        nz = ((x >> 8) & 0x3FF) - 512
        t = 2 * math.pi * i / fs
        left = 6000 * math.sin(440 * t) + 3000 * math.sin(1234 * t) + 2000 * math.sin(3100 * t) + nz
        right = 6000 * math.sin(660 * t) + 2500 * math.sin(2210 * t + 1) + nz * 2
        frames.append(struct.pack("<hh", int(left), int(right)))
    data = b"".join(frames)
    with open(path, "wb") as f:
        f.write(b"RIFF" + struct.pack("<I", 36 + len(data)) + b"WAVEfmt " +
                struct.pack("<IHHIIHH", 16, 1, 2, fs, fs * 4, 4, 16) + b"data" + struct.pack("<I", len(data)) + data)


def write_mix24(src, dst):
    """the 16-bit mix as 24-bit samples (shifted up, a deterministic pattern in the 8 new bits)"""
    d = open(src, "rb").read()
    v = struct.unpack("<%dh" % ((len(d) - 44) // 2), d[44:])
    data = b"".join(max(-(1 << 23), x * 256 + (i * 37) % 511 - 255).to_bytes(3, "little", signed=True)
                    for i, x in enumerate(v))
    with open(dst, "wb") as f:
        f.write(b"RIFF" + struct.pack("<I", 36 + len(data)) + b"WAVEfmt " +
                struct.pack("<IHHIIHH", 16, 1, 2, 44100, 44100 * 6, 6, 24) + b"data" + struct.pack("<I", len(data)) +
                data)


def samples(path):
    d = open(path, "rb").read()
    n = (len(d) - 44) // 4
    return struct.unpack("<%df" % n, d[44:44 + 4 * n])


def same_audio(a, b, seconds=2, fs=44100):
    """identical float samples for `seconds` from each capture's first non-zero sample"""
    sa = next((i for i, v in enumerate(a) if v), None)
    sb = next((i for i, v in enumerate(b) if v), None)
    n = 2 * fs * seconds
    if sa is None or sb is None or len(a) - sa < n or len(b) - sb < n:
        return False
    return a[sa:sa + n] == b[sb:sb + n]


def analyse(path):
    """(rate, (left Hz, left peak), (right Hz, right peak)) over 0.5 s, 1 s after the sound starts"""
    d = open(path, "rb").read()
    rate, n = struct.unpack("<I", d[24:28])[0], (len(d) - 44) // 8
    fr = struct.unpack("<%df" % (2 * n), d[44:44 + 8 * n])
    left, right = fr[0::2], fr[1::2]
    start = next((i for i in range(n) if abs(left[i]) > 1e-5), None)
    if start is None or start + rate * 3 // 2 > n:
        return rate, (0, 0), (0, 0)
    out = []
    for ch in (left, right):
        seg = ch[start + rate:start + rate + rate // 2]
        hz = sum(1 for a, b in zip(seg, seg[1:]) if a < 0 <= b) / 0.5
        out.append((hz, max(map(abs, seg))))
    return rate, out[0], out[1]


def warnings(log):
    """the hardware-warning keys of the run's final report"""
    keys = set(re.findall(r"^.*?  (\S+)\s+x\d+\s+first: ", log, re.M))
    if not keys and "hardware warning" in log:
        keys = {"(unparsed report)"}
    return keys


def audible_underruns(log):
    """underruns that cut off sound (audible gaps on the device); those after silence don't count"""
    m = re.search(r"I2S1: \d+ underrun\(s\), \d+ silent sample slots; (\d+) cut off sound", log)
    if m:
        return int(m.group(1))
    return 1 if "underrun(s)" in log else 0       # a report this test cannot read counts as a gap


def expected_warnings(image):
    """HIFIYF26 (2026-07-23) clocks the microSD at 75 / 80 MHz (confirmed in its code), so it warns for that in every run"""
    return set() if language_list(image) else {"sd-clock-too-fast"}


def header_date(image):
    """the image header's date as YYYYMMDD (u16 year, u8 mday, u8 month, BCD)"""
    with open(image, "rb") as fh:
        year, mday, month = struct.unpack("<HBB", fh.read(4))
    return "%04x%02x%02x" % (year, month, mday)


def gapless(image):
    """V1.8.3 (2026-11-23) on: FLAC -> FLAC of the same format plays without a gap (checked on a device)"""
    return header_date(image) >= "20261123"


def write_split(path, a, b, at):
    """the WAV file at `path` cut at frame `at` into two WAV files a and b"""
    d = open(path, "rb").read()
    hdr, data = d[:44], d[44:]
    for out, part in ((a, data[:4 * at]), (b, data[4 * at:])):
        with open(out, "wb") as f:
            f.write(b"RIFF" + struct.pack("<I", 36 + len(part)) + hdr[8:40] + struct.pack("<I", len(part)) + part)


def language_list(image):
    """the build shows a language list on first boot: header date (u16 year, u8 mday, u8 month, BCD) from 2026-08-19 on"""
    return header_date(image) >= "20260819"


def build_apeenc(d):
    """tests/apeenc.c (a test encoder of our own) built into d with the host C compiler, or None"""
    cc = shutil.which(os.environ.get("CC", "cc")) or shutil.which("cc")
    if not cc:
        return None
    exe = os.path.join(d, "apeenc")
    p = subprocess.run([cc, "-O2", "-o", exe, os.path.join(HERE, "apeenc.c")], capture_output=True)
    return exe if p.returncode == 0 else None


def run(image, d, until, script, extra=()):
    sc = os.path.join(d, "in.txt")
    with open(sc, "w") as f:
        f.write(script)
    p = subprocess.run([*EMU, image, "--headless", "--until", until, "--input", sc, "--persist", d] + list(extra),
                       capture_output=True, text=True, errors="replace", timeout=1200)
    return p.returncode, p.stderr


# Up to 41 s: with the microSD's measured read time some firmware versions start a track 5 s late now and then (core
# B sends two mailbox messages back to back on one channel; when an interrupt delays core A, the first is lost and the
# player waits out its 5 s timeout) [inferred from emulation]. The checks look at the sound, not when it starts.
PLAY = ("14.5s tap down\n15.5s tap a\n18s tap down\n18.6s tap a\n21s tap left\n22s tap a 400ms\n26.5s tap a 400ms\n"
        "41s quit\n")


def flac_pair(mix, m):
    """the mix as two FLAC tracks cut off the block grid (2.5 s + 37 frames), named to play in order"""
    a, b = os.path.join(m, "01.wav"), os.path.join(m, "02.wav")
    write_split(mix, a, b, 44100 * 5 // 2 + 37)
    for w in (a, b):
        subprocess.run(["flac", "-s", "-8", "--delete-input-file", "-o", w[:-4] + ".flac", w], check=True)


def codecs(image, d, allowed=frozenset()):
    """the mix as WAV, FLAC and ALAC and the tone as MP3, each from a copy of the set-up internal flash, in parallel"""
    mix, tone = os.path.join(d, "mix.wav"), os.path.join(d, "tone.wav")
    write_mix(mix)
    write_tone(tone)
    make = {
        "wav": lambda m: shutil.copy(mix, m),
        "flac": lambda m: subprocess.run(["flac", "-s", "-8", "-o", os.path.join(m, "mix.flac"), mix], check=True),
        "alac": lambda m: subprocess.run(["ffmpeg", "-loglevel", "error", "-i", mix, "-c:a", "alac",
                                          os.path.join(m, "mix.m4a")], check=True),
        "mp3": lambda m: subprocess.run(["lame", "--quiet", "-b", "192", tone, os.path.join(m, "tone.mp3")], check=True),
    }
    if gapless(image):
        make["gapless"] = lambda m: flac_pair(mix, m)
    enc = build_apeenc(d)
    if enc:                                      # HIFIACC's APE filters: the extra-high level over 3 frames; 24-bit, file version 3970
        make["ape"] = lambda m: subprocess.run([enc, "-l", "5000", "-b", "73728", mix, os.path.join(m, "mix.ape")],
                                               check=True)
        mix24 = os.path.join(d, "mix24.wav")
        write_mix24(mix, mix24)
        make["wav24"] = lambda m: shutil.copy(mix24, m)
        make["ape24"] = lambda m: subprocess.run([enc, "-l", "4000", "-v", "3970", mix24, os.path.join(m, "mix.ape")],
                                                 check=True)
    procs = {}
    for kind, mk in make.items():
        k = os.path.join(d, kind)
        music = os.path.join(k, "music")
        os.makedirs(music)
        shutil.copy(os.path.join(d, "internal.cow"), k)
        mk(music)
        with open(os.path.join(k, "in.txt"), "w") as fh:
            fh.write(PLAY)
        procs[kind] = subprocess.Popen([*EMU, image, "--headless", "--until", "42s", "--input", os.path.join(k, "in.txt"),
                                        "--persist", k, "--sd-dir", music, "--wav", os.path.join(k, "out.wav")],
                                       stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True, errors="replace")
    warn, gaps = {}, {}
    for kind, p in procs.items():
        _, err = p.communicate(timeout=1200)
        warn[kind] = bool(warnings(err) - allowed)
        gaps[kind] = audible_underruns(err)
    out = {kind: os.path.join(d, kind, "out-2.wav") for kind in procs}
    pcm = {kind: samples(w) if os.path.exists(w) else () for kind, w in out.items() if kind != "mp3"}
    rate, left, right = analyse(out["mp3"]) if os.path.exists(out["mp3"]) else (0, (0, 0), (0, 0))
    joined = []
    if "gapless" in procs:
        # 4 s from the first sample spans the join at 2.5 s and stays clear of the firmware's end-of-track fade
        joined = [("gapless: two FLAC tracks play as the one file did (same samples across the join)",
                   same_audio(pcm["flac"], pcm["gapless"], seconds=4)),
                  ("gapless playback: no hardware warning", not warn["gapless"])]
    ape = []
    if "ape" in procs:
        ape = [("APE level 5000 playback is lossless, across frames (same output as the WAV)",
                same_audio(pcm["wav"], pcm["ape"])),
               ("APE 24-bit level 4000, file version 3970, playback is lossless (same output as the 24-bit WAV)",
                same_audio(pcm["wav24"], pcm["ape24"])),
               ("APE playback: no hardware warning", not (warn["ape"] or warn["ape24"] or warn["wav24"]))]
    else:
        print("skip  APE checks (no C compiler for tests/apeenc.c)")
    return joined + ape + [
        ("FLAC playback is lossless (same output as the WAV)", same_audio(pcm["wav"], pcm["flac"])),
        ("ALAC playback is lossless (same output as the WAV)", same_audio(pcm["wav"], pcm["alac"])),
        ("MP3 playback: 440 Hz left, 660 Hz right at 44.1 kHz",
         rate == 44100 and abs(left[0] - 440) < 2 and abs(right[0] - 660) < 2),
        ("MP3 playback: level within 0.5 dB of the WAV's",
         left[1] > 0 and abs(20 * math.log10(left[1] / (12000 / 32768)) + 43) < 0.5),
        ("FLAC / ALAC / MP3 playback: no hardware warning", not any(warn[k] for k in ("flac", "alac", "mp3"))),
        ("WAV / FLAC / ALAC / MP3%s%s playback: no audible underrun" % (" / gapless" if "gapless" in gaps else "",
                                                                       " / APE" if "ape" in gaps else ""),
         not any(gaps.values())),
    ]


def main():
    if len(sys.argv) < 2 or not os.path.exists(sys.argv[1]):
        print("skip: no official image given")
        return 0
    image, ok = sys.argv[1], True
    with tempfile.TemporaryDirectory() as d:
        f = lambda n: os.path.join(d, n)  # noqa: E731
        rc, log = run(image, d, "40s", "16s dump %s\n16s tap down\n16.4s dump %s\n16.6s tap down\n17.2s dump %s\n"
                                       "17.5s tap a\n23s dump %s\n24s quit\n"
                      % (f("lang.png"), f("down1.png"), f("sel.png"), f("menu.png")))
        w = re.search(r"internal flash: (\d+) sectors read, (\d+) written", log)
        allowed = expected_warnings(image)
        hw = bool(warnings(log) - allowed)
        lang, down1, sel, menu = (pixels(f(n)) for n in ("lang.png", "down1.png", "sel.png", "menu.png"))
        listed = language_list(image)
        checks = [
            ("first boot runs to the script's end", rc == 0),
            ("the firmware formats the user volume (>1000 sectors written)", bool(w) and int(w.group(2)) > 1000),
            ("no hardware warning" + (" (but the expected sd-clock-too-fast)" if allowed else ""), not hw),
            ("D-pad Down moves the selection (small change)", 0.001 < differs(lang, down1) < 0.2),
            ("A leaves the first screen (large change)", differs(sel, menu) > 0.2),
        ]
        rc2, log2 = run(image, d, "14s", "13s dump %s\n13.5s quit\n" % f("boot2.png"))
        if listed:
            checks.append(("second boot keeps the settings: no language list",
                           rc2 == 0 and differs(pixels(f("boot2.png")), lang) > 0.2))
        else:
            print("skip  second boot keeps the settings (this build has no first-boot language list)")
            checks.append(("second boot opens on the main menu, as the first did", rc2 == 0 and differs(pixels(f("boot2.png")), lang) < 0.001))
        checks.append(("second boot: no power-off", "POWERHOLD driven low" not in log2))
        # playback: a generated tone (440 Hz left, 660 Hz right, 44.1 kHz 16-bit) on a microSD card
        music = f("music")
        os.mkdir(music)
        write_tone(os.path.join(music, "tone.wav"))
        rc3, log3 = run(image, d, "42s", PLAY, ["--sd-dir", music, "--wav", f("out.wav")])
        rate, left, right = analyse(f("out-2.wav")) if os.path.exists(f("out-2.wav")) else (0, (0, 0), (0, 0))
        checks += [
            ("playback from microSD at 44.1 kHz", rate == 44100),
            ("left channel 440 Hz, right 660 Hz", abs(left[0] - 440) < 2 and abs(right[0] - 660) < 2),
            ("level -43 dB (default volume 30)", left[1] > 0 and abs(20 * math.log10(left[1] / (12000 / 32768)) + 43) < 0.5),
            ("playback: no hardware warning", not warnings(log3) - allowed),
            ("playback: no audible underrun (the FIFO never runs dry mid-sound)", not audible_underruns(log3)),
        ]
        # the same from the internal storage without a card (the only entry in the browser), on the settings of the first
        # boots, whose own file must stay as it is
        with open(f("internal.cow"), "rb") as fh:
            before = fh.read()
        for fs in ("fat32", "fat16:32K"):
            _, logi = run(image, d, "42s", PLAY.replace("18s tap down\n", ""), ["--internal-dir", music, "--internal-fs", fs,
                                                                              "--wav", f("int-%s.wav" % fs[:5])])
            out = f("int-%s-2.wav" % fs[:5])
            rate, left, right = analyse(out) if os.path.exists(out) else (0, (0, 0), (0, 0))
            checks.append(("playback from the internal storage (%s), no card" % fs,
                           rate == 44100 and abs(left[0] - 440) < 2 and abs(right[0] - 660) < 2 and
                           "firmware formatted it" not in logi and not warnings(logi) - allowed))
        with open(f("internal.cow"), "rb") as fh:
            checks.append(("--internal-dir leaves the saved player as it was", fh.read() == before))
        if all(shutil.which(t) for t in ("flac", "ffmpeg", "lame")):
            checks += codecs(image, d, allowed)
        else:
            print("skip  FLAC / ALAC / MP3 checks (flac, ffmpeg or lame not found)")
        # USB: the cable to a PC on the main menu, File Transfer chosen in the USB Mode menu
        rc4, log4 = run(image, d, "22s", "15s vbus on\n17.5s tap a\n21s dump %s\n21.5s quit\n" % f("usb.png"),
                        ["--usb", "pc"])
        checks += [
            ("USB: a PC enumerates the player as mass storage 071b:3203",
             "usb host: device 071b:3203" in log4 and "class 08/06/50 (mass storage, SCSI, bulk-only)" in log4),
            ("USB: LUN 0 is the internal volume (partition table, FAT32 partition)",
             bool(re.search(r"LUN 0 block 0: partition table, first partition type 0x0[bc]", log4))),
            ("USB: LUN 1 is the microSD slot (no card: no medium)", "usb host: LUN 1: no medium" in log4),
            ("USB: no hardware warning", not warnings(log4) - allowed),
        ]
        # USB Audio, the menu's second entry: the firmware hands the cable to the board's USB audio chip and takes it
        # back on leaving; plugged in again, File Transfer works
        rc5, log5 = run(image, d, "36s", "15s vbus on\n17.3s tap down\n18.2s tap a\n21.5s tap b\n24s vbus off\n"
                        "27s vbus on\n29.5s tap a\n35s quit\n", ["--usb", "pc"])
        at = [log5.find("usb host: " + w) for w in ("the data lines go to the USB audio chip", "device 0bda:4a35",
                                                    "the data lines are back at the RKNanoD", "device 071b:3203")]
        checks += [
            ("USB Audio: the PC finds the USB audio chip 0bda:4a35 instead of the RKNanoD", -1 < at[0] < at[1]),
            ("USB Audio: left with B, then File Transfer works", at[1] < at[2] < at[3] and -1 not in at),
            ("USB Audio: no hardware warning", not warnings(log5) - allowed),
        ]
        # the same mode with the PC playing a tone, and the Bluetooth module with headphones in reach
        pc, heard = f("pc.wav"), f("usb-audio.wav")
        write_tone(pc, 48000, 8)
        _, log6 = run(image, d, "22.5s", "15s vbus on\n17.3s tap down\n18.2s tap a\n22s quit\n",
                      ["--usb", "pc", "--usb-audio", pc, "--wav", heard])
        rate, left, right = analyse(heard) if os.path.exists(heard) else (0, (0, 0), (0, 0))
        _, log7 = run(image, d, "28s", "13s tap down\n13.6s tap right\n14.2s tap a\n15s tap a\n15.8s tap up\n16.4s tap a\n"
                      "22s tap a\n26s bluetooth off\n27s quit\n",
                      ["--bluetooth", "Test Cans"])
        bt = [log7.find("bluetooth: " + w) for w in ("module ready", "scanning (1 in reach)", 'connected to "Test Cans"',
                                                    'disconnected from "Test Cans"')]
        checks += [
            ("USB Audio: the PC's tone reaches the jacks",
             rate == 48000 and abs(left[0] - 440) < 2 and abs(right[0] - 660) < 2),
            ("USB Audio: at 47 % of the CS43198's full scale", abs(left[1] / (12000 / 32768) - 0.47) < 0.01),
            ("Bluetooth: the headphones are found and connected", -1 not in bt and bt == sorted(bt)),
            ("USB Audio, Bluetooth: no hardware warning", not warnings(log6 + log7) - allowed),
        ]
    for name, good in checks:
        print("%s  %s" % ("PASS" if good else "FAIL", name))
        ok &= good
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
