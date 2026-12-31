#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
"""Make a music library that is hard on a player: many songs, odd names, damaged tags, songs that end too early.

    testlibrary.py DIR [--songs 300] [--seed 1] [--only names,tags] [--skip deep] [--list FILE]

DIR must be new or empty; give it to ap30emu with --sd-dir. All songs are made here (short tones), nothing is copied. WAV and FLAC are
written by this script, MP3 needs lame or ffmpeg, AAC, Ogg Vorbis and Opus need ffmpeg; without them those are left out, and that is said.
The same options give the same names, tags and damage; the MP3, AAC, Ogg and Opus sound depends on the encoder's version.

Groups: good (healthy songs in Artist/Album folders), names, tags, cut, wrong (content that isn't what the name says), deep (folders)."""
import argparse
import hashlib
import math
import os
import random
import shutil
import struct
import subprocess
import sys
import tempfile

RATE = 44100
GROUPS = ["good", "names", "tags", "cut", "wrong", "deep"]
WORDS = ("Amber Ash Blue Cold Copper Dawn Deep Distant Early Empty Fading Glass Golden Grey Hollow Iron Last Little Long Low Night North Open Pale "
         "Paper Quiet Rain Red River Salt Silver Slow Small Snow South Stone Summer Tall White Winter").split()
THINGS = ("Birds Boats Bridge Chairs Clouds Fields Garden Harbour Hills Horses House Lanterns Letters Machines Maps Mirrors Mountain Orchard "
          "Road Room Rooftops Sea Shadows Station Streets Tower Trains Valley Water Windows").split()
GENRES = ["Ambient", "Classical", "Electronic", "Folk", "Jazz", "Rock"]


# --- sound -------------------------------------------------------------------------------------------------------------------------

def pcm(seconds, hz, big=False):
    n = int(seconds * RATE)
    one = [int(9000 * math.sin(2 * math.pi * hz * i / RATE)) for i in range(n)]
    return struct.pack((">" if big else "<") + "%dh" % (2 * n), *[v for v in one for _ in (0, 1)])


def riff(*chunks):
    body = b"WAVE" + b"".join(k + struct.pack("<I", len(v)) + v + b"\0" * (len(v) & 1) for k, v in chunks)
    return b"RIFF" + struct.pack("<I", len(body)) + body


def fmt(tag=1, channels=2, rate=RATE, bits=16, align=None):
    align = channels * bits // 8 if align is None else align
    return b"fmt ", struct.pack("<HHIIHH", tag, channels, rate, rate * align & 0xFFFFFFFF, align, bits)


def crc_table(poly, bits):
    top, mask, t = 1 << (bits - 1), (1 << bits) - 1, []
    for i in range(256):
        c = i << (bits - 8)
        for _ in range(8):
            c = (c << 1 ^ poly) & mask if c & top else c << 1 & mask
        t.append(c)
    return t


CRC8, CRC16 = crc_table(0x07, 8), crc_table(0x8005, 16)


def flac_sound(seconds, hz):
    """(STREAMINFO, frames): uncompressed FLAC (verbatim subframes), whole blocks of 4096 samples"""
    blocks = max(1, int(seconds * RATE) // 4096)
    le, be = (pcm(blocks * 4096 / RATE + 0.01, hz, b)[:blocks * 16384] for b in (False, True))
    frames = []
    for i in range(blocks):
        h = b"\xFF\xF8\xC9\x18" + chr(i).encode("utf-8")
        c = 0
        for b in h:
            c = CRC8[c ^ b]
        part = be[i * 16384:(i + 1) * 16384]
        f = h + bytes([c]) + b"\x02" + b"".join(part[k:k + 2] for k in range(0, 16384, 4)) + b"\x02" + b"".join(
            part[k + 2:k + 4] for k in range(0, 16384, 4))
        c = 0
        for b in f:
            c = (c << 8 & 0xFFFF) ^ CRC16[c >> 8 ^ b]
        frames.append(f + struct.pack(">H", c))
    size = len(frames[0])
    info = struct.pack(">HH", 4096, 4096) + size.to_bytes(3, "big") + max(map(len, frames)).to_bytes(3, "big")
    info += (RATE << 44 | 1 << 41 | 15 << 36 | blocks * 4096).to_bytes(8, "big") + hashlib.md5(le).digest()
    return info, b"".join(frames)


def encode(ext, wav):
    """the sound of a WAV in another format, or None without an encoder; no tags"""
    with tempfile.TemporaryDirectory() as d:
        src, dst = os.path.join(d, "a.wav"), os.path.join(d, "a." + ext)
        with open(src, "wb") as f:
            f.write(wav)
        if ext == "mp3" and shutil.which("lame"):
            cmd = ["lame", "--quiet", "-t", "-b", "128", src, dst]
        elif shutil.which("ffmpeg"):
            codec = {"mp3": ["libmp3lame", "-b:a", "128k", "-write_xing", "0", "-id3v2_version", "0"], "m4a": ["aac"], "ogg": ["libvorbis"], "opus": ["libopus"]}[ext]
            cmd = ["ffmpeg", "-v", "error", "-i", src, "-map_metadata", "-1", "-fflags", "+bitexact", "-flags:a", "+bitexact", "-c:a", *codec, dst]
        else:
            return None
        if subprocess.run(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode:
            return None
        with open(dst, "rb") as f:
            return f.read()


# --- tags -------------------------------------------------------------------------------------------------------------------------

def syncsafe(n):
    return bytes(n >> s & 0x7F for s in (21, 14, 7, 0))


def frame(name, body, size=None, v4=False):
    n = len(body) if size is None else size
    return name + (syncsafe(n) if v4 else struct.pack(">I", n)) + b"\0\0" + body


def text_frame(name, text, v4=False):
    return frame(name, b"\x03" + text.encode("utf-8") if v4 else b"\x01\xFF\xFE" + text.encode("utf-16-le"), v4=v4)


def id3(frames, size=None, version=3, flags=0):
    return b"ID3" + bytes([version, 0, flags]) + syncsafe(len(frames) if size is None else size) + frames


def id3_song(t, v4=False):
    return id3(b"".join(text_frame(k, t[n], v4) for k, n in ((b"TIT2", "title"), (b"TPE1", "artist"), (b"TALB", "album"), (b"TRCK", "track"), (b"TCON", "genre"))),
               version=4 if v4 else 3)


def comments(items, count=None, vendor=b"testlibrary"):
    out = struct.pack("<I", len(vendor)) + vendor + struct.pack("<I", len(items) if count is None else count)
    return out + b"".join(struct.pack("<I", len(i)) + i for i in items)


def flac(info, frames, *blocks, last=True):
    """blocks: (type, data) or (type, data, claimed size)"""
    every = [(0, info)] + list(blocks)
    out = b"fLaC"
    for i, b in enumerate(every):
        end = 0x80 if last and i == len(every) - 1 else 0
        out += bytes([b[0] | end]) + (b[2] if len(b) > 2 else len(b[1])).to_bytes(3, "big") + b[1]
    return out + frames


def vorbis(t):
    return [("%s=%s" % (k, t[n])).encode("utf-8") for k, n in (("TITLE", "title"), ("ARTIST", "artist"), ("ALBUM", "album"), ("TRACKNUMBER", "track"), ("GENRE", "genre"))]


def list_info(t):
    out = b"INFO"
    for k, n in ((b"INAM", "title"), (b"IART", "artist"), (b"IPRD", "album")):
        v = t[n].encode("utf-8") + b"\0"
        out += k + struct.pack("<I", len(v)) + v + b"\0" * (len(v) & 1)
    return b"LIST", out


# --- the library --------------------------------------------------------------------------------------------------------------------

class Library:
    def __init__(self, a):
        self.a, self.rnd, self.made = a, random.Random(a.seed), []
        self.pcm = pcm(a.seconds, 440)
        self.info, self.frames = flac_sound(a.seconds, 550)
        self.wav = riff(fmt(), (b"data", self.pcm))
        self.sound = {e: encode(e, self.wav) for e in ("mp3", "m4a", "ogg", "opus")}
        self.missing = [e for e, v in self.sound.items() if v is None]

    def put(self, group, path, data, what):
        full = os.path.join(self.a.dir, *path.split("/"))
        os.makedirs(os.path.dirname(full), exist_ok=True)
        with open(full, "wb") as f:
            f.write(data)
        self.made.append((group, path, len(data), what))

    def tags(self, i, rnd):
        return {"title": "%s %s" % (rnd.choice(WORDS), rnd.choice(THINGS)), "artist": "The %s %s" % (rnd.choice(WORDS), rnd.choice(THINGS)),
                "album": "%s %s" % (rnd.choice(WORDS), rnd.choice(THINGS)), "track": str(i), "genre": rnd.choice(GENRES)}

    def song(self, ext, t):
        """a healthy file; None if there is no encoder for it"""
        if ext == "wav":
            return riff(fmt(), list_info(t), (b"data", self.pcm))
        if ext == "flac":
            return flac(self.info, self.frames, (4, comments(vorbis(t))))
        s = self.sound[ext]
        return s and (id3_song(t, t["track"] in "2468") + s if ext == "mp3" else s)

    def good(self):
        exts = [e for e in ("mp3", "mp3", "flac", "flac", "wav", "m4a", "ogg", "opus") if e not in self.missing]
        n = 0
        while n < self.a.songs:
            album = self.tags(0, self.rnd)
            for i in range(1, min(self.rnd.randint(1, 14), self.a.songs - n) + 1):
                t = dict(self.tags(i, self.rnd), artist=album["artist"], album=album["album"], genre=album["genre"])
                ext = self.rnd.choice(exts)
                self.put("good", "Music/%s/%s/%02d %s.%s" % (t["artist"], t["album"], i, t["title"], ext), self.song(ext, t), "healthy")
                n += 1

    def names(self):
        t = self.tags(1, self.rnd)
        long = "A very long name that goes on "
        for name, what in [
                ((long * 9)[:251] + ".wav", "255 characters, the most FAT and exFAT hold"), ((long * 9)[:250] + "2.wav", "the same but for its last character"),
                ("\u65e5\u672c\u8a9e\u306e\u6b4c.wav", "Japanese"), ("\u4f60\u597d \u4e16\u754c.flac", "Chinese"), ("\uc548\ub155.wav", "Korean"),
                ("\u041f\u0440\u0438\u0432\u0435\u0442.flac", "Russian"), ("\u0645\u0631\u062d\u0628\u0627.wav", "Arabic, right to left"), ("\u05e9\u05dc\u05d5\u05dd.wav", "Hebrew, right to left"),
                ("\u0e2a\u0e27\u0e31\u0e2a\u0e14\u0e35.wav", "Thai, with combining marks"), ("\U0001F3B5\U0001F3B6 party \U0001F389.wav", "emoji: two UTF-16 units each"),
                ("\u65e5" * 80 + ".wav", "80 wide characters"), ("e\u0301te\u0301.wav", "accents as characters of their own"), ("\u00e9t\u00e9.wav", "the same word with ready-made accents"),
                ("a\u200bb\u202ec\ufeffd.wav", "invisible and direction characters"), ("Z" + "\u0300\u0316" * 40 + ".wav", "80 accents on one letter"),
                (" leading space.wav", "leading space"), ("...dots...in...name....wav", "many dots"), (".wav", "nothing before the extension"), (".hidden.flac", "hidden on a computer"),
                ("SHOUT.WAV", "capitals"), ("Mixed.FlAc", "mixed case extension"), ("no extension", "WAV without an extension"), ("song.wav.txt", "a second extension"), ("song.txt.wav", "a first extension"),
                ("100% %s%n%x {0} $HOME `x`.wav", "signs that mean something to printf and shells"), ("a;b,c=d+e[f]&'g'.wav", "punctuation"), ("0.wav", "one digit"),
                ("CON.wav", "a device name on Windows")]:
            self.put("names", "Names/" + name, self.song("flac" if name.lower().endswith(".flac") else "wav", t), what)
        for i in range(120):
            self.put("names", "Names/Same start/Same beginning of the name %03d.wav" % i, self.song("wav", dict(t, title="Same %d" % i, track=str(i))) if i < 3 else self.short, "short names alike (~1 to ~120)")
        for n in ("._song.mp3", "._0.wav"):
            self.put("names", "Names/" + n, b"\0\x05\x16\x07\0\x02\0\0Mac OS X        " + b"\0" * 4072, "what a Mac leaves next to files: no sound in it")

    @property
    def short(self):
        return riff(fmt(), (b"data", self.pcm[:RATE // 5 * 4]))

    def damaged_tags(self):
        t, put = self.tags(1, self.rnd), lambda n, d, w: self.put("tags", "Tags/" + n, d, w)
        art = b"\0image/jpeg\0\x03\0\xFF\xD8\xFF\xE0" + self.rnd.randbytes(300000)
        long = "x" * 70000
        if "mp3" not in self.missing:
            s, title = self.sound["mp3"], text_frame(b"TIT2", "Title")
            for n, tag, w in [
                    ("size past the end", id3(title, 0xFFFFFFF), "tag says 256 MB"), ("size 0", id3(title, 0), "tag says 0 bytes, but there is a frame"),
                    ("frame past the tag", id3(frame(b"TIT2", b"\x01\xFF\xFEa\0", 0x7FFFFFFF)), "frame says 2 GB"), ("frame of size 0", id3(frame(b"TIT2", b"") * 3 + title), "empty frames before the title"),
                    ("frame size negative", id3(frame(b"TIT2", b"\0abc", 0xFFFFFFFF)), "frame size with every bit set"), ("odd UTF-16", id3(frame(b"TIT2", b"\x01\xFF\xFEa\0b")), "UTF-16 text of an odd length"),
                    ("UTF-16 without mark", id3(frame(b"TIT2", b"\x01a\0b\0")), "byte order mark missing"), ("half a surrogate", id3(frame(b"TIT2", b"\x01\xFF\xFEa\0\x3C\xD8")), "text ends in half a character"),
                    ("bad UTF-8", id3(frame(b"TIT2", b"\x03ok\xC3\xFF\xF8\x80\xED\xA0\x80", v4=True), version=4), "bytes that aren't UTF-8"), ("unknown encoding", id3(frame(b"TIT2", b"\x09abc")), "text encoding 9"),
                    ("70000 letters", id3(text_frame(b"TIT2", long) + text_frame(b"TPE1", long)), "very long title and artist"), ("line breaks", id3(text_frame(b"TIT2", "one\r\ntwo\ttab\0three\x1b[31m")), "control characters in the title"),
                    ("5000 frames", id3(text_frame(b"TXXX", "k") * 5000 + title), "5000 small frames before the title"), ("version 9", id3(title, version=9), "a version that doesn't exist"),
                    ("all flags", id3(title, flags=0xFF), "every flag set, with none of what they announce"), ("extended header", id3(b"\x7F\xFF\xFF\xFF" + title, flags=0x40), "extended header of 2 GB"),
                    ("broken picture", id3(title + frame(b"APIC", art)), "300 kB picture that isn't one"), ("picture past the end", id3(title + frame(b"APIC", art[:2000], 5000000), 5000100), "picture says 5 MB, the file is smaller"),
                    ("two tags", id3(title) + id3(title), "one tag after the other"), ("only a tag", None, "no sound after the tag")]:
                put("mp3 %s.mp3" % n, id3(title) if tag is None else tag + s, w)
            put("mp3 old tag.mp3", s + b"TAG" + b"\xFF" * 125, "ID3v1 tag full of 0xFF")
        ok, big = comments(vorbis(t)), 0xFFFFFFFF
        for n, blocks, w in [
                ("vendor past the end", [(4, struct.pack("<I", big) + b"abc")], "vendor text says 4 GB"), ("4 billion comments", [(4, comments(vorbis(t), big))], "comment count with every bit set"),
                ("comment past the end", [(4, comments([]).replace(b"\0\0\0\0", b"\1\0\0\0") + struct.pack("<I", big) + b"TITLE=x")], "comment says 4 GB"), ("comment without =", [(4, comments([b"TITLE", b"=", b"", b"=x", b"TITLE="]))], "comments without a name or value"),
                ("bad UTF-8", [(4, comments([b"TITLE=\xFF\xFE\xC3", b"ARTIST=\xF0\x9F"]))], "bytes that aren't UTF-8"), ("3000 comments", [(4, comments([b"X%d=y" % i for i in range(3000)] + vorbis(t)))], "3000 comments before the title"),
                ("70000 letters", [(4, comments([b"TITLE=" + long.encode()]))], "very long title"), ("block past the end", [(4, ok, 0xFFFFFF)], "comment block says 16 MB"),
                ("broken picture", [(4, ok), (6, struct.pack(">II", 3, big) + b"image/jpeg")], "picture text says 4 GB"), ("picture 65535 wide", [(4, ok), (6, struct.pack(">II", 3, 10) + b"image/jpeg" + struct.pack(">IIIIII", 0, 65535, 65535, 24, 0, 100) + art[-100:])], "huge picture in 100 bytes"),
                ("seek table of nonsense", [(3, b"\xFE" * 18 * 50), (4, ok)], "seek points far past the end"), ("unknown blocks", [(77, b"?" * 99)] * 40 + [(4, ok)], "40 blocks of an unknown type")]:
            put("flac %s.flac" % n, flac(self.info, self.frames, *blocks), w)
        put("flac no last block.flac", flac(self.info, self.frames, (4, ok), last=False), "no block is marked as the last")
        put("flac no info.flac", b"fLaC\x84" + len(ok).to_bytes(3, "big") + ok + self.frames, "STREAMINFO missing")
        for n, info, w in [("rate 0", bytes(self.info[:10]) + b"\0\0\x02" + self.info[13:], "0 Hz"), ("block size 0", b"\0\0\0\0" + self.info[4:], "blocks of 0 samples"),
                           ("8 channels", self.info[:12] + bytes([self.info[12] | 0x0E]) + self.info[13:], "8 channels in the header, 2 in the frames"), ("endless", self.info[:13] + b"\xFF" * 5 + self.info[18:], "68 billion samples")]:
            put("flac %s.flac" % n, flac(info, self.frames, (4, ok)), w)
        data = (b"data", self.pcm)
        for n, f, w in [("0 channels", fmt(channels=0, align=4), ""), ("0 Hz", fmt(rate=0), ""), ("0 bits", fmt(bits=0, align=4), ""), ("alignment 0", fmt(align=0), ""), ("65535 channels", fmt(channels=65535, align=4), ""),
                        ("4 GHz", fmt(rate=0xFFFFFFFF), "sample rate with every bit set"), ("7 bits", fmt(bits=7, align=4), ""), ("codec 0x7777", fmt(tag=0x7777), "a codec that doesn't exist"), ("short fmt", (b"fmt ", b"\1\0\2\0"), "format of 4 bytes")]:
            put("wav %s.wav" % n, riff(f, data), w or "says " + n)
        head = riff(fmt())
        for n, d, w in [("data size 0", head + b"data\0\0\0\0" + self.pcm, "data says 0 bytes, as an interrupted recorder leaves it"), ("data size 4 GB", head + b"data\xFF\xFF\xFF\xFF" + self.pcm, "data says 4 GB"),
                        ("no data", head, "no sound at all"), ("data before fmt", riff(data, fmt()), "blocks in the wrong order"), ("LIST past the end", head + b"LIST\xFF\xFF\xFF\x7FINFO" + self.pcm, "text block says 2 GB"),
                        ("odd block", b"RIFF\0\0\0\0WAVEjunk\3\0\0\0abc" + riff(fmt(), data)[12:], "odd block without its padding byte"), ("zeros", head + b"\0" * 400000, "zeros where blocks should be"),
                        ("2000 blocks", riff(fmt(), *[(b"junk", b"")] * 2000, data), "2000 empty blocks before the sound"), ("odd data", riff(fmt(), (b"data", self.pcm[:40001])), "ends in the middle of a sample")]:
            put("wav %s.wav" % n, d, w)

    def cut(self):
        t = self.tags(1, self.rnd)
        for ext in ("mp3", "flac", "wav", "m4a", "ogg", "opus"):
            s = None if ext in self.missing else self.song(ext, t)
            if s:
                for n in (0, 1, 3, 11, 43, 511, 512, 513, len(s) // 2, len(s) - 1):
                    self.put("cut", "Cut off/%s after %06d.%s" % (ext, n, ext), s[:n], "ends after %d of %d bytes" % (n, len(s)))
                hole = bytearray(s)
                hole[len(s) // 2:len(s) // 2 + 4096] = b"\0" * len(hole[len(s) // 2:len(s) // 2 + 4096])
                self.put("cut", "Cut off/%s hole.%s" % (ext, ext), bytes(hole), "4 kB of zeros in the middle")
                noise = bytearray(s)
                for _ in range(40):
                    noise[self.rnd.randrange(len(s) // 4, len(s))] ^= 1 << self.rnd.randrange(8)
                self.put("cut", "Cut off/%s noise.%s" % (ext, ext), bytes(noise), "40 wrong bits")

    def wrong(self):
        t, noise = self.tags(1, self.rnd), self.rnd.randbytes(60000)
        for ext in ("mp3", "flac", "wav", "m4a", "ogg", "opus", "ape", "dsf", "dff", "aiff", "wma", "aac"):
            self.put("wrong", "Wrong/noise.%s" % ext, noise, "random bytes")
            self.put("wrong", "Wrong/text.%s" % ext, b"This is not a song.\n" * 100, "text")
            self.put("wrong", "Wrong/wav inside.%s" % ext, self.song("wav", t), "a WAV")
        self.put("wrong", "Wrong/flac inside.wav", self.song("flac", t), "a FLAC")
        self.put("wrong", "Wrong/FF.mp3", b"\xFF" * 60000, "looks like the start of a frame everywhere")
        self.put("wrong", "Wrong/list.m3u", b"#EXTM3U\n../../../../x.mp3\n\\\\server\\a.mp3\nhttp://example.invalid/a.mp3\nlist.m3u\n" + b"y" * 9000 + b"\nwav inside.wav\n\n\0\0", "a playlist with itself, missing songs and a long line")
        self.put("wrong", "Wrong/noise.m3u8", noise, "random bytes")
        self.put("wrong", "Wrong/noise.cue", noise, "random bytes")
        self.put("wrong", "Wrong/wav inside.lrc", b"[99:99.99]a\n[-1:0]b\n[" + b"9" * 5000 + b"]\n[00:01.00", "broken song text")
        self.put("wrong", "Wrong/cover.jpg", noise, "random bytes")

    def deep(self):
        t = self.tags(1, self.rnd)
        for d in range(1, 15):
            self.put("deep", "Deep/" + "/".join("%d down" % i for i in range(1, d + 1)) + "/song.wav", self.short, "%d folders down" % (d + 1))
        self.put("deep", "Deep/folder.mp3/song.wav", self.song("wav", t), "a folder named like a song")
        self.put("deep", "Deep/" + "/".join(["long folder name " * 14] * 3).replace(" /", "/").rstrip() + "/song.wav", self.short, "a path of over 700 characters")
        for i in range(400):
            self.put("deep", "Deep/Many/%03d.wav" % i, self.short if i % 40 == 0 else b"", "one of 400 in a folder")
        for n in range(60):
            os.makedirs(os.path.join(self.a.dir, "Deep", "Empty", "%02d" % n), exist_ok=True)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("dir")
    p.add_argument("--songs", type=int, default=300, help="healthy songs (default 300)")
    p.add_argument("--seconds", type=float, default=2, help="how long a song is (default 2)")
    p.add_argument("--seed", type=int, default=1, help="another number, another library (default 1)")
    p.add_argument("--only", default=",".join(GROUPS), metavar="GROUPS", help="only these, such as names,tags")
    p.add_argument("--skip", default="", metavar="GROUPS", help="all but these")
    p.add_argument("--list", metavar="FILE", help="write what is wrong with each file, one per line")
    a = p.parse_args()
    only, skip = ([g for g in v.split(",") if g] for v in (a.only, a.skip))
    for g in only + skip:
        if g not in GROUPS:
            p.error("no group %s; there are %s" % (g, ", ".join(GROUPS)))
    if a.songs < 0 or not 0.5 <= a.seconds <= 600:
        p.error("--songs from 0, --seconds from 0.5 to 600")
    if os.path.exists(a.dir) and (not os.path.isdir(a.dir) or os.listdir(a.dir)):
        p.error("%s is there already and not an empty folder" % a.dir)
    os.makedirs(a.dir, exist_ok=True)
    lib = Library(a)
    for g in GROUPS:
        lib.rnd.seed("%d %s" % (a.seed, g))       # a group is the same with and without the others
        if g in only and g not in skip:
            getattr(lib, "damaged_tags" if g == "tags" else g)()
    if a.list:
        with open(a.list, "w", encoding="utf-8") as f:
            f.writelines("%-6s %9d  %s  -- %s\n" % (g, n, path, what) for g, path, n, what in lib.made)
    print("%s: %d files, %.0f MB (%s)" % (a.dir, len(lib.made), sum(m[2] for m in lib.made) / 1e6, ", ".join(
        "%s %d" % (g, sum(m[0] == g for m in lib.made)) for g in GROUPS if any(m[0] == g for m in lib.made))))
    if lib.missing:
        print("left out, no encoder: %s (install lame or ffmpeg)" % ", ".join(lib.missing))


if __name__ == "__main__":
    try:
        main()
    except OSError as e:
        sys.exit("testlibrary: %s" % e)
