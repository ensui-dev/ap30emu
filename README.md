<!-- SPDX-License-Identifier: MIT -->
<!-- Copyright (c) the ap30emu contributors -->
# ap30emu

An emulator for the Hidizs AP30 (Rockchip RKNanoD: two Cortex-M3 cores, 296×240 panel on an
i8080 bus, SD/MMC storage, I2S DAC). It runs RKnanoFW images: MUNIX test images and, from
the user's own copy, the official firmware. A graphical window renders the display (with an
optional overlay of the glass's rounded-corner cut-off) and maps host keys to the AP30's
inputs; a headless mode runs scripted, for automated checks.

Documentation: **https://ap30emu.ensui.dev** (source: [ensui-dev/ap30emu-docs](https://github.com/ensui-dev/ap30emu-docs)).
Related: [MUNIX](https://github.com/ensui-dev/munix), the free firmware whose test images this emulator runs, and
the public AP30 documentation [hidizs-ap30-docs](https://ap30.ensui.dev).

Status: **in development**, steps a-h of [docs/architecture.md](docs/architecture.md) § 10 done.
* Modelled: both Cortex-M3 cores (interpreter, and JITs for x86-64 and ARM64 hosts), exception model and NVIC, the boot loader's
  hand-off, CRU / GRF / PMU, TIMER, WDT, GPIO, UART (to the log), SAR-ADC, PWM, the VOP and the panel controller
  (with the device's tearing), DMAC1 / DMAC2, PLL and clock changes, core B with PD_HIGH and the mailbox, core B's
  IMDCT36 / SYNTH / HIFIACC (FLAC, ALAC, APE) accelerators, the SD/MMC hosts with the internal SD-NAND and a microSD card
  built from a host folder, I2C with the RTC and the CS43198 DAC, the ACODEC PLL, I2S1 out (to a WAV file or the
  window's sound) and I2S0 in, inputs, an SDL3 window.
* MUNIX test images from T0 to T23 and M2 to M13A, and MUNIX's player preset, have checks (`make check`), several
  against values measured on a device (M4's frame times within 0.1 %, the panel's tear drift within 10 %, M7B's
  176.4 kHz running 0.68 % fast as on the device).
* Official firmware, from your own copy: V1.8.3, V1.7.8, the factory 5.0.0 and the July 0.0.0 build boot to their
  UI, keep their settings (`--persist`) and play WAV, FLAC, ALAC, APE, MP3, AAC and Ogg Vorbis from microSD; FLAC,
  ALAC and APE (all compression levels) decode bit-exact, V1.8.3's gapless FLAC joins sample for sample
  (`make check-official`).
* USB File Transfer: with `--usb pc`, plugging the cable in (F5, `vbus on`) connects the player to a built-in PC that
  enumerates it and reads both drives (internal volume and microSD) the way a computer does; the stock firmware shows
  its USB Mode menu and connected screen. `--usbip PORT` connects a real computer instead: attach the player with
  USB/IP (`usbip attach -r 127.0.0.1 -b 1-1` on Linux) and its two drives appear as disks.
* USB audio mode: the PC finds the player's USB audio chip, as on the device, and with `--usb-audio FILE.wav` plays a
  48 kHz file through it. A real computer can't use the chip over USB/IP yet.
* Bluetooth: `--bluetooth "My headphones"` puts headphones in reach of the player's Bluetooth module (repeatable, up to
  6). They can be found, connected and disconnected, and their buttons pressed (`bluetooth next` in an input script).
  The sound isn't encoded: what they would play is the player's normal output. The module's timing is assumed, not measured.
* Window audio can stutter in heavy phases on a slow host; headless output, including `--wav`, is exact regardless of
  speed.

Not affiliated with Hidizs or Rockchip. No firmware is included: official images are your own copy.

## Download

Ready-made builds are on the [releases page](https://github.com/ensui-dev/ap30emu/releases): one file, nothing to
install (SDL3 is built in). Check a download against `SHA256SUMS` from the same release.

| System | File | Notes |
|---|---|---|
| Linux x86-64 / AArch64 | `ap30emu-VERSION-linux-ARCH.tar.gz` | glibc 2.35 or newer (Ubuntu 22.04, Debian 12, Fedora 36 and later); X11 or Wayland |
| macOS 11 or newer | `ap30emu-VERSION-macos-universal.tar.gz` | Apple silicon and Intel. Not signed: the first time, right-click → Open, or `xattr -d com.apple.quarantine ap30emu` |
| Windows 10 / 11 x86-64 | `ap30emu-VERSION-windows-x86_64.zip` | Not signed: SmartScreen may ask once (More info → Run anyway). Run it from a terminal: it prints its log there |

The JIT runs on every release build: Linux (x86-64 and AArch64), Macs (Intel and Apple silicon) and Windows x86-64.
On Windows, file and folder names outside ASCII (`--sd-dir`) need Windows 10 version 1903 or later, which runs the
emulator in UTF-8. `ap30emu --version` prints the version.

## Build and run
```
make                         # build/ap30emu (C11; the window and sound need SDL3, else headless only)
make test                    # CPU program tests (needs arm-none-eabi binutils) and tool tests
make check MUNIX=../munix    # run the built MUNIX test images headless and check their results
build/ap30emu IMAGE.IMG                        # window (SDL3), real time
build/ap30emu HIFIYF18.IMG --persist ~/.local/share/ap30emu   # official firmware; keep its writes between runs
build/ap30emu IMAGE.IMG --headless --until 30s [--dump-frame 4s:out.png] [--gpio-trace FILE] [--strict]
python3 -I tools/blinktrace.py FILE    # decode a MUNIX blink code from a GPIO trace
```

## Inputs
Default keys: arrows = D-pad, X = A, Z = B, Tab = Function (left pill), Space = Play (right pill), P or W = Power
(wheel push), PageUp / PageDown or the mouse wheel = volume wheel; F5 USB power, F6 / F7 3.5 mm / 4.4 mm plug,
F8 microSD; F1 help, F2 glass mask (rounded corners, radius 60 px), F3 outline lines (measured edge and the 62 px
layout circle), F4 status line, C is the computer fast enough, F9 pause, F12 screenshot, R record a GIF, S save what was pressed as a script that repeats the run (or `--record FILE`), F11 / F10 save / load state, Esc quit.
Drop an image on the window to restart with it (same options), or a `.state` file to load it.

Bindings and start-up settings come from one file: `--config FILE`, else `ap30emu.toml` in the current directory, else
`~/.config/ap30emu/config.toml` (`$XDG_CONFIG_HOME/ap30emu` if set; Windows: `%APPDATA%\ap30emu\config.toml`); `ap30emu --print-config > ap30emu.toml` writes the defaults
to edit (`[keys]` action = ["SDL key name", ...], `[window]`, `[board]`). Command-line options override the file.

Headless runs take a timed input script (`--input FILE`), one command per line, times from the start of the run:
```
1.5s press a          # keys: right up left down function play b a power
1.9s release a
2s   tap play 300ms   # press + release (default 100 ms)
3s   wheel +5         # volume wheel steps, + = the firmware's "volume up" (`wheel +5 200ms`: 200 ms per detent)
4s   vbus on          # also headphone_35 / headphone_44 / microsd on|off; microsd hang|ok: the card stops answering
4s   set storage.microsd.read_hs x5 # change a timing from here on; --list-timings names them
4s   microsd write_pause 95ms   # the next write to the card takes that long; internal write_pause: the internal flash
4s   microsd bad_crc 3   # the next 3 blocks read from the card arrive damaged; microsd no_start 3: do not arrive
6s   microsd swap     # with the slot empty: the --second-microsd card is the next one put in
8s   bluetooth next   # a button on the headphones: play, next, previous; on / off switches them
8s   bluetooth send CV1   # the Bluetooth module sends these bytes; \xNN for unprintable ones
5s   battery 3300 60s # battery voltage in mV: now, or a linear change over a time
7s   reset            # a system reset, as the watchdog's: RAM is kept
8s   power_cut        # the supply fails and comes back: RAM is lost
9s   dump out.png     # panel picture
10s  quit
```
Or wait for what the firmware does; the last word is the limit, and missing it ends the run with exit status 7:
```
wait uart "ready" 5s      # a text on a UART; also: wait lit 2s, wait dark 90s, wait sound 5s, wait silence 1s 300s
+200ms tap a              # after a wait, times count from its end
wait change 1s            # the picture changes; wait still 500ms 5s: it stays the same for 500 ms
wait screen menu.png 5s   # it is this one (transparent pixels don't count)
```
`--expect-text TEXT` and `--fail-text TEXT` judge a run by what the UARTs send, `--expect "sound.gaps == 0"` by its
figures (also exit status 7; `--expect list`), and `--report FILE` writes all figures as JSON.
`tools/experiment.py` runs a firmware many times with other timings and finds where it breaks.
`tools/testlibrary.py DIR` makes a card folder full of odd and damaged songs for it.
A run ends (exit status 6) when the firmware powers the player off, unless the script presses Power or connects USB power
later: that starts the player again, as on the device.

Model notes: a wheel step is one detent (each phase changes once, as measured; up B then A, down A then B), 20 ms per detent like a quick flick (12 detents per turn on the device), or slower from a script; no contact bounce; the 3.5 mm plug sets
GPIO0_13 to 1 and the 4.4 mm plug changes no input (as measured on a device; how the AP30 detects it is open); the peripheral bit-band alias
is modelled as wired, which is not yet tested on the device.

Hardware warnings: whatever corrupts or hangs on the real device (VOP reconfigured with words queued, a command
in a split mode, a read right after a command followed by more stores, PD_HIGH off while core B runs, ...) is
reported as `HARDWARE:` in the log and listed at exit; `--strict` makes the first one fatal.
Developer-only: `tests/diff_unicorn.py` compares random instructions, and with `--seq K` whole sequences run
through the production run loop, against Unicorn (install it in a local `.venv`, see the script);
`tests/jit_loops.py [LOOPS [SEED]]` compares the JIT with the interpreter on random loops, cycles included;
`tests/fuzz_firmware.py` runs firmware that misbehaves (random register accesses, damaged images), best on a build with
the address and undefined-behaviour sanitizers;
`tests/bench.py` measures interpreter speed (MIPS), `tests/bench_ir.py` its cost in host instructions per emulated
instruction (valgrind; deterministic); `tools/icount.c` counts the host instructions of any run with the CPU's
counter (Linux; deterministic, native speed). See [docs/architecture.md](docs/architecture.md).

## Audio
`--wav FILE` records the DAC output (32-bit float stereo at the I2S rate; a rate change starts `FILE-2.wav`, ...);
`--i2s-wav FILE` records the samples as the firmware sends them to the DAC, before its volume (32-bit integer);
`tools/compare_sound.py A.wav B.wav` compares two such recordings sample by sample;
the window plays the DAC output through SDL3 (`--no-audio` to turn it off). The DAC model applies its digital volume, the
full-scale setting and the mute line (GPIO2_1); filters, Class H and the amplifier are not modelled. The RTC
starts at the host's local time (`--rtc "2026-11-25 12:00:00"` to set it).

To play music with the official firmware: `--sd-dir ~/Music/some-album` (a FAT32 card holding a copy of the
folder tree, long names kept; nothing is copied into memory), then Files -> SD Card (confirm "Update Library?"
with a long press of A), select a file, long-press A. `--export-sd FILE` / `--export-emmc FILE` write the card or
the internal flash as the firmware left them, as sparse raw images (headless runs only).

To play from the internal storage instead, start the firmware once with `--persist DIR` (its first start formats that
storage), quit at the menu, then add `--internal-dir ~/Music/some-album` (216 MiB; Files -> the only entry). The
settings are taken over from the first run; the player saved there is not changed.

## Save states
F11 saves the whole machine (both cores, memory, devices, the panel, the DAC, the cards and what the firmware wrote
to them) to `ap30emu.state` (`--state FILE` for another file); F10 loads it. Headless: `--save-state T:FILE` saves
at emulated time T, `--load-state FILE` starts from a state, and all times (`--until`, `--dump-*`, the input
script) then count from it. A loaded run continues exactly as the run that saved it. A state belongs to one
emulator build, one image, the same cards (`--sd`, `--sd-dir`, `--microsd`, `--emmc`,
`--internal-dir`) and the same USB setting; a
mismatch is refused before anything changes. With `--usb pc` the computer is part of the state; with `--usbip` it
plugs the device in again after a load (a client can't be saved). Boot once to a menu or into a track, save, and start there every time.

## Storage
The internal flash (SD-NAND, 983 040 sectors) is built from the image unless `--emmc DUMP` gives a raw dump: IDB
tag sectors, the image in both firmware slots, an empty settings partition (the firmware starts from factory
defaults and formats the user volume on its first boot), and an MBR + FAT32 user volume. The microSD card is
`--sd IMAGE` or a blank 1 GiB FAT32 card (with `--microsd` / F8). Writes land in a copy-on-write overlay; backing
files are opened read-only. `--persist DIR` saves the overlays as `DIR/internal.cow` and `DIR/microsd-<card>.cow` (one per card) and
loads them next time (DIR is made if it's missing); an overlay saved for a different base (other image, dump or emulator layout) is refused.
A write to the boot area (physical sectors below 0x2000) raises a hardware warning: on the device it would
destroy the loader and the recovery path.

Debugging: `--gdb 1234 --gdb-wait`, then `arm-none-eabi-gdb my.elf -ex 'target remote :1234'`: breakpoints, watchpoints and steps on both
cores; stopping doesn't change the run. `--symbols my.elf` puts function names behind the addresses in the log. `--profile FILE` samples where each core spends its (emulated) time; `--trace-pc ADDR[,ADDR]` (up to 32) logs registers, flags and ITSTATE whenever a core reaches an address;
`--watch ADDR[,ADDR]` logs every CPU or DMA store that changes a word, also through an alias such as core B's
HIGHRAM0 at address 0, and every CPU write to a device register at that address (both slow the emulator down).

## Contributing

Contributions are welcome, also without a player: [CONTRIBUTING.md](CONTRIBUTING.md) says where to start. Security problems go through
[SECURITY.md](SECURITY.md).

## Rules
* Licence: MIT (COPYING), compatible with GPL-2.0-only.
* Clean room: the emulator is written from the RKNanoD TRM, component data sheets and the
  AP30 hardware specifications; no vendor code, SDK files or firmware-derived data.
* No firmware, flash dumps or disk images in the repository. Official images are runtime
  input from the user's own copy; backing files are never written (copy-on-write overlays).
