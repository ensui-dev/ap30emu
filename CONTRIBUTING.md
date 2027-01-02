<!-- SPDX-License-Identifier: MIT -->
<!-- Copyright (c) the ap30emu contributors -->
# Contributing to ap30emu

Contributions are welcome: code, tests, measurements on a player, documentation, bug reports. You don't need an AP30 for most of it, and you don't
need to have written an emulator before.

* Conduct: [CODE_OF_CONDUCT.md](CODE_OF_CONDUCT.md). Security problems: [SECURITY.md](SECURITY.md).
* Questions: open an issue. If the documentation should have answered it, that is a bug in the documentation.
* The documentation has its own repository: [ap30emu-docs](https://github.com/ensui-dev/ap30emu-docs).

## Where to start

| You have | You could |
|---|---|
| a computer | add a test for an instruction or a peripheral, improve an error message, try the emulator on your system and report what goes wrong |
| firmware of your own for the AP30 | run it, and report where the emulator and the player differ |
| an AP30 | compare a run with your player: [How accurate is it?](https://ap30emu.ensui.dev/validation/accuracy) lists the known gaps |
| measuring instruments | see the end of the same page for what would help most |
| time for something larger | take an item from the [roadmap](https://ap30emu.ensui.dev/project/roadmap) |

Issues labelled `good first issue` are small and described in full. For anything bigger than a bug fix, **open an issue before you write the code**, so
that nobody does work twice or in a direction that doesn't fit.

## Your first change

1. Fork the repository and make a branch.
2. Install a C compiler, GNU make, Python 3 and the `arm-none-eabi` tools ([Building](https://ap30emu.ensui.dev/guide/building) has the packages). On Ubuntu:
   `sudo apt-get install build-essential pkg-config binutils-arm-none-eabi gcc-arm-none-eabi`
3. `make HEADLESS=1`, then `make HEADLESS=1 test`. Both have to work before you change anything. Tests that need a file you don't have are skipped.
4. Make the change, with a test in `tests/` that fails without it.
5. Add a line to `CHANGELOG.md` under *Unreleased* if a user can notice it.
6. `git commit -s` and open a pull request.

`src/cpu/` has the two cores, `src/soc/` the chip's blocks, `src/board/` and `src/storage/` what is around them, `src/front/` the window and input scripts. How it fits
together: [How the emulator works](https://ap30emu.ensui.dev/emulation/).

## What a pull request needs

* One subject. Unrelated clean-ups go into their own.
* `make test` passes. The automatic check runs it on x86-64 and ARM64.
* A source for every hardware fact (next section).
* The same instruction counts with the compiled and the interpreted mode (`--no-jit`), if it changes the processor. Both compilers (`jit_x64.c`, `jit_arm64.c`) get
  the change; if you can only try one, say so.
* `make check MUNIX=...` if it changes timing, storage or sound, and `make check-official IMAGE=...` if you have an official image. Without them, say so: we run both before a merge.

**You don't need to have tried it on a player.** Say what you did try.

What happens next: somebody reads it, asks or suggests changes, and merges it or says why not. This is done in spare time. If you have heard nothing
for two weeks, a reminder is welcome. Your name stays on your commits.

## Clean room

* Model hardware from public sources: the RKNanoD TRM, component data sheets, the AP30 hardware specifications
  kept with [MUNIX](https://github.com/ensui-dev/munix) and the public AP30 documentation
  ([hidizs-ap30-docs](https://ap30.ensui.dev)), and from behaviour you can observe (traces, logs, device
  measurements).
* No vendor code, SDK files or code taken from disassembled or decompiled firmware. No firmware-specific hacks in
  the peripheral models: if the official firmware misbehaves, find the hardware behaviour that explains it.
* Say where a fact comes from in the comment next to it (TRM chapter, data-sheet section, specification page,
  "measured on a device", "fitted", or "inferred" until a device confirms it). A default that is a guess is called one.

## Never in the repository, an issue or a log

Firmware images, flash dumps, disk images, frame dumps, audio captures or anything else taken from a device. Serial numbers, card and chip IDs, Bluetooth addresses.
Tests that need an official image take it as an argument and skip when it is absent; they never print or store
its content.

## Sign-off and licence

Sign off your commits (`git commit -s`), with your name or a stable pseudonym: the [Developer Certificate of Origin](https://developercertificate.org/)
applies. Contributions are under the MIT licence (`COPYING`), and there is no contributor agreement. New files start with
`SPDX-License-Identifier: MIT` and `Copyright (c) the ap30emu contributors`.
