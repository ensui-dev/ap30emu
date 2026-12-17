<!-- SPDX-License-Identifier: MIT -->
<!-- Copyright (c) the ap30emu contributors -->
# Contributing

Thanks for helping. A few rules keep the emulator free and its results trustworthy.

## Clean room
* Model hardware from public sources: the RKNanoD TRM, component data sheets, the AP30 hardware specifications
  kept with [MUNIX](https://github.com/ensui-dev/munix) and the public AP30 documentation
  ([hidizs-ap30-docs](https://ap30.ensui.dev)), and from behaviour you can observe (traces, logs, device
  measurements).
* No vendor code, SDK files or code taken from disassembled or decompiled firmware. No firmware-specific hacks in
  the peripheral models: if the official firmware misbehaves, find the hardware behaviour that explains it.
* Say where a fact comes from in the comment next to it (TRM chapter, data-sheet section, specification page,
  "measured on a device", or "inferred from emulation" until a device confirms it).

## Never in the repository
Firmware images, flash dumps, disk images, frame dumps, audio captures or anything else taken from a device.
Tests that need an official image take it as an argument and skip when it is absent; they never print or store
its content.

## Changes
* Keep `make test` green; run `make check MUNIX=...` and, if you have an image, `make check-official IMAGE=...`
  for changes that touch timing, storage or audio.
* A device fact the emulator now relies on goes into `docs/architecture.md` § Status notes.
* Sign off your commits (`git commit -s`): the [Developer Certificate of Origin](https://developercertificate.org/)
  applies. Contributions are under the MIT licence (`COPYING`).
