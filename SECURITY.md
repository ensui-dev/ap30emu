<!-- SPDX-License-Identifier: MIT -->
<!-- Copyright (c) the ap30emu contributors -->
# Security

ap30emu runs firmware you may not trust, on your computer. What happens inside the emulated player is the firmware's business. It must not get out.

## Report a problem

**Privately:** on GitHub, this repository's **Security** tab, then **Report a vulnerability**. Only the maintainers see it. Use it when somebody could be harmed before there
is a fix, or when you're unsure. An ordinary issue is fine for anything else.

Please write the version (`ap30emu --version`) and your system, what an attacker needs, what they get, and the smallest file or program that shows it. Official
firmware images, dumps of a player and personal data don't belong in a report.

## What counts

* A firmware image, ELF file, card or flash image, loader, saved state, input script or configuration file that runs code on your computer, or reads or writes files it shouldn't.
* Firmware in the emulator that reads or changes the emulator's own memory. This includes faults in the two compilers (`src/cpu/jit_*.c`), which write machine code.
* Writes to a file that is documented as opened read-only: firmware, `--sd`, `--emmc`, a folder given with `--sd-dir`.
* A way in through the network ports of `--gdb` and `--usbip` that goes beyond what these protocols are for.
* The release archives or the automatic build containing something that isn't from the source.

**What doesn't:**
* A harmful image that only harms the emulated player, and an emulator that hangs or ends with an error because of one. That is an ordinary bug.
* Anybody who can reach the port of `--gdb` or `--usbip` can control the emulated player. Neither has a password. Both listen on `127.0.0.1` unless you give an address: give one only in a
  network you trust.
* Faults in the manufacturer's firmware. [hidizs-ap30-docs](https://github.com/ensui-dev/hidizs-ap30-docs) takes reports about them.

## What happens next

* We aim to answer within **7 days** and to tell you what we plan.
* We fix it on `main` and in the next release. Older releases don't get fixes of their own.
* The problem is published with its fix, in `CHANGELOG.md` and as an advisory on GitHub, with your name if you want it. If a fix takes longer than **90 days**, we
  describe the problem without it, and tell you before.

This is a volunteer project. There is no reward for reports except thanks.

## Until it has been looked at from outside

Nobody has reviewed ap30emu's security independently. If you don't trust a file at all, run the emulator as a user without rights to your data, or in a virtual machine.
