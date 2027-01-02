<!-- SPDX-License-Identifier: MIT -->
<!-- Copyright (c) the ap30emu contributors -->
# Changelog

Versions follow [Semantic Versioning](https://semver.org/). A tag `vX.Y.Z` builds and publishes the release; its
notes are the section of that version below. Until 1.0.0, a minor version may change options and behaviour.

## [Unreleased]

### Changed

* **Jumps and returns cost what they do on an AP30.** Table jumps (TBB, TBH), loads into the PC, returns with POP and, at 48 MHz, 32-bit conditional branches that aren't taken were too
  cheap, by 0.5 to 5 cycles each. At 200 MHz such a branch fetches its target for nothing if the RAM bank is idle. PUSH and POP in the RAM bank the code runs from take longer too. Measured one by one on a player. An app in MUNIX's virtual machine, which wasn't used for
  the fit, now takes 97 % of the player's time at 50 MHz, not 87 %, and 96 % at 200 MHz, not 91 %. Saved states of earlier versions can't be loaded.
* **Loads and stores cost more next to instruction fetches**, as on an AP30 at 200 MHz. A load from another RAM bank takes the fetch side a cycle, and the bank the code runs from
  idles around a row of loads (2 cycles before, 1 after) and after a store. MUNIX T44's JPEG block, which wasn't used for the fit, is now 1.5 % quicker than on the player at 200 MHz, not
  5.7 %. Firmware gets a little less done in the same time. Saved states of earlier versions can't be loaded.
* **The microSD card reads written places more slowly**, as the measured card does: 185 µs more for a read command that starts where something was once written, and 370 µs on top
  before the first cluster (boot area and FAT). Songs therefore load a little more slowly than before. New timings `storage.microsd.read_written` and `storage.microsd.read_written_low`;
  0 for both gives the old card. Saved states of earlier versions can't be loaded.
* **Reading over USB takes about as long as on an AP30** with `--usb pc` and `--usbip`: a PC that got no packet asks again after 24 µs (new timing `usb.pc_retry`), not 2. Fitted to
  one laptop's recorded transfers (reads of 4 to 120 KiB from the internal storage, within 8 %); MUNIX M13a's rate, not used for that, comes out right too. Other computers may differ.
* **A SYSRESETREQ leaves every block as it was**, and core B and the DMA run on over it (MUNIX T39). They were reset. Firmware that restarts itself has to stop them first. As
  before, the watchdog's and the clock unit's reset clear all but the GRF and the GPIOs; `--warm-reset clean` clears everything.
* **Stores right after a change of the APB divider are lost** (MUNIX T39): in the I2C controllers for 2 µs (new timing `clock.apb_settle`), elsewhere the next one, if the system
  clock changed just before and no DSB comes between. New hardware warning `store-after-divider`. From 8 to 1 (MUNIX T45) it is the
  next one only: in the GRF always, elsewhere if the system clock changed just before, and a DSB saves the I2C controllers' alone. From 2 to 1 at 24 MHz nothing is lost. Coming from the PLL with a divider of 2 or 4
  isn't measured and loses nothing here.
* **Core B's times follow a measurement** (MUNIX T45): its reads from the slow bus (APB) end on a tick of that bus, and a store to the RAM its code runs from costs a cycle more.
  19 of 20 loop times are now within 0.3 % of the player's with core A asleep; the last is 9 % too short. With both cores reading the same bus at once core B is still too fast. Saved states of earlier versions can't be loaded.
* microSD reads follow a second measurement of the same card (MUNIX T42). It keeps the last two 2 MiB parts ready, not four. Waking up takes 386 µs instead of 365, after 4.5 ms
  without work instead of 5. Each read is 22 µs quicker, unless it comes within 34 µs of the last data: new timing `storage.microsd.read_again`. Saved states of earlier versions
  can't be loaded.
* **The USB controller can be a host**: it takes its role from the ID line, which the PHY only reads with GRF_UOC_CON2 bit 3 set (MUNIX T40). With the bit clear, no computer sees
  the player, and neither does it see the boot loader after a restart, as every reset but a power cut keeps the bit. New hardware warnings `usb-host-role` and `loader-usb-role`.
* Registers of the USB PHY and GRF_UOC_CON2 start with the values an AP30's firmware finds after a power cut (MUNIX T40), which differ from the TRM's in four places.
* A watchdog that was on runs on over a SYSRESETREQ (MUNIX T40), so it can reset what starts next, the boot loader's USB mode included. It was stopped.
* The watchdog's registers have the values after a reset that an AP30 shows (WDT_CR 0x0A, counter 0xFFFF; MUNIX T40), and its counter goes on at the new speed after a clock
  change instead of starting its period again.
* The watchdog's reset keeps the GRF and the GPIOs, as the clock unit's does, and no longer starts everything from its reset values (MUNIX T40).
* Pulling the USB cable as on an AP30 (MUNIX M13a, one pull): the chip sees USB power for another 36 ms (`usb.vbus_fall`), and neither a suspend nor a session-end
  interrupt comes. Up to 0.5.0 the power went at once, with both interrupts; `--set usb.vbus_fall=0 --set usb.pull_suspend=3ms` is close to that.
* The warning `loader-usb-off` (the PHY suspended from the GRF) comes after the clock unit's and the watchdog's reset too, and with `--loader` (MUNIX T40, inferred).
* With `--emmc` and a loader, a warning says when the dump holds another firmware than the one on the command line, as the dump's starts.
* The USB controller's DCTL and DSTS have an AP30's values after a reset of the block (MUNIX T40): DCTL 2, so a player isn't connected until its firmware says so.
* I2C takes an AP30's time (MUNIX T22: 164 us for a write to a DAC register, 204 for a read; up to 0.5.0 153 and 213). Each phase has its own (MUNIX T43: START, bytes, STOP and the
  second START of a read, within about 1 us at 375 and 100 kHz), the clock line's rise counts once it is longer than the divider's step (`i2c.scl_rise`), and a read without a register
  address sends the chip's address once, not twice (inferred from the time).
* I2C's receive-only mode (2) sends no address, whatever MRXADDR says (MUNIX T43). Without a chip that was addressed before, it reads FF and reports a success.
* Save states from before don't load.

### Added

* **Erasing works** (CMD32, 33 and 38) on the microSD card and the internal storage. The sectors lose their contents, where before the command was accepted and did nothing. They read
  as the card's SCR register says: 00 on the microSD card, FF on the internal storage. Wrong order, wrong range and a write-protected card give the SD specification's error bits. On the
  microSD card erased places are as quick to read as never-written ones; that is an assumption, not measured. Saved states of earlier versions can't be loaded.
* `--usb pc:read=LIST`: the built-in PC reads on from every disk in the sizes given, as a file copy does, and logs the rate and the time of each part. For comparing with a real computer.
* `storage.microsd.read_place`: more time for every microSD read command, as in the slower areas of a measured card (about 180 or 550 µs more; 0 by default).
* `tools/damagecard.py` damages the file system in a card image: cluster chains that loop or end too early, files that share clusters, folders that contain themselves, a broken
  boot sector, FAT or root folder; FAT32 and exFAT. Each damage has a file or folder of its own, so the others show whether the firmware carries on.
* With `--loader`, the boot ROM's time before the loader runs, 41 ms (MUNIX T38, T40): new timing `loader.boot_rom`.

### Fixed

* A timer started with a count of 0 never ends, as on an AP30 (MUNIX T43). It ended at once.
* Clearing a pending interrupt in the NVIC (ICPR) does nothing while its source still asks (ARM DUI 0552A, 4.2.9); it went away. With it, a watchdog warning that nobody acknowledged
  before a SYSRESETREQ comes again as soon as the next start enables it.
* GRF_PVTM_CON1 takes all 32 bits written to it; the upper half was taken for write enables (TRM).
* `--emmc` with a dump of another firmware started the image given, which then read the rest of itself from the dump's firmware: a mix of both. Now the image takes the slot's
  place for the run. With the same firmware in the dump, the slots start, updates in them (`--persist`) included.

## [0.5.0] - 2027-01-01

Measured times: the processor, both storages, the DAC, Bluetooth and the FLAC accelerator as on a real player. And the real boot loader can run.

In short, against 0.4.0:

* Divides and multiplies take as many cycles as on an AP30; loads, stores and interrupts come closer, with some still off by one to four cycles at 200 MHz.
* A microSD read of one sector takes 0.13 ms instead of 0.7 ms, and a write to the internal flash depends on its length and place. All of it comes from one player and one card.
* `--loader` runs a boot loader's own code, from a dump of your player or written by you.
* Core B's memory without power reads as 0 instead of hanging, as on the player.
* New warnings for mistakes when changing clocks, and for a DAC set to another sample rate than it gets.
* Firmware with tight timing may behave differently than in 0.4.0. Every time can be changed (`--list-timings`).
* Save states from 0.4.0 don't load; what `--persist` saved does.

### Added

* `--loader FILE` runs a boot loader's own code at every start, as the player does, instead of the built-in hand-off: a dump of your own player's loader
  area, or a loader you wrote. It sits in the emulated flash in five copies, and a damaged copy is passed over. With a player's loader, its serial output, its choice of
  the firmware slot, its restarts and its USB mode (Right held at the start, with USB power) come from its code. `flash` uses the one already there
  (`--emmc`, `--persist`), `[boot] loader` in the configuration sets it for every run. No loader comes with the emulator; without one nothing changes.
* Script line `hifiacc stall N [always]`: the N-th run of the audio accelerator HIFIACC since power-on gives no output and never ends.
* The serial flash controller (SFC), with no flash connected, as on the AP30. A boot loader that looks for one no longer waits in vain.
* Hardware warnings for clock changes: `pll-changed-in-use` (the PLL changed while the system runs from it), `pll-not-locked` (switched to it before it has locked) and
  `systick-old-reload-a` / `-b` (a core's SysTick still has the reload value for its old clock, three periods after the change).
* `--no-power hang`: core A's access to core B's memory or the mailbox hangs the bus while their power is off, as the emulator assumed until now.

### Changed

* **Processor times as measured on an AP30** (MUNIX T22): divides take 5 to 12 cycles by the length of the result, 32 x 32 multiply-accumulates 3, 5 or 7, a NOP
  right after a load nothing, an interrupt 2 cycles less than a system call, core B's single loads from the system memory 1 or 2 cycles more; loads and
  stores in the bank the code runs from share it more as the player's do.
* **The DAC's volume moves by 1 dB in 1 ms**, in 1.09 ms at 44.1 kHz, and goes on 35 ms after a stopped clock is back (MUNIX T22). It was 1.08 dB per ms at every rate.
  New timings `sound.dac_ramp` and `sound.dac_resume`.
* **Core B's memory and the mailbox without power** read as 0 and lose what is stored, and nothing hangs (MUNIX T35). An access with the power on and core B's clock off still hangs.
* The warning about a block without its bus clock names the clock gate. A load from such a block gives the old value, as measured.
* USB: the player learns that a packet was sent when it has left the cable, not as soon as it is written. Firmware that wasn't done with its own bookkeeping by then could
  send a packet twice.
* The built-in PC goes on when a device has no names to give, as a real one does.
* The built-in hand-off leaves the internal flash's clock on the crystal (CRU_CLKSEL7), as measured on an AP30 (MUNIX M6a).
* The Bluetooth module answers as measured on an AP30 (MUNIX T27, T37): ready after 1.3 s instead of 0.5 s, answers after 108 ms instead of 5 ms, in the real module's
  words (`CV13`, `CKKKCPOK`, `CKKKCYOK`, `CQSOK`), connected after 0.59 s, a search of 25.7 s. The headphones' play key sends `CPOK` and `CCOK` in turns, next `CBOK` and
  previous `CAOK` (they were the other way round).
  New timings `bluetooth.first` and `bluetooth.reconnect`; `bluetooth.scan` now counts from the start of the search.
* The internal flash is busy for 395 µs after a write command and 36 µs more for each sector, as measured (MUNIX T28). It was 755 µs whatever the length;
  `--internal-write-busy 755` gives that back.
* The internal flash pauses when it is written out of order: it tidies up a block of 256 KiB after about 34 sectors written there that didn't follow
  each other, for 125 ms and 52 ms more (MUNIX T28). `storage.internal.tidy_after=0` switches it off, and so does `--internal-write-busy`.
* microSD reads as measured on one card (MUNIX T38): 0.13 ms for a single sector instead of 0.7 ms, 255 µs more in a 2 MiB part not read lately and 365 µs more after
  a pause of 5 ms. New timings `storage.microsd.read_region`, `read_wake` and `read_wake_after`; `--sd-read-latency US` still sets one time for every read.
* A load or store right after the instruction that computed its address waits a cycle, on both cores (MUNIX T22, T38).
* The clock selectors have the manual's reset values, and the SAR-ADC shows its interrupt flag only with the interrupt enabled (MUNIX T38).
* The audio accelerator HIFIACC needs a core-B clock for each filter coefficient and sample (MUNIX M12a: core B's share with a 192 kHz FLAC of order 32 was 54 % on an AP30,
  42 % here before, 52 % now). It answered at once. New timing `accel.hifiacc`.
* I2S1's master clock divider CKR.MDIV 0 divides by 1, as the TRM's table says. It divided by 2, so a firmware that wrote 0 by mistake
  at 176.4 kHz played at the right speed here. New hardware warning `dac-wrong-rate`: 100 ms of sound while the DAC's sample-rate setting differs from LRCK.
* The USB PHY's control registers (GRF_USBPHY_CON0-8) have the TRM's reset values (they were 0).
* Watchdog: restarting the counter also clears a pending interrupt (TRM ch20); only reading WDT_EOI did.
* Save states from 0.4.0 don't load.

### Fixed

* Core B's SysTick went on counting while the core was held in reset.
* The UART's shadow registers (such as SFE, which switches the FIFOs on) had no effect.
* `tools/experiment.py` stopped with an error for factors of 10000 and more.

## [0.4.0] - 2027-01-01

Tools to find out why a firmware fails, and times and restarts as on a real player.

In short, against 0.3.0:

* Debugging with GDB on both cores, with function names in the log.
* Input scripts wait for a text, a picture or sound, and judge the run; a session in the window can be recorded and repeated exactly.
* Dozens of hardware faults to test drivers with, and `tools/experiment.py`, which searches for what makes a firmware fail.
* Every timing can be looked up and changed; writes, keys and the boot loader's serial line now take the time they take on an AP30.
* After a restart by the firmware, clocks, pins and timers stay as they were, as on the player. Firmware that relied on a clean start may fail now: it
  would on the player too.
* `C` in the window tells whether the computer is fast enough.
* Save states from 0.3.0 don't load; what `--persist` saved does.

### Added

* The cores' data watchpoints (DWT) and the DebugMonitor exception, as measured on an AP30 (MUNIX T32): four comparators for
  loads, stores or instructions, on ranges of up to 32 KiB. Firmware can use them to notice stores through a null pointer,
  which the chip itself ignores. Core B is taken to have the same unit. `--dwt off` gives a chip without it.
* The cores' breakpoint unit (FPB, 0xE0002000) and the ROM table that lists the debug units: firmware that writes to the unit
  no longer faults. Breakpoints raise DebugMonitor; remapping leads to addresses without memory on the AP30 and only gives a
  warning. Its eight comparators are inferred.
* `--rom-write stop` ends the run (exit 3) with the registers at the first store to the boot ROM, for any firmware.
* The player's timings are in one table. `--list-timings` prints them with how well each is known; `--set NAME=VALUE` changes one or
  a group (`--set storage.microsd.write=20ms`, `--set storage=x2`), `--timing` takes a preset (`ideal`, `slow-card`, `flash-pauses`),
  the configuration has a `[timing]` section, and `set` in an input script changes one during the run. A run that isn't on the
  AP30's timing says so in the log and in the window's title.
* Debugging with GDB: `--gdb PORT`, then `target remote :PORT`. Both cores as threads, breakpoints (in the boot ROM too), watchpoints that
  also see DMA, single steps, memory and registers, reset. `--gdb-wait` holds the player until GDB continues; `-s` and `-S` as in QEMU.
  Emulated time stands still while the cores are stopped, so a run with stops is the same run as one without.
* `--symbols FILE.elf` puts function names behind the code addresses in the log: `pc 0x03050502 <idle+0x6>`. Repeat it for core B and for
  modules, also ones that get their address when they are loaded. A name appears only while the memory really holds that function.
  `--trace-pc` and `--watch` then take names, and `--profile` logs the busiest functions.
* Input scripts can wait instead of guessing a time: for a text on a UART, a picture, any change of the picture, a still picture, the
  backlight, sound or silence (`wait uart "ready" 5s`, `wait screen menu.png 5s`), then go on relative to it (`+200ms tap a`). A wait that
  doesn't come true in its time ends the run with the new exit status 7. The log says how long each took, such as from a key to
  the changed picture.
* A session in the window can be repeated exactly: `S` saves everything pressed so far as an input script, `--record FILE` writes it as you
  go. Its first lines hold the command that plays it back, with the clock and settings of the run. Same instructions, same sound,
  also when the computer was too slow while recording.
* A run in figures: `--report FILE` writes gaps in the sound, the time from a key to the changed picture, both cores' load, storage
  use and more as JSON. `--expect "key.slowest < 100ms"` makes a run fail (exit status 7) when a figure is worse; `--expect list` shows them all.
* Input scripts, more faults to test drivers with: `irq dmac1 lose [N]` (interrupts that never arrive), `irq dmac1 late 5ms [N]` (they arrive later),
  `irq dmac1 raise` (one without a cause),
  `dmac1 3 stall [TIME]` (a transfer that doesn't end) and `i2c0 nak [N]` (a chip that doesn't answer).
* Input scripts: `dmac1 3 stuck [suspend|disable|both] [TIME]` makes a DMA channel run on when the firmware suspends or disables it, to test
  what a driver does then.
* `tools/experiment.py`: runs a firmware many times with other timings. `sweep` tries values, `limit` finds where it starts to fail and how much room the
  AP30 leaves, `suspects` slows each timing down in turn, `guesses` shows whether a result rests on a value nobody has measured.
* `--timing-report` logs at the end which of the player's timings a run used, how often and for how long, the guessed ones first. `--report` files hold the same.
* `--expect-text TEXT` and `--fail-text TEXT` make a run fail (exit status 7) when a UART never sends a text, or does.
* The log says so when a picture is taken, or a script presses a key, while the screen is dark.
* Is the computer fast enough? `C` in the window opens a panel: speed now and at its lowest, how fast it could go, how often it fell
  behind, gaps in the sound that come from the computer and not from the firmware, and changed timings. The status line turns red
  while it is too slow. `--host-report` logs the figures at the end, also without a window. The player's own times never depend on it.
* The window keeps up better on a slow computer, and has fewer gaps in the sound: it keeps 40 ms of sound in hand and follows the
  clock of the sound device (by at most 2 %; only what you hear, not the recordings).
* `--sd-write-busy US[+PER][:LONG:EVERY[:SEED]]` sets how long the microSD programs after a write command: a time, a part for
  each sector, and a longer pause for every EVERY-th write, or with SEED at random. `--internal-write-busy` takes the same.
* Input scripts: `microsd write_pause 95ms` and `internal write_pause 95ms` make the next write command take that long, once.
* `--install FILE` puts another firmware image over FW1 before the start, as an installation does. Settings and files on the
  internal flash stay, so an update over a used player (`--persist`, `--emmc`) can be tested.
* `tools/compare_sound.py A.wav B.wav` says whether two recorded runs sound the same, sample by sample, or where they first differ.
* `--dwt-delay` and `--late-bus-faults` set how many cycles behind a buffered store its watchpoint and its bus fault come.
* `tools/experiment.py faults` tries 42 hardware faults one after another at a chosen moment of a run (lost, late and false interrupts, stalled DMA channels,
  chips that don't answer, damaged card data) and shows in a table what still works.
* Input scripts, storage faults for the microSD card and the internal flash: `microsd unreadable next` (or sector numbers), `microsd read_fails 2`
  (works again after two attempts), `microsd write_fails` (the write is lost and
  the card reports it afterwards), `microsd read_only` (the card protects itself).
* `tools/experiment.py keys` presses random keys for as long as you like and looks for resets, a player that switched off and a picture that no longer changes. The same
  number gives the same keys. `--plugs` and `--faults` mix in headphones, USB power, the card and hardware faults. A script that fails
  is shortened to the lines it needs.
* `tools/testlibrary.py DIR` makes a music library that is hard on a player: 300 healthy songs and over 700 other files with odd names, damaged tags, songs that end
  too early, wrong contents and deep folders. All generated, the same every time.
* Worn keys: `--set input.key_bounce=5ms`, `input.key_noise=6` and `input.wheel_bounce=1ms` make contacts bounce and the key voltage unsteady. Off by default.
* `--bus-hang hold`: the watchdog doesn't end an access that hangs the bus, for a cautious test. By default it does, as before. The log no longer says that
  an AP30's watchdog doesn't end a mailbox access with PD_HIGH off: that came from one early test and isn't proven.
* Input scripts: `dac pdn_done never` (or `late 50ms`) and `dac xtal_ready never`: the DAC doesn't report that it has powered down, or that its crystal runs.
* CMD0 or a power-off while a card still programs the last write is a hardware warning (`sd-write-abort`): the SD specification says it may destroy the
  data. The card stops being busy then. `--sd-write-abort lose` also destroys it: those sectors can't be read until they are written again.

### Changed

* USB audio is 6.6 dB quieter than the player's own sound at full scale, as the data sheets say: 0.94 against 2 Vrms. Not measured; `--set sound.usb_level=100` is the old level.
* UART1 starts as the boot loader leaves it: 115,200 baud, and still sending the end of the loader's last line for 1.7 ms. Firmware that writes to UART1 without
  setting it up is no longer logged at once, and loses what it writes to a full FIFO, as on an AP30. `--set loader.uart_tail=0` is the old behaviour.
* A reset by the firmware (SYSRESETREQ) no longer clears everything: as on an AP30, the clock settings (CRU), the pin and system settings
  (GRF), the timers and the GPIOs stay as they were, and the boot loader sets only its own few. The CRU's global soft reset keeps GRF and
  GPIOs. Firmware that relies on reset values after its own restart now fails here too. `--warm-reset clean` is the old behaviour;
  `reset firmware` in an input script restarts any firmware this way.
* A key's voltage settles as on the AP30 (MUNIX M5, M5B) and no longer jumps: up to 13 ms after a press it passes other keys' levels, and it needs up to 40 ms
  to come back. A session recorded before plays back as it was with `--set input.key_settle=0`.
* A script that says `quit` runs until then when there is no `--until`; it ended after 10 s. Script lines with the same time run in the order
  of the file. Events of the same moment inside the player have a fixed order, whatever a script has planned.
* A buffered store to an address that doesn't exist is reported as on the device (MUNIX T31, T32): 5 cycles later, as an
  imprecise bus fault without the address, also when the next instructions are slow. `--late-bus-faults off` reports it at
  once with its address, as before. With ACTLR.DISDEFWBUF set, faults are precise, as on the device.
* BKPT raises DebugMonitor when the firmware has switched that on. Otherwise it still halts the core.
* Writes take as long as measured on an AP30 by default: 950 µs after a write command on the microSD, with one of 26.2 ms
  in 5000 (MUNIX T25, one card), and 755 µs on the internal flash (MUNIX M12b). Both were 250 µs; `--sd-write-busy 250
  --internal-write-busy 250` gives that back. The official firmware's first start takes 5 s instead of 3.3 s.
* Save states from 0.3.0 don't load.

### Fixed

* The charger's status pin follows the cable as measured on an AP30 (MUNIX M5): 0 while charging, 1 without USB power; it was always 0.
  `charger done` in an input script stops the charging. The USB status bits read 0xE with the cable in, as measured, instead of 3.

## [0.3.0] - 2026-12-29

Sound in USB Audio mode, Bluetooth headphones to connect to, the player's two firmware slots, and hardware blocks that can be
reset and have their clocks turned off.

In short, against 0.2.0:

* The official firmware's USB Audio mode plays a WAV file, and its Bluetooth screen finds and connects headphones.
* The official firmware V1.8.3 no longer crashes when it is switched off with a song loaded: that was the emulator's mistake.
* `--persist` makes its folder, and says when it can't save.
* For testing firmware: failing cards, card swaps, slow flash writes, the exact samples sent to the DAC.
* Save states from 0.2.0 don't load; what `--persist` saved does.

### Added

* `--usb-audio FILE.wav`: with `--usb pc`, the PC plays a 48 kHz WAV file through the player in USB Audio mode. A real computer can't use the
  USB audio chip over USB/IP yet.
* `--bluetooth NAME[=AA:BB:CC:DD:EE:FF]`: headphones in reach of the player's Bluetooth module, up to 6. They can be found,
  connected and disconnected; `bluetooth next` and the like in an input script press their buttons, `bluetooth on` / `off` switch
  them. Their sound isn't encoded (`--wav` records what they would play), and the module's times are assumed, not measured.
* Input scripts: `bluetooth send BYTES` makes the Bluetooth module send any bytes at that moment, such as `CV1` or `C\xFF`. With
  `--bluetooth none` the module says nothing else, so a script can play its whole part.
* `--second-microsd PATH` and `microsd swap` in input scripts: another card, an image or a folder, to put in during the run.
* `--i2s-wav FILE` records the samples as the firmware sends them to the DAC, bit for bit and before the DAC's volume, to measure
  an equaliser or compare a decoder. `--wav` still records what comes out behind the volume.
* The boot loader's choice between FW1 and FW2, read from the internal flash at every start, as the public AP30 documentation
  describes it: a firmware that updates itself comes up in its new version, FW2 starts when FW1 is damaged or when the
  firmware asks for it (0x18CF in PMU_SYS_REG3 and a soft reset), also after a power cut in the middle of an update. The image
  from the command line used to start every time. `--fw2-image FILE` puts another image into FW2. With `--emmc` the image from
  the command line still starts.
* `--internal-write-busy US[:LONG:EVERY]` sets how long the internal flash programs after a write command, and a longer time for every
  EVERY-th one. The default stays at 250 us; `755:94600:18` is about what one AP30 measured (MUNIX M12b).
* Input scripts: `microsd bad_crc [N]` and `microsd no_start [N]` make the next N data blocks read from the card arrive
  damaged (CRC error) or not at all (start-bit error), to see how a firmware copes with a bad contact or a failing card.
* `--rom-write fault`: a store to the boot ROM is a bus fault (see below), to find stores through a null pointer.

### Changed

* The software resets of the blocks (CRU SOFTRST) put a block's registers back to their reset values and stop what it was doing;
  stores to it are lost while it is held. They acted on I2C, core B and the high RAMs only.
* The clock gates of the blocks (CRU CLKGATE): without its bus clock a block loses stores, and an access to it is a hardware warning
  unless it is also held in reset. Timers, watchdog and DMA stand still, the ADC doesn't convert, I2S1 and the card hosts have
  no output clock. `--strict` can therefore stop where 0.2.0 went on: V1.8.3 uses the ADC without its clock while it switches off.
* The UART works in both directions, at the real rate, with its FIFOs and interrupts.
* A DMA memory copy takes 3 bus cycles a word, not 2, when it reads and writes on the same AHB master or within one RAM, as
  measured on the player (MUNIX M3b, page 5). It is held up while core B runs code from one of its two RAMs (M3b R2).
* A load from the RAM the code runs from takes 1 cycle more, 2 with the extra response cycle on, unless it follows another
  such access directly (MUNIX T10, page 6). MUNIX T13's direct drawing now leaves as much CPU as on the player.
* After a single-block read (CMD17) of an unreadable sector, a card takes the next command at once.
* `make check` covers MUNIX T14, T15 and T17 to T23, the player on the internal storage, with a failing card and after a power cut.

### Fixed

* A store to the boot ROM (core A, 0 to 0x3FFF) does nothing, as measured on the player (MUNIX T31); the log names it, since it is
  often a store through a null pointer. It raised a bus fault, so the official firmware V1.8.3 crashed when it was switched off
  with a song loaded and was reset 21.5 s later. `--rom-write fault` brings the fault back for testing.
* `--persist DIR` makes the folder if it's missing, and one that can't be used is refused at the start. The run used to go on, lose
  everything the firmware had written and end with status 0; a scripted run whose saves fail at the end now ends with 1.
* `--sd-dir` and `--internal-dir`: emoji and other characters above U+FFFF in file names are written as a PC writes them (two
  UTF-16 units); they were replaced by `_`. In a name that is not valid UTF-8, an accented Latin-1 letter no longer takes the
  letters after it with it.
* The emulator crashed when a firmware's stack pointer had run out of memory and an exception came. It now does what the
  ARMv7-M manual says: the failed save is a BusFault of its own (STKERR), and the more urgent of the two is handled first.
  The same for a failed restore on return (UNSTKERR), and for a vector that cannot be read (HFSR.VECTTBL).
* Unaligned LDM, STM, LDRD, STRD, LDREX and STREX raise a UsageFault, as on the player's Cortex-M3; they went through, which
  hid such a bug in a firmware.
* The stack pointer always stays a multiple of 4: an instruction that wrote another value to it left the low bits set.
* An unaligned access to a peripheral or core register is split into aligned ones. One to the last interrupt priority
  register wrote past the end of a table in the emulator.
* Input scripts: a `dump` path of more than 199 characters was cut without a word.
* More than 32 `--dump-frame` options were refused with a message about the time format; there is no limit now.
* `--watch` changed the timing a little: with the SRAMs' extra response cycle on (system clock from 180 MHz), a load of several
  registers took that cycle for each word, not once. A run with `--watch` now takes the same cycles as one without.
* Input scripts: after `microsd hang` and `microsd ok`, the stop command a driver sends when its read times out no longer raises
  `sd-clock-too-fast`: the driver can't know yet that the card has started again. The clock is checked from its next CMD0 on.

## [0.2.0] - 2026-12-24

Music from the internal storage, timing closer to the player's, a faster JIT, and a fix for dimmed screens.

In short, against 0.1.2:

* `--internal-dir DIR` puts a folder on the player's internal storage: no microSD card needed.
* A firmware that dims the screen (Aerogel) is shown dimmed, not at full brightness.
* Faster: 20 s of the official firmware's start-up take 5.6 s instead of 8.6 s on a 2017 laptop (x86-64), and starting
  up and playing a 24-bit 96 kHz FLAC, 41 s in all, 23 s instead of 27 s.
* CPU, display and microSD timing fitted further to measurements on a player. Reading a file one sector at a time from
  the card was up to twice as slow as on the player.
* The official firmware's USB Audio mode is recognised (the USB audio chip's sound isn't emulated). Too long USB
  transfers hang as on the player, and a cable pull follows the USB standard.
* For testing firmware: `--power-cut` and `--write-log`, and in input scripts `reset`, `power_cut` and `microsd hang`.
* Save states from 0.1.x don't load; what `--persist` saved does.

In detail:

* Fixed: the backlight followed the wrong pin-function register, so a firmware that dims it by PWM was shown at full
  brightness (Aerogel) unless it happened to set the same bits for another pin (the official firmware).
* `--internal-dir DIR` puts a host folder on the internal storage, so a firmware can be used without a microSD card;
  `--internal-fs fat32[:CLUSTER]` or `fat16[:CLUSTER]` picks the file system. The official firmware formats the
  internal storage on its first start (the log says so): start it once with `--persist`, then add `--internal-dir`.
* `--sd-fs fat32:CLUSTER` sets the cluster size of a FAT32 card. Cluster sizes that would make the volume another FAT type
  are refused.
* Playback runs faster: while both cores work, a compiled block finishes its time slice itself instead of leaving the
  last few instructions to the interpreter. Decoding 24-bit 96 kHz FLAC takes 13 % fewer host instructions, with the same
  results.
* The macOS and Windows release builds run the JIT tests (`tests/jit_smoke.py`, which can now insist on a JIT, and
  `tests/jit_loops.py`; the Intel half of the Mac build only the first, through Rosetta).
* USB: start-of-frame interrupts (GINTSTS.Sof), 8000 a second at high speed, 1000 at full speed. After a cable pull the
  player sees suspend 3 ms after the last SOF, as USB 2.0 has it, not at once. `make check` pulls the cable in newer
  MUNIX M13a images.
* The JIT is faster on both hosts: 20 s of the official firmware take 29.3 G host instructions on x86-64 (45.1 before
  this change) and about 30 % fewer CPU cycles, with the same instruction counts, frames and sound. A straight run is
  timed together with the branch, load or store after it, literals are read directly, flags nobody reads aren't stored, and compiled
  blocks jump straight into each other.
* CPU timing: a not-taken 16-bit conditional branch counted as an ordinary instruction for the fetch unit when it was
  the first one after a jump; its cost is now the same everywhere.
* `make test` compares the JIT with the interpreter on random loops (`tests/jit_loops.py`: registers, memory, flags and
  cycles). Its JIT cases now fail if nothing was compiled: after 32 test programs in one process the JIT had silently
  stopped, so later cases tested the interpreter twice.
* USB audio mode: the switch in the USB data lines (GPIO0_14). When the firmware hands the cable to the board's USB
  audio chip, the built-in PC finds that chip (`0bda:4a35`; its sound isn't emulated), and the player's own port again
  when the firmware takes the cable back. Before, the PC kept asking the player and gave up. `make check-official`
  goes through the official firmware's "USB Audio" and then File Transfer.
* Display controller: the FIFO is 32 entries deep with at most 30 waiting (64 before, an assumption), and DMA refills it
  a burst at a time when it runs empty, by the watermarks the TRM describes, instead of keeping it full. MUNIX M4D's nine
  full-frame DMA times (4.6 to 40 ms, at 48 and 200 MHz) are within 2 us of the device's; before they were 14-63 us
  short. A DMA transfer now ends, with its interrupt, when its last item has moved, not when the last burst starts.
  `make check` compares M4D's frame times with the device's. Save states change format (5).
* `make check` runs MUNIX T13 (the display service), T16 (JPEG covers; needs Pillow) and M13a (a USB disk at the built-in
  PC, unplugged and plugged in again), compared with the device's runs. M8b's check knows the player's new list page.
* Input scripts: `reset` (a system reset as the watchdog's, RAM kept) and `power_cut` (RAM lost, the firmware boots
  anew). When the firmware powers the player off, a headless run goes on if the script still presses Power or connects
  USB power, and that starts the player again: a firmware's own shutdown and what it restores can be tested in one run.
  Exit status 6 as before when nothing in the script would start it.
* A power cycle also resets the panel (settings and picture memory); before, `--power-cut` left them as they were.
* `make check` runs MUNIX M11a (an app that corrupts memory, three reboots with the music back), M11b (ten WebAssembly
  cases) and the player preset (paused, reset and started again it goes on at the same place), compared with the
  device's results where there are any.
* SD reads: the CMD12 that stops a read has no busy phase (20 us before, a guess). Small files read through MUNIX's
  driver on the player in 672, 673, 883 or 1091 us, whole steps of its sleep; now 672, 674, 883 and 1092, before 691,
  693, 900 and 1111. The internal flash's pause between blocks is 3.15 us (3.0). MUNIX T11, the image the player ran:
  internal 8 sectors per command 8000 KiB/s (player 8000, before 7927), 256 spinning 19697 (19696).
* `make check` runs MUNIX M10a, M10b, T11 and T12 and compares them with the device's results.
* CPU timing, two rules of the Cortex-M3 TRM that were missing. Long multiplies cost by their operands: SMULL / UMULL
  3-5, UMLAL 4-6, SMLAL 5-7 cycles, one for each operand that doesn't fit 16 bits (the TRM gives the ranges, the step
  is inferred; before 4 / 5 for all). A load that updates its base register isn't pipelined, nor is the load after it: 2
  cycles where a plain one takes 1. Decoding audio was too fast: the longest decode step of a third-party firmware
  playing two 24-bit FLACs, 28.2-30.2 and 29.6-30.6 ms on the player, takes 27.8-29.3 and 27.3-29.7 ms (before
  26.1-26.8 and 24.9-27.1); MP3 5.7 ms (6.2; before 5.4). 16-bit and 96 kHz FLACs stay 8-9 % too fast.
* CPU timing: SDIV / UDIV by both operands, 2 cycles for a quotient of 0 to 12 for one of 32 bits, as the Cortex-M3 TRM
  describes (it went by the divisor alone, about 4 cycles too many in typical code). In the RAM bank the code runs from,
  a data access waits one more cycle when the bank's last access was a fetch. MUNIX T10 at 48 / 200 MHz: loads from that
  bank 1.75 / 3.24 cycles (device 1.87 / 3.48, before 1.62 / 2.99), stores to it 2.00 / 2.74 (2.25 / 2.75; before 1.75 /
  2.49). M3's core-B restart 296 us (295, before 291); core B's set-up at 48 / 100 / 200 MHz 44.7 / 21.5 / 15.5 us (45.3 /
  21.5 / 17.5; before 40.6 / 19.5 / 14.5).
* CPU timing: the fetch unit. The prefetch holds three words and fetches one per 1 + response cycle; a taken branch
  waits for the fetch in progress before its own, a not-taken one has fetched its target for nothing, and data
  accesses to the RAM bank the code runs from take turns with the fetch. MUNIX T10's branch rows are now the device's
  (4.00 / 4.24 / 4.00 / 6.00 cycles at 200 MHz, device 4.00 / 4.25 / 4.01 / 5.98; before 2.99 / 2.99 / 3.00 / 4.74).
  T16's covers decode 4-6 % faster than on the device (before 4-8 %), T13 leaves 16.1 / 10.2 M rounds/s free (16.4 /
  9.3; before 17.9 / 11.8), M4D's busy loop is 300 % at 200 MHz as on the device (318), and core B's
  set-up, whose variables lie in its code bank, takes 40.6 us at 48 MHz (45.3; before 32.0). The JITs were
  slower for it, about 15 % on a firmware's start-up; the faster JIT above more than makes up for that. Save states of
  older versions don't load.
* `make check` compares MUNIX T10's 34 cost rows with the device's (19 within 0.07 cycles, the others within their
  known differences).
* microSD read timing: a read command that starts in the 4 KiB page of the last sector read takes 0.165 ms, not the full
  access time of 0.65-0.8 ms: the card still holds the page. A firmware that reads a file one sector at a time was up to
  twice as slow as on the player with the same card (one library step 2822 ms, now 1518; player 1517). Larger reads and
  scattered single sectors take as long as before. `--sd-read-latency US` below 165 applies to both.
* CS43198: the volume / mute ramp steps with the serial clock. With I2S1 TX stopped a ramp in progress stands still,
  and PDN_DONE, which waits for its end, does not come until TX runs again (it ended by time alone). As on a device:
  Aerogel stopping TX before the power-down never saw PDN_DONE within 100 ms at a rate change, and saw it after 25 and
  43 ms once it kept TX running.
* Input script: `microsd hang` makes the inserted card stop answering (no response, reads end with the data timeout,
  writes without a CRC status, RINTSTS bit 15), `microsd ok` brings it back as after power-up: a failing card that
  card detect does not show.
* Hardware warning dac-outfs-while-on only when OUT_FS (HP control bits 5:4) changes with the amp powered, as DS 7.5.1
  says, not on any change of that register; it now names the OUT_FS values. The stock firmware (V1.8.3, V1.7.8) raises
  it when High gain is chosen during playback (OUT_FS 11 -> 01, a value the data sheet lists as reserved).
* Headless runs log when the backlight goes off and on ("board: backlight off (the screen is dark; frame dumps still
  show the panel's memory)"): `--dump-every` and script dumps show the panel's memory either way, so a screen that
  timed out looked frozen (V1.8.3 turns it off about 60 s after start-up or the last key; A and the D-pad then do
  nothing, Power wakes it).
* SD writes: a card in its programming busy after a write or erase reports state prg (READY_FOR_DATA clear) to
  CMD13 until DAT0 is released (it went straight back to tran); a data command whose CMD bit 10 (read_write)
  disagrees with the card moves no data and ends with a data timeout / CRC error (hardware warning
  `sd-cmd-direction`). New `--write-log FILE`: one line per write command (time, device, first sector, count).
  New `--power-cut internal:N` / `sd:N[b]`: the power fails after N sectors (or bytes) of write data, the sector in
  progress torn, and the machine powers on again with RAM cleared, to test a file system or settings store across
  power loss.
* Load / store timing fitted to MUNIX T10's second device run (the interpreter and both JITs alike). The data bus is
  handed over when an access does not directly follow another: a load then costs 3 cycles, 1 right after another load
  unless its address uses that load's result, plus the SRAM's response cycle. A store costs 1 cycle (3 with a register
  offset), its wait and its hand-over hidden by the write buffer; the access right after it pays for the hand-over.
  POP / LDM pay the response cycle once, PUSH / STM 1 + n. ISB 3 cycles + the refill; a CPSID + CPSIE pair 3. Per T10
  row, cycles at 48 / 200 MHz, device / emulated: 8 loads 1.24 / 1.25, 2.26 / 2.24; 8 stores 1.11 / 1.12, 1.25 /
  1.12; dependent loads 2.99 / 3.00, 3.98 / 4.00; stores with a register offset 2.99 / 3.00, 3.02 / 3.00; store + load
  pairs 3.25 / 3.25, 4.22 / 4.25; PUSH + POP of 8 registers 19.99 / 20.00, 20.99 / 21.00; load, add, store 5.87 /
  5.87, 6.86 / 6.87; ISB 2.99 / 3, 3.98 / 4. Whole programs: MUNIX M2's core-to-core round
  trip 715 ticks (device 726, before 641), M3's echo 41.5 us (42.2) and core-B restart 291 us (295), M4D's DMA band
  249.8 fps (247.5, before 262.4), T16's cover decoding 4-8 % faster than on the device.
* Core A's stores to APB peripherals take the bridge one at a time, 2 x (core clock / pclk) cycles each, and a
  later APB access waits for the store before it (MUNIX T10 H8, 8 stores to a UART register back to back: 3.62 /
  15.49 cycles each at 48 / 200 MHz, device 3.62 / 15.50, before 1 / 1). T10's core-B start, from READY to core A
  seeing it: 15.2 / 6.3 / 5.1 us at 48 / 100 / 200 MHz (device 15.5 / 6.3-6.7 / 4.9-5.4, before 14.2 / 6.0 / 4.9).
* New hardware warning `loader-usb-off`: a reboot to the boot loader's USB mode (PMU_SYS_REG3 0x18AF, then
  SYSRESETREQ) with the USB clocks gated or held in reset. A software reset leaves the clock unit as it is, so the
  loader would find its USB dead; the stock reboot puts the clock gates and resets back first [inferred: MUNIX M13a
  R2's reboot without that found no USB on the device]. It also fires when the USB PHY's GRF controls are left away
  from their reset values (GRF_UOC_CON1 bit 0 or GRF_UOC_CON2 bit 0 set, GRF_USBPHY_CON6 bit 2 clear), as a driver
  leaves them after suspending the PHY; GRF_USBPHY_CON6 now resets to 0x4 as in the TRM.
* USB: the endpoint 1-3 transfer counters are 11 bits (bytes) and 4 bits (packets) wide, as the controller's
  GHWCFG3 says: at most 2047 bytes and 15 packets per transfer. A wider value is cut, as on the device, with the
  new hardware warning `usb-xfer-too-big` (MUNIX M13a R2's 64 KiB transfers hung the device and now hang the
  emulator the same way). The built-in `--usb pc` host also reads the first 64 KiB of each disk in one command.
* DMA: the channels of a controller take its bus in turn, a transaction at a time, by priority (CFG_LO.CH_PRIOR,
  7 highest; equal priorities: the lower channel first); the priority resets to the channel number as in the TRM.
  An access across to the other clock domain costs a DMA item what it costs core A: a 4 KiB copy between SYSRAM0
  and HIGHRAM1 at 48 MHz takes 215-231 us (device 225 / 226 us, before 43 us). MUNIX M3b with every channel at
  priority 0 now counts an I2S underrun at 192 kHz each time it reruns its copies, as on the device; with the
  reset priorities none.
* JITs (x86-64, ARM64): MOVW, MOVT, ADDW, SUBW, UBFX, SBFX, BFI and BFC compile to host code, also inside IT
  blocks, instead of calling the interpreter. 3 s of 24-bit 96 kHz FLAC playback: -2.3 % host instructions; results
  unchanged.
* Core B starts at the moment core A releases it from reset. With only core A running, its clock may be up to 1 ms
  ahead of the held core's, and core B started from the held core's time, so part of its start-up ran before its
  release (MUNIX T10: core B's first timer read came before core A's release stamp). MUNIX M3's start-up times as
  measured on a device / emulated, before -> now: READY 36.2 / 15.7 -> 32.8 us, restart 295 / 263 -> 278 us.
  Every run that starts core B changes slightly.
* Faster firmware delay loops: the JIT (x86-64 and ARM64) runs the countdown loop `subs rX, rX, #1; bne` itself,
  skipping whole passes as the interpreter does, instead of calling the interpreter for each pass; another SUBS of
  that form is compiled as a plain one. Host instructions: the first 4 s of V1.8.3's boot -11 %, the 20 s boot
  -1.6 %. Results unchanged.
* Faster on ARM64 hosts (Apple silicon Macs, Linux AArch64): the ARM64 JIT now compiles what the x86-64 one does,
  IT blocks, BX, 32-bit data processing, long multiplies and the 32-bit loads / stores with writeback or a literal,
  instead of calling the interpreter's handlers for them. Results unchanged; under qemu-user (no ARM64 hardware
  was at hand) a boot runs in half the time.

## [0.1.2] - 2026-12-22

Timing fitted to measurements on a device, USB (also to a real computer over USB/IP), exFAT cards, the JIT on ARM64
hosts and a faster one on x86-64.

* Timing recalibrated against MUNIX T10, the per-access cost table measured on a device at 48 and 200 MHz. Every
  emulated time changes slightly; the official firmware's checks and MUNIX's all pass as before.
  * Fetch: sequential instruction fetch is hidden by the prefetch, so 16-bit code runs one instruction per cycle at
    one SRAM wait state too (a NOP loop took 17 cycles per pass at 200 MHz against the device's 12; now 12); a
    32-bit instruction lasts at least one word fetch (2 cycles at one wait state). A taken branch costs 2 cycles
    plus the target's refill (its word's wait state, a second word for a 32-bit target across a word boundary):
    3 + the wait before.
  * Exceptions: an SVC or a fault paid no entry cost (13 cycles for SVC in and out, against the device's 26); entry
    12 cycles, return 11 and tail-chaining 7, each with the refills' wait states. The pops on return no longer add
    wait states of their own.
  * Between the two cores' clock domains: core A's loads and stores to HIGHRAM and core B's to the system RAMs and
    peripherals cost what the device measured (8-15 cycles instead of 2, depending on both clocks).
* microSD read timing now defaults to the card MUNIX measured (M6a, T11): 650 us + 198 clocks before a command's
  first block in High Speed mode (805 us in default speed) instead of 100 us, and 0.55 us between blocks instead of
  4.1 us. MUNIX T11's read rates at 48 MHz, measured / emulated in KiB/s: 8 sectors per command 4007 / 4001, 32
  sectors 11173 / 10668, 128 sectors 17262 / 17459, 256 sectors 19722 / 19531 (before: 8000, 16000, 17605, 18286).
  `--sd-read-latency US` still replaces the first-block time; `m6a` now names the default.
  Some official builds now start a track 5 s late now and then, as they would on such a card (a race between the
  two cores' mailbox messages; see the docs' findings): check_official's playback runs last 42 s instead of 36 s.
* SysTick no longer loses the part of a tick in progress when its control register is read: a loop polling it
  could lose a tick per pass (MUNIX T0 measured the core clock as 47 MHz instead of 48).
* USB: the OTG controller now runs as the AP30's does, read on a device with MUNIX M13a: shared transmit FIFO
  (GHWCFG4 reports no dedicated FIFOs), fixed FIFO sizes (receive 147 words, non-periodic transmit 128, periodic 16;
  writes to the size registers are ignored) and the device's identification and configuration registers. EP0 and
  bulk IN endpoints share the one non-periodic FIFO: an IN token finds another endpoint's data on top
  (DIEPINT.INTknEPMis), complete packets take the request queue's two places (GNPTXSTS), GINTSTS.NPTxFEmp /
  PTxFEmp follow GAHBCFG's empty levels, and DIEPINT.TxFEmp no longer exists. New hardware warnings: a packet
  written with the request queue full, a non-periodic endpoint with a TxFIFO number. `tests/usb_test.c` checks it
  all; the official firmware, Aerogel and MUNIX M13a's USB storage work as before.
* VOP: a CON write right after a store lets the entry on the bus and the one queued behind it finish (RAMWR and one
  data byte, as measured with MUNIX T10); only entries further back are dropped, with the hardware warning. The
  byte behind used to be dropped too.
* Input scripts: `wheel N TIME` turns the volume wheel at TIME per detent (a slow turn); without TIME, 20 ms as
  before. The wheel has 12 detents per turn (measured with MUNIX T12; 15 was a count by feel).
* Faster on x86-64 hosts (Linux, Macs with Intel, Windows): the JIT compiles IT blocks and more load / store forms
  (register offset, pre- and post-indexed, literal) inline instead of calling the interpreter for them. The
  official firmware's boot takes 31 % fewer host instructions, 24-bit FLAC playback 26 % fewer; results are
  unchanged (the same instruction counts, frames and audio as before and as `--no-jit`).
* Faster again on x86-64: BX, 32-bit data processing (shifted register, modified immediate, shifts by register) and
  the long multiplies (SMULL, UMULL, SMLAL, UMLAL) are compiled inline too, and IT blocks with 32-bit data
  processing or ending in POP / LDM. Against 0.1.1 the official firmware's boot now takes 55 % fewer host
  instructions and 24-bit FLAC playback 50 % fewer, with unchanged results.
* `make test`, `make check` and `make check-official` use the emulator and test library of the `BUILD` they are
  given (they used `build/`'s whatever `BUILD` was); `$AP30EMU` still picks another emulator command, and
  `$AP30EMU_CPUTEST` another test library.
* `make check`: of equally full readings of a MUNIX screen, the latest counts (a full log page scrolls without
  growing, so the earliest could miss the newest line: a false M8A failure with MUNIX builds from 2026-12-21).
* Windows: the x86-64 JIT runs there too (calls into C follow the Windows x64 convention; code memory from
  VirtualAlloc). The same blocks as on Linux, the same instruction counts and frames as `--no-jit`; about 1.6 times
  the interpreter's speed, as on Linux (measured under Wine).
* Windows: the executable carries a manifest that runs it in UTF-8 (Windows 10 1903 and later), so `--sd-dir`
  folders and paths with names outside ASCII work; such names came out garbled on the card before. Long paths are
  allowed where the system enables them. The manifest is linked in place of the toolchain's default one.
* Core B's HIFIACC runs the APE filters (functions 0 and 1): Monkey's Audio's NN filters of compression levels 2000
  to 5000, file versions before and after 3980, each channel keeping its memories across blocks. APE files of every
  level, 16 and 24 bit, now play bit-exact on the official firmware (they decoded to noise above level 1000).
  `tests/apeenc.c`, a small test encoder of our own, makes the files; run_tests checks it against ffmpeg,
  check_official plays its output on all four official releases.
* Window: F4 shows a status line (audio rate, USB, card, headphones, core B); R records the screen as an animated GIF;
  dropping an image on the window restarts with it, dropping a `.state` file loads it. Headless: `--gif FILE`.
* `--ram-init random[:SEED]` fills RAM with seeded noise at power-on instead of zeros, as a cold device has, so
  firmware reading never-written RAM shows up.
* `--watch` takes up to 16 addresses (was 4) and refuses more with an error; extra addresses used to be
  dropped silently.
* USB: the OTG controller works in device mode, and `--usb pc` puts a computer at the other end of the cable. Plugging
  in (F5, `vbus on`) on the stock firmware brings up its USB Mode menu; File Transfer enumerates as the real player
  (`071b:3203`, two drives) and the log lists what the computer found: descriptors, each drive's name and size, its
  partition table. The default stays `charger`.
* ARM64 JIT: Linux AArch64 and Apple silicon Macs now compile hot code to host code as x86-64 hosts do (same blocks,
  same exactness: results identical to `--no-jit`). `--jit-hot N` compiles after N arrivals (1 = at once, for tests);
  `tests/jit_smoke.py` checks a JIT against the interpreter without binutils or firmware images, and CI runs the tests
  on an ARM64 runner too. The test scripts take another emulator command from `$AP30EMU` (e.g. through qemu-user).
* USB/IP: `--usbip [ADDR:]PORT` exports the player's USB device to a real computer, which attaches it as if it were
  plugged in (Linux: `usbip attach -r 127.0.0.1 -b 1-1`): the stock firmware's File Transfer drives then show up as
  disks. Headless runs keep to wall time while it is on.
* microSD cards from `--sd-dir` (or the blank `--microsd`) can be exFAT: `--sd-fs exfat[:CLUSTER]` (cluster size
  such as 32K or 128K, default by card size; files and folders contiguous with NoFatChain, as a desktop system writes
  them). Checked with fsck.exfat and an independent reader in the tests; the stock firmware plays from it and Aerogel
  boots, writes and leaves it clean.
* `--sd-read-latency US`: the microSD's read access time before a command's first block, in microseconds. The default
  is fitted to the card MUNIX M6a measured (single-block reads 11.19 ms / 905 us / 730 us at 400 kHz / 24 MHz / 48 MHz;
  emulated 11.19 ms / 899 us / 732 us); `m6a` names it.
* USB enumerates at the speed the firmware asks for (DCFG.DevSpd): Aerogel's full-speed USB storage mode now works
  with `--usb pc` and `--usbip` (one drive: the microSD).
* `--trace-dev NAME[,NAME]` logs every register access to the named devices.
* Save states cover a USB session: with `--usb pc` the computer is saved too, so a state taken mid-enumeration or
  mid-transfer continues exactly (before, the loaded run had the cable in and nobody at the other end). With
  `--usbip` the computer plugs the device in again after a load. A state saved with another USB setting is refused.
  States from earlier builds don't load (they never did across builds).
* `--watch` matches the RAM word, not the address: a core B store through its alias of HIGHRAM0 at address 0
  shows on a watch of 0x0100xxxx (and the other way round); before, it was invisible. A watched device register
  logs every CPU write to it (before: nothing).
* CS43198: an ASP_SPRATE / LRCK mismatch is reported per stretch (start, end and length for the first three) and
  summed up at exit, ending with whether the two agree at the end, so a transient at a rate change can be told
  from a lasting mismatch. It was one warning per run.
* The exit line `audio: N frames from I2S1, M audible` says that the WAV file holds all N frames, silent underrun
  slots included.
* `--trace-pc` takes up to 32 addresses (was 8) and refuses more with an error; addresses past the eighth used to
  be dropped silently, so they looked as if the code never ran there.
* Input scripts: `battery MV` sets the battery voltage during a run, `battery MV TIME` changes it linearly over TIME
  (10 ms steps), so low-battery paths that start mid-session can be tested. `--battery` only set it at start-up.
* `--profile` counted a core as busy far too often while both cores ran: every time slice, even one of ~50 cycles,
  took a sample (playback read ~20 % / ~26 % instead of ~3 % / ~9 %). Samples now come every 997 cycles of running,
  counted across slices, so the result no longer depends on `--quantum`.
* `--sd-dir` reports every entry it leaves off the card (a broken link, a file gone during the scan, a path over
  4095 bytes, more than 16 folder levels, a file over 4 GiB) instead of skipping it silently.
* Clearer start-up errors: a missing image, a folder, a ZIP archive, a file that is no firmware image or is cut short,
  unknown options, missing or bad values each get their own message; in window mode also in a message box.

* CS43198: volume and mute changes ramp at about 1 dB/ms when PCM_SZC selects the soft ramp (the reset value), as
  the data sheet describes; they used to step at once. PDN_DONE comes when a ramp in progress has ended, not a fixed
  48 ms after PDN_HP (MUNIX M7b and M7c measured 50 ms and 0 ms).

* Save states: F11 / F10 in the window (`--state FILE`), `--save-state T:FILE` and `--load-state FILE` headless. The
  whole machine is saved; a loaded run continues bit for bit as the run that saved it (checked on the official
  firmware, MUNIX M6B / M7C / M8B and Aerogel). States from another build, image or card are refused unchanged.

* Volume wheel: a detent now moves the phases in the order a real encoder does in each direction (up B then A, down
  A then B). Turning back used to give half a detent first; x4 decoders (MUNIX M5) counted one step short.
* ACODEC LICFG4 resets to 0x33 (mic amplifiers and input muxes off), as measured on the device; the TRM prints
  LICFG3's value there.
* `make check` runs MUNIX M5, M5B, M6A and M7D too, reading their results off the screen (`tests/screentext.py`
  matches MUNIX's console font exactly); the M3B and M8 checks now read their screens as well.

* The internal flash answers as the device's chip does (MUNIX M6a): an SD 2.0 standard-capacity card with byte
  addressing, CSD structure 1.0, its manufacturer, product name and SCR. It was modelled as an SDHC card with block
  addressing, which hid bugs in firmware that handles only block addressing.

* `make check` runs MUNIX M3B, M8A and M8B too: the test tone checked sample for sample across gapless file joins,
  every sample rate, and the PCM ring in each memory placement.

* CPU timing closer to the device: a read from an APB peripheral now costs 1 + 2 x (core clock / pclk) cycles, an
  exception return 10 cycles (was free) and a tail-chain 6 (was a full 12-cycle entry). MUNIX M2's IPC round trip
  went from 7.7 % to 5.5 % shorter than on the device, timer lateness from 19 % to 12 %.

* Volume wheel: one step is one detent, 20 ms apart (a quick flick), instead of an A edge every 1 ms. Firmware that
  debounces the wheel (Aerogel: 2 ms) lost most scripted steps and quick mouse-wheel turns.
* microSD from a host folder: the FAT always has an entry for every cluster. At some card sizes, the default 1 GiB
  among them, it was one entry short, and `fsck.fat` refused an exported card (`--export-sd`).
* I2S1 keeps frame alignment after an underrun, as measured on a device (MUNIX T10): output resumes at the next left
  slot, so left and right never swap, also after an odd number of silent slots or an empty-FIFO start (Aerogel 1.4
  to 1.6 start it empty).

## [0.1.1] - 2026-12-17

Fixes for third-party firmware: Aerogel now finds its files on the microSD card and plays music.

* microSD from a host folder (`--sd-dir`): names starting with a dot are now on the card too (only `.` and `..` are
  skipped). Aerogel keeps its add-on code and decoders in `/.rechord`; without it the card looked empty to it.
* I2S1 raises its interrupt (line 32, TRM table 2-1): TX FIFO at or below the threshold, and underrun, each when
  enabled in INTCR, timed to the slot the FIFO reaches that level. Firmware that refills the FIFO from this
  interrupt instead of by DMA (Aerogel) now plays; before, playback stayed at 0:00.

## [0.1.0] - 2026-12-17

First release. Downloads for Linux (x86-64, AArch64), macOS (universal) and Windows (x86-64).

* Hidizs AP30 (Rockchip RKNanoD) emulation: both Cortex-M3 cores (interpreter, and an x86-64 JIT on Linux and Intel
  Macs), exceptions and NVIC, the boot loader's hand-off, clocks and PLLs, timers, watchdog, GPIO, UART, SAR-ADC, PWM,
  the VOP and panel controller with the device's tearing, DMA, core B with its mailbox and its IMDCT36 / SYNTH /
  HIFIACC (FLAC, ALAC) accelerators, the internal SD NAND and a microSD card built from a host folder, I2C with the
  RTC and the CS43198 DAC, I2S out (window sound or a WAV file) and in.
* Runs the MUNIX test images T0 to M7C, checked against values measured on a device (`make check`).
* Runs the official firmware from your own copy: V1.8.3, V1.7.8, 5.0.0 and the July 0.0.0 build boot to their UI,
  keep their settings with `--persist`, and play WAV, FLAC, ALAC, MP3, AAC and Ogg Vorbis from microSD (FLAC and ALAC
  bit-exact, V1.8.3's gapless FLAC sample for sample).
* Runs third-party firmware such as Aerogel.
* An SDL3 window with key bindings, a config file and the glass's rounded-corner overlay; a headless mode for
  scripted runs, frame dumps and checks.
* Not yet: HIFIACC's APE filters (high-compression APE files), USB, Bluetooth.

No firmware is included. Not affiliated with Hidizs or Rockchip.
