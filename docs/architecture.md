<!-- SPDX-License-Identifier: MIT -->
<!-- Copyright (c) the ap30emu contributors -->
# ap30emu architecture

## Scope
Emulate an AP30 well enough to run:
* the **MUNIX** test images (T0, M2, M3, M4, M4D, later ones) from `../munix/build/`, headless for automated checks and
  in a window;
* the **official firmware** (RKnanoFW `.IMG`, e.g. V1.7.8 / V1.8.3) from the user's own copy: boot to the UI, usable
  menus, settings and file browser, and playback as far as the emulated hardware allows.

The same hardware models serve both; no firmware-specific hacks in the peripheral models. Hardware knowledge comes from
the RKNanoD TRM, component data sheets, the AP30 hardware specifications kept with MUNIX (cited as `audio.md`,
`dualcore.md`, `platform.md`, `storage.md`, ...) and the public AP30 documentation (hidizs-ap30-docs,
https://ap30.ensui.dev); questions the specifications don't answer go to their maintainers, and the answers go into
the specifications first.

## 1. Language and CPU core
**C11 throughout, own ARMv7-M (Cortex-M3) interpreter; SDL3 for window and audio; Python only for the test harness.**

| Option | Speed | Exception model / timing | Verdict |
|---|---|---|---|
| Own interpreter in C | ~150-400 MIPS per core with a decoded-instruction cache; core A at 200 MHz (with WFI idle skipping) and core B at or somewhat below real time | exact: NVIC, BASEPRI, tail-chaining, cycle accounting for VOP FIFO drain and timers | **chosen** |
| Unicorn (QEMU JIT) | fastest raw execution | no NVIC / exception model (grafted on with hooks, fragile), slow MMIO hooks, loose cycle counts | optional developer-only differential tester |
| Python | 1-5 MIPS | — | too slow for two cores and the official firmware |

Cortex-M3 = ARMv7-M without FPU or DSP extensions: a bounded instruction set. Correctness: an assembled instruction
test suite (`arm-none-eabi-as`) with expected register / flag states, the MUNIX test images, and optional random
differential tests against Unicorn when it is installed.

## 2. Layout
```
src/cpu/      decoder, executor, decode cache (invalidated on code writes: overlays and core-B modules are reloaded),
              exceptions / NVIC / SCB / SysTick, local exclusive monitor (no global monitor, as measured)
src/bus/      per-core address map (core B sees HIGHRAM0 aliased at 0), RAM, bit-band (peripheral window only),
              MMIO dispatch, unmapped-access policy
src/soc/      cru grf pmu timer wdt gpio pwm saradc mailbox vop dmac mmc i2c i2s accelerators(later) usb/uart stubs
src/board/    ap30: panel controller, key ladder, power key, wheel encoder, VBUS / headphone / card detect,
              CS43198, SD-NAND and microSD cards, battery
src/loader/   high-level loader: RKnanoFW checks (magic, header copy), stage3 records, handoff state, PMU_SYS_REG3
              slot marker, FW1 / FW2 choice; idb.c: the mask ROM's step for --loader
src/storage/  block backends: read-only base + copy-on-write overlay; eMMC layout builder (.IMG + FAT volume)
src/front/    SDL3 window (zoom, backlight, overlays, key help), audio sink; headless front end
src/util/     TOML subset parser, PNG / WAV writers, trace log (all own code)
tests/        C unit tests, instruction tests (.S), image checks (Python harness)
```

## 3. Timing and two-core scheduling
* One host thread, deterministic. Emulated time is a 64-bit picosecond clock with an event queue (timer expiry, VOP
  FIFO drain, DMA beats, panel refresh, watchdog, card latency).
* Each core runs in quanta up to the next event (at most 250 ns while both cores run, `--quantum`; larger quanta
  lose the stock firmware's back-to-back mailbox messages); core clocks come from the CRU model, so a PLL change
  speeds the cores up. WFI skips to the next event.
* Per-instruction cycle costs, fitted to MUNIX T10 (the device's per-access costs at 48 and 200 MHz, core B at 48
  and 100 MHz; tests/results/2026-12-21-t10-ap30.toml in MUNIX):
  * loads 2 cycles + the SRAM's response cycle when its bit is set; stores 2 (write buffer). A read from an APB
    peripheral costs 1 + 2 x (core clock / pclk) cycles more (AMBA APB: setup and access phases, one pclk each).
  * fetch (src/cpu/fetch.c): a prefetch of three words, one word per 1 + W cycles (W = the code RAM's response
    cycle); an instruction starts the cycle after its last word arrived. A taken branch (2 cycles) puts its target's
    address out in its first cycle, behind a fetch already accepted, and empties the buffer; a not-taken 16-bit
    conditional branch has fetched its target for nothing. A load from the bank the code runs from takes the bank for
    1 + W cycles, a store for one (from the write buffer, whatever W), a cycle after it was issued. A
    pipelined load waits 2 cycles more after a fetch; one that a NOP follows goes at once at W = 0 and 3 cycles later at
    W = 1; others wait for one fetch. Fitted to 11 loops of T10 and T22 whose data lies in the code's bank.
    The model's distinguishable states are few (47 / 148 between instructions at W = 0 / 1), so fetch_init() walks
    them once and numbers them: the core carries a number (core_t.fs), and every instruction is a look-up when it
    starts (its wait) and one when it ends (by its cycles and what it did). The JITs keep the number in a register
    and look up a straight run (fetch_run), or a run and the branch, load or store after it (fetch_run_last), in one
    step.
  * exceptions: entry 12 + 2 x the code's response cycle (vector read, handler refill), tail-chaining 7 + 2 x, a
    return 11 + 1 x. An interrupt's entry is 2 less (T22: in and out 23 / 26 with its BX LR, an SVC 26 / 29).
  * across the bridge between the system domain and core B's (core A to HIGHRAM; core B to the system RAMs and
    every peripheral but its SCS): a + b x (the core's clock / the other side's clock) cycles per access, fitted
    per row (soc_cross_costs); those regions stay off the inline load / store paths.
  * loads and stores (MUNIX T10 R2's page 5, exec.c ld_cost / st_cost / multi_cost, the same inline in both JITs):
    the data bus is handed over, 1 cycle, when an access does not directly follow another. A single load 3 + wait;
    directly after a single load 1 + wait, unless its address uses that load's register (3 + wait again); directly
    after a store 2 + wait, or 4 + wait when that store's own hand-over is still open. A store with an immediate
    offset 1 cycle: the write buffer hides its wait, and its hand-over is left open for the access directly after it
    (another store pays 1 more). A store with a register offset 3. A multiple load 2 + n + the wait once, + 1 for the
    hand-over; a multiple store 1 + n, its hand-over left open. ISB 3 + the refill, a CPSID + CPSIE pair 3.
    "Directly" = the instruction starts at the cycle the last access ended (core_t.ls_end, ls_kind). A single load that
    doesn't follow directly takes 1 less when a NOP comes next (T22 K1, K3). Core B's from the system RAMs take 1 more, and one of core A's cycles more
    with the response cycle, when they don't follow another load directly or follow one that updates its base (core_t.far_alone; T22 B13-B17).
  * UDIV / SDIV 5 + (bits the dividend is longer than the divisor) / 4, 2 for a shorter dividend or a divisor of 0; SMULL / UMULL 3 + 1 and
    SMLAL / UMLAL 3 + 2 for each operand over 16 bits (T22).
  * core A's APB stores: the write buffer takes a store at once, but the bridge carries one at a time for
    2 x (core clock / pclk) cycles; a later APB store or load waits for it (core_t.apb_busy; T10 H8, 8 stores to a
    UART register back to back: 3.62 / 15.49 cycles each at 48 / 200 MHz, device 3.62 / 15.50). Core B's APB
    accesses keep their bridge fit.
  Open: accesses to the code's bank still cost less than on the device (T10 B3 loads 1.75 / 3.24 cycles, device 1.87 /
  3.48; H7 stores 2.00 / 2.74, device 2.25 / 2.75), and an interrupt's entry and return cost more at 48 MHz (T10 C2).
* Later, optional `--parallel`: core B on its own host thread with larger quanta (faster, not bit-reproducible).
* Throttle: real time (GUI default) or as fast as possible (headless default).

## 4. Hardware fidelity and warnings
Modelled from device measurements, each with a warning when software triggers it (counted, listed at exit, fatal
with `--strict`):
* VOP: busy bit always 0; FIFO drains on timed beats; a CON write with words still waiting in the FIFO, or a VOP
  read with words queued, corrupts the transfer (the entry already on the bus finishes as stored, assumed); a
  split-mode CMD store sends an extra command cycle; 2/4-phase byte and half-word orders.
* Panel: 59.95 Hz refresh (16.68 ms, device M4N; scans physical rows 0 -> 319 = screen columns right to left, ~0.9 of the period over the visible 296; scan-out model: the glass holds a copy of each row taken when the scan reaches it, so updates crossing the scan tear; `--no-tearing` shows GRAM directly); GRAM kept in sleep; 320×240 GRAM with columns 24..319 visible.
* Backlight: PWM duty is the off time.
* Mailbox and HIGHRAM with PD_HIGH off: core A reads 0, its stores are lost, nothing hangs (device T35; --no-power hang for the old assumption); HIGHRAM lost across a PD_HIGH power-down.

## 5. Storage (official firmware)
* SD/MMC host model (both controllers) and an SD-protocol card model for the internal SD-NAND and the microSD.
* Writes (both controllers): CMD24 / CMD25 (+ CMD12 or auto stop) with CMD bit 10 read_write set, data from the
  TX FIFO by PIO or DMA, then the card's programming busy: STATUS bit 9 data_busy, CMD13 reporting state prg with
  READY_FOR_DATA clear, data transfer over once DAT0 is released (after its last block, src/timing.c, unless
  `--internal-write-busy` says otherwise; no busy between the blocks of a CMD25 [assumption]). A CMD12 or a
  controller reset doesn't end the programming; only a card without power releases DAT0.
  Measured on one AP30's internal flash (MUNIX M12b, 2026-12-27; a commit = CMD25 of 2 sectors, CMD12, read back, core
  at 48 MHz): 1.13-1.14 ms as a rule, 94.6-95.3 ms now and then, on average 6.2-6.5 ms over 200-1370 commits. The same
  image takes 0.63 ms here with the default; `--internal-write-busy 755:94600:18` gives 1.13 / 95.0 ms, 5.8 ms on average
  over 100 commits [fit; whether the long ones come regularly or depend on the address is not known, nor how the time splits
  between the last block and CMD12].
  T28 (2027-01-01, the same device): after the transfer 430 us for 1 sector, 671 for 8, 1533 for 32, 5048 for 128: 395 + 36 per sector, the default.
  M12b's commits come out 0.3 ms too short with it [not explained]. T28 also refutes a pause by count: 1 in 512 front to back or at two places, 37 in 512 at five.
  A data command whose bit 10 disagrees with the
  card moves no data (hardware warning `sd-cmd-direction`). The written sectors land in the overlay (`--persist`,
  `--export-sd` / `--export-emmc`); `--write-log FILE` lists each write command's sectors.
* `--power-cut internal:N` / `sd:N` (sectors, or bytes with a `b` suffix, counted from the start of the run): the
  card loses power at that point. The sector in progress keeps the bytes it received over its old contents, the
  rest of the transfer is lost; then a power-on reset: RAM cleared (or noise with `--ram-init random`), the cards
  back to idle, the firmware boots again within the same run. A real card's flash translation layer may also leave
  the torn sector old, new or unreadable, or disturb other sectors [not modelled].
* **Backing files are never written:** read-only base + copy-on-write overlay (in memory by default, or a sparse
  overlay file with `--persist DIR`); this covers the firmware's own updater too.
* Internal storage: the user's own full dump, or a layout built at run time (the `.IMG` in FW1 / FW2, a FAT32 user
  volume made by our own formatter or from a given FAT image / host directory).
* microSD: a FAT image or a host directory exported read-only.

## 6. Audio
I2S1 model (TX FIFO, DMA request 2, FIFO interrupts on line 32, sample rate from the ACODEC PLL dividers), I2C1 controller + CS43198 register model
(volume and mute applied), PCM to SDL audio or a WAV file (exact even when slower than real time).

## 7. Inputs and configuration
* Keys map to the SAR-ADC channel 1 ladder codes, the Power key / wheel push to GPIO levels, wheel steps to encoder
  A/B edge sequences; toggles for VBUS, headphone plug and microSD; battery voltage setting.
* `ap30emu.toml` (built-in defaults): keybinds, zoom, overlays, storage paths, audio sink, trace filters. `--help`
  and the window's help panel (F1) show the active binds.
* Default keys: arrows = D-pad, X = A, Z = B, Tab = Function, Space = Play, P = Power, mouse wheel or PgUp / PgDn =
  volume wheel, W = wheel push; F2 glass mask, F3 outline + 62 px safe circle; F5 / F6 / F7 VBUS / headphones /
  microSD; F12 screenshot, Pause, F10 single step.

## 8. CLI and checks
```
ap30emu IMAGE.IMG [--emmc dump.bin | --user-fat fat.img] [--sd sd.img|DIR] [--headless] [--zoom 3]
        [--until 30s] [--input script.txt] [--dump-frame 12s:out.png ...] [--dump-on-exit out.png]
        [--dump-every 20ms|scan:PREFIX] [--no-tearing]
        [--trace vop,dmac,mmc] [--wav out.wav] [--strict] [--persist DIR] [--config ap30emu.toml]
```
* Input script: one event per line (`1.5s press A`, `1.6s release A`, `3s wheel +5`, `4s vbus on`,
  `5s battery 3300 60s`).
* Exit status: 0 at `--until`; non-zero for a fault, watchdog reset (if requested), strict warning or timeout.
* `make` builds `build/ap30emu` (headless-only build with `make HEADLESS=1`, no SDL); `make test` runs the C unit
  and instruction tests; `make check MUNIX=../munix` runs the built MUNIX images headless (T0 / M2 / M3: blink code
  from the backlight GPIO trace; M4 / M4D: frame dumps against reviewed reference images).
* Official-image checks skip when no image is given, never print or store its content, and keep frame dumps local.

## 9. Licences and dependencies
MIT (user decision 2026-11-25; compatible with GPL-2.0-only). SDL3 (zlib) is a system library, linked dynamically by
the GUI build only. Unicorn (GPL-2.0) is optional and only used by a developer test; linking it would make that test
binary GPL-2.0 as a combined work, which MIT permits. Code taken from GPL-2.0 projects (e.g. MUNIX helpers) would turn
the combined emulator GPL-2.0 when distributed: avoid it in the emulator proper, or keep it in a separate tool. No
other third-party code.

## 10. Build order
a. CPU, memory, loader, TIMER, NVIC: MUNIX T0 boots.
b. GPIO, WDT, PWM: T0 / M2 blink codes decode headless.
c. VOP, panel, window and overlay: M4 renders.
d. DMAC1 and clock: M4D renders.
e. Key ladder, wheel, keybinds.
f. Core B, PD_HIGH, mailbox: M3 passes.
g. SD/MMC with copy-on-write backing: the official image boots to its UI.
h. I2S, codec model, audio out: official playback.

Known gaps (questions to the specifications' owner when a step reaches them): the HIFI / IMDCT / SYNTH accelerators
used by the stock codecs; the stock firmware's handling of the reserved partition and the boot-loader area on a
built layout.

USB (2026-12-20): src/soc/usbotg.c models the OTG controller in device / slave mode (register layout from the public
RK312X TRM ch26, the same controller family; features from TRM ch14); src/usb/host.c is the PC at the other end
(`--usb pc`): bus idle 3 ms (the device suspends; the stock attach detection waits for that), reset, enumeration,
a mass-storage probe of every LUN. Test: tests/usbdev.c, a small mass-storage device built with arm-none-eabi-gcc.
2026-12-21: shared FIFO operation, as the device's registers say (MUNIX M13a read SNPSID 4F54291A, GHWCFG1-4
0x40 / 0x0820CC42 / 0x01340480 / 0x09E04061 and the FIFO size registers after reset): no dedicated transmit FIFOs,
fixed sizes (GRXFSIZ 147, GNPTXFSIZ 128 at 147, DIEPTXF1 16 at 275; the TRM says reads return the power-on
value without dynamic FIFO sizing), a non-periodic request queue of 2. The non-periodic FIFO keeps the endpoint of
each word; an IN token needs its endpoint's data on top (INTknEPMis otherwise) except for a zero-length packet,
which fetches nothing (assumption: a CSW queued on the bulk endpoint before EP0's status ZLP, as MUNIX does after
CLEAR_FEATURE, would otherwise deadlock). Unit test: tests/usb_test.c.
2026-12-22: the endpoint 1-3 transfer counters are as wide as GHWCFG3 says (XferSizeWidth 0 = 11 bits, PktSizeWidth
0 = 4 bits: 2047 bytes, 15 packets per transfer); wider values are cut and warned (`usb-xfer-too-big`). MUNIX
M13a R2 programmed 64 KiB in one transfer and hung on the device; the model hangs the same way. The built-in host
reads the first 64 KiB of each LUN in one READ(10) after block 0, as a PC does, so a multi-packet transfer runs in
every `--usb pc` session.
src/usb/usbip.c exports the device over USB/IP (protocol 1.1.1): the host addresses it and reads its descriptors,
then relays the client's URBs one at a time through the same transfer engine; the socket is polled every emulated
millisecond (a host event), and headless runs pace to wall time. Test: a Python USB/IP client in run_tests.py.

## Decisions (user, 2026-11-25)
1. CPU core: own ARMv7-M interpreter in C; SDL3 for window and audio.
2. Official firmware storage: built at run time from the `.IMG` by default; the user's full dump via `--emmc`.
3. Licence: MIT.

## Status notes
* 2026-11-25, steps a-b: MUNIX T0 reports the same values as on the device (CPUID, ICTR, NVIC priority bits,
  boot marker, 48 MHz); M2 passes its criteria, watchdog reset included. M2's timings come out 8-20 % shorter
  than on the device (IPC 670 vs 726 ticks): the per-instruction cycle estimates are a little optimistic.
* CPU correctness: 8000 random instructions agree with Unicorn (data processing, shifts, extends, bit fields,
  saturation, multiply / divide, all load / store forms); hand-written tests cover IT blocks, branches, SVC,
  fault escalation, NVIC priorities / BASEPRI / PRIMASK / tail-chaining, PSP, stack alignment, exclusives.
* Speed (first version): ~13 MIPS (about 200 host instructions per emulated one).
* 2026-11-25, step c: VOP (FIFO, bus timing, byte / half-word order, the device's hazards as warnings), panel
  controller (DCS subset, MADCTL addressing, scroll, idle, sleep), PWM backlight with the measured minimum
  on-pulse, SDL3 window with glass mask and outline overlays. VOP bus timing fitted to M4's frame times:
  csrw + rwpw + rwcs + 3 hclk per byte plus 2 per FIFO entry (all eight M4 values within 0.1 %).
* 2026-11-25, step d: DMAC1 / DMAC2 (DesignWare: linked lists, increments, widths, memory-to-memory and
  memory-to-peripheral with the VOP's FIFO as handshake, interrupts); one wait cycle per SRAM access while its
  response-cycle bit is set; warnings for the clock above 150 MHz without those bits and for DMA registers written
  while a channel runs. MUNIX M4D runs to DONE (PLL to 200 MHz included). Not modelled yet: DMA / CPU bus
  contention (M4D's "CPU free" reads 100 %), the panel's maximum bus speed (the log notes bus timings faster than
  the 125 ns per byte verified on the device), peripheral-to-memory DMA.
* 2026-12-22, DMAC arbitration: a controller's channels share its master bus, one transaction at a time (a
  handshaking peripheral's burst; for memory SRC_MSIZE items while another channel is active, else up to 64); the
  highest CFG_LO.CH_PRIOR goes first, equal priorities to the lower channel number [inferred: MUNIX M3b R1, every
  channel at priority 0, a 4 KiB copy on channel 2 cost an I2S underrun on channel 5]; CFGx resets to 0xE00 with
  CH_PRIOR = the channel number [TRM ch8]. A peripheral's stall (the VOP's FIFO full) is not bus time. An item
  costs 2 hclk plus each access's crossing to the other clock domain as core A pays it (M3b R1: 1024 words
  SYSRAM0 <-> HIGHRAM1 at 48 MHz 225 / 226 us on the device with the polling, emulated 215-231 us). M3b at 192 kHz
  with the old all-zero priorities: one underrun per long-Play rerun of the copies, as on the device; with each
  channel's reset priority none. Core B's load and the I2S stream slow the copies down too: next entry.
* 2026-12-27, memory copies against core B. MUNIX M3b R2 has all 64 copy times on the device while 192 kHz plays from
  HIGHRAM1. Core B idle: as here, within about 5 % but for single copies that a task or an interrupt held up. Core B's
  load loop (48 MHz, 6 instructions in 10.5 cycles, code in HIGHRAM0, a load and a store in HIGHRAM1): copies to and
  from HIGHRAM0 take 66-82 us more, HIGHRAM1 18-29 us more, SYSRAM0 and PMU-SRAM nothing. One rule fits both: about
  0.55 cycles a word for each access of core B to that RAM. Modelled for its code: 0.6 of a cycle per instruction
  executed during a transaction, paid after it (HIGHRAM0 277-316 us, device 270-309). Not modelled: its data accesses,
  which nothing counts, and what the copy costs core B. Peripheral transfers are left alone. Save-state
  format 9.
* 2026-11-25, calibration against the device's M4D run (MUNIX tests/results/2026-11-25-m4d-ap30.toml): PLL lock
  328 reference cycles (device 82 us at 4 MHz; the TRM's 1500 is a maximum); SRAM response cycle charged on loads
  and instruction fetches, not on stores (write buffer): busy-loop ratio 305 vs 300 on the device; the panel took
  every timing down to 30 ns per byte, so the "faster than verified" note starts below that; no DMA / CPU
  contention was measurable on the device either (code in SYSRAM1, frame buffer in SYSRAM0). Remaining
  differences: DMA full frames 0.15-0.4 % shorter than on the device, the 40-row band 0.9 %, animations within 1 %.
  The panel scans along screen columns (native portrait rows) at 59.95 Hz (corrected by M4N; the earlier ~63 Hz was wrong) with visible tearing (device video);
  the scan-out model followed on 2026-11-26 (below).
* 2026-11-26, panel scan-out: GRAM -> glass copy row by row at the scan (period 16.69 ms, the M4N beat zero;
  rows 0..319 at 16.69 x 0.9 / 296 = 50.7 us each, then blanking; restart at reset / SWRESET / SLPOUT, an
  assumption). Lazy: the copy catches up whenever GRAM is written or the picture is rendered. Inversion, idle and
  scrolling are still applied at render time. `--dump-every scan:PREFIX` writes the glass at the end of every
  pass (whole passes, without the repaint front a camera also sees). Validation: `tests/panel_test.c` (row-by-row
  appearance, a mid-scan tear at the scan position, beat drift 0.168 / 0 / 0.057 widths/s at 16.66 / 16.69 /
  16.70 ms against the device's 0.19 / 0 / 0.09), and M4N R2 itself (`make check`: 0.17 at 16.66 ms; 16.60 / 16.76
  ms drift 0.52 / 0.40, "too fast to track" on the device). Split shares are not comparable: they depend on the
  phase of the updates against the scan, which the emulated run does not share with the filmed one (the R2 16.68 ms
  segment split in 96 % of the passes here, 5 % on the device; 16.70 ms 0 % here, 43 % there). The sign of the
  drift is not compared: the device record defines none.
* 2026-11-25, interpreter speed-up: 203 -> 122 host instructions per emulated instruction (`tests/bench_ir.py`,
  valgrind, deterministic); ~42 MIPS on the bench loop on this (shared, loaded) host. Changes: inline RAM fast
  paths for loads, stores and fetches (per-core cache of the last region), APSR flags kept as separate bytes
  (packed only for MRS, exceptions, tests), table dispatch of the 16-bit groups, rare forms out of line, the
  run loop inlined with the executor, -fno-semantic-interposition. Unicorn differential test and all tests
  unchanged. The pre-decoded instruction cache followed on 2026-11-26.
* 2026-11-26, decoded-instruction cache: one entry per halfword of each executable RAM (handler, halfwords,
  width; 16 bytes, allocated on first fetch), filled on first execution and dropped by any write that overlaps
  it: every RAM writer calls `ram_written` (inline store path, slow store path, DMAC, power-loss fill, PMU SRAM
  clear, the test library), filtered by a per-256-byte page "decoded" byte. Entries are independent of address
  and core, so aliases and both cores share them. For common encodings the decoder picks a specialised handler
  (MOVS / CMP / ADDS / SUBS imm8, Bcc per condition, B, ADD / SUB SP, CBZ / CBNZ, extends, PUSH / POP, 16-bit
  logic and compare, hi-register MOV / ADD / CMP, LDR / STR family with imm12, S = 0 data processing with LSL
  or a modified immediate, CMP.W imm, BL / B.W); instructions inside an IT block always take the generic
  handlers, so the specialised ones need no IT checks. Other changes: one 32-bit fetch for both halfwords,
  the IT path out of line. Bench: 125.5 -> 85.3 host instructions per emulated instruction; official firmware,
  20 s emulated: 41.0 -> 25.1 s wall (1.63x). Exactness: Unicorn differential test 33,000 cases without a
  mismatch; all unit tests, MUNIX checks (same M3 / M4 / M4N numbers) and official-firmware checks pass; with a
  fixed `--rtc` the official firmware executes the same instruction count at 10 s and 20 s as before (without
  `--rtc` the host clock makes runs differ from one another).
* 2026-11-26, chained run loop (block interpreter). exec_run now runs straight through decoded entries while
  the PC stays in the fetch region (exec_chain), following taken branches without leaving. Entries carry a
  class: register-only one-cycle handlers (moves, ALU, compares, extends, SP adjust, shifts; DC_SIMPLE) run
  without any per-instruction check or core update (time, instruction count and PC are kept in locals and
  flushed before anything that may look at them); direct branches (B, Bcc, BL / B.W, CBZ / CBNZ; DC_BRANCH)
  check only the PC; everything else is flushed and checked as before (fault, Thumb bit, arbitration, core
  state, cycle target, fetch region). IT blocks run inside the chain through the generic handlers. A write to
  GRF_INTER_CON0 (SRAM wait states) zeroes fetch_size; the chain leaves on that (the first version kept the
  old wait for the rest of the run and diverged by 214 instructions after 1 s). Fixed on the way:
  resolve_fast covered only groups 0x16 and 0x1A, so CBNZ, POP and B<c> with HI..LE always took the generic
  handlers (the 2026-11-26 entry above claimed them). Register-list bit counts no longer call libc's
  __popcountdi2. Result: official firmware, 20 s emulated, 134.0 G -> 122.9 G host instructions (-8.3 %,
  tools/icount.c: hardware instruction counter, deterministic, native speed; wall time on this shared host
  varied by 15 % between identical runs). Exactness: the same emulated instruction counts with a fixed --rtc;
  tests/diff_unicorn.py --seq K runs K-instruction sequences (random instructions, forward branches, IT
  blocks) through the production run loop against Unicorn: 10,000 + 4,000 + 4,000 sequences of 12 to 30
  instructions without a mismatch (sequences that store to their own code are discarded: the core needs an
  ISB there and Unicorn keeps its translated copy); single-instruction cases, unit tests, MUNIX and
  official-firmware checks pass. Most of the remaining cost is per instruction in the handlers and the
  flush/check of the complex path; the next step is a JIT built on these classes.
* 2026-11-27, JIT (x86-64; src/cpu/jit_x64.c, own code; --no-jit for the interpreter, other hosts interpret).
  2026-12-21, x86-64: IT blocks and more single loads / stores inline. A callgrind profile of 24-bit 96 kHz FLAC
  playback (official V1.8.3, from a save state) showed handler calls from blocks at ~100 host instructions each:
  every IT instruction and each instruction in its block (dc_it_step), and ldst_single's forms (register offset
  4.7 M/s, imm8 pre-indexed with writeback 2.2 M/s, post-indexed 0.9 M/s, literal 0.5 M/s, negative offset
  0.4 M/s). Now an IT block's register-only instructions are inline, each under its condition (16-bit forms that
  set flags outside IT leave them alone inside; CMP / CMN / TST still set them); a last instruction of another
  kind (BX LR, POP {pc}, a load) goes through dc_it_step with ITSTATE set for it, and if the cycle target is
  reached just before it the block leaves there with ITSTATE set, where the interpreter stops too. The
  register-only part is entered only if the target cannot fall inside it, as a simple run, and a skipped
  instruction costs 1 cycle and is not counted, as in exec_in_it. JOP_LDST32 covers ldst_single's forms except
  LDRT and friends, loads / stores of PC and PLD (handler): the address from n +/- imm, n + (m << s) or the literal,
  writeback from r11d after the access (a load's own register written last, as the handler does). Host
  instructions (tools/icount): 3 s of that playback 21.37 G -> 15.86 G (-26 %), 20 s of V1.8.3's boot 61.3 G ->
  42.2 G (-31 %); instruction counts on both cores, the WAV and the frame identical to the old build and to
  --no-jit; run_tests (with libcputest from these sources), diff_unicorn --seq 30 x 4000 and 60 x 3000 with the
  JIT compiling at the first arrival: 0 mismatches. The ARM64 JIT keeps the generic path for both (it tests the
  load / store classes by name).
  2026-12-21, second round (the next profile): BX Rm inline, alone and as an IT block's last instruction (Thumb bit
  set and no EXC_RETURN pattern: PC set, 3 cycles, the indirect exit; otherwise the handler); 32-bit data
  processing inline for dp_shifted / dp_modimm (AND / BIC / ORR / ORN / EOR / ADD / SUB / RSB, MOV / MVN and the
  test forms, with or without S; logical S takes C from the shifter or the immediate's rotation and keeps V),
  dp_register's shifts by register without S (counts of 32 and more as ARM: 0, or all sign for ASR) and the long
  multiplies SMULL / UMULL / SMLAL / UMLAL (RdLo written before RdHi as the handler). Hot in the
  playback profile: LSL.W by register 2.6 M/s, SMLAL 2.0 M/s, SUBS.W / RSB.W / TST.W #imm 2.1 M/s. Host instructions
  now 11.8 G for the 3 s of playback (21.4 G before both rounds) and 32.2 G for the 20 s boot (61.3 G); counts,
  WAV and frame identical as before; diff_unicorn --seq 40 x 4000 with three seeds: 0 mismatches.
  Third round: an IT block's inline part also takes the 1-cycle 32-bit data processing (one RSB.W in a block sent
  the whole block, its CMP and BX included, to dc_it_step), and a last POP / LDM (POP.W) runs on the multiple-load
  fast path under its condition, its slow path through dc_it_step with ITSTATE set. 10.75 G for the 3 s of playback,
  27.4 G for the 20 s boot (61.3 G at 0.1.1). What is left is mostly per slice: with both cores running the run loop
  switches every 250 ns (~50 cycles), ~240 host instructions of dispatch per slice (emu_run, cpu_run, exec_run,
  jit_run, the trampoline); longer slices would change the interleaving, so the results.
  2026-12-20: Windows x86-64 too (the Windows x64 convention for calls into C: arguments in rcx / rdx / r8, 32 bytes
  of shadow space, rdi / rsi saved by the entry; VirtualAlloc). Its volatile registers are a subset of System V's,
  so code that assumed System V clobbers stays right. Under Wine: the same 1159 blocks for 5 s of V1.8.3, the same
  instruction counts and frame as --no-jit and as the Linux build, run_tests 43/43 with the Windows build.
  2026-12-20: src/cpu/jit_arm64.c, the same blocks and exits for AArch64 hosts (Linux, macOS with MAP_JIT and
  per-thread write protection, the instruction cache flushed after each block). Guest flags stay bytes in core_t;
  AArch64's NZCV after ADDS / SUBS has the guest's meaning, so CSET takes them and a guest condition is tested by
  MSR NZCV + B.cond on the same code. Verified under qemu-user (no ARM64 hardware here): the unit tests with every
  emulator run on the AArch64 build, tests/jit_smoke.py, official boots and the MUNIX checks with --jit-hot 1;
  instruction counts, frames and WAVs identical to --no-jit. CI runs the tests on an ARM64 runner.
  2026-12-22: the ARM64 JIT catches up with the three x86-64 rounds above: ldst_single's 32-bit forms (imm8 with
  pre / post-indexed writeback through w14, register offset with LSL, literal), BX Rm inline, 32-bit data processing
  (dp_shifted / dp_modimm with the flags as on x86-64: logical S takes C from the shifter or the immediate's
  rotation; dp_register's shifts by register through LSLV / LSRV / ASRV / RORV with CSEL for counts of 32 and more),
  SMULL / UMULL / SMLAL / UMLAL through SMADDL / UMADDL, and IT blocks inline (emit_simple_it: a 16-bit instruction
  inside IT sets no flags; each one under its condition through MSR NZCV + B.cond on the inverse; a last POP / LDM
  or BX on its fast path under its condition, anything else through dc_it_step with ITSTATE set). Verified under
  qemu-user: the 12 s boot's instruction counts and frame identical to --no-jit and --jit-hot 1, jit_smoke, and the
  FLAC / MP3 playback WAVs byte-identical to the interpreter's (the interpreter run natively on x86-64: it gives the
  same results on every host). Speed, measured only under qemu-user (a proxy; no ARM64 hardware here): the 12 s
  boot in 125 s instead of 243 s of wall time, the same 1381 blocks.
  2026-12-22, the countdown loop in the JITs: a profile of V1.8.3's first 4 s (callgrind) had op16_03 at 9 % of the
  host instructions, 6.2 M handler calls from JIT code: the countdown SUBS ("subs rX, rX, #1", excluded from DC_SIMPLE
  so that its handler can skip passes) went through emit_checked on every pass, and with both cores running a 250 ns
  slice holds only a few passes. Now, when the next instruction is "bne / bhi <the subs>" (known when compiling;
  the code-write epoch covers a change), the block computes the skip inline (budget = (run_target - (cycles + 1)) /
  (3 + fetch wait), k = min(r - 1, budget), unless arb), with the handler's flags, cycles, counts and
  loops_skipped; any other SUBS of that form is a plain SUBS. Both keep the handler path's arb and cycle checks
  after it. Host instructions: 4 s 5.23 G -> 4.66 G, 20 s 34.76 G -> 34.19 G; counts, frame and loops skipped
  identical with --no-jit and --jit-hot 1; diff_unicorn 0 mismatches.
  2026-12-22, core B's release time: soc_coreb_reset started core B with its clock where a held core's stands, at
  the step start, while core A, alone in a step of up to 1 ms, could be far past it at the releasing CRU write.
  Core B then ran part of its start-up before its release: MUNIX T10's start-up split read core B's first timer
  stamp up to 0.6 ms before core A's release stamp. The release now goes through emu_core_woken (core B's time
  base = the releaser's time, the step shrunk to it + the quantum), as a wake-up does. M3 (device image): READY
  15.7 -> 32.8 us (device 36.2), restart 263 -> 278 us (295.2), echo unchanged. T10's split at core B 48 / 100 /
  200 MHz: release -> first instruction 0.3 / 0.2 / 0.1 us, -> READY 36.1 / 17.3 / 11.0, -> core A sees it 14.5 /
  6.6 / 5.0.
  Blocks start at branch targets reached 8 times and run straight through the decoded entries (up to 48
  instructions): DC_SIMPLE instructions become inline x86 on the guest registers and flag bytes in core_t (ADD /
  SUB / CMP set the bytes with SETcc; ARM C after a subtraction is NOT borrow); B, BL, B.W, B<c> and CBZ / CBNZ
  are inline (a not-taken conditional branch falls through); IT blocks run inside the block (inline since
  2026-12-21, below); everything else calls its handler with the interpreter's flush and checks (fault, Thumb
  bit, arbitration, core state, fetch region, ITSTATE, code written, cycle target, PC moved). Time stays exact:
  a straight run of register-only instructions is entered only if the cycle target cannot fall inside it,
  otherwise the interpreter runs it. Blocks jump to each other directly through the block table when the
  target is compiled for the same mapping. Blocks are keyed by RAM offset and checked against the mapping they
  were compiled for (address, region, wait states); ram_code_invalidate drops every block overlapping a write
  and bumps an epoch that a running block checks after each handler call. Bug found on the way: a block
  ending in B / BL did not count that branch in its length, so an overlay rewriting just that BL left the block
  in place; the first official-firmware playback check failed on it (core B never started). Regression test:
  run_tests test_jit_block_ending_in_bl_rewritten (fails without the fix). Exactness: with a fixed --rtc the
  three-run boot / settings / microSD playback scenario gives the same instruction counts on both cores and a
  byte-identical WAV with and without the JIT; diff_unicorn --seq runs every sequence through the
  interpreter and the JIT (compiling at the first arrival, ct_set_jit) and requires the same registers, memory
  and cycle count, then compares with Unicorn (8,000 sequences clean; planted errors in a flag and in a branch
  cost were caught); unit tests, MUNIX and official-firmware checks pass. Result: official firmware, 20 s
  emulated, 124.1 G (interpreter) -> 91.7 G host instructions (-26 %; -32 % against the decoded-instruction
  cache commit). Loads and stores still call their handlers with a full flush: inline RAM fast paths are next.
* 2026-11-27, JIT step 2: single loads and stores inline (LDR literal, the 16-bit register / imm5 / SP forms, the
  32-bit imm12 forms; JOP_LDST16 / JOP_LDST12). The fast path is the interpreter's (mem_read / mem_write in
  cpu_int.h) in x86: the core's two data-region entries, the region's wait added for loads, stores need a
  writable entry and then do ram_written's page check (decoded entries on the pages of offset - 2 or offset +
  size - 1); a hit calls ram_code_invalidate out of line and leaves the block if that dropped a block (epoch).
  Misaligned addresses and misses go to the handler out of line with the full flush and checks, then back.
  Same cost as the handler (2 cycles + fetch stall + data wait for loads), cycle target checked after each.
  Testing note: libcputest.so is rebuilt by make test / make build/libcputest.so, not by make; mutation runs
  against a stale library find nothing. Exactness: same instruction counts (20 s: 1395476409) and WAV hash in
  the three-run scenario with and without the JIT; diff_unicorn --seq 16, 6,000 sequences clean; planted errors
  in the load cost and the stored value were caught by the diff, a skipped invalidation call by the two
  self-modifying-code tests. Result: 91.7 G -> 81.3 G host instructions for 20 s emulated (-11 %; -39 % against
  the decoded-instruction cache commit); wall time 23 s vs 29-32 s with --no-jit (loaded host).
* 2026-11-30, JIT step 3: PUSH / POP, 16-bit LDMIA / STMIA and the 32-bit LDM / STM forms inline (JOP_PUSH ..
  JOP_LDM32), on the load / store fast path: one region check over the whole word-aligned range, the region's wait
  once per loaded word, one ram_written page check over the stored bytes (the union of the handler's per-word
  checks), write-back unless a load's list holds the base. A loaded PC is read and checked first (Thumb bit set,
  not EXC_RETURN in handler mode); anything else goes to the handler before a register changes; the block ends
  there and leaves with the PC in the core. Exactness: 20 s count unchanged (1395476409), three-run scenario
  identical with and without the JIT, MP3 and FLAC playback identical (counts and WAV) with and without it;
  diff_unicorn --seq 16, 4,000 sequences clean; planted errors in stored values and write-back caught by the diff,
  in the per-word load wait by the firmware count (the test RAM has no wait states). Result: 81.3 G -> 69.3 G host
  instructions for 20 s emulated (-15 %; -48 % against the decoded-instruction cache commit).
* 2026-11-30, default quantum 1 us -> 250 ns. check_official's MP3 check failed with some RTC values, with and
  without the JIT alike: core B sends two messages on mailbox channel 2 back to back (B->A cmd 0x66, then 0x6b)
  without waiting, and core A, which runs first in a step and so is up to a quantum ahead, only took the doorbell
  after the second had overwritten the first; the file never opened. With 1 us, 4 of 6 RTC values hung the MP3
  start; with 250 ns (and 200 / 500 ns, 2 us at the first value) all played. 250 ns keeps a core's lead on the
  other near a real interrupt latency; cost +1.2 % host instructions on a playback run (100 ns: +5.8 %), nothing
  while only one core runs. The missing wait is confirmed in the stock code (core B sends the 0x66 handshake and
  then the 0x6b read request on the same channel without reading the status); whether the device loses the message depends on core A's interrupt latency (not seen on a device).
* 2026-12-05, the 250 ns quantum was never in effect, and a scheduler fault it uncovered. main.c kept its own
  default of 1 us and wrote it over emu_new's 250 ns, so every run since the entry above used 1 us (the help text
  said 250 ns). Found running check_official on the other official images: V1.8.3 (HIFIYF23) lost the 0x66 handshake at
  every WAV / FLAC / ALAC start (core B sends 0x6b about 190 core-B cycles after it, core A was up to 1 us ahead)
  and the factory 5.0.0 (HIFIYF05) failed ALAC and MP3. With 250 ns in effect, V1.7.8's WAV start then hung too:
  during the playback clock change core A runs in slow mode at 4 MHz (24 MHz / 6, CLKSEL0 0x2005, MODE bit 0
  clear) while it waits for the PLL, one cycle = 250 ns = one quantum; cycles_at() floors, so each step gave core
  A no whole cycle, and the step end moved its local time up to the step end, dropping the part cycle every
  step. Core A stood still while core B (8 MHz) ran; core B's FreqChange wait timed out ("FreqChange timeout!!!")
  and playback never started (with 1 us core A got 4 cycles a step, so this stayed hidden). Fixes: main.c sets the
  quantum only for --quantum; the step end moves only cores that are not running (held, asleep, stalled, locked
  up) up to the step end, a running core keeps its part cycle; the repeat passes count a core as behind only
  while a whole cycle is due (cpu_can_run), which also ends eight empty passes per step for a core a part cycle
  short. A B->A mailbox doorbell now ends core B's time slice at the write, so core A, first in every step, takes
  it before core B goes on. Result: check_official 16/16 on HIFIYF18, HIFIYF23 and HIFIYF05; HIFIYF26 (July
  0.0.0 build) plays every format but runs the microSD clock at 75 MHz (80 MHz for some commands; later builds 50
  MHz), a correct sd-clock-too-fast warning (confirmed in its code: the SD bus-clock routine
  raises the 50 MHz high-speed request to 80 MHz; card clock = PLL / even divider, so 75 MHz at PLL 150 / 300 /
  450 MHz, 80 MHz at 160 / 320). Its first-boot D-pad and second-boot failures (2026-12-06) were the test's:
  HIFIYF26 has no first-boot language list (from its code: the version-mismatch flag that later builds' main menu
  turns into a jump to Settings > Language is never set, the check absent) and opens in zh-CN on the 2 x 3 main
  menu, where Down x2 wraps back to the start; check_official now presses Down once for the D-pad check and, on
  builds dated before 2026-08-19, expects the second boot to open on the same main menu and accepts the
  sd-clock-too-fast warning (any other warning still fails the warning checks). HIFIYF26 now passes all 16 checks. The official-firmware regression numbers (instruction counts, WAV hash) change with the quantum.
* 2026-12-06, underruns told apart, and a gapless check. Every official image showed two I2S underruns in a WAV
  playback run, reported as audible gaps. Debug logs of TX stop and underrun spans placed them: one in a short
  48 kHz session before playback that the firmware feeds a few zero words and stops 0.17 s later, one at the track
  end, 55 ms after the firmware's end-of-track fade reached zero and before it stops TX. Neither is audible, and neither
  is an emulator fault. The I2S model now counts an underrun as audible only when the last frame played was not
  silent, and check_official fails on an audible one (WAV run and the codec runs). New check on V1.8.3 and later
  (header date from 2026-11-23): the mix cut into two FLAC tracks 2.5 s + 37 frames in plays sample for sample as
  the single file does for 4 s across the join (V1.8.3's gapless, checked on a device). Forced onto
  V1.7.8 it fails, as it should.
* 2026-12-06, MUNIX M7c check, CS43198 PCM mute, I2S0 report. check_m7c runs the M7c image (sha256
  95c71233...) through the pre-check of MUNIX docs/m7c.md: B mutes the tone, A steps the mic probe through its
  six settings, Play long powers the path down (DAC supply off, then a NAK) and up (supply on, TX restarts, still
  muted), Up / Down go to 88.2 kHz and back; no reset, warning or underrun. It showed that the CS43198 model kept
  PCM_MUTE_A / _B (0x090003 bits 1 / 0, DS 7.5.5) without effect: B left the tone playing. Now a mute bit silences
  its channel at once (the PCM_SZC ramp and PCM_AMUTE are not modelled). With the mute live, M7c's power-up plays
  0.6 ms of tone 528 ms after TX restarts: the DAC comes back from its supply cut unmuted (reset values) and the
  image wrote the mute only after releasing the output lines. MUNIX confirmed and fixed it (M7c
  95c71233: the mute goes in right after the DAC set-up), and check_m7c now wants silence from B to the end. I2S0 now reports words read, non-zero words and words lost at the end of a run; M7c
  loses words between its capture windows by design (it empties the FIFO before each). An I2S1 stop is logged
  once (XFER and CLR both stop it).
* 2026-12-19, CPU timing: APB reads, exception return, tail-chaining. M2's timings were 8-20 % shorter than on
  the device. Counted per round trip in the emulator: an IPC round trip is 691 instructions, two PendSV entries and
  returns and 8 TIMER reads (the timestamps); a notification round trip 353 instructions with the same exceptions
  and reads. Charging the AMBA APB transfer (1 + 2 x core/pclk cycles per read, 5 at M2's 48 / 24 MHz), 10 cycles
  per exception return (was 0) and 6 for tail-chaining (was 12) gives IPC 686 (device 726), notify 366 (396),
  lateness 434 (489-500). The rest is left for the MUNIX T10 timing image rather than fitted. M3 rebuilt at MUNIX
  HEAD carries a larger core-B executive, so its restart is not comparable to the device's; the device-tested M3
  (8d121ad, rebuilt byte for byte) gives echo 39.2 us (device 42.2), READY 14.0 (36.2), restart 171 (295).
* 2026-12-19, save states (src/state.c, one `*_state()` per module). Structs are written whole; on load the host
  pointers and event callbacks named in each keep list stay this process's. Events are identified by their place in
  creation order (host events such as the input script are left out), and the heap array is restored in its saved
  order so events due at the same moment fire in the same order. Saving and loading both restart the code caches
  cold (decoded instructions, JIT blocks, hotness counts): warm caches end a step at another instruction boundary,
  which kept time exact but let the two runs drift apart by an instruction. Checked bit for bit (picture, audio,
  instruction counts after the load) on the official V1.7.8 and V1.8.3, MUNIX M6B / M7C / M8B and Aerogel 1.6; the
  first M8B check found the mailbox missing from the state. A compatibility chunk (cards, their contents, devices,
  events) is checked before a load changes anything.
  The built-in USB host joined the state on 2026-12-20: in `--usb pc` mode its event is a machine event and the
  struct is saved with its callbacks as indices into a table and its transfer buffer as an offset into the struct
  (in that mode every buffer is the host's own); the USB setting is part of the compatibility chunk. In `--usbip`
  mode the host stays outside (its client can't be saved) and replays a plug-in after the board's VBUS is restored.
* 2026-11-30, DMAC1 hardware handshake for the SD / eMMC hosts (requested for MUNIX M6b;
  TRM ch. 8 CFGx / CTLx, ch. 10 FIFOTH / CTRL / STATUS). DMAC: a channel whose peripheral side uses hardware
  handshaking (HS_SEL_SRC / HS_SEL_DST = 0) asks the peripheral on SRC_PER / DEST_PER before each transaction and
  moves SRC_MSIZE / DEST_MSIZE items per burst request (or what is left of the block), one per single request;
  without a request it waits until the peripheral raises one (dmac_hs_connect / dmac_hs_request). Interfaces
  nobody connects (VOP request 14, DMAC2) keep the earlier stall / bus_wait model. MSHC with CTRL bit 5: burst
  request while the FIFO holds more than RX_WMark words (reads) or at most TX_WMark (writes), single requests at
  the end of a read until the FIFO is empty, data transfer over only then, no RXDR / TXDR in DMA mode, STATUS
  bit 31 = dma_req; SDMMC on request 12, EMMC on 13. M6B now runs clean with --strict: DMA 2 MiB reads at 22.4 MB/s
  on both cards (device 19.8 internal / 18.9 microSD; PIO 11.0 / 11.0 vs 10.6 / 8.5), a 3 MB microSD file's CRC
  equal to the host's; check_munix m6b added (strict run, >= 16 DMA transfers from each host FIFO). The emulated
  DMA rate is ~13-18 % above the device's: the card side has no per-block read latency (N_AC) between the blocks
  of a CMD18, and the microSD's slower PIO rate on the device points to a card-specific latency too [?].
  Official firmware unchanged (no host DMA use): three-run scenario counts and WAV hash identical.
* 2026-11-30, CS43198 from its public data sheet DS1156F2 (gaps found with MUNIX M7a). Every
  register reads its DS ch. 6 reset value until written (was 0; revision IDs, "x" in the DS, read 0); writes to the
  ID, HP status and interrupt status registers are ignored. Fixes: XTAL ready sets bit 4 (XTAL_READY_INT), not bit 7
  (DAC_OVFL_INT); PCM volume resets to 0x78 (-60 dB), not 0. Headphone detect (DS 4.4.1, 7.5.11-12, 7.6.1):
  HP_DETECT pulled up inside, a plug pulls it low; HPDETECT_CTRL = 11 debounces the level (after HPDETECT_INV) with
  the rise / fall times (0 / 250 / 500 / 1000 ms) into PLUG_DBC / UNPLUG_DBC and sets the sticky, read-cleared
  PLUG_INT / UNPLUG_INT; CTRL = 00 clears both. Enabling counts the current level as a new state [inferred]. Which
  jack drives the pin on the AP30 is open until M7a's device run: `--dac-hp-detect none|3.5|4.4` / [board]
  dac_hp_detect, default none (pin floating = no plug). The audio power lines (GPIO2_2 / 2_14 / 1_4 / 2_1) still do
  not affect the DAC, also until M7a. M7A runs clean with --strict: register dump = DS reset values, plug / unplug
  shown with the 4.4 mm wiring. Stock playback unchanged (three-run scenario identical; the stock firmware writes
  the volume and never polls XTAL ready).
* 2026-11-30, card read latency: a pause before each further block of a multi-block read (sdcard block_gap_ps),
  fitted to MUNIX M6b R1's DMA rates: internal 3.0 us, microSD 4.1 us (one card measured) [measured fit].
  Emulated M6B now: DMA 19755 / 18928 KB/s (device 19756 / 18929). PIO stays 10986 on both (device 10635 /
  8523): the microSD's slower PIO on the device is not explained by a per-block pause (its DMA rate would drop
  too) and is left open [?]. The official firmware reads storage a little slower, so the regression baseline
  moves: three-run scenario coreA 1677222727 / 942730317 / 2454641282, coreB 6974290, WAV 9cbf4fd446b82670.
* 2026-12-20, HIFIACC's APE filters (src/soc/accel.c). The TRM lists the function only; the register use is
  echo-mini-newfw's (docs/HIFIACC.md, from the Echo Mini's stock APE module [EM]) and was seen again with
  `--trace-dev hifiacc,dmac2` on official V1.8.3: when a stream opens, +0x0c = 0x1000 << 15, +0x20 = the
  configuration, then the same | 0x200000, +0x10 = 3, +0x00 = 0x01080108, +0x04 = 0x830083 and a start with no data;
  then per channel and block of 4096 samples, +0x0c = function (0 = Y, 1 = X) | n << 15, +0x20 = 0x80000000 and then
  the configuration, the start, and the in-place DMAC2 transfer; the end is read from DMAC2 (RawTfr), not +0x08.
  The model: the configuration word as a whole picks one of the four filter sets of Monkey's Audio levels 2000-5000
  (orders 16; 64; 32 + 256; 16 + 256 + 1280; shifts from the nibbles at bits 16 / 12 / 8), bit 31 picks the
  adaptation of file versions 3980 and later, each channel keeps its own memories across blocks, a write with bit
  21 set clears both. Results: mixes encoded by tests/apeenc.c (our own encoder, checked against ffmpeg with CRC
  checks for every level, both versions, mono and stereo, 16 and 24 bit) play identically to the WAV on V1.8.3:
  level 5000 over frame boundaries, level 4000 as file version 3970, levels 2000 and 3000, mono, and 24-bit 96 kHz
  at levels 5000 and 4000 (3970); check_official's APE boots pass on V1.8.3, V1.7.8, 5.0.0 and the July build. Not on a device: whether
  the hardware matches the format's maths in corner cases (saturation, 32-bit overflow of the dot product) is
  open.
  2026-12-25: that 0 is Y (R - L) and 1 is X was read off V1.8.3 at work: with left = right, function 0 gets only zeros, with
  left = -right function 1 does (level 2000, 6 s of noise); 0 comes first in each block, as Y does in the file.
* 2026-12-20, exFAT cards and read latency (prompted by third-party firmware whose cover decoder re-walked a path
  every slice and ran 2-3x slower on a device with an exFAT card than emulated). src/storage/exfat.c builds exFAT volumes from
  the public specification (boot regions with checksum, one FAT holding chains only for the bitmap, up-case table and
  root; files and folders contiguous with NoFatChain; up-case table generated from Unicode simple mappings by
  tools/gen_exfat_upcase.py); `--sd-fs exfat[:CLUSTER]`. Checked by fsck.exfat and by an independent reader in
  run_tests (set checksums, name hashes, every byte). `--sd-read-latency m6a` sets the microSD's first-block access
  time to a fit of MUNIX M6a R1's PIO CMD17 means (805 us + 198 clocks, High Speed 650 us + 198 clocks): emulated
  11189 / 899 / 732 us at 400 kHz / 24 MHz / 48 MHz against 11190 / 905 / 730 measured. Off by default (100 us,
  which the internal flash matches) so existing timings stay comparable; one card measured, other cards differ.
  2026-12-23, what that fit stands for: M6a's CMD17s read sectors 97 apart with a 10 ms sleep every 8 reads; T11 read
  consecutive sectors, 8 or more per command, on the same card and paid the same first-block time per command.
  2026-12-24, the card's read buffer (sdcard buffer_ps): a read command that starts in the 4 KiB page of the last
  sector read takes 165 us instead of the access time. Basis, all on that one 512 GB card: M6a and T11 never start two
  commands in the same 4 KiB and paid the full time; a third-party firmware that verifies its index with ~2300
  consecutive CMD17s took 1517 ms per list step, emulated 2822 ms with the full time for each and 1518 with the
  buffer. 165 us is fitted to that one figure (200 us, 1532 ms, before the CPU's fetch unit and divides); T11's 8-sector commands rule out a page over 4 KiB, a smaller one with
  a shorter time would fit as well. A write empties the buffer [?]. T11 and M6a emulate as before
  [inferred; per-command times to be measured: MUNIX T22].
  2026-12-22: the default since MUNIX T11 (read rate by command size on the same card), with the pause between
  blocks refitted from 4.1 to 0.55 us: T11 measured / emulated KiB/s 4007 / 4001, 11173 / 10668, 17262 / 17459,
  19722 / 19531 at 8 / 32 / 128 / 256 sectors per command, 19940 / 19971 spinning; the internal flash 8000 / 8000,
  16000 / 16004, 18287 / 18581, 19350 / 19526, 19696 / 19692 unchanged. M6b's one DMA pass on the card measured
  18929 against 19954 now (the 4.1 us had been fitted to it; T11 takes the best of three). PIO reads on the card
  measured 8523 (M6b) against 10934: the card is slower when the host stops its clock with a full FIFO, which is not
  modelled [open].
  2026-12-24, no busy after the CMD12 that stops a read (20 us before, a guess). MUNIX's driver sleeps in 200 us
  steps while a transfer runs, so the time of one short read is a whole number of steps plus the fixed cost around
  them: M10b's and M11b's app loads took 672, 673, 883 and 1091 us on the device; the same images here, over a sweep
  of the access time, 672, 674, 883 and 1092 without the busy, 691, 693, 900 and 1111 with it [measured]. The internal
  flash's pause between blocks refitted from 3.0 to 3.15 us. T11, the image the device ran, measured / emulated:
  internal 8000 / 8000, 16000 / 16189, 18287 / 18553, 19350 / 19367, spinning 19696 / 19697; microSD 4007 / 4101,
  11173 / 10669, 17262 / 17427, 19722 / 19693, spinning 19940 / 20004. The same loads show that the card's access
  time varies from read to read (about 370 to over 600 us for a small file); one fixed time is modelled [open: T22].
  With the access time of 2026-12-22, HIFIYF05 / 18 (WAV, FLAC, ALAC, APE) and HIFIYF26 (FLAC) started playback 5 s late in check_official:
  core B's handshake (0x66) and next read request (0x6b) go out back to back on mailbox channel 2; core A reads the
  card inside its mailbox interrupt with SysTick held off, so a tick due during the 0.7 ms read is taken right after
  the reply, the handshake is overwritten and the player waits out its 5 s timeout (a 100 us read made a pending tick
  about 7x rarer; the test's fixed taps happened to miss it). check_official's playback runs now last 42 s instead of
  36 s. MUNIX M8a: one 44 ms main-loop stall at the 192 kHz track's open (GAPS 1; reported to MUNIX).
* 2026-11-30, JIT indirect exits: after a handler that moved the PC (BX, POP / LDM with PC through the handler,
  LDR PC, exception entry) once every exit check has passed, and after the inline POP / LDM with PC, the block
  looks the new PC up in the block table at run time (same mapping, fetch-wait and cycle-target checks as a
  direct chain) and jumps into that block instead of returning to the dispatcher. Exactness: three-run
  scenario identical with and without the JIT; diff_unicorn --seq 16, 4,000 sequences clean; make test, MUNIX
  and official checks pass. Result: 69.3 G -> 62.0 G host instructions for 20 s emulated (-10.5 %; -54 % against
  the decoded-instruction cache commit); 20 s in 12-13 s of wall time (shared host, load ~4).
* 2026-11-30, I2S0 receive from the ACODEC ADC (src/soc/i2s0.c; for MUNIX M7c's microphone probe, which
  MUNIX specified): I2S0 as slave of the ACODEC's I2S master (I2SCKM MST + SCK_EN, GRF_IOMUX_CON
  bit 12), rate clk_i2s0 (CLKSEL4) / (MCK_DIV + 1) / 64, 32-word FIFO, RXDR at 0x28 and 0x800-0xBFC, RFL, RXFI,
  RXOI (lost words) with RXOIC. The ADC, when powered, unmuted, clocked and enabled, gives a small DC per channel
  plus about -102 dBFS noise: a stand-in, nothing measured. ACODEC registers now start at the TRM reset values
  (RTCFG2 0x07, ADCCFG0 0xD8, ...). The I2S0 stub is gone.
* 2026-11-30, M7b device results (munix tests/results/2026-11-30-m7b-ap30.toml). ACODEC PLL:
  the stock 176.4 kHz entry (VCO 564.48 MHz) runs +6837 ppm, modelled as that (still a hardware warning, now
  with the measured figure; other out-of-range settings exact); the five in-range rates are exact. CS43198
  PDN_DONE 48 ms after PDN_HP (device STOP phase 81 ms, emulated 84; it never came before, so the driver's poll
  timed out). 2026-12-23: the ramp steps with LRCK and stands still while I2S1 TX is stopped, and with it PDN_DONE:
  on an AP30 a firmware that stopped TX before PDN_HP never saw it within 100 ms at any rate change, the same firmware
  with TX left running saw it after 25 and 43 ms. Not matched: the emulator gives PDN_DONE at the first
  poll there (that firmware fades at 1 dB/ms itself, in 3 dB steps every 3 ms, then stops TX for 40-100 ms). 25 and
  43 ms would need a steady ramp of 0.78 dB/ms leaving 48 kHz and 0.68 leaving 44.1 kHz, but M7b's single mute from
  -40 dB fits 1.08 (81 ms; 89 ms at the change to 48 kHz), so no single speed fits both. Open: a cost per volume
  write, or time the DAC needs after LRCK restarts. Not the I2C time: M7b's output-on phase (8 accesses and 12 ms) is
  17 ms emulated, 16 on the device. With the ramp over PDN_DONE comes at once, clocks or not [?]. Output path: GPIO1_4 = amp enable (high = on), GPIO0_12 = source (1 = away, input pull-up), with
  GPIO2_1 mute as before; GPIO2_14 no effect. Both jacks carry the output.
  check_munix m7b (munix c383a61): one WAV per rate (48 / 88.2 / 96 / 176.4 / 192 / 44.1 kHz), tone and level
  (-49.1 dBFS) as the image plays them, 176.4 kHz at 177606 Hz, no underrun.
* 2026-11-30, M7a device results (munix tests/results/2026-11-30-m7a-ap30.toml). DAC supply:
  GPIO2_2 output high = on; otherwise the CS43198 NAKs its address, and powering it again starts from the reset
  values (GPIO1_4 / 2_14 / 2_1 do not affect the control port). I2C: after a NAK the controller completes no
  further phase until the CRU SOFTRST1 block reset (bits 10-12); a START or data phase meanwhile is a hardware
  warning (`i2c-after-nak`), a STOP just does not complete. DAC reset values from the unit: revision A1,
  subrevision 06, PCM filter 0x090000 = 0x0A (DS 0x02). HP detect: one PLUG_INT at enable; UNPLUG_INT reads as a
  level while UNPLUG_DBC is set; the DAC pin sees neither jack (dac_hp_detect default none, now measured). Jacks:
  GPIO0_13 = 3.5 mm, 1 = plugged; GPIO2_8 stays 1, the 4.4 mm plug changes no input.
  check_munix m7a (munix 1a9bf3c): 2 NAKs (before the lines, GPIO2_2 low), a block reset after each, the stock
  line order and gaps from the GPIO trace, the headphone-detect part reached; --strict.
* 2026-11-29, core B's accelerators (src/soc/accel.c, own code, from AP30 dualcore.md § Accelerator behaviour;
  nothing measured on an AP30 yet). IMDCT36: 36-point transform on the store of the 18th input, x 2^-12 in mode 3,
  IRQ 7 1 us later until +0x80c is written. SYNTH: MPEG-1 subband synthesis on the store of the 32nd input
  (matrixing, per-channel 16-slot history, 512-tap window, sat16(round(y x 2^-13))), outputs in place, +0x80c
  status and IRQ 1 after 3 us; a store into SRAM1 (stock only zeroes it) clears the history. The window is a ROM
  in the block (TRM ch27; the stock MP3 module was checked and the
  firmware never loads one), so the model carries the standard D[512] (ISO 11172-3 table 3-B.3; values from the
  public-domain PDMP3, src/soc/synth_window.c, NOTICE). HIFIACC: FLAC (function 5) and ALAC (function 3) filters in
  exact integer maths behind the FIFOs at +0x40 / +0xa0, done bit +0x08[15] gated by +0x04[15]; an empty output
  FIFO makes the DMA channel wait. APE (0 / 1): modelled since 2026-12-20 (note above). FFT (2) and MAC (4): pass-through with a hardware warning. DMAC
  fixes: a channel whose source is not ready (bus_wait on the read) no longer writes the destination; DMAC2 uses
  core B's address map: stock passes HIGHRAM addresses at 0x0100xxxx (dualcore.md § DMA transfer), and the
  HIGHRAM0 alias at 0 is accepted as well [inferred]. Results (official V1.7.8, tests/check_official.py): a noisy
  three-tone signal decodes identically as WAV, FLAC (flac -8) and ALAC (ffmpeg), 352,800 samples compared; planted
  errors in either filter break that. MP3 (lame 192 kbit/s) against ffmpeg's float decoder: residual median 0.8 LSB,
  max 5.6 LSB at a fitted gain of 0.9995 (the spec quotes 1-2 LSB for the device; the firmware's fixed-point
  layer III adds its own error).
* 2026-11-25, step e: named input actions with configurable bindings (TOML subset parser, own code), timed
  input scripts for headless runs, the volume-wheel encoder (one phase-A edge per step, direction by the
  firmware's A == B rule), headphone and microSD detect pins, USB power toggle. MUNIX T0's keys work end to end
  (Function -> bit-band test, Up -> SYSRESETREQ, the action survives in PMU_SYS_REG0 across the reset).
  Assumptions to confirm on the device: steps per detent, headphone pin roles and polarity, bit-band alias wired.
* 2026-11-25, step f: core B with the mailbox (4 channels per direction, DAT write = doorbell [EM], IRQ 9+ch to
  the receiving core only), HIGHRAM reachability from the CRU gates / resets and PD_HIGH (gated bank or
  interface = bus stall), and the rules measured in the M3 device run: no status bit rises while core B is held
  in reset or hclk_cal_core is gated. With PD_HIGH down it reads 0 and takes no store (hwwarn; device T35);
  GRF core status reads 2 for core B idling in WFI. Scheduler: a newly scheduled event or core B's release ends
  the running step early, so a single-core step no longer runs up to 1 ms past them.
  MUNIX M3 passes; probe bits, HIGHRAM retention, exclusives and core status match the device. Timing gaps:
  READY 13.4 us (device 36.2), restart 170 us (295), echo 38.8 / 39.0 us (42.2 / 42.9), PD_HIGH down / up
  46 / 115 ticks (33 / 121). Core-B start-up cost is not calibrated yet.
* 2026-11-25, step g: storage. SD/MMC hosts (DesignWare MSHC layout from TRM ch. 10: registers, RINTSTS bits,
  STATUS fields, 32-word FIFO, PIO with watermarks, card clock from CRU_CLKSEL7 and CLKDIV, the clock stops on a
  full/empty FIFO), an SD 2.0 card model (simplified physical layer spec; SDHC for the microSD, the internal chip as
  measured by MUNIX M6a: standard capacity, byte addressing, CSD 1.0), a three-layer disk (overlay /
  synthesized / read-only file extents) with saved overlays, an MBR + FAT32 formatter, and the AP30 flash layout
  from AP30 storage.md. The IDB check the stock firmware makes (sector 0 word 0xFCDC8C3B, sector 1 "NANO" at +0x0a,
  system zone MiB at +0x02, loader version at +0x16) is documented in hidizs-ap30-docs (formats/idb_and_flash_layout.md).
  Findings while bringing it up: the stock driver fills the FIFO before it sends a write command; with no system
  zone in the IDB the firmware would put part 1 at physical 0x2000 and write its settings over FW1 (now a hardware
  warning for the boot area). The official V1.7.8 image boots to the language list, takes keys, reaches the main
  menu, and boots past the language list from a saved overlay.
  CPU bug found through the firmware (fixed, regression test): when an exception handler returns from inside an
  IT block whose ITSTATE equals the interrupted code's, the interpreter advanced the restored ITSTATE once more,
  so the interrupted IT block's next instruction ran unconditionally. In V1.7.8 this hit the message check's
  "it ne; movs r0, #1" and made the power-off service see a power-off request (WELCOME -> GOODBYE on one boot path,
  timing-dependent). Found with --trace-pc and --watch. Same family: SVC inside an IT block stacked the SVC's own
  ITSTATE instead of the next instruction's. Both are invisible to the Unicorn differential test (no exceptions).
* 2026-11-25, step h: audio. I2C controllers (Rockchip layout, TRM ch. 22) with slaves: the RTC (PCF8563-class,
  I2C0 0x51, host time) and the CS43198 (I2C1 0x33: MAP + control-byte protocol, sparse registers, power / OUT_FS /
  volume / rate code, data-sheet rules as warnings). ACODEC PLL (TRM 9.3.1 formula, Echo Mini output-divider
  codes, 200 us lock, VCO range warning). I2S1: 32-word FIFO drained at the rate from PLL -> CLKSEL3 -> CKR, DMA
  handshake (a DMA write waits while the FIFO is full; a CPU write to a full FIFO is lost), underrun accounting.
  Audio sink: WAV writer and SDL3 stream. microSD from a host folder (FAT32 with LFN, file data as read-only
  extents).
  Findings, all from running V1.7.8 (to the specs owner): I2S TXDR is also decoded at +0x24 (the stock DMA writes
  there; the TRM lists only 0x400-0x7FC); TXCR.HWT = 1 means "low 16 bits valid, one sample per word" and applies
  to 16-bit data only (TRM text; audio.md has it inverted); the stock playback uses VDW 32 with 16-bit audio in
  the upper half. The core-B start's first mailbox write comes 37.9 us after PD_HIGH power-up without polling.
  Emulator bugs found on the way: power-domain transitions applied only at step boundaries (a core running ahead
  saw PD_HIGH still off: now applied lazily at the core's time, like the VOP), synthesized disk chunks shadowing
  file extents added later (per-sector mask now), one RCA for every CMD3 (the firmware asks again until it
  changes), and a panel MADCTL model that mirrored native-order writes (fixed from M4N: MV first, then MY on
  physical rows, MX on physical columns; physical row 0 at the right edge).
  Checks: tests/audio_test.c (rate from the PLL chain, DAC level, mute, RTC); check_official plays a generated
  tone from microSD and checks 440 / 660 Hz at -43 dB (the stock volume curve at the default volume 30).
* 2026-11-25, speed step 1. Exact countdown-loop skipping: "subs rX, rX, #1; bne/bhi <subs>" (the
  firmware's delay loops on both cores) runs in whole passes within the cycle budget; registers, flags, cycles and the
  instruction count equal single-stepping (test). 14 % of core A's and 49 % of core B's instructions in a boot +
  playback run. Two-entry data fast path (SYSRAM0 stack/data and SYSRAM1 literal pools alternate). Scheduler:
  a core asleep in WFI/WFE no longer forces 1 us interleaving; a wake-up brings it in at the waker's time and
  cuts the step to one quantum; passes repeat so a core woken by the other one still runs within the step (M3
  timings unchanged within 1 us). CRU: PLL fractional mode (DSMPD = 0: FBDIV + FRAC / 2^24).
  --profile FILE samples core PCs every 997 cycles of running (guest time; sleep takes no samples, and the count
  carries over between time slices, so short slices with both cores running neither add nor lose samples).
  Finding: the stock firmware runs core A at 200-225 MHz (PLL 1350 MHz fractional / 6) and core B at up to
  450 MHz during operation, and its main loop polls messages without WFI. Real time therefore needs ~200-225
  million emulated core-A instructions per second; the interpreter does ~55 million (122 host instructions per
  emulated instruction). Headless results (frames, WAV) do not depend on host speed; the window paces to real
  time when it can and otherwise runs as fast as it can (audio then stutters).
* 2026-11-25, codec survey (official V1.7.8, tone files from ffmpeg / lame / flac on a microSD card):
  WAV, AAC (M4A) and Ogg Vorbis decode correctly in core B software (440 / 660 Hz at the expected -43 dB);
  FLAC decodes a pure tone (subframes that do not use the accelerator) but not a "flac -8" signal: its LPC
  frames go through HIFIACC (stub); MP3 waits on IMDCT36 / SYNTH (stubs). The TRM (ch26-28) has only overviews of
  these three blocks; behaviour specs were requested from the specs owner (dualcore.md / audio.md) and the models
  wait for them (clean room: no SDK driver code). DMAC: transfer types 2 and 3 (peripheral to memory /
  peripheral) with DMAC flow control are now modelled; a non-requesting peripheral makes the channel wait.
  Note for scripts: on the file list, the first long press on a file reads its tags (core B starts briefly);
  playback starts with the next press.
* 2026-12-21, timing recalibration against MUNIX T10 (section 3). Before / after / device, cycles per operation at
  48 / 200 MHz: NOP-loop pass 12 / 17 -> 11 / 12 (device 11 / 12); taken B.N 3 / 3.5 -> 2 / 3 (2 / 4: the device
  adds a cycle for back-to-back branches at one wait state); SVC in and out 14 / 24 -> 26 / 30 (26 / 29); two
  tail-chained interrupts 34 / 51 -> 34 / 39 (30 / 37); core A to HIGHRAM0 load 2 / 2 -> 8 / 13 (8.4 / 12.5); core
  B to SYSRAM0 load 2 / 3 -> 9 / 7 (9.4 / 7.3). Images the device ran, rebuilt bit for bit from MUNIX: M3 echo
  39.2 -> 39.9 us (device 42.2), restart 171 -> 263 us (295); M4D busy loop 307 -> 312 (300), CPU frames
  unchanged (bus-bound, equal to the device); M2 IPC round trip 686 -> 641 ticks (726); T13 FREE (200 MHz)
  service 14.3 -> 18.0 M rounds/s (16.4), direct drawing 8.7 -> 12.6 (9.3). The old per-word fetch charge had
  made 16-bit code at one wait state ~40 % slow and so hid part of what is still missing. Found on the way: an
  SVC or fault never paid its entry; SysTick lost the part of a tick in progress on every read of its control
  register (MUNIX T0 measured 47 MHz); exactness kept (the same instruction counts and frames with the JIT on
  x86-64 and ARM64 as without). Tests: run_tests test_systick_reads_lose_no_ticks.
* 2026-12-24, load / store hand-over (section 3) and what is still missing. The rules before counted a lone load as 2
  and a lone store as 1 and left 1-2 cycles per T10 pass unexplained, wherever a run of accesses began. One rule, a
  cycle to hand the data bus over, covers those rows; two special cases went with it (+1 for a load whose result the
  next instruction reads, +1 for a load after a store to the same word). Largest difference left in rows H1-H4, H9 and
  H10: 0.03 cycles. MUNIX T16 (JPEG covers decoded at 200 MHz, not used for the fit), ms per cover, device / before /
  now: 96 / 88 / 92, 215 / 189 / 197, 526 / 472 / 492, 154 / 138 / 144, 123 / 109 / 115, 287 / 253 / 264, 321 / 289 /
  301.
  Images the device ran, before / now (device): M2 round trip 680 / 715 ticks (726), notify 363 / 380 (396), timer
  lateness 432 / 453 (489-500); M3 echo 40.0 / 41.5 us (42.2), restart 284.7 / 290.8 (295.2); T13 FREE 18.1 / 17.9
  and 12.4 / 11.8 M rounds/s (16.4, 9.3). One moved away: M3's core-B start 34.5 / 32.2 us (36.2). Core B's READY
  doorbell arrives while core A is still switching to its idle task, so the figure depends on how the two overlap,
  and core B's part is too short (its bss in its code bank, below).
* 2026-12-24, the fetch unit (section 3). What was left after the hand-over: taken branches at W = 1 (T10 E1-E4 4.00 /
  4.25 / 4.01 / 5.98 cycles, emulated 2.99 / 2.99 / 3.00 / 4.74) and accesses to the code's bank (B3, H7). The buffer
  size is fixed by E4 (two words would give 5.12); the store's single cycle by H7, whose totals per 8 stores, 18 and
  22 cycles, leave no room for 1 + W each. Now: E1-E4 4.00 / 4.24 / 4.00 / 6.00; B2 at W = 1 1.25 (device 1.25,
  before 1.12: the loop's branch waits for the last fetch). Images not used for the fit, before / now (device): T16 ms
  per cover 92 / 92 (96), 197 / 205 (215), 492 / 505 (526), 144 / 148 (154), 115 / 114 (123), 264 / 274 (287), 301 /
  309 (321); T13 FREE 17.9 / 16.1 (16.4) and 11.8 / 10.2 (9.3) M rounds/s; M4D busy loop 318 / 300 % (300); M3 core-B
  start 32.2 / 35.0 us (36.2); M2 round trip 715 / 716 ticks (726); core B from its first instruction to READY in
  T10's split (MUNIX c8d0566, which the device ran), clearing 784 bytes in its code bank, at 48 / 100 / 200 MHz: 32.0 /
  40.6 us (45.3), 15.3 / 19.5 (21.5), 11.0 / 14.5 (17.5). Instruction counts (HIFIYF23, 20 s): 1,627,612,804
  -> 1,491,584,231, the same frame; x86-64, ARM64 (qemu-user) and Windows (Wine) alike in all three modes.
* 2026-12-24, what is left of T16. Counting every instruction of the seven covers by class and fitting the missing time
  (0.8-4.3 M cycles each) to the counts named two causes. Divides were charged too much: the interpreter went by the
  divisor's leading zeros only (8.6 cycles on average), the Cortex-M3 TRM says 2-12 by both operands with an early end
  when they are close in size. Now in proportion to the quotient's length (4.6 on average; the exact steps are not
  published, so inferred). And accesses to the code's bank cost about a cycle more than charged: data after a fetch now
  waits a cycle for the bus, which T10's rows confirm (B3 1.62 / 2.99 -> 1.75 / 3.24, device 1.87 / 3.48; H7 1.75 /
  2.49 -> 2.00 / 2.74, device 2.25 / 2.75). Tried and refuted by B3: a fetch waiting after data as well (2.62 / 3.99),
  fetches always going first (2.12 / 3.87). Now, before / after (device): T16 92 / 92 (96), 205 / 205 (215), 505 / 505
  (526), 148 / 148 (154), 114 / 116 (123), 274 / 274 (287), 309 / 308 (321) ms: the two changes cancel in the totals,
  but the rest is now even, 4-6 % on every cover, and follows no class of instruction. T13 FREE 16.1 / 16.1 (16.4) and
  10.2 / 9.9 (9.3) M rounds/s; M3 core-B restart 290.8 / 296.0 us (295.2); M2 round trip 716 / 718 ticks (726); core B's set-up at 48 /
  100 / 200 MHz, not used for the fit, 40.6 / 44.7 (45.3), 19.5 / 21.5 (21.5), 14.5 / 15.5 us (17.5). HIFIYF23,
  20 s: 1,491,584,231 -> 1,448,495,709 instructions, the same frame, the three modes alike.
  T10 C2 (an interrupt's entry + return 21.00 / 25.98 cycles, emulated 25.5 / 28.5) stays open: with SVC at 26 / 29 the
  two totals don't say where the pended interrupt is taken between the store, the DSB and the ISB.
* 2026-12-24, audio decoding. A player's log of a third-party firmware gives the longest decode step per 5 s; the same
  image and files here were 9-14 % too short on core B (200 MHz, code and data in different banks), against 4-6 % for
  T16. Counting core B's instructions for five files (FLAC 16-bit, 24-bit and 24-bit / 96 kHz, MP3) led to two rules the
  Cortex-M3 TRM (DDI 0337G, table 18-1 and 18.3) has and the model did not:
  - SMULL / UMULL take 3-5 and UMLAL / SMLAL 4-7 cycles by the operands' sizes, SMLAL one more than UMLAL. Now 3 / 4 / 5
    (SMLAL) plus one for each operand that doesn't fit 16 bits [inferred: the TRM gives the ranges only]. Nothing was
    fitted here. 24-bit audio has one wide operand (6), 16-bit audio none (5, as before).
  - a load with base update isn't pipelined: 2 cycles, not 1, directly after another load, and the load after it as well
    [the latter inferred]. The TRM's exception (1 cycle when the next instruction reads no register) is not modelled.
  Longest step in ms, before / now (player): 24-bit FLACs 26.1-26.8 / 27.8-29.3 (28.2-30.2) and 24.9-27.1 / 27.3-29.7
  (29.6-30.6), MP3 5.45 / 5.70 (6.23), 16-bit FLAC 3.52 / 3.51 (3.84), 96 kHz FLAC 4.45 / 4.54 (4.91). T10's rows have
  neither case and stay; T16 206 / 506 / 149 / 276 / 309 ms on five covers (1 more each). What is left, 3 % on the
  24-bit files and 8-9 % on the others, fits several unrelated instruction classes equally well, so no rule was made of
  it; it needs rows of its own on a device (shifted operands, long multiplies, base updates, addresses just computed).
  HIFIYF23, 20 s: 1,448,495,709 -> 1,448,495,473 instructions, the same frame; 11 s of 24-bit playback alike on x86-64,
  ARM64 (qemu-user) and Windows (Wine). Test: test_cycles_by_operand_size_and_base_update.
* 2026-12-24, power in input scripts. `reset` requests the watchdog's kind of reset, `power_cut` the power cycle of
  --power-cut without a torn sector (a sector in progress keeps its old contents). Powered off (POWERHOLD low, no USB
  power) with a later Power press or USB power in the script: soc_power_off resets every device with RAM lost and holds
  both cores, so only the clock, the RTC and the script go on; the press then requests a power-on reset, with the key
  still held when the firmware looks at it. In the window the program still closes at power-off. The panel had kept its
  settings and picture memory across --power-cut. Tests: class Power in run_tests.py.
* 2026-12-24, T13's direct mode looked at again (FREE 9.91 M rounds/s, device 9.34 M; service mode 16.41 / 16.39 M; the
  image the device ran). Its frame draws 29,808 text pixels in one loop of 19 instructions, 35 cycles per pixel here;
  the device needs about 3 more. The display bus takes 14 cycles per pixel and isn't the limit, and M4D's frames of
  plain stores, which it does limit, agree within 0.1 % (20,723 / 20,733 us at 48 MHz, 5,699 / 5,701 us at 200 MHz),
  so they say nothing about the store's own cost. Whether the missing cycles belong to the store to the VOP or to the
  other instructions can't be told from this: the same loop with a store to RAM has to be timed on a device.
* 2026-12-24, the VOP's FIFO. M4D prints the time of a DMA frame with the driver's drain after it, at least the time a
  64-entry FIFO needs plus 10 us. All nine times were short here, by 49-52 words' time at 48 MHz and 108-120 at 200 MHz,
  whatever the word's length (26 to 110 cycles). With the drain's fixed part taken off, the device's DMA ends with 10-20
  words left to send, the model's with 128: 64 in the FIFO, which was kept full, and the last batch of 64, whose
  interrupt came when the batch started. The TRM (15.4) has watermarks "almost empty" (bits 12:8) and "almost full"
  (4:0, a value below 2 counts as 2) for the FIFO, both 0 at reset, and neither MUNIX nor the stock firmware sets them.
  Now request 14 is raised when no more entries wait than "almost empty" says, and a store waits when only "almost
  full" entries are free. Depth 32: M4 R4's STATUS line field moved on by 60 pixels, 30 words, after a burst of stores,
  which is 32 less the 2 (the "44" in the old comment was that drain's 44 us read as words). Nothing was fitted. M4D,
  before / now (device), us: 48 MHz 19253 / 19279 (19281), 22213 / 22244 (22245), 28133 / 28172 (28172), 39973 / 40027
  (40028); 200 MHz 4636 / 4650 (4650), 5348 / 5365 (5366), 6775 / 6796 (6796), 11054 / 11089 (11089), 19612 / 19674
  (19675). T13's longest flush 4862 / 4864 us (4867).
  HIFIYF23, 20 s: 1,448,486,381 -> 1,448,460,684 instructions, the same frame; the three modes, ARM64 (qemu-user) and
  Windows (Wine) alike. Test: test_fifo_holds_thirty_waiting_words.
* 2026-12-24, write times, evidence only. The author of an Aerogel pull request (#52) reports, measured from a PC over
  USB on another AP30, 2.7 ms for a single-sector write to the internal flash and 6.0 ms to their microSD card. Both
  contain the USB transfer and the PC's own time, so neither gives a programming time, but their difference is the
  cards' own: the model's 250 us for every write is an unmeasured placeholder and likely several times too short. Left
  as it is until a device run times the busy signal itself.
* 2026-12-24, USB packet time, open. MUNIX M13a's image of its second device run (ec054df), one 512-byte packet per
  transfer: 32 us from one packet's start to the next here, 30 of them the 128 FIFO stores; a 64 KiB READ takes 10.1 ms
  with the first card read. The device's rates (200 MiB in 51.3 s with 64 KiB card reads; 3.8 and 3.6 MB/s with 16 KiB
  ones, overlapped or not) leave about 105-130 us a packet after the card reads [inferred, assuming 120-128 KiB commands
  without read-ahead]. 51.3 s is also close to one packet per 125 us microframe, but then no time would be left for the
  card reads, and the run without overlap would have been slower than it was: not taken as a rule. Could be the FIFO
  stores, the PC's next try after a NAK, or the way from the interrupt to the task; needs times taken on the device.
* 2026-12-24, USB audio mode. The AP30's USB audio is a separate chip (Realtek ALC5686, own firmware, 0bda:4a35
  "Realtek" "AP30" as enumerated by a PC) behind a switch in the data lines, GPIO0_14: low = to the chip. The stock
  firmware's GPIO trace here, "USB Audio" chosen: GPIO1_4 1, GPIO0_14 0, GPIO2_1 0, GPIO1_0 0 within 4 us, GPIO0_12 1
  0.51 s later; B undoes them in the same order. board_usb_lines_away; the host model ends its session, the RKNanoD's
  controller sees the bus idle (suspend after 3 ms), the PC logs the chip after its debounce, reset and recovery times
  (the chip's own start-up time isn't known). Lines back: a normal attach when the pull-up is on. Without the firmware
  driving the pin the lines stay with the RKNanoD [?]. The chip's sound isn't modelled: output is silent in this mode, as
  GPIO0_12 takes the CS43198's path away. A USB/IP client sees the device go. Save-state format 5.
  Checked: the four official versions through "USB Audio", back and into File Transfer; MUNIX 23d4dd9's images, and M8a,
  M8b, T13, T16, M13a and the player of 7a339fc; the same USB log, instruction count and frame with JIT, --no-jit, ARM64 (qemu-user) and Windows (Wine).
* 2026-12-24, faster JITs. The fetch unit's model had made them slower: a table look-up per instruction or run, and more
  for a load's wait. Now, in jit_x64.c and jit_arm64.c alike:
  - a run of register-only instructions (fixed-cost 32-bit data processing included) and the branch, load or store
    that ends it are one look-up. The region a load or store hits picks one of four variants of the table; bus_access
    keeps that choice ready with each cached region (core_t.data_var). Whether a load or store comes directly after
    another is known when the block is compiled, but for a block's first instruction, which checks;
  - a literal in the RAM the code runs from is read from its host address, its cycles known (core_t.fetch_plain: no
    bridge, no gated bank, no watchpoint);
  - N, Z, C and V are stored only if something may read them before they are set again within the run, and a branch
    right after the instruction that set them uses the host's flags;
  - src/cpu/jit_link.h: an exit to a known address is a jump, patched into the target's block when there is one for the
    same mapping, and patched back when that block is dropped or replaced.
  20 s of V1.8.3, x86-64: 45.1 -> 29.3 G host instructions, 20.1 -> 14.0 G CPU cycles (best of three runs). ARM64 speed:
  not measured, no such host here.
  Found on the way: a not-taken 16-bit B<c> run by the generic handler (the first instruction after a jump) didn't tell
  the fetch unit about its useless fetch; libcputest never filled the fetch unit's tables, so blocks took no time there
  and diff_unicorn's cycle comparison said nothing; the test programs' machines were never freed, and a JIT serves 32
  RAMs, so from the 33rd program on nothing was compiled. Test machines are freed now, and a JIT case in which nothing
  is compiled fails.
  Tests: tests/jit_loops.py, random loops run by both, 600 of them in make test; run_tests
  test_jit_blocks_that_jump_to_a_rewritten_one (fails without the patching back; the random loops don't catch that).
  Checked: V1.8.3, 20 s with a fixed --rtc, the same instruction count and frame by default, with --jit-hot 1 and with
  --no-jit; the first two also on Windows (Wine), and 6 s of it on ARM64 (qemu-user), as is the rewriting test program;
  random loops without a difference: 30,000 on x86-64, 6,000 on ARM64; make test; make check with MUNIX 462d145's
  images; make check-official on the four versions.
* 2026-12-24, USB SOFs. GINTSTS.Sof is worked out when the register is read (a frame boundary since it was last cleared),
  with an event per (micro)frame only while the interrupt is unmasked: firmware that leaves it masked costs nothing. No
  SOFs without the pull-up. A cable pull ends the session at once [?] and raises ErlySusp and USBSusp 3 ms after the last
  SOF, if the pull-up is still on [USB 2.0 7.1.7.6]; before, USBSusp came with the pull. MUNIX M13a's PULL row: SUSP
  3000, SESEND 57 us after the last SOF (that one is where in the microframe the cable goes); the device's figures are
  still to be taken.
  Checked: tests/usb_test.c at both speeds; make check-official on the four versions; MUNIX M5b, M8b, M13a and the
  player; a state saved with the interrupt running, and one between the pull and the suspend, go on identically; the
  same instruction count and frame on x86-64, ARM64 (qemu-user) and Windows (Wine).
* 2026-12-24, time slices in the JITs. While both cores run they alternate every 250 ns, and 10 s of 24-bit 96 kHz FLAC
  (V1.8.3) are 10.3 M slices of 94 instructions on average. More than half ended inside a register-only run, which a
  block enters only whole: the interpreter ran its last 4 instructions or so, at about 200 host cycles a time. The
  block now has the run a second time, out of line, with the target checked after every instruction, and goes on into
  the next block if the target isn't reached there. 36.0 -> 31.4 G host instructions, 19.0 -> 16.7 G CPU cycles (best
  of three runs); the boot, with one core most of the time, is unchanged.
  Tried without a gain, not kept: ending a block where a jump target's block begins (fewer copies of the same code). The
  rest is spread thin: 6 MB of host code for 3,000 blocks (345 M instruction misses in the L2 cache), the switching
  itself, handlers for registers and IT blocks.
  The test library links the compiler's runtime statically on Windows, so that Python can load it there.
  Checked: 30,000 random loops on x86-64, 6,000 each on ARM64 (qemu-user) and Windows (Wine), none differ; an error
  planted in the new code shows in 48 of 600; the boot and 10 s of playback, sound included, identical by default, with
  --jit-hot 1 and --no-jit; make test, make check, make check-official on the four versions. M10b's check takes placing
  times from 3.0 ms on: 3.7 ms became 3.3 with MUNIX 80bd7b8, with the same emulator. (Its author found the cause: not
  that change itself, but the loop clearing the app's memory, which it moved to another alignment. With memset instead
  the placing takes 1.8 ms; the check takes 1.6-2.2 as well.)
* 2026-12-24, files on the internal storage (prompted by a third-party firmware that can now run without a card, from a user
  volume its installer formats as FAT16 with 32 KiB clusters). The volume builder makes FAT16 as well as FAT32, with a
  given cluster size; readers go by the cluster count alone, so a count outside the type's range is refused, as are more
  than 512 entries in a FAT16 root directory. `--internal-dir DIR` builds the user volume from a folder,
  `--internal-fs` picks the format. V1.8.3 and the other official versions format that volume on the first start (both
  FATs, 3416 sectors): the settings partition is empty then, as after a factory reset. So with `--persist` a folder's first
  run takes the part below the user volume from internal.cow, and its own writes go to internal-<base>.cow; without
  such settings the firmware's formatting is reported.
  Checked: fsck.fat on four formats, an independent reader in run_tests on four formats (every byte, long and
  non-ASCII names, a folder of 300 files); check_official plays from FAT32 and from FAT16 with 32 KiB clusters, no
  card in, on the four versions, and compares internal.cow before and after.
* 2026-12-24, backlight dimming (reported from a MUNIX player build that dims by PWM). board_backlight() read the function of
  GPIO2_A4 at GRF + 0x00, which is GPIO0_A4's; it is in GRF_GPIO2A_IOMUX at + 0x40 (0x20 per bank, 4 per port, TRM
  ch. 4). The official firmware sets the same two bits in both, so its 401 per mille were right and hid the
  mistake; Aerogel 1.6 read 1000 and now reads 630. The other GRF readers use the right offsets. Checked: panel_test
  drives the pin through the registers (fails with the old offset); the official V1.8.3, V1.7.8, 5.0.0 and July
  builds as before, V1.8.3 also with the screen turned off and on by Power.
  The player check opens the track on MUNIX players that list the volumes first (a4a6cb0) as well as on earlier ones, and
  reports a player that never starts it. T16's and M11b's times are held to the device's in both directions only with the
  very image the device ran, as M3's already were; other builds may be faster (MUNIX's JPEG decoder now is).
* 2026-12-24, the FAT32 hint for the next free cluster on the internal volume (no change to the emulator). The author of an
  Aerogel pull request (#52) reports that on the factory format (FAT32, 512-byte clusters) an index update "did not finish in
  minutes"; here it took 0.7 s from an `--internal-dir` volume (81 tracks, 122 MB). The difference is FSInfo's next-free
  field. With 2 in it, or 0xFFFFFFFF, the same build searches the FAT from the start again and again: 249,871 sectors read
  instead of 3,369, and the last write comes 108 s after the start of the update. The free count makes no difference.
  Whether their volume had such a hint is not known [inferred].
  Which one a player has: the official format leaves free = 0xFFFFFFFF, next = 2 (V1.8.3 here; the backup FSInfo sector
  in a dump of a real player says the same). The main sector of that dump has free 0x5C4FB, next 0xE007, both filled in with
  57,349 clusters in use, although only 4 are now. The other 57,345 are exactly the size of a firmware file (29,360,132
  bytes): the hint was written with one on the volume, and deleting it did not change the hint. So a filled-in hint, as `--internal-dir` writes it, is what a volume filled
  from a PC has, and 2 is what a volume has straight after the format.
  The pull request's build also plays from `--internal-dir` without a card, as FAT16 with 32 KiB clusters and as FAT32
  with 512-byte ones: index, list, playback, no audible gap.
  The MUNIX player check now also plays from the internal storage without a card (players that list both volumes).
* 2026-12-24, MUNIX 83de92a (every image and the player built from that commit): all checks pass. T14, T15 and T17-T23, until
  now run by hand, have checks of their own: T14's tone plays on while core A goes through 200, 100, 50 and 200 MHz; T15's
  screen goes off after 15 s and Power brings it back, the music playing on; the others draw their pages without a reset
  or a hardware warning. They hold no times against the device: MUNIX records a device run of only one of the nine, T19,
  by hand and without times.
  check_munix.py now prints the emulator's version and path first; without $AP30EMU it takes build/ap30emu, which may
  be older than the sources.
* 2026-12-24, file names on generated volumes. Characters above U+FFFF are written as surrogate pairs on FAT and exFAT (they
  became `_`), as Windows and Linux do; both builders share one converter (name_utf16 in layout.c). A byte that is not part of
  valid UTF-8 is taken as Latin-1 by itself. Tests: storage_test, test_internal_dir_holds_the_folder and
  test_sd_dir_as_exfat_holds_the_folder (which also checks the exFAT name hash).
  V1.8.3 finds and plays files whose names hold Japanese, a kanji above U+FFFF, an emoji or a combining accent, on both file
  systems. It draws the Japanese and leaves the other three kinds of character out. MUNIX's player (30b54cf) lists
  such names with one box for each character it has no glyph for, and played the one with the kanji above U+FFFF.
  Not changed: `?`, `:` and `"` in a host file's name go onto the volume as they are, though no PC would write them there.
  V1.8.3 plays such files.
* 2026-12-24, bus errors in exception entry and return. Found with a MUNIX image (M6B, 30b54cf) whose task overran its stack
  and ran the start-up code again with PSP = 0: the register save hit unmapped memory, which raised a fault, whose save
  hit it again, without end (a crash of the emulator). The save and restore raised PRECISERR faults through the path of an
  ordinary store, and where that did end, the core locked up. Now after the ARMv7-M ARM (DDI 0403E.e, B1.5.11, B1.5.12
  and B1.5.15):
  - entry: STKERR, BFAR unchanged, the stack pointer moved all the same. The BusFault escalates to HardFault if it is disabled
    or not more urgent than the interrupted code; the more urgent of it and the original exception is entered, the other
    stays pending (the manual's DerivedLateArrival; when the late arrival happens is left to the implementation, and the
    M3's choice is not measured);
  - return: UNSTKERR, its handler entered by tail-chaining, the stack pointer as before the return;
  - a vector that cannot be read: HFSR.VECTTBL and a HardFault;
  - lockup only at priority -1 and above, or when the HardFault or NMI vector itself cannot be read.
  M6B's fault now reaches MUNIX's handler, which resets the player. Tests: five in CpuPrograms (stacking, unstacking, vectors).
  HIFIYF23, 20 s: 1,448,460,684 instructions, the same frame, in all three modes. MUNIX fixed the overrun in e473bb8.
* 2026-12-25, firmware that misbehaves, and three rules of the core. New tests/fuzz_firmware.py: programs of 3,000 random
  register reads and writes (all peripherals and the core's own registers; half of them first turn every clock on and release
  every reset, core B's too, which finds no program and locks up), and images with 1-64 changed halfwords, on a build with
  the address and undefined-behaviour sanitizers. The first 1,000 runs (750 of images, 250 of registers with the clocks as
  at reset), on a build with the entry fix above, found one error, an unaligned word written to the last priority
  register, past the end of the priority table. Fixed, with two more differences from the core that came up in the manual on the way:
  - unaligned accesses to registers (undefined for device memory in ARMv7-M): split into aligned bytes and halfwords, for every
    device, instead of being handed to it whole;
  - LDM, STM, LDRD, STRD and the exclusives fault on an unaligned address whatever CCR.UNALIGN_TRP says (DDI 0403E.e,
    A3.2.1), before anything changes, STREX even when it would not store. They were carried out. Compiled code already left
    such an address to the handlers;
  - SP bits 1:0 read as zero and ignore writes (B1.4.1). MOV, ADD, SUB, loads and write-back could set them; those
    instructions now go through a handler that clears them, and aligned immediates keep the fast one.
  Tests: four in CpuPrograms. HIFIYF23, 20 s: 1,448,460,684 instructions and the same frame in all three modes, so it relies on
  none of these.
  check_munix T13: the longest flush may be as short as the panel bus needs for a frame; the bound took MUNIX's display
  driver of 2026-12-21 for granted.
  T11 likewise: the reads that sleep may be as quick as the spinning one, now that a driver can wake with the transfer's end.
* 2026-12-25, bad blocks from the card. Input script `microsd bad_crc [N]`: the next N blocks read arrive with one bit wrong and
  RINTSTS.DCRC, the rest of the transfer follows. `microsd no_start [N]`: RINTSTS.SBE, the block does not arrive and the
  transfer ends there with data transfer over [assumption]. The TRM (ch. 10) names both errors and says that the data received may
  have errors, for any block of a transfer, but not how the transfer ends; neither is measured. A DMA channel
  waiting for the rest is left waiting, so a driver that only waits for the DMA shows it. What firmware does with one bad
  block in a playing WAV (HIFIYF23 and MUNIX 28d8906, both faults alike): the official firmware skips that read of 12 KiB,
  70 ms of sound, and plays on (two failed reads in a row: silence); MUNIX's player stopped reading and repeated its last
  buffer, reported there. Tests: SdFaults.
  Later that day MUNIX read a bad block again and started a silent card anew. check_munix "card" (from MUNIX 15d1559 on): a file
  plays through three missing blocks and a card silent for 0.1 s with nothing lost or repeated (0.75 s of silence for the new
  start), and the folder screen is back after the card fell silent or was pulled while a folder opened. MUNIX 28d8906 fails the
  sound part, 9958102 and fe72ee4 the folder part. The screens are compared as whole pictures with a run without the fault.
  check_munix M13a: the suspend time may be 2990 to 3050 us; one image gives 2999 to 3011, with the moment of the pull.
  check_munix T12 takes 4042 / 442 task switches a second as well: MUNIX 0347766 sleeps through each ADC conversion.
* 2026-12-25, the blocks' software resets (prompted by a third-party firmware that holds the DMA controller in reset for
  good, so that the RAM the loader's transfers used is safe). CRU SOFTRST0-3 [TRM ch3] acted only on I2C0-2, core B and
  the high RAMs' infrastructure; every other bit was stored and ignored. Now setting a bit puts the block's registers at
  their reset values and stops what it does (a DMA copy, a timer, the watchdog, a conversion, the USB pull-up); while it
  stays set, stores to the block are lost. USB: the controller's bit and the global one reset the registers, any of the
  three (PHY too) takes the pull-up away. The two timer channels are reset separately. Accelerators: registers only,
  their RAMs keep their contents [inferred]. SDMMC: PWREN goes to 0 with the rest, so the card starts anew. Not
  modelled: SRAM, boot ROM, bus matrix, SDIO (that it is the EMMC host's is a guess), the PMU bridge, core A's own.
  Evidence: the official firmware sets most of the bits 16 ms after its start and clears each before it sets the block
  up (HIFIYF23: display controller, SD host, timers, watchdog, I2C0), except for one store to the VOP and the watchdog's
  restarts, which it makes with those two still held. It does so at every start and works, so a store to a held block
  does not hang the bus; that is why a lost store is a line in the log (once per reset) and not a hardware warning. What
  a load gives on the device is not measured; here the reset values.
  While playing, the same firmware clears I2S1, the mailbox, the high RAMs and the bridges just before their first use and
  resets I2S1 between two tracks. It then enables the DMA channel 166 ms before DMACR.TDE. With the bit kept across
  the reset that went unseen; now the channel has to wait, so I2S1's transmit request (DMAC1 line 2, TRM table 2-2) is a
  request line: nothing moves until TDE is set.
  HIFIYF23, 20 s: the same 1,448,460,684 instructions and frame in all three modes. Test: SoftResets (tests/softrst.c).
* 2026-12-25, the blocks' clock gates. CRU CLKGATE0-9 [TRM ch3] acted only on the high RAMs and core B's mailbox signals.
  With its bus clock off (hclk_x, pclk_x) a block now takes no store, and any access to it is a hardware warning
  (clock-off-NAME). Timer 0 / 1 and the watchdog stand still while their clock is off and go on from there, a DMA
  controller likewise, I2S1 and the card hosts have no output clock, the SAR-ADC does not convert. What a load gives is
  not measured; here the register. Not modelled: gates of whole branches, of the RAM banks in PD_LOGIC and of core A, and
  the VOP, USB and the accelerators stopping halfway.
  Basis for the warning, counted before anything was modelled: four official versions (start, playback, USB), one
  third-party firmware and all MUNIX images. The official ones touch a gated block only where they also hold it in
  reset (a watchdog restart 0.67 s after the start, I2S0 between two tracks) and go on, so that alone does not hang the
  bus and gives the reset's log line instead; the others never do. None of them gives a warning now.
  The TRM's register table and its clock diagram number three gates differently (timer 0 / 1, SAR-ADC: 11, 12, 10 against
  12, 13, 11). The official firmware opens bit 11 4 ms before it starts timer 0, and 13 is the PMU bus clock in both:
  the table is right. HIFIYF23, 20 s: 1,448,460,684 instructions, the same frame. Test: ClockGates (tests/clkgate.c).
* 2026-12-27, the UART in both directions, the Bluetooth module, sound in USB audio mode. Save-state format 8.
  UART (src/soc/uart.c, TRM ch. 23 and the clock selects CRU_CLKSEL9-12): characters take their time on the line, 32-byte
  FIFOs, receive trigger levels and character timeout, overrun, interrupts in IIR's priority order. A byte written with
  the transmit FIFO full is lost (uart-tx-overflow). With the divisor latch at 0 the text goes to the log at once, as
  before: a convenience of the emulator. A system reset now resets the UARTs.
  Bluetooth module (src/board/btmodule.c): GPIO2_7 is its power, UART1A on GPIO2_16 / 17 its link; the frames are those
  of the public AP30 documentation. All its times are assumptions (0.5 s to CV1, a scan result every 0.7 s, 1.2 s to
  connect, 5 s to give up), and so are the CKKK answers and the CTOK when headphones are switched off. No sound goes
  over the link; the log says when the stream is on.
  USB audio chip (src/board/usbaudio.c): the built-in PC sends a WAV file in packets of 1 ms. That the chip's analog
  output is what GPIO0_12 = 1 selects is inferred: measured is only that the CS43198 no longer reaches the jacks. The
  amplifier and mute pins act on it as on the CS43198. Its level against the CS43198's isn't known; full scale is 1.0.
  Not modelled: the chip as a USB device for a real computer (its descriptors aren't documented), its microphone, HID
  and volume. Test: tests/link_test.c.
  A second microSD (--second-microsd, a card image or a folder; `microsd swap` with the slot empty): its own contents,
  serial number and RCA sequence, the same timing. Part of save states and of --persist.
* Choice of the firmware slot (src/soc/soc.c, boot_from_flash): at every start the loader step reads FW1 and FW2 from the
  internal flash, after the public AP30 documentation (firmware/boot_loader.md): the markers 0x18DF / 0x18CF / 0x18EF in
  PMU_SYS_REG3, the header and its copy, the search for FW2 in 16 places 1 MiB apart behind the size FW1's header states (so
  not found below header.size 0xDFC000). That page took these rules from the loader's code; the search is not tested on a
  device. Assumptions: the start of the search is header.size + 0x104000 rounded down to 1 MiB (the updater's rounding; it
  agrees with 0xDFC000), without a valid FW1 only the slot at half the system zone is tried, a watchdog reset keeps the marker
  as SYSRESETREQ does, a sector that can't be read is a failed check. The loader's time (about 1.5 s) is not modelled, and
  0x18AF / 0x18EF (loader USB mode) end the run. With --emmc the image from the command line starts. Test: tests/slot_test.c.
* 2026-12-31, GDB (src/debug/gdb.c the protocol, src/cpu/debug.c the stops; TCP in src/util/net.c, shared with USB/IP). A stop is a
  call from inside the core's run loop that returns when the user goes on: nothing is unwound, so the run is the same as without it.
  A breakpoint is a decoded entry (f_stop in exec.c) that stops and then calls the real handler; compiled blocks end before one, so
  only the code around it is slower. In both JITs three places choose by the opcode instead of the handler and look for it
  explicitly: the block loop, a last BX in an IT block, the branch of a countdown loop. A step runs one instruction in cpu_run.
  Watchpoints are found by RAM word, like --watch, and keep their region off the inline paths; the cost of a multiple load there
  is that of the inline path (multi_wait_once). After a change of watchpoints the fetch region is looked up again only after the
  instruction under way, whose cost depends on it. The firmware sees nothing: DHCSR.C_DEBUGEN stays 0. Save-state format 13.
  Checked with several hundred stops, steps and watchpoints on both cores while T33 plays music: instruction counts, sound and
  picture as without a debugger, with either JIT setting and the interpreter. Test: GdbServer (tests/rsp.py is the client).
* 2026-12-31, names (src/debug/symbols.c, --symbols): the ELF symbol table, applied to finished log lines by their wording ("pc 0x...",
  "lr", "at", "watch"), so no message needs to know about it. A function's first 64 bytes must be in memory at that moment; words with an
  R_ARM_ABS32 relocation (kept by ld -q) don't count, as a module loader changes them. A file linked at 0 is found by its longest
  function. For lr the function is that of the call before it. --profile now also samples while --trace-pc is on. Test: Symbols.
* 2026-12-31, scripts that wait (src/front/input.c). The lines up to a wait are one part, sorted by time, with the wait last. UART texts are collected
  from the part's beginning, or from right behind the last wait's text, so one sent before a tap's release isn't missed; a changed picture is looked for from the last key on for the same
  reason. Pictures are compared at the end of each panel refresh, light and sound every millisecond. The checks are events of the host, not part of the
  machine or of saved states. Status 7 only replaces 0: a lock-up, a reset with --stop-on-reset or a power-off keep theirs. PNG files are read
  by src/util/png_read.c. Tests: Waits, PngReader.
* 2026-12-31, recorded sessions (src/front/session.c). A run depends on where emu_run is told to stop while both cores run, and on the moment a key
  arrives. So the window now runs in whole milliseconds from the start, as a run without a window does, and a key becomes a host event half
  a millisecond after it was noticed: the script's line has that time. Events of the same picosecond had no fixed order (it followed from the heap's
  shape, which a script's own events change); now it is the order of their creation, the host's last. The reference run stayed the same.
  Checked with random keys in real windows on the MUNIX player, with sound, on a computer too slow for it. Test: Recorded (tests/window_keys.c).
* 2026-12-31, faults for driver tests, none measured on a device. A lost interrupt (cpu_set_irq) is a rise of the line that the core doesn't see, until the line
  falls: a driver that doesn't clear the cause gets no further one either. Only a line that is enabled in the NVIC counts. State format 15. Test: DmaStuck.
* 2026-12-31, experiments (tools/experiment.py). A tool over the command line (--set, --report, exit status 7), so the emulator knows nothing of it. One run at a
  time unless told otherwise. Test: Experiment.
* 2026-12-31, the timings a run used (timing_use, src/timing.c). Counted where a value is applied, so a timing that only decides something (does this write
  pause?) counts with no time, and a wait still going at the end counts up to it. Test: Report.
* 2026-12-31, a DMA channel that doesn't stop (dmac_stick, src/soc/dmac.c): a fault for tests, not measured on a device. The state is part of the
  channel, so saved states carry it (format 14). It ends by its time or with a reset of the controller. Test: DmaStuck.
* 2026-12-31, a run in figures (src/front/report.c, counters in src/figures.h). The counters are the host's: nothing in the machine reads them and saved
  states leave them out. A core's idle time is what emu_run and emu_core_woken add to a core that isn't executing. A key is timed from its event
  to the end of the first panel refresh with another picture; one that the next key overtakes is left out, since the change can't be assigned.
  Checked: the loads against --profile samples at each core's clock, the gaps against the I2S log. Test: Report.
* The boot loader's own code (src/loader/idb.c, `--loader`): the emulator does the mask ROM's part and runs the rest. Sources: the public AP30 documentation
  (firmware/boot_loader.md; hardware/soc_rknanod.md, "Boot ROM and boot sources"): five copies from sector 0x40 on, 0x400 apart; RC4 per sector with
  Rockchip's published key; the main loader's place from the header's table at +0x38; it runs at 0x03000000; the ROM leaves 48 (MHz), 2 (internal flash) and the copy's sector at
  0x03050000. Stage A is not run, its effect (PLL at 48 MHz) is set. The controllers the ROM has just used (eMMC, SFC) are clocked and out of reset
  [inferred]. Not modelled: the ROM's own time, its RK26 tag check, other boot sources, MaskROM USB mode. The reset code then skips loader_handoff()'s other settings and uart_loader().
  Compared with what a player's loader does on a real device (same page): USB identity, commands, and that after a button entry the first reset leads back to
  USB mode and the second into the firmware. Tests: class Loader; with $AP30_LOADER (a dump, never part of this repository) also a player's own.
* USB IN packets (src/usb/host.c): the transfer-complete interrupt comes after the packet's time on the wire. It came at once, and a loader that sends 8 KiB at a time sent the
  first packet twice, which it doesn't on a player.
* The Bluetooth module's words and times (src/board/btmodule.c) follow measurements with one module and one speaker (MUNIX docs/t27.md, docs/t37.md). Each message has the
  earliest time it may begin; messages wait for one another. Not modelled: falling a command behind, and the two gates the sound has to pass. Save-state format 26.
  Test: Bluetooth.
* 2027-01-01, the processor's times after MUNIX T22 (one run on a player, 48 and 200 MHz). The load, store and fetch rules were searched for offline, with a copy of
  fetch.c's model over 23 loops of T10 and T22, and then checked with T10, T13, T16 and T22 here. What is left, emulated (player), cycles at 48 / 200 MHz: LDR + NOP in the code's bank 3.00 / 7.00
  (3.00 / 5.75), LDR.W there 2.62 / 4.74 (2.62 / 5.26), STR + 3 NOPs 4.00 / 5.99 (4.49 / 5.99), a pended interrupt with DSB and ISB after the store 23.50 / 26.49 (21.00 / 22.74),
  an inverse DCT 5702 / 7568 (5675 / 8026). HIFIYF23, 20 s: 1,470,642,743 -> 1,462,652,040
  instructions, the same frame, the three modes alike. Tests: test_cycles_by_operand_size_and_base_update, Mailbox, audio_test.
* 2027-01-01, after MUNIX T38, T28, T14 and M12a on a player (one run each, one card):
  a load or store waits a cycle for an address the instruction right before it computed (agu_wait in exec.c). The cycle is charged to that instruction, by looking at the next one when it is decoded, so the
  three engines agree by construction. T22 B16 / B17 14.00 / 14.99 and 13.00 / 14.00 (player 14.00 / 15.00, 13.00 / 14.00). Index registers and 32-bit multiplies count as well [inferred]; multiple and dual accesses don't.
  The microSD's reads (sdcard_read_more_ps): a base time, more for a 2 MiB part not read lately, more after a pause; T38's rows within 2 us, but 125 against 102 us after 1 ms.
  The internal flash's tidy-ups (tidy() in sdcard.c): each 256 KiB block counts what is written out of order. HIFIACC: a core-B clock per coefficient and sample.
  The serial flash controller (sfc.c) has no flash, and a player's loader now takes 361 ms until it starts a small image (player 402); the boot ROM's own time is not modelled.
  Still off: T14's idle loop (literal load, load, ADDS, STR, B) takes 11 cycles at 0 wait states, 10 on the player. An unconditional branch or a literal load must be cheaper; making every first load
  from the code's bank cheaper was tried and made T10's J6 and T22's K2 and IDCT worse. HIFIYF23, 20 s: 1,462,652,040 -> 1,440,098,353 instructions, the same frame, the three modes alike.
  Tests: test_address_just_computed, storage_test, DmaStuck (`hifiacc stall`).
