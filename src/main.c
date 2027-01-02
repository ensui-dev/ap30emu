/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* ap30emu command line (headless front end). */
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <sys/stat.h>
#include <time.h>
#include <stdlib.h>
#include <string.h>
#include "emu_int.h"
#include "loader/idb.h"
#include "soc/soc.h"
#include "board/board.h"
#include "board/btmodule.h"
#include "board/usbaudio.h"
#include "board/panel.h"
#include "util/png.h"
#include "util/gif.h"
#include "util/compat.h"
#include "state.h"
#include "debug/gdb.h"
#include "debug/symbols.h"
#include "front/front.h"
#include "front/input.h"
#include "front/session.h"
#include "front/report.h"
#include "front/audio.h"
#include "storage/disk.h"
#include "storage/layout.h"
#include "usb/host.h"
#include "usb/usbip.h"
#include "storage/sdcard.h"

#ifndef AP30EMU_VERSION
#define AP30EMU_VERSION "unknown"
#endif

static const char USAGE[] =
        "usage: ap30emu IMAGE.IMG [options]\n"
        "  --headless          no window (default when built without SDL3)\n"
        "  --zoom N            window scale (default 3)\n"
        "  --speed X           emulated seconds per wall second in the window (default 1)\n"
        "  --mask / --lines    start with the glass mask / outline lines shown (F2 / F3)\n"
        "  --until TIME        stop after TIME of emulated time (e.g. 30s, 500ms; default 10s headless,\n"
        "                      no limit in the window)\n"
        "  --fw2               the first start is from FW2 (PMU_SYS_REG3 marker 0x18CF)\n"
        "  --fw2-image FILE    another firmware image in FW2 (default: the same one in both slots)\n"
        "  --loader FILE       run a boot loader's own code at every start instead of the built-in hand-off: a dump of the flash's\n"
        "                      loader area, or code linked at 0x03000000; `flash`: the one already there (--emmc, --persist);\n"
        "                      `builtin`: the hand-off (default)\n"
        "  --install FILE      put another firmware image over FW1 before the start, as an installation does, and start it:\n"
        "                      settings and files on the internal flash stay (use with --persist or --emmc; with --persist\n"
        "                      it stays installed: keep giving the first image, without --install)\n"
        "  --battery MV        battery voltage (default 3950 mV)\n"
        "  --vbus              USB power connected from the start\n"
        "  --trace-dev NAME[,NAME]   log every register access to these devices (usb, mailbox, i2s, ...)\n"
        "  --usb pc|charger    what the USB cable leads to: a PC that enumerates the player, or a charger\n"
        "                      (default; power only)\n"
        "  --usb pc:read=LIST  the PC also reads from every disk, as a file copy does, and logs how long it took: 20\n"
        "                      reads of each size in LIST (KiB, 1 to 128), e.g. 4,16,64 or 4,120x50 for 50 of each\n"
        "  --usbip [ADDR:]PORT export the player's USB device to a real computer over USB/IP (bus id 1-1;\n"
        "                      127.0.0.1 unless ADDR is given); headless runs then keep to wall time\n"
        "  --headphone-35 / --headphone-44 / --microsd   plugged / inserted from the start\n"
        "  --usb-audio FILE    with --usb pc: the PC plays this WAV file (48 kHz) to the player in USB Audio mode\n"
        "  --bluetooth NAME    headphones in reach of the Bluetooth module; repeatable, up to 6; NAME=AA:BB:CC:DD:EE:FF\n"
        "                      sets the address; none: the module does not answer\n"
        "  --dac-hp-detect J   jack wired to the CS43198's HP_DETECT pin: none (default), 3.5 or 4.4\n"
        "  --input FILE        timed input script (see docs: '1.5s press a', '3s wheel +5', ...)\n"
        "                      `wait uart \"ready\" 5s`, `wait screen menu.png 5s`, `wait still 500ms 10s` ... wait instead of a time;\n"
        "                      one that doesn't come true ends the run with exit status 7\n"
        "  --expect-text TEXT  exit status 7 unless a UART sends TEXT during the run; --fail-text TEXT: as soon as one does; repeatable\n"
        "  --report FILE       write the run in figures as JSON: sound gaps, time from a key to the picture, load, storage ... (- = output)\n"
        "  --expect \"F < V\"    exit status 7 unless figure F of the report is so, such as \"key.slowest < 100ms\"; repeatable;\n"
        "                      --expect list shows them\n"
        "  --record FILE       write what is pressed in the window to FILE, as an input script that repeats the run exactly (S in the\n"
        "                      window saves it at any time, also without this option)\n"
        "  --config FILE       configuration (default ./ap30emu.toml, then ~/.config/ap30emu/config.toml)\n"
        "  --print-config      print the configuration in effect (TOML) and exit\n"
        "  --emmc FILE         internal flash from a raw dump (read-only; default: built from the image)\n"
        "  --sd FILE           microSD card image (read-only; implies --microsd; default card: blank 1 GiB FAT32)\n"
        "  --second-microsd P  another card, an image or a folder: `microsd swap` in an input script puts it in\n"
        "  --wav FILE          write the DAC output to FILE (32-bit float stereo WAV; a rate change starts FILE-2.wav)\n"
        "  --i2s-wav FILE      write the samples the firmware sends to the DAC to FILE, before the DAC's volume (32-bit\n"
        "                      integer stereo WAV, each sample left-aligned; a rate change starts FILE-2.wav)\n"
        "  --no-audio          no sound in the window\n"
        "  --rtc \"Y-M-D H:M:S\" RTC time at power-on (default: the host's local time)\n"
        "  --gdb [ADDR:]PORT   let GDB connect: `target remote :PORT` (127.0.0.1 unless ADDR is given; -s = port 1234).\n"
        "                      Both cores as threads, breakpoints, watchpoints; time stands still while they are stopped\n"
        "  --gdb-wait, -S      with --gdb: start only when GDB is connected and continues\n"
        "  --symbols FILE.elf  names from the firmware's ELF file behind the code addresses in the log; repeatable (core B's file,\n"
        "                      modules). --trace-pc and --watch then take names too; --profile also logs the busiest functions.\n"
        "                      FILE.elf@ADDR: loaded ADDR higher than linked (a file linked at 0 is looked for in memory)\n"
        "  --trace-pc A[,A..]  log the registers whenever core A or B reaches one of these addresses (up to 32; debugging)\n"
        "  --watch A[,A..]     log every store that changes one of these words, or write to this register (up to 16; slow)\n"
        "  --sd-dir DIR        microSD card built from a host directory (FAT32, long names; implies --microsd)\n"
        "  --internal-dir DIR  the internal storage's user volume built from a host directory (216 MiB). The official\n"
        "                      firmware formats that volume on its first start: start it once with --persist, then add\n"
        "                      this (the settings are taken over, the player saved in --persist is not changed)\n"
        "  --internal-fs FS    its file system: fat32[:CLUSTER] (default, 512-byte clusters) or fat16[:CLUSTER]\n"
        "  --host-report       say at the end how fast the computer was; in the window also open the panel (C) that shows\n"
        "                      whether it keeps up with real time. The player's own times never depend on it\n"
        "  --set NAME=VALUE    change one of the player's timings: storage.microsd.write=2ms, x3 (three times the AP30's), default;\n"
        "                      a group with a factor: storage=x2. Repeatable; also [timing] in the configuration, and `set` in\n"
        "                      the input script\n"
        "  --timing NAME[,..]  a preset: ideal, slow-card, flash-pauses, ap30\n"
        "  --timing-report     log at the end which timings the run used, how much time they took, and which of them are guesses\n"
        "  --list-timings      all of them with the AP30's value, this command line's, and how well it is known\n"
        "  --sd-read-latency US  microSD read access time before a command's first block, in microseconds, for every read\n"
        "                      alike (default: measured on one card, longer for a part not read lately, after a pause and for\n"
        "                      places once written; 'm6a' names the default, too)\n"
        "  --sd-write-busy US[+PER][:LONG:EVERY[:SEED]]  how long the microSD programs after a write command, in\n"
        "                      microseconds: US and PER for each sector; LONG instead for every EVERY-th write command\n"
        "                      from the start of the run, with SEED at random, once in EVERY on average (default\n"
        "                      950:26200:5000, fitted to a card MUNIX T25 measured; 250 = as up to v0.3.0)\n"
        "  --internal-write-busy ...  the same for the internal flash (default 395+36, fitted to one AP30, MUNIX T28;\n"
        "                      755:94600:18 = its saves in one place with their pauses, M12b; 250 = as up to v0.3.0)\n"
        "  --sd-fs FS          file system of the built card (--sd-dir, --microsd): fat32[:CLUSTER] (default) or\n"
        "                      exfat[:CLUSTER] (cluster size such as 32K or 128K; default by card size; exFAT: files\n"
        "                      contiguous, NoFatChain)\n"
        "  --export-sd FILE / --export-emmc FILE   at exit, write the card / internal flash as seen by the\n"
        "                      firmware (base + its writes) to a sparse raw image\n"
        "  --profile FILE      write core A / B PC samples (every 997 running cycles) as 'core pc' lines\n"
        "  --power-cut DEV:N[b]  cut the power after the firmware wrote N sectors (N bytes with 'b') to DEV\n"
        "                      (internal or sd, counted from the start of the run), then power on again: the\n"
        "                      sector in progress keeps the bytes it received over its old contents, the rest of the\n"
        "                      transfer is lost, RAM is cleared and the firmware boots anew (repeatable, at most 8)\n"
        "  --power-cut-torn MODE  what a sector torn by a power cut holds: mix (default: the bytes received\n"
        "                      over the old contents), old (the old contents) or ecc (unreadable until written again:\n"
        "                      reads get R1 bit 19 ERROR and no data, the host's data timeout runs out)\n"
        "  --sd-write-abort MODE  CMD0 or a power-off while a card still programs: keep (default: a hardware warning,\n"
        "                      the data is kept) or lose (the command's sectors are unreadable until written again)\n"
        "  --write-log FILE    write each write command's sectors as 'time device first-sector count' lines\n"
        "                      (physical sectors of the card or the internal flash)\n"
        "  --persist DIR       keep what the firmware writes in DIR/internal.cow and DIR/microsd-<card>.cow; DIR is made if missing\n"
        "                      (one per card) across runs\n"
        "                      (backing files are never written; without --persist writes vanish at exit)\n"
        "  --quantum TIME      longest slice a core runs ahead (default 250ns)\n"
        "  --gpio-trace FILE   write GPIO output transitions to FILE\n"
        "  --dump-frame T:FILE write the panel picture (296x240 PNG) at emulated time T (repeatable)\n"
        "  --save-state T:FILE save the whole machine at time T (headless; F11 in the window)\n"
        "  --load-state FILE   start from a saved state (same build and image; the same --sd / --sd-dir /\n"
        "                      --microsd); all times (--until, --dump-*, the input script) then count from it\n"
        "  --state FILE        the window's quick save / load file (F11 / F10; default ap30emu.state)\n"
        "  --dump-on-exit FILE write the panel picture when the run ends\n"
        "  --gif FILE          record the screen as an animated GIF, 25 frames per emulated second (headless)\n"
        "  --dump-every T:PREFIX  write the panel picture every T of emulated time as PREFIXnnnnnn.png\n"
        "                      (T = scan: at the end of every panel scan pass); dumps show the panel's memory\n"
        "                      whether the backlight is on or not (the log says when it goes off / on)\n"
        "  --no-jit            interpreter only (default on x86-64 and ARM64: hot code is compiled to host code)\n"
        "  --jit-hot N         compile a block after N arrivals (default 8; 1 = at once, for testing the JIT)\n"
        "  --ram-init MODE     RAM at power-on: zero (default) or random[:SEED] (noise, as on a device: finds\n"
        "                      reads of never-written RAM; the same seed gives the same run)\n"
        "  --no-tearing        show panel memory directly (default: rows appear as the 59.9 Hz scan reaches them)\n"
        "  --log-level N       0 error, 1 warn, 2 info (default), 3 debug\n"
        "  --log FILE          write the log to FILE instead of stderr\n"
        "  --no-power WHAT     what core A's access to core B's memory or the mailbox does while their power (PD_HIGH) is off:\n"
        "                      empty (default, as on the AP30: reads give 0, stores are lost) or hang (the bus hangs)\n"
        "  --bus-hang WHAT     does the watchdog end an access that hangs the bus (core B's memory without its clock)?\n"
        "                      watchdog (default: it does, as the AP30's did in the one case measured) or hold (it\n"
        "                      doesn't: the player hangs until a reset from outside)\n"
        "  --rom-write WHAT    what a store to the boot ROM (core A, 0 to 0x3FFF) does: ignore (default, as on the AP30;\n"
        "                      the log names it), fault (a bus error: finds stores through a null pointer) or\n"
        "                      stop (exit 3 with the registers)\n"
        "  --warm-reset device|no-gpio|clean  after a reset by the firmware (SYSRESETREQ) every block stays as it was and core B and\n"
        "                      the DMA run on: as on the AP30 (default), the GPIOs reset, or everything reset\n"
        "  --dwt on|off        the cores' data watchpoints: on (default, as on the AP30) or off (a chip without them)\n"
        "  --dwt-delay N       cycles from a buffered store to its watchpoint's exception (default 2, fitted to the AP30)\n"
        "  --late-bus-faults N cycles from a buffered store to its bus fault (default 5, fitted to the AP30), or off: at\n"
        "                      once, with the store's own address, which finds the place more easily\n"
        "  --strict            stop (exit 3) at the first hardware warning\n"
        "  --stop-on-reset     stop (exit 4) at the first system reset after boot\n"
        "  -h, --help          this text\n"
        "  --version           print the version\n"
        "Exit status: 0 time limit reached, 1 usage, 2 image rejected or restart into\n"
        "             loader / MaskROM mode, 3 strict warning,\n"
        "             4 reset (with --stop-on-reset), 5 core A locked up / halted, 6 powered off\n"
        "             (a script that presses Power or connects USB power later starts the player again).\n";

static void usage(FILE *f) { fputs(USAGE, f); }

/* the option is one of USAGE's (as '  --opt ', '/ --opt' or '--opt,') */
static bool option_known(const char *a)
{
    size_t n = strlen(a);
    for (const char *p = strstr(USAGE, a); p; p = strstr(p + 1, a))
        if ((p[-1] == ' ' || p[-1] == '/') && (p[n] == ' ' || p[n] == '\n' || p[n] == ','))
            return true;
    return false;
}

/* a start-up error: on the terminal, and in a message box when a window was asked for (a double-clicked or
 * dropped image on Windows has no terminal to read) */
static bool g_window;
static int fail(const char *fmt, ...)
{
    char msg[1200];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof msg, fmt, ap);
    va_end(ap);
    fprintf(stderr, "ap30emu: %s\n", msg);
    if (g_window) gui_message("ap30emu", msg);
    return 1;
}

/* --set and the older options that are short for it, as NAME=VALUE in the order given; after the configuration's */
static char g_sets[256][72];
static unsigned g_nsets;
static int add_set(const char *fmt, ...)
{
    if (g_nsets == sizeof g_sets / sizeof g_sets[0]) return -1;
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(g_sets[g_nsets], sizeof g_sets[0], fmt, ap);
    va_end(ap);
    if (n < 0 || (size_t)n >= sizeof g_sets[0]) return -1;
    g_nsets++;
    return 0;
}

/* --sd-write-busy, --internal-write-busy: US[+PER][:LONG:EVERY[:SEED]] */
static bool parse_write_busy(const char *p, const char *card)
{
    unsigned n[5] = { 0 };
    static const char before[] = " +:::";
    static const char *const name[] = { "write", "write_sector", "write_pause", "write_pause_every", "write_pause_seed" };
    bool pause = false;
    for (int k = 0; k < 5; k++) {
        if (k) {
            if (k == 1 && *p != '+') continue;
            if (!*p) break;
            if (*p++ != before[k]) return false;
        }
        if (*p < '0' || *p > '9') return false;
        char *end;
        unsigned long x = strtoul(p, &end, 10);
        if (x > 1000000 || (k >= 3 && !x)) return false;
        n[k] = (unsigned)x;
        p = end;
        if (k == 2 && !*p) return false;         /* LONG without EVERY */
        pause |= k == 2;
    }
    if (*p) return false;
    for (int k = 0; k < 5; k++)
        if ((k != 2 || pause) && add_set("storage.%s.%s=%u%s", card, name[k], n[k], k < 3 ? "us" : "")) return false;
    if (!strcmp(card, "internal") && add_set("storage.internal.tidy_after=0")) return false;   /* these times and no others */
    return true;
}

/* the image file: there, a file, an RKnanoFW image, complete; 0 or a message */
static int check_image(const char *path, char *msg, size_t n)
{
    struct stat st;
    if (stat(path, &st)) { snprintf(msg, n, "cannot open the firmware image '%s': %s", path, strerror(errno)); return -1; }
    if (S_ISDIR(st.st_mode)) {
        snprintf(msg, n, "'%s' is a folder: give the firmware image file itself (an official HIFIYFnn.IMG, a MUNIX "
                 "M*.IMG, ...)", path);
        return -1;
    }
    FILE *f = fopen(path, "rb");
    if (!f) { snprintf(msg, n, "cannot open the firmware image '%s': %s", path, strerror(errno)); return -1; }
    uint8_t h[0x200] = { 0 };
    size_t got = fread(h, 1, sizeof h, f);
    fclose(f);
    if (got >= 4 && !memcmp(h, "PK\x03\x04", 4)) {
        snprintf(msg, n, "'%s' is a ZIP archive: unpack it and give the .IMG inside", path);
        return -1;
    }
    if (got < 0x200 || memcmp(h + 0x1F8, "RKnanoFW", 8)) {
        snprintf(msg, n, "'%s' is not an AP30 firmware image (an RKnanoFW image has 'RKnanoFW' at byte 0x1F8; "
                 "official images are named HIFIYFnn.IMG)", path);
        return -1;
    }
    uint32_t hs = (uint32_t)(h[0x1F4] | h[0x1F5] << 8 | h[0x1F6] << 16 | (uint32_t)h[0x1F7] << 24);
    if ((uint64_t)hs + 0x200 > (uint64_t)st.st_size) {
        snprintf(msg, n, "'%s' is cut short: %lld bytes, but its header describes at least %llu (an incomplete "
                 "download or copy?)", path, (long long)st.st_size, (unsigned long long)hs + 0x200);
        return -1;
    }
    return 0;
}

/* --power-cut / --write-log: per card, the cuts still to come and the write command being logged */
typedef struct {
    emu_t *e;
    FILE *log;
    const char *dev;
    uint64_t cuts[8];                            /* thresholds in bytes of write data, ascending */
    unsigned ncuts, next;
    uint64_t run_lba, run_n;
    emu_time_t run_t;
    uint64_t boot_lba;                           /* --internal-dir: the boot sector of its volume, until it's written */
} storage_hooks_t;

/* a file system option: bits 16 / 32 for FAT, 0 for exFAT; the cluster size in bytes (0 = by volume size) */
typedef struct { unsigned bits, cluster; } fs_opt_t;

static int parse_fs(const char *v, fs_opt_t *fs)
{
    size_t n = strcspn(v, ":");
    unsigned long k = 0;
    if (n == 5 && !strncmp(v, "fat32", 5)) fs->bits = 32;
    else if (n == 5 && !strncmp(v, "fat16", 5)) fs->bits = 16;
    else if (n == 5 && !strncmp(v, "exfat", 5)) fs->bits = 0;
    else return -1;
    if (v[n]) {
        char *end;
        k = strtoul(v + n + 1, &end, 10);
        if (*end == 'K' || *end == 'k') { k <<= 10; end++; }
        else if (*end == 'M' || *end == 'm') { k <<= 20; end++; }
        if (*end || !k || k > (32ul << 20)) return -1;
    }
    fs->cluster = (unsigned)k;
    return 0;
}

static void hooks_flush(storage_hooks_t *h)
{
    if (h->log && h->run_n)
        fprintf(h->log, "%.6f %s 0x%08llx %llu\n", (double)h->run_t / PS_PER_S, h->dev,
                (unsigned long long)h->run_lba, (unsigned long long)h->run_n);
    h->run_n = 0;
}

static void hook_write(void *ctx, sdcard_t *c, uint64_t lba)
{
    storage_hooks_t *h = ctx;
    if (h->boot_lba && lba == h->boot_lba) {
        emu_log(h->e, LOG_WARN, "internal storage: the firmware formatted it, the files from --internal-dir are gone (the "
                "official firmware does so on its first start: start it once with --persist, then add --internal-dir)");
        h->boot_lba = 0;
    }
    if (!h->log) return;
    if (c->blocks_done == 0 || !h->run_n || lba != h->run_lba + h->run_n) {    /* a new command, or not contiguous */
        hooks_flush(h);
        h->run_lba = lba;
        h->run_t = emu_now(h->e);
    }
    if (lba >= h->run_lba + h->run_n) h->run_n = lba - h->run_lba + 1;
}

static void hook_cut(void *ctx, sdcard_t *c, bool torn)
{
    storage_hooks_t *h = ctx;
    hooks_flush(h);
    if (h->log) fprintf(h->log, "# %.6f %s power cut%s\n", (double)emu_now(h->e) / PS_PER_S, h->dev,
                        torn ? ": the last sector torn" : "");
    emu_log(h->e, LOG_INFO, "power cut (--power-cut %s): after %llu bytes of write data (%llu sectors written), %s; "
            "powering on again", h->dev, (unsigned long long)c->bytes_in, (unsigned long long)c->writes,
            torn ? "the sector in progress torn" : "at a sector boundary");
    emu_request_power_cycle(h->e, "power cut");
    if (++h->next < h->ncuts) c->cut_at = h->cuts[h->next];
}

static bool parse_time(const char *s, emu_time_t *out)
{
    char *end;
    errno = 0;
    double v = strtod(s, &end);
    if (errno || end == s || v < 0) return false;
    double mul = (double)PS_PER_S;
    if (!strcmp(end, "ms")) mul = (double)PS_PER_MS;
    else if (!strcmp(end, "us")) mul = (double)PS_PER_US;
    else if (!strcmp(end, "ns")) mul = 1000.0;
    else if (*end && strcmp(end, "s")) return false;
    *out = (emu_time_t)(v * mul + 0.5);
    return true;
}

static uint8_t *read_file(const char *path, size_t *size)
{
    FILE *f = fopen(path, "rb");
    if (!f) return 0;
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *buf = n > 0 ? malloc((size_t)n) : 0;
    if (buf && fread(buf, 1, (size_t)n, f) != (size_t)n) { free(buf); buf = 0; }
    fclose(f);
    *size = buf ? (size_t)n : 0;
    return buf;
}

/* a microSD card from a card image or from a host folder; NULL after an error message */
static disk_t *card_disk(emu_t *e, const char *sd_path, const char *sd_dir, fs_opt_t sd_fs)
{
    char derr[300];
    disk_t *d;
    if (sd_path) {
        FILE *f = fopen(sd_path, "rb");
        if (!f) { fail("cannot open the microSD image '%s': %s", sd_path, strerror(errno)); return 0; }
        fseek(f, 0, SEEK_END);
        uint64_t n = (uint64_t)ftell(f) / SECTOR / 1024 * 1024;
        fclose(f);
        if (n < 1024) { fprintf(stderr, "ap30emu: %s: too small for an SD card image\n", sd_path); return 0; }
        d = disk_new("microSD", n);
        if (disk_add_file(d, 0, sd_path, 0, n, derr, sizeof derr)) { fprintf(stderr, "ap30emu: %s\n", derr); return 0; }
    } else {
        uint64_t n = fat32_size_for_dir(sd_dir, sd_fs.cluster, sd_fs.bits);
        unsigned nfiles = 0;
        d = disk_new("microSD", n);
        int brc = sd_fs.bits ? fat_make_volume_from_dir(d, 0, n, 8192, 32, sd_fs.cluster, sd_dir, "AP30EMU SD", "microSD",
                                                        derr, sizeof derr, &nfiles)
                             : exfat_make_volume_from_dir(d, 0, n, 8192, sd_dir, sd_fs.cluster, derr, sizeof derr, &nfiles);
        if (brc) {
            fail("the microSD folder: %s", derr);
            return 0;
        }
        emu_log(e, LOG_INFO, "microSD: %u files from %s, %llu MiB card (%s)", nfiles, sd_dir, (unsigned long long)(n >> 11),
                sd_fs.bits ? "FAT32" : "exFAT");
    }
    return d;
}

/* an argument as a shell takes it back */
static size_t quoted(char *o, size_t n, const char *a)
{
    size_t k = 0;
    bool plain = *a && !a[strspn(a, "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_@%+=:,./-")];
    if (n < 8) return 0;
    o[k++] = ' ';
    if (!plain) o[k++] = '\'';
    for (; *a && k + 8 < n; a++) {
        if (*a == '\'') { memcpy(o + k, "'\\''", 4); k += 4; }
        else o[k++] = *a == '\n' || *a == '\r' ? ' ' : *a;
    }
    if (!plain) o[k++] = '\'';
    o[k] = 0;
    return k;
}

/* the top of a recorded script: the command that plays it back, with what came from the configuration and the clock */
static void session_head(char *o, size_t n, int argc, char **argv, const config_t *c, long long rtc, const char *path)
{
    size_t k = (size_t)snprintf(o, n, "# Recorded by ap30emu %s. Play it back with the same firmware, cards and folders:\n#   ap30emu --headless", AP30EMU_VERSION);
    char t[80];
    time_t when = (time_t)rtc;
    struct tm tm;
    compat_gmtime(when, &tm);
    snprintf(t, sizeof t, "%04d-%02d-%02d %02d:%02d:%02d", tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);
    k += (size_t)snprintf(o + k, n - k, " --rtc");
    k += quoted(o + k, n - k, t);
    k += (size_t)snprintf(o + k, n - k, " --battery %u%s%s%s%s", c->battery_mv, c->vbus ? " --vbus" : "", c->hp35 ? " --headphone-35" : "",
                          c->hp44 ? " --headphone-44" : "", c->microsd ? " --microsd" : "");
    if (*c->loader) { k += (size_t)snprintf(o + k, n - k, " --loader"); k += quoted(o + k, n - k, c->loader); }
    if (c->dac_hp >= 0) k += (size_t)snprintf(o + k, n - k, " --dac-hp-detect %s", c->dac_hp ? "4.4" : "3.5");
    if (*c->tm_preset) { k += (size_t)snprintf(o + k, n - k, " --timing"); k += quoted(o + k, n - k, c->tm_preset); }
    for (int i = 0; i < c->tm_n && k + 300 < n; i++) { k += (size_t)snprintf(o + k, n - k, " --set"); k += quoted(o + k, n - k, c->tm_set[i]); }
    bool persist = false, usbip = false;
    for (int i = 1; i < argc && k + 300 < n; i++) {
        static const char *const with[] = { "--record", "--rtc", "--battery", "--zoom", "--speed", "--config", "--gdb", "--log", "--state",
                                            "--loader" };
        static const char *const alone[] = { "--gdb-wait", "-S", "-s", "--mask", "--lines", "--no-audio", "--vbus", "--headphone-35", "--headphone-44",
                                             "--microsd" };
        bool skip = false;
        for (unsigned j = 0; j < sizeof with / sizeof with[0]; j++) if (!strcmp(argv[i], with[j]) && i + 1 < argc) { skip = true; i++; break; }
        for (unsigned j = 0; !skip && j < sizeof alone / sizeof alone[0]; j++) skip = !strcmp(argv[i], alone[j]);
        if (skip) continue;
        persist |= !strcmp(argv[i], "--persist");
        usbip |= !strcmp(argv[i], "--usbip");
        k += quoted(o + k, n - k, argv[i]);
    }
    k += (size_t)snprintf(o + k, n - k, " --input");
    k += quoted(o + k, n - k, path ? path : "THIS_FILE");
    k += (size_t)snprintf(o + k, n - k, "\n");
    if (persist) k += (size_t)snprintf(o + k, n - k, "# The run started from the --persist folder as it was then. It has changed since: play back from a copy made before.\n");
    if (usbip) (void)snprintf(o + k, n - k, "# --usbip: what the other computer did isn't recorded, so the playback differs.\n");
}

/* FW1 on the internal flash: does it hold this image; put it there */
static bool slot_holds(disk_t *d, const uint8_t *im, size_t n)
{
    uint8_t sec[SECTOR];
    for (size_t at = 0; at < n; at += SECTOR) {
        disk_read(d, AP30_FW1_LBA + at / SECTOR, sec, 1);
        if (memcmp(sec, im + at, n - at < SECTOR ? n - at : SECTOR)) return false;
    }
    return true;
}

static void slot_fill(disk_t *d, const uint8_t *im, size_t n)
{
    for (size_t at = 0; at < n; at += SECTOR) {
        uint8_t sec[SECTOR] = { 0 };
        memcpy(sec, im + at, n - at < SECTOR ? n - at : SECTOR);
        disk_write(d, AP30_FW1_LBA + at / SECTOR, sec, 1);
    }
}

int main(int argc, char **argv)
{
    const char *image = 0, *gpio_trace = 0, *logpath = 0;
    emu_time_t until = 10 * PS_PER_S, quantum = 0;   /* 0: keep emu_new's default (250 ns) */
    int log_level = LOG_INFO;
    const char *fw2_image = 0, *install = 0;
    uint8_t bus_hang = BUS_HANG_WATCHDOG;
    bool unpowered_hang = false;
    int warm_reset = WARM_DEVICE;
    const char *loader = 0;
    bool strict = false, rom_fault = false, rom_stop = false, no_dwt = false, fw2 = false, stop_on_reset = false, headless = !gui_available(), until_set = false;
    unsigned battery = 0, zoom = 0;
    int dac_hp = -2;                             /* -2: not given */
    double speed = 0;
    fs_opt_t sd_fs = { 32, 0 }, internal_fs = { 32, 0 };
    const char *internal_dir = 0;
    const char *presets[16];
    unsigned npresets = 0;
    bool list_timings = false, host_report = false;
    static hostmon_t mon;
    const char *usb_end = "charger", *trace_devs = 0, *usbip_addr = 0;
    const char *bt_spec[BT_DEVICES + 1];
    unsigned nbt = 0;
    const char *usb_audio = 0, *second_path = 0;
    bool vbus = false, hp35 = false, hp44 = false, microsd = false, mask = false, lines = false, print_config = false;
    const char *profile_path = 0, *gdb_addr = 0;
    bool gdb_hold = false;
    symbols_t *symbols = 0;
    const char *record_path = 0, *report_path = 0;
    bool timing_report = false;
    report_t *report = 0;
    struct { const char *text; bool never; } expect[32];
    unsigned nexpect = 0;
    const char *trace_pcs = 0, *watch_addrs = 0, *wav_path = 0, *i2s_wav_path = 0, *export_path[2] = { 0, 0 };
    bool no_audio = false, no_tearing = false, no_jit = false;
    int jit_hot = 0;
    long long rtc_secs = -1;
    const char *config_path = 0, *input_path = 0, *emmc_path = 0, *sd_path = 0, *persist = 0, *sd_dir = 0;
    gui_opts_t go = { .zoom = 3, .overlays = 0, .speed = 1.0, .until = 0 };
    struct dump { emu_time_t t; const char *path; } save_at = { 0, 0 };
    static struct dump *dumps;                   /* one --dump-frame each: at most one per argument */
    const char *load_path = 0, *state_path = "ap30emu.state";
    int image_arg = 0;
    const char *gif_path = 0;
    bool ram_random = false;
    uint32_t ram_seed = 1;
    static char drop_image[4096];
    unsigned ndumps = 0;
    const char *dump_exit = 0, *seq_prefix = 0;
    emu_time_t seq_every = 0, seq_next = 0;
    unsigned seq_n = 0;
    bool seq_scan = false;
    static storage_hooks_t hooks[2] = { { .dev = "sd" }, { .dev = "internal" } };
    const char *write_log = 0;
    int torn_mode = SDCARD_TORN_MIX;
    bool abort_lose = false;

    if (!(dumps = calloc((size_t)argc + 1, sizeof *dumps))) { perror("ap30emu"); return 1; }
    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        const char *v = i + 1 < argc ? argv[i + 1] : 0;
        if (!strcmp(a, "-h") || !strcmp(a, "--help")) { usage(stdout); return 0; }
        if (!strcmp(a, "--version")) { printf("ap30emu %s\n", AP30EMU_VERSION); return 0; }
        else if (!strcmp(a, "--until") && v) { if (!parse_time(v, &until)) goto bad; until_set = true; i++; }
        else if (!strcmp(a, "--headless")) headless = true;
        else if (!strcmp(a, "--zoom") && v) { zoom = (unsigned)atoi(v); if (zoom < 1 || zoom > 12) goto bad; i++; }
        else if (!strcmp(a, "--speed") && v) { speed = atof(v); if (speed <= 0) goto bad; i++; }
        else if (!strcmp(a, "--mask")) mask = true;
        else if (!strcmp(a, "--lines")) lines = true;
        else if (!strcmp(a, "--headphone-35")) hp35 = true;
        else if (!strcmp(a, "--headphone-44")) hp44 = true;
        else if (!strcmp(a, "--microsd")) microsd = true;
        else if (!strcmp(a, "--config") && v) { config_path = v; i++; }
        else if (!strcmp(a, "--input") && v) { input_path = v; i++; }
        else if (!strcmp(a, "--print-config")) print_config = true;
        else if (!strcmp(a, "--emmc") && v) { emmc_path = v; i++; }
        else if (!strcmp(a, "--sd") && v) { sd_path = v; microsd = true; i++; }
        else if (!strcmp(a, "--second-microsd") && v) { second_path = v; i++; }
        else if (!strcmp(a, "--sd-dir") && v) { sd_dir = v; microsd = true; i++; }
        else if (!strcmp(a, "--sd-read-latency") && v) {
            char *end;
            if (strcmp(v, "m6a")) {              /* the default since T11; kept for old command lines */
                unsigned long us = strtoul(v, &end, 10);
                if (!us || *end || us > 1000000) return fail("--sd-read-latency: m6a or microseconds (1 to 1000000), not \"%s\"", v);
                if (add_set("storage.microsd.read=%luus", us) || add_set("storage.microsd.read_hs=%luus", us) ||
                    add_set("storage.microsd.read_clocks=0") ||
                    add_set("storage.microsd.read_region=0") || add_set("storage.microsd.read_written=0") ||
                    add_set("storage.microsd.read_written_low=0") || add_set("storage.microsd.read_wake=0") ||
                    add_set("storage.microsd.read_again=0"))
                    return fail("%s: too many settings", a);
            }
            i++;
        }
        else if ((!strcmp(a, "--internal-write-busy") || !strcmp(a, "--sd-write-busy")) && v) {
            if (!parse_write_busy(v, a[2] == 'i' ? "internal" : "microsd"))
                return fail("%s: US[+PER][:LONG:EVERY[:SEED]] (microseconds up to 1000000, EVERY and SEED from 1), "
                            "not \"%s\"", a, v);
            i++;
        }
        else if (!strcmp(a, "--sd-fs") && v) {
            if (parse_fs(v, &sd_fs) || sd_fs.bits == 16)
                return fail("--sd-fs: fat32[:CLUSTER] or exfat[:CLUSTER] with a cluster size like 32K, not \"%s\"", v);
            i++;
        }
        else if (!strcmp(a, "--internal-dir") && v) { internal_dir = v; i++; }
        else if (!strcmp(a, "--internal-fs") && v) {
            if (parse_fs(v, &internal_fs) || !internal_fs.bits)
                return fail("--internal-fs: fat32[:CLUSTER] or fat16[:CLUSTER] with a cluster size like 32K, not \"%s\"", v);
            i++;
        }
        else if (!strcmp(a, "--export-sd") && v) { export_path[0] = v; i++; }
        else if (!strcmp(a, "--export-emmc") && v) { export_path[1] = v; i++; }
        else if (!strcmp(a, "--persist") && v) { persist = v; i++; }
        else if (!strcmp(a, "--loader") && v) { loader = v; i++; }
        else if (!strcmp(a, "--write-log") && v) { write_log = v; i++; }
        else if (!strcmp(a, "--sd-write-abort") && v) {
            if (strcmp(v, "keep") && strcmp(v, "lose")) return fail("--sd-write-abort: keep or lose, not \"%s\"", v);
            abort_lose = !strcmp(v, "lose");
            i++;
        }
        else if (!strcmp(a, "--power-cut-torn") && v) {
            if (!strcmp(v, "mix")) torn_mode = SDCARD_TORN_MIX;
            else if (!strcmp(v, "old")) torn_mode = SDCARD_TORN_OLD;
            else if (!strcmp(v, "ecc")) torn_mode = SDCARD_TORN_ECC;
            else return fail("--power-cut-torn: mix, old or ecc, not \"%s\"", v);
            i++;
        }
        else if (!strcmp(a, "--power-cut") && v) {
            const char *colon = strchr(v, ':');
            int k = !colon ? -1 : !strncmp(v, "internal:", 9) ? 1 : !strncmp(v, "sd:", 3) ? 0 : -1;
            char *end;
            unsigned long long n = colon ? strtoull(colon + 1, &end, 0) : 0;
            if (k < 0 || !n || end == colon + 1 || (*end && strcmp(end, "b")))
                return fail("--power-cut: internal:N or sd:N (sectors) or N followed by 'b' (bytes), not \"%s\"", v);
            storage_hooks_t *h = &hooks[k];
            if (h->ncuts == 8) return fail("--power-cut: at most 8 per device");
            uint64_t at = *end ? n : n * 512;
            if (h->ncuts && at <= h->cuts[h->ncuts - 1])
                return fail("--power-cut: give a device's cuts in ascending order (\"%s\")", v);
            h->cuts[h->ncuts++] = at;
            i++;
        }
        else if (!strcmp(a, "--usb-audio") && v) { usb_audio = v; i++; }
        else if (!strcmp(a, "--bluetooth") && v) {
            if (nbt == BT_DEVICES + 1) return fail("--bluetooth: at most %d devices", BT_DEVICES);
            bt_spec[nbt++] = v;
            i++;
        }
        else if (!strcmp(a, "--trace-pc") && v) { trace_pcs = v; i++; }
        else if (!strcmp(a, "--trace-dev") && v) { trace_devs = v; i++; }
        else if (!strcmp(a, "--usbip") && v) { usbip_addr = v; i++; }
        else if (!strcmp(a, "--gdb") && v) { gdb_addr = v; i++; }
        else if ((!strcmp(a, "--expect-text") || !strcmp(a, "--fail-text")) && v) {
            if (nexpect == sizeof expect / sizeof expect[0]) return fail("%s: at most %d texts", a, (int)nexpect);
            expect[nexpect].never = a[2] == 'f';
            expect[nexpect++].text = v;
            i++;
        }
        else if (!strcmp(a, "--report") && v) { report_path = v; i++; }
        else if (!strcmp(a, "--expect") && v) {
            char xerr[200];
            if (!strcmp(v, "list")) { report_list(stdout); return 0; }
            if (!report && !(report = report_new())) return fail("no memory");
            if (!report_expect(report, v, xerr, sizeof xerr)) return fail("%s", xerr);
            i++;
        }
        else if (!strcmp(a, "--record") && v) { record_path = v; i++; }
        else if (!strcmp(a, "--symbols") && v) {
            char serr[600];
            if (!symbols_add(&symbols, v, serr, sizeof serr)) return fail("%s", serr);
            i++;
        }
        else if (!strcmp(a, "-s")) gdb_addr = "1234";
        else if (!strcmp(a, "--gdb-wait") || !strcmp(a, "-S")) gdb_hold = true;
        else if (!strcmp(a, "--watch") && v) { watch_addrs = v; i++; }
        else if (!strcmp(a, "--profile") && v) { profile_path = v; i++; }
        else if (!strcmp(a, "--wav") && v) { wav_path = v; i++; }
        else if (!strcmp(a, "--i2s-wav") && v) { i2s_wav_path = v; i++; }
        else if (!strcmp(a, "--no-audio")) no_audio = true;
        else if (!strcmp(a, "--no-tearing")) no_tearing = true;
        else if (!strcmp(a, "--no-jit")) no_jit = true;
        else if (!strcmp(a, "--jit-hot") && v) {
            jit_hot = atoi(v);
            if (jit_hot < 1 || jit_hot > 254) return fail("--jit-hot: a number from 1 to 254, not \"%s\"", v);
            i++;
        }
        else if (!strcmp(a, "--rtc") && v) {
            struct tm tm = { 0 };
            if (sscanf(v, "%d-%d-%d %d:%d:%d", &tm.tm_year, &tm.tm_mon, &tm.tm_mday, &tm.tm_hour, &tm.tm_min,
                       &tm.tm_sec) != 6) goto bad;
            tm.tm_year -= 1900; tm.tm_mon -= 1;
            rtc_secs = (long long)compat_timegm(&tm);
            i++;
        }
        else if (!strcmp(a, "--quantum") && v) { if (!parse_time(v, &quantum) || !quantum) goto bad; i++; }
        else if (!strcmp(a, "--gpio-trace") && v) { gpio_trace = v; i++; }
        else if (!strcmp(a, "--log") && v) { logpath = v; i++; }
        else if (!strcmp(a, "--dump-on-exit") && v) { dump_exit = v; i++; }
        else if (!strcmp(a, "--dump-frame") && v) {
            const char *colon = strchr(v, ':');
            char tbuf[32];
            if (!colon || (size_t)(colon - v) >= sizeof tbuf) goto bad;
            memcpy(tbuf, v, (size_t)(colon - v));
            tbuf[colon - v] = 0;
            if (!parse_time(tbuf, &dumps[ndumps].t)) goto bad;
            dumps[ndumps++].path = colon + 1;
            i++;
        }
        else if (!strcmp(a, "--save-state") && v) {
            const char *colon = strchr(v, ':');
            char tbuf[32];
            if (!colon || (size_t)(colon - v) >= sizeof tbuf) goto bad;
            memcpy(tbuf, v, (size_t)(colon - v));
            tbuf[colon - v] = 0;
            if (!parse_time(tbuf, &save_at.t)) goto bad;
            save_at.path = colon + 1;
            i++;
        }
        else if (!strcmp(a, "--load-state") && v) { load_path = v; i++; }
        else if (!strcmp(a, "--gif") && v) { gif_path = v; i++; }
        else if (!strcmp(a, "--ram-init") && v) {
            if (!strcmp(v, "zero")) ram_random = false;
            else if (!strncmp(v, "random", 6) && (!v[6] || v[6] == ':')) {
                ram_random = true;
                ram_seed = v[6] ? (uint32_t)strtoul(v + 7, 0, 0) : 1;
            } else goto bad;
            i++;
        }
        else if (!strcmp(a, "--state") && v) { state_path = v; i++; }
        else if (!strcmp(a, "--dump-every") && v) {
            const char *colon = strchr(v, ':');
            char tbuf[32];
            if (!colon || (size_t)(colon - v) >= sizeof tbuf) goto bad;
            memcpy(tbuf, v, (size_t)(colon - v));
            tbuf[colon - v] = 0;
            if (!strcmp(tbuf, "scan")) seq_every = 1, seq_scan = true;
            else if (!parse_time(tbuf, &seq_every) || !seq_every) goto bad;
            seq_prefix = colon + 1;
            i++;
        }
        else if (!strcmp(a, "--log-level") && v) { log_level = atoi(v); i++; }
        else if (!strcmp(a, "--strict")) strict = true;
        else if (!strcmp(a, "--no-power") && v) {
            if (strcmp(v, "empty") && strcmp(v, "hang")) return fail("--no-power: empty or hang, not \"%s\"", v);
            unpowered_hang = !strcmp(v, "hang");
            i++;
        }
        else if (!strcmp(a, "--bus-hang") && v) {
            if (!strcmp(v, "watchdog")) bus_hang = BUS_HANG_WATCHDOG;
            else if (!strcmp(v, "hold")) bus_hang = BUS_HANG_HOLD;
            else return fail("--bus-hang: watchdog or hold, not \"%s\"", v);
            i++;
        }
        else if (!strcmp(a, "--rom-write") && v) {
            if (strcmp(v, "ignore") && strcmp(v, "fault") && strcmp(v, "stop")) return fail("--rom-write: ignore, fault or stop, not \"%s\"", v);
            rom_fault = !strcmp(v, "fault");
            rom_stop = !strcmp(v, "stop");
            i++;
        }
        else if (!strcmp(a, "--set") && v) {
            if (add_set("%s", v)) return fail("--set: too long, or more than 256 settings: \"%s\"", v);
            i++;
        }
        else if (!strcmp(a, "--timing") && v) {
            if (npresets == 16) return fail("--timing: at most 16 times (names can be given as a list)");
            presets[npresets++] = v;
            i++;
        }
        else if (!strcmp(a, "--host-report")) host_report = true;
        else if (!strcmp(a, "--timing-report")) timing_report = true;
        else if (!strcmp(a, "--list-timings")) list_timings = true;
        else if (!strcmp(a, "--warm-reset") && v) {
            warm_reset = !strcmp(v, "device") ? WARM_DEVICE : !strcmp(v, "no-gpio") ? WARM_NO_GPIO : !strcmp(v, "clean") ? WARM_CLEAN : -1;
            if (warm_reset < 0) return fail("--warm-reset: device, no-gpio or clean, not \"%s\"", v);
            i++;
        }
        else if (!strcmp(a, "--dwt") && v) {
            if (strcmp(v, "on") && strcmp(v, "off")) return fail("--dwt: on or off, not \"%s\"", v);
            no_dwt = !strcmp(v, "off");
            i++;
        }
        else if ((!strcmp(a, "--dwt-delay") || !strcmp(a, "--late-bus-faults")) && v) {
            bool bus = a[2] == 'l';
            char *end;
            long n = strtol(v, &end, 10);
            if (bus && !strcmp(v, "off")) n = -1;
            else if (end == v || *end || n < 0 || n > 100000) return fail("%s: 0 to 100000 cycles, not \"%s\"", a, v);
            if (n < 0 ? add_set("cpu.bus_fault_delay=off") : add_set("cpu.%s=%ld", bus ? "bus_fault_delay" : "watch_delay", n))
                return fail("%s: too many settings", a);
            i++;
        }
        else if (!strcmp(a, "--fw2")) fw2 = true;
        else if (!strcmp(a, "--install") && v) { install = v; i++; }
        else if (!strcmp(a, "--fw2-image") && v) { fw2_image = v; i++; }
        else if (!strcmp(a, "--battery") && v) { battery = (unsigned)atoi(v); i++; }
        else if (!strcmp(a, "--dac-hp-detect") && v) {
            if ((dac_hp = config_dac_hp(v)) < -1) { fprintf(stderr, "ap30emu: --dac-hp-detect: none, 3.5 or 4.4\n"); return 1; }
            i++;
        }
        else if (!strcmp(a, "--vbus")) vbus = true;
        else if (!strcmp(a, "--usb") && v) {
            if (!strncmp(v, "pc:read=", 8)) {
                if (usbhost_read_series(v + 8))
                    return fail("--usb pc:read=: sizes in KiB from 1 to 128, such as 4,16,64x50, not \"%s\"", v + 8);
                usb_end = "pc";
            } else if (strcmp(v, "pc") && strcmp(v, "charger"))
                return fail("--usb: pc, pc:read=SIZES or charger, not \"%s\"", v);
            else usb_end = v;
            i++;
        }
        else if (!strcmp(a, "--stop-on-reset")) stop_on_reset = true;
        else if (a[0] == '-') goto bad;
        else if (!image) { image = a; image_arg = i; }
        else goto bad;
        continue;
bad:
        if (a[0] == '-' && !option_known(a))
            fprintf(stderr, "ap30emu: unknown option '%s' (ap30emu --help lists them)\n", a);
        else if (a[0] == '-' && (!v || v[0] == '-'))
            fprintf(stderr, "ap30emu: %s needs a value (ap30emu --help)\n", a);
        else if (a[0] == '-' && (!strcmp(a, "--until") || !strcmp(a, "--quantum") || !strcmp(a, "--save-state") ||
                                 !strcmp(a, "--dump-frame") || !strcmp(a, "--dump-every")))
            fprintf(stderr, "ap30emu: %s %s: not understood (times are like 10s, 500ms, 2.5s, 250ns; ap30emu --help)\n",
                    a, v);
        else if (a[0] == '-')
            fprintf(stderr, "ap30emu: %s %s: not understood (ap30emu --help)\n", a, v);
        else
            fprintf(stderr, "ap30emu: '%s': only one image can be given (ap30emu --help)\n", a);
        return 1;
    }
    /* configuration: built-in defaults, then the file, then the command line */
    static config_t cfg;
    config_defaults(&cfg);
    char cerr[256];
    if (config_path) {
        if (config_load(&cfg, config_path, false, cerr, sizeof cerr)) { fprintf(stderr, "ap30emu: %s\n", cerr); return 1; }
    } else {
        char home_cfg[512] = "";
        const char *xdg = getenv("XDG_CONFIG_HOME"), *home = getenv("HOME");
#ifdef _WIN32
        const char *appdata = getenv("APPDATA");
        if (appdata && *appdata) snprintf(home_cfg, sizeof home_cfg, "%s\\ap30emu\\config.toml", appdata);
        else
#endif
        if (xdg && *xdg) snprintf(home_cfg, sizeof home_cfg, "%s/ap30emu/config.toml", xdg);
        else if (home) snprintf(home_cfg, sizeof home_cfg, "%s/.config/ap30emu/config.toml", home);
        FILE *probe = fopen("ap30emu.toml", "r");
        const char *use = probe ? "ap30emu.toml" : home_cfg;
        if (probe) fclose(probe);
        if (*use && config_load(&cfg, use, true, cerr, sizeof cerr)) { fprintf(stderr, "ap30emu: %s\n", cerr); return 1; }
    }
    if (zoom) cfg.zoom = zoom;
    if (speed > 0) cfg.speed = speed;
    if (mask) cfg.mask = true;
    if (lines) cfg.lines = true;
    if (battery) cfg.battery_mv = battery;
    if (vbus) cfg.vbus = true;
    if (hp35) cfg.hp35 = true;
    if (hp44) cfg.hp44 = true;
    if (microsd) cfg.microsd = true;
    if (dac_hp > -2) cfg.dac_hp = dac_hp;
    if (loader) snprintf(cfg.loader, sizeof cfg.loader, "%s", loader);
    if (print_config) { config_write(&cfg, stdout); return 0; }
    /* timings: the AP30's, the configuration's, the presets, then --set and the options that are short for it */
    uint64_t tm[TM_COUNT];
    timing_defaults(tm);
    if (*cfg.tm_preset) (void)timing_preset(tm, cfg.tm_preset, cerr, sizeof cerr);
    for (int k = 0; k < cfg.tm_n; k++) (void)timing_set_pair(tm, cfg.tm_set[k], cerr, sizeof cerr);
    for (unsigned k = 0; k < npresets; k++)
        if (timing_preset(tm, presets[k], cerr, sizeof cerr)) return fail("--timing: %s", cerr);
    for (unsigned k = 0; k < g_nsets; k++)
        if (timing_set_pair(tm, g_sets[k], cerr, sizeof cerr)) return fail("--set: %s", cerr);
    if (list_timings) { timing_list(tm, stdout); return 0; }
    go.cfg = &cfg;
    go.zoom = cfg.zoom;
    go.speed = cfg.speed;
    go.overlays = (cfg.mask ? OVL_MASK : 0) | (cfg.lines ? OVL_LINES : 0);
    script_t *script = 0;
    if (input_path && !(script = script_load(input_path, cerr, sizeof cerr))) { fprintf(stderr, "ap30emu: %s\n", cerr); return 1; }
    if (nexpect && !script && !(script = script_empty())) return fail("no memory");
    for (unsigned k = 0; k < nexpect; k++)
        if (!script_expect(script, expect[k].text, expect[k].never)) return fail("--expect-text, --fail-text: a text of 1 to 219 characters");
    if (headless && !until_set && script_decides_end(script)) {    /* no time was given: the script decides */
        until = UINT64_MAX / 4;
        script_end_quits(script);
    }
    if (record_path && headless) return fail("--record keeps what is pressed in the window; there is none here");
    if (input_path && !headless && record_path) return fail("--record can't be combined with --input: the recording would miss the script's part");
    if (!image) { usage(stderr); return 1; }
    if (internal_dir && emmc_path) return fail("--internal-dir builds the internal storage; it can't go into a dump (--emmc)");

    emu_t *e = emu_new();
    e->ram_random = ram_random;
    e->ram_seed = ram_seed;
    e->log_level = log_level;
    e->strict = strict;
    e->rom_fault = rom_fault;
    e->rom_stop = rom_stop;
    e->bus_hang = bus_hang;
    e->unpowered_hang = unpowered_hang;
    e->no_dwt = no_dwt;
    e->warm_reset = (uint8_t)warm_reset;
    memcpy(e->tm, tm, sizeof tm);
    e->no_jit = no_jit;
    if (jit_hot) e->jit_hot = (unsigned)jit_hot;
    if (quantum) e->quantum = quantum;
    if (logpath && !(e->logf = fopen(logpath, "w"))) { perror(logpath); return 1; }
    g_window = !headless;
    char imsg[1200];
    if (check_image(image, imsg, sizeof imsg)) return fail("%s", imsg);
    if (fw2_image && emmc_path) return fail("--fw2-image fills the built storage's second slot; it can't go into a dump (--emmc)");
    if (fw2_image && check_image(fw2_image, imsg, sizeof imsg)) return fail("--fw2-image: %s", imsg);
    if (install && check_image(install, imsg, sizeof imsg)) return fail("--install: %s", imsg);
    if (install && load_path) return fail("--install writes to the flash before the start; a saved state brings its own (--load-state)");
    if (persist && compat_make_dirs(persist)) return fail("--persist: cannot use the folder '%s': %s", persist, strerror(errno));
    soc_t *s = soc_new(e);
    s->image = read_file(image, &s->image_size);
    if (!s->image) return fail("cannot read the firmware image '%s': %s", image, strerror(errno));
    s->boot_slot = fw2 ? 2 : 1;
    s->boot_flash = !emmc_path || install;                  /* a dump: see below */
    bool given = false;
    s->fw2_first = fw2;
    if (loader && load_path) return fail("--loader is for a start; a saved state brings its own loader, or none (--load-state)");
    loader = load_path || !*cfg.loader || !strcmp(cfg.loader, "builtin") ? 0 : cfg.loader;
    s->run_loader = loader != 0;

    /* storage: internal SD-NAND and the microSD card, copy-on-write over read-only bases */
    char derr[300], cowpath[2][600] = { "", "" };
    static sdcard_t cards[2];
    disk_t *disks[2] = { 0, 0 };
    if (emmc_path) {
        FILE *f = fopen(emmc_path, "rb");
        if (!f) return fail("cannot open the internal flash dump '%s' (--emmc): %s", emmc_path, strerror(errno));
        fseek(f, 0, SEEK_END);
        uint64_t n = (uint64_t)ftell(f) / SECTOR / 1024 * 1024;
        fclose(f);
        disks[1] = disk_new("internal flash", n);
        if (disk_add_file(disks[1], 0, emmc_path, 0, n, derr, sizeof derr)) { fprintf(stderr, "ap30emu: %s\n", derr); return 1; }
        /* a dump of another firmware: a loader starts that one. Else the image given goes into FW1 (below), as a firmware reads the
         * rest of itself from there. The dump's own firmware: its slots start, with what --persist or an update changed in them */
        if (!install && !load_path && !slot_holds(disks[1], s->image, s->image_size)) {
            if (loader)
                emu_log(e, LOG_WARN, "with --emmc the loader starts the firmware in the dump, NOT %s (--install FILE puts one in first)", image);
            else if (!fw2) given = true;
        } else if (!fw2) s->boot_flash = true;
    } else {
        disks[1] = disk_new("internal flash", AP30_FLASH_SECTORS);
        unsigned nfiles = 0;
        if (ap30_flash_from_image(disks[1], image, fw2_image, internal_dir, internal_fs.bits, internal_fs.cluster, derr, sizeof derr, &nfiles))
            return fail(internal_dir ? "the internal storage (--internal-dir): %s" : "the internal storage: %s", derr);
        if (internal_dir) {
            emu_log(e, LOG_INFO, "internal storage: %u files from %s (FAT%u)", nfiles, internal_dir, internal_fs.bits);
            hooks[1].boot_lba = AP30_USER_LBA + AP30_USER_PART;
        }
    }
    disk_t *second = 0;                          /* --second-microsd: put in with `microsd swap` */
    char second_cow[600] = "";
    if (sd_path || sd_dir) {
        if (!(disks[0] = card_disk(e, sd_path, sd_dir, sd_fs))) return 1;
    } else {
        uint64_t n = sd_fs.bits ? fat32_size_for_dir(0, sd_fs.cluster, true) : 2097152;   /* 1 GiB, more for large clusters */
        disks[0] = disk_new("microSD", n);
        if (sd_fs.bits ? fat_make_volume(disks[0], 0, n, 8192, 32, sd_fs.cluster, "MICROSD", derr, sizeof derr)
                       : exfat_make_volume_from_dir(disks[0], 0, n, 8192, 0, sd_fs.cluster, derr, sizeof derr, 0))
            return fail("the microSD card (--sd-fs): %s", derr);
    }
    if (second_path) {
        struct stat sb;
        bool dir = !stat(second_path, &sb) && S_ISDIR(sb.st_mode);
        if (!microsd) return fail("--second-microsd needs a first card (--microsd, --sd or --sd-dir)");
        if (!(second = card_disk(e, dir ? 0 : second_path, dir ? second_path : 0, sd_fs))) return 1;
        if (persist) {
            snprintf(second_cow, sizeof second_cow, "%s/microsd-%016llx.cow", persist, (unsigned long long)disk_base_id(second));
            if (disk_load_overlay(second, second_cow, derr, sizeof derr) < 0) return fail("%s", derr);
        }
    }
    for (int k = 0; k < 2; k++) {
        if (persist) {
            /* one overlay per microSD card (keyed by its base), one for the internal flash */
            if (k && !internal_dir) snprintf(cowpath[k], sizeof cowpath[k], "%s/internal.cow", persist);
            else snprintf(cowpath[k], sizeof cowpath[k], "%s/%s-%016llx.cow", persist, k ? "internal" : "microsd",
                          (unsigned long long)disk_base_id(disks[k]));
            int lr = disk_load_overlay(disks[k], cowpath[k], derr, sizeof derr);
            if (k && internal_dir && !lr) {      /* the folder's first run: the settings of the player in DIR, not its files */
                disk_t *plain = disk_new("internal flash", AP30_FLASH_SECTORS);
                char from[600];
                snprintf(from, sizeof from, "%s/internal.cow", persist);
                if (ap30_flash_from_image(plain, image, fw2_image, 0, 32, 0, derr, sizeof derr, 0)) return fail("%s", derr);
                lr = disk_load_overlay_below(disks[k], from, disk_base_id(plain), AP30_USER_LBA, derr, sizeof derr);
                disk_free(plain);
                if (lr > 0) {
                    emu_log(e, LOG_INFO, "internal storage: the settings from %s (its files are not used)", from);
                    lr = 0;
                }
            }
            if (lr < 0) { fprintf(stderr, "ap30emu: %s\n", derr); return 1; }
            if (lr > 0) emu_log(e, LOG_INFO, "%s: %llu KiB of earlier writes loaded from %s", disk_name(disks[k]),
                                (unsigned long long)(disk_overlay_bytes(disks[k]) >> 10), cowpath[k]);
        }
        if (k && loader && strcmp(loader, "flash")) {
            size_t n;
            uint8_t *f = read_file(loader, &n);
            if (!f) return fail("cannot read the boot loader '%s' (--loader): %s", loader, strerror(errno));
            if (!idb_install(disks[1], f, n, derr, sizeof derr)) return fail("--loader: '%s': %s", loader, derr);
            free(f);
        }
        if (k && given) {
            if (s->image_size > (size_t)(AP30_FW2_LBA - AP30_FW1_LBA) * SECTOR) return fail("'%s' is larger than the firmware slot (30 MiB)", image);
            slot_fill(disks[1], s->image, s->image_size);
            s->boot_flash = true;
            emu_log(e, LOG_INFO, "internal flash: the dump holds another firmware in FW1; %s takes its place in this run (the dump doesn't change)", image);
        }
        if (k && install) {                      /* into the overlay: neither the dump nor the image given changes */
            size_t n = 0;
            uint8_t *im = read_file(install, &n);
            if (!im) return fail("cannot read the firmware image '%s' (--install): %s", install, strerror(errno));
            if (n > (size_t)(AP30_FW2_LBA - AP30_FW1_LBA) * SECTOR)
                return fail("--install: '%s' is larger than the firmware slot (30 MiB)", install);
            slot_fill(disks[1], im, n);
            free(im);
            emu_log(e, LOG_INFO, "internal flash: %s installed over FW1", install);
        }
        sdcard_init(&cards[k], k ? "internal" : "microsd", disks[k]);
        if (k) sdcard_set_ap30_internal(&cards[k]);
        else cards[k].other = second;
        hooks[k].e = e;
        cards[k].cb_ctx = &hooks[k];
        cards[k].on_cut = hook_cut;
        cards[k].on_write = hook_write;
        if (hooks[k].ncuts) cards[k].cut_at = hooks[k].cuts[0];
        cards[k].torn_mode = (uint8_t)torn_mode;
        cards[k].abort_lose = abort_lose;
        /* Where the read times in timing.c come from. The internal flash: 100 us before a command's first block (MUNIX M6a R1: CMD17 185 / 160 us at
         * 24 / 48 MHz, emulated 183 / 175) and 3.15 us between blocks (T11 at 256 sectors per command, spinning:
         * 19696 KiB/s measured, 19697 emulated). The microSD (one card,
         * 512 GB, high-speed mode at 50 MHz): MUNIX T38 read 1 sector at a time, next / 1 MiB further on, 125 / 126 and 381 us by
         * turns, 102 after a pause of 1 ms, 490 after 10 ms to 1 s, and 8 sectors in 278 us; T42 200 reads a row, never at once after
         * the last one: 120 us by its slower code, 384 more after 5 ms, 251 more from 3 places in turn on. So 71 us + 198 card clocks, up to
         * 34 us more right after data, 255 us for a 2 MiB part not read lately, 386 us to wake up. Default speed: 155 us more,
         * the difference in M6a [inferred]. The older M6a and T11 on the same card, from sector 0x10000 on, were slower: 730 us for
         * one sector, 1 ms for 8, by T11's rates; not explained. 0.55 us between blocks fits T11's long reads (128 and 256 sectors per
         * command). --sd-read-latency US replaces it all by one time. */
        s->card[k] = &cards[k];
    }
    timing_apply(e);
    timing_log(e, 0, "this run");
    s->card_present[1] = true;
    if (profile_path)
        for (int k = 0; k < 2; k++) {
            e->core[k].prof_cap = 1u << 24;
            e->core[k].prof_pc = malloc(e->core[k].prof_cap * sizeof(uint32_t));
        }
    e->symbols = symbols;
    for (const char *p = watch_addrs; p && *p;) {
        char aerr[300];
        uint32_t at;
        if (!symbols_parse(symbols, &p, &at, aerr, sizeof aerr)) return fail("--watch: %s", aerr);
        for (int k = 0; k < 2; k++) {
            if (e->core[k].nwatch >= CPU_MAX_WATCH)
                return fail("--watch: at most %d addresses (more were given)", CPU_MAX_WATCH);
            e->core[k].watch[e->core[k].nwatch++] = at & ~3u;
        }
    }
    for (int k = 0; k < 2; k++) cpu_watch_resolve(&e->core[k], e->map);
    for (const char *p = trace_pcs; p && *p;) {
        char aerr[300];
        uint32_t at;
        if (!symbols_parse(symbols, &p, &at, aerr, sizeof aerr)) return fail("--trace-pc: %s", aerr);
        for (int k = 0; k < 2; k++) {
            if (e->core[k].ntrace >= CPU_MAX_TRACE)
                return fail("--trace-pc: at most %d addresses (more were given)", CPU_MAX_TRACE);
            e->core[k].trace_pc[e->core[k].ntrace++] = at & ~1u;
        }
    }
    if (write_log) {
        FILE *wl = fopen(write_log, "w");
        if (!wl) return fail("cannot write the write log '%s' (--write-log): %s", write_log, strerror(errno));
        fprintf(wl, "# time_s device first_sector sectors (one line per write command)\n");
        hooks[0].log = hooks[1].log = wl;
    }
    FILE *gt = 0;
    if (gpio_trace) {
        if (!(gt = fopen(gpio_trace, "w"))) { perror(gpio_trace); return 1; }
        board_set_gpio_trace(s->board, gt);
    }

    if (usb_audio) {
        const char *why;
        if (usbip_addr || strcmp(usb_end, "pc")) return fail("--usb-audio needs --usb pc");
        if (!usbaudio_open(board_usbaudio(s->board), usb_audio, &why)) return fail("--usb-audio %s: %s", usb_audio, why);
    }
    for (unsigned k = 0; k < nbt; k++)
        if (!bt_add(board_bluetooth(s->board), bt_spec[k]))
            return fail("--bluetooth: NAME (up to %d bytes), NAME=AA:BB:CC:DD:EE:FF or none, at most %d; not \"%s\"",
                        BT_NAME_MAX, BT_DEVICES, bt_spec[k]);
    board_set_battery_mv(s->board, cfg.battery_mv);
    board_set_vbus(s->board, cfg.vbus);
    if (trace_devs) {
        char names[256];
        snprintf(names, sizeof names, "%s", trace_devs);
        for (char *t = strtok(names, ","); t; t = strtok(0, ",")) {
            bool found = false;
            for (unsigned k = 0; k < s->ndevs; k++)
                if (!strcmp(s->devs[k].name, t)) { e->trace_mask |= 1ull << (s->devs[k].trace_id & 63); found = true; }
            if (!found) {
                char known[600] = "";
                for (unsigned k = 0; k < s->ndevs; k++)
                    if (!strstr(known, s->devs[k].name)) {
                        strncat(known, " ", sizeof known - strlen(known) - 1);
                        strncat(known, s->devs[k].name, sizeof known - strlen(known) - 1);
                    }
                return fail("--trace-dev: no device \"%s\"; devices:%s", t, known);
            }
        }
    }
    usbhost_t *usbhost = usbip_addr ? usbhost_new(s, false) : !strcmp(usb_end, "pc") ? usbhost_new(s, true) : 0;
    usbip_t *usbip = 0;
    if (usbip_addr) {
        char uerr[200];
        if (!(usbip = usbip_new(s, usbhost, usbip_addr, uerr, sizeof uerr))) return fail("%s", uerr);
    }
    board_set_headphone(s->board, 0, cfg.hp35);
    board_set_headphone(s->board, 1, cfg.hp44);
    board_set_dac_hp_detect(s->board, cfg.dac_hp);
    board_set_sd(s->board, cfg.microsd);
    if (!headless && rtc_secs < 0) {             /* the computer's local time, but known, to repeat the run */
        time_t t = time(0);
        struct tm lt;
        compat_localtime(t, &lt);
        rtc_secs = (long long)compat_timegm(&lt);
    }
    if (rtc_secs >= 0) board_set_rtc(s->board, rtc_secs);
    if (no_tearing) board_set_panel_scan(s->board, false);
    audio_t *audio = audio_new();
    if (wav_path && audio_open_wav(audio, wav_path)) { perror(wav_path); return 1; }
    if (!headless && !no_audio && !audio_open_sdl(audio)) emu_log(e, LOG_WARN, "no sound device: running without audio");
    board_set_audio_sink(s->board, audio_sink, audio);
    if (i2s_wav_path) {
        if (audio_open_i2s_wav(audio, i2s_wav_path)) { perror(i2s_wav_path); return 1; }
        board_set_i2s_sink(s->board, audio_i2s_sink, audio);
    }
    soc_reset(s, true);
    if (load_path) {                             /* a loaded run is like a run that starts at the saved moment */
        if (state_load(e, s, disks, load_path, derr, sizeof derr)) { fprintf(stderr, "ap30emu: %s\n", derr); return 1; }
        emu_time_t t0 = e->now;
        emu_log(e, LOG_INFO, "state loaded from %s (emulated time %.3f s)", load_path, (double)t0 / PS_PER_S);
        until += t0;
        for (unsigned k = 0; k < ndumps; k++) dumps[k].t += t0;
        if (save_at.path) save_at.t += t0;
        seq_next += t0;
    }
    if ((report_path || timing_report) && !report && !(report = report_new())) return fail("no memory");
    if (report) report_start(report, s, cards);
    if (script) script_start(script, s);
    gdb_t *gdb = 0;
    if (gdb_addr) {
        char gerr[200];
        if (!(gdb = gdb_new(e, gdb_addr, gdb_hold, gerr, sizeof gerr))) return fail("%s", gerr);
        if (usbip) emu_log(e, LOG_WARN, "gdb: the computer on the other end of --usbip doesn't stop with the player and may give up on it");
    } else if (gdb_hold) return fail("--gdb-wait needs --gdb PORT (or -s)");
    if (!headless) {
        go.gdb = gdb;
        go.until = until_set ? until : 0;
        go.disks = disks;
        go.state_path = state_path;
        go.drop_image = drop_image;
        go.drop_cap = sizeof drop_image;
        go.audio = audio;
        go.mon = &mon;
        go.show_computer = host_report;
        static char head[16384];
        char serr[600];
        session_head(head, sizeof head, argc, argv, &cfg, rtc_secs, record_path);
        if (!(go.session = session_new(s, head, record_path, serr, sizeof serr))) return fail("%s", serr);
        int grc = gui_run(e, s, &go);
        if (record_path) emu_log(e, LOG_INFO, "keys written to %s (play it back with --input; its first lines say how)", record_path);
        session_free(go.session);
        gdb_free(gdb);
        emu_report(e);
        unsigned nfig, nbad;
        if (timing_report) report_timings(report);
        report_judge(report, &nfig, &nbad);
        if (!script_verdict(script, e, nfig, nbad) && !grc) grc = 7;
        const char *rbad = report_path ? report_write(report, report_path, AP30EMU_VERSION, image, grc) : 0;
        if (rbad) fprintf(stderr, "ap30emu: --report: %s: %s\n", report_path, rbad);
        report_free(report);
        symbols_report(symbols, e);
        hostmon_report(&mon, e, true, host_report);
        i2s_report(s);
        i2s0_report(s);
        usbotg_report(s);
        usbip_free(usbip);
        usbhost_report(usbhost);
        usbhost_free(usbhost);
        audio_close(audio);
        if (persist && second && disk_save_overlay(second, second_cow, derr, sizeof derr)) fprintf(stderr, "ap30emu: %s\n", derr);
        for (int k = 0; k < 2; k++)
            if (persist && disk_save_overlay(disks[k], cowpath[k], derr, sizeof derr)) fprintf(stderr, "ap30emu: %s\n", derr);
        if (gt) fclose(gt);
        emu_free(e);
        if (drop_image[0]) {                     /* an image dropped on the window: the same options, that image */
            char **nargv = calloc((size_t)argc + 1, sizeof *nargv);
            int n = 0;
            for (int k = 0; k < argc; k++) {
                if ((!strcmp(argv[k], "--load-state") || !strcmp(argv[k], "--install")) && k + 1 < argc) { k++; continue; }   /* for the old image */
                nargv[n++] = k == image_arg ? drop_image : argv[k];
            }
            if (!image_arg) nargv[n++] = drop_image;
            nargv[n] = 0;
            fflush(0);
            compat_execv(argv[0], nargv);
            return fail("cannot restart with %s: %s", drop_image, strerror(errno));
        }
        return grc;
    }
    unsigned resets0 = e->resets;
    static uint32_t frame[SCREEN_W * SCREEN_H];
    gif_t *gif = 0;
    emu_time_t gif_next = e->now;
    if (gif_path && !(gif = gif_open(gif_path, SCREEN_W, SCREEN_H))) return fail("%s: cannot write", gif_path);
    uint64_t wall0 = compat_monotonic_ns();
    emu_time_t emu0 = e->now;
    bool was_lit = false, off = false;
    uint64_t worst_lag = 0;
    hostmon_init(&mon, 1, wall0, e->now);
    if (gdb) gdb_poll(gdb);
    while (!e->stop && e->now < until) {
        emu_time_t step = e->now + PS_PER_MS;
        if (usbip) {                             /* a real computer on the other end: keep to wall time */
            uint64_t wall = compat_monotonic_ns() - wall0;
            emu_time_t ahead = e->now - emu0 > wall * 1000ull ? e->now - emu0 - wall * 1000ull : 0;
            uint64_t lag = wall * 1000ull > e->now - emu0 ? wall - (e->now - emu0) / 1000 : 0;
            if (lag > worst_lag) worst_lag = lag;
            if (ahead > PS_PER_MS) compat_sleep_us((unsigned)(ahead / PS_PER_US));
        }
        for (unsigned k = 0; k < ndumps; k++)
            if (dumps[k].path && dumps[k].t > e->now && dumps[k].t < step) step = dumps[k].t;
        if (save_at.path && save_at.t > e->now && save_at.t < step) step = save_at.t;
        if (gif && gif_next > e->now && gif_next < step) step = gif_next;
        if (seq_prefix && seq_next < step) step = seq_next > e->now ? seq_next : e->now;
        emu_run(e, step < until ? step : until);
        {   /* the panel picture in dumps is its memory, lit or not: say when the screen goes dark / lights up */
            bool lit = !board_powered_off(s->board) && board_backlight(s->board) > 0;
            if (lit != was_lit) emu_log(e, LOG_INFO, "board: backlight %s", lit ? "on" : "off (the screen is dark; "
                                        "frame dumps still show the panel's memory)");
            was_lit = lit;
        }
        if (seq_prefix && seq_next <= e->now) {
            char path[4096];
            snprintf(path, sizeof path, "%s%06u.png", seq_prefix, seq_n++);
            board_render(s->board, e->now, frame);
            if (png_write(path, frame, SCREEN_W, SCREEN_H)) { perror(path); seq_prefix = 0; }
            seq_next = seq_scan ? board_next_pass_end(s->board, e->now + 1) : seq_next + seq_every;
        }
        for (unsigned k = 0; k < ndumps; k++)
            if (dumps[k].path && dumps[k].t <= e->now) {
                board_render(s->board, e->now, frame);
                if (png_write(dumps[k].path, frame, SCREEN_W, SCREEN_H)) perror(dumps[k].path);
                else emu_log(e, LOG_INFO, "frame written to %s (backlight %u per mille%s)", dumps[k].path,
                             board_backlight(s->board), board_backlight(s->board) ? "" : ": the screen is dark");
                dumps[k].path = 0;
            }
        if (gif && gif_next <= e->now) {          /* 25 frames per emulated second */
            board_render(s->board, e->now, frame);
            if (gif_frame(gif, frame, 4)) { fprintf(stderr, "ap30emu: %s: write failed\n", gif_path); gif_close(gif); gif = 0; }
            gif_next += 40 * PS_PER_MS;
        }
        if (save_at.path && save_at.t <= e->now) {
            if (state_save(e, s, disks, save_at.path, derr, sizeof derr)) fprintf(stderr, "ap30emu: %s\n", derr);
            else emu_log(e, LOG_INFO, "state saved to %s (emulated time %.3f s)", save_at.path, (double)e->now / PS_PER_S);
            save_at.path = 0;
        }
        if (gdb) gdb_poll(gdb);
        core_t *a = &e->core[0];
        if (board_powered_off(s->board) && !e->reset_pending) {
            if (!script_powers_on(script)) { e->exit_code = 6; break; }
            if (!off) {
                off = true;
                soc_power_off(s);
                emu_log(e, LOG_INFO, "board: off until the script presses Power or connects USB power");
            }
            continue;
        }
        off = false;
        if (a->state == CORE_LOCKUP || a->state == CORE_HELD) {
            emu_log(e, LOG_ERR, "core A %s: stopping", cpu_state_name(a->state));
            e->exit_code = 5;
            break;
        }
        if (stop_on_reset && e->resets != resets0) { e->exit_code = 4; break; }
    }
    if (e->exit_code == 0 && e->stop && !e->strict && e->now < until && !script_quit_requested(script) && !gdb_wants_quit(gdb))
        e->exit_code = 2;
    unsigned nfig, nbad;
    if (timing_report) report_timings(report);
    report_judge(report, &nfig, &nbad);
    if (!script_verdict(script, e, nfig, nbad) && !e->exit_code) e->exit_code = 7;
    const char *rbad = report_path ? report_write(report, report_path, AP30EMU_VERSION, image, e->exit_code) : 0;
    if (rbad) {
        fprintf(stderr, "ap30emu: --report: %s: %s\n", report_path, rbad);
        if (!e->exit_code) e->exit_code = 1;
    }
    report_free(report);
    gdb_free(gdb);
    hostmon_tick(&mon, compat_monotonic_ns(), e->now, 0);
    if (gif) {
        unsigned n = gif_frames(gif);
        if (gif_close(gif)) fprintf(stderr, "ap30emu: %s: write failed\n", gif_path);
        else emu_log(e, LOG_INFO, "%s: %u frames", gif_path, n);
    }
    if (dump_exit) {
        board_render(s->board, e->now, frame);
        if (png_write(dump_exit, frame, SCREEN_W, SCREEN_H)) perror(dump_exit);
    }
    emu_report(e);
    hostmon_report(&mon, e, false, host_report);
    if (usbip && (host_report || worst_lag > 100000000ull))
        emu_log(e, worst_lag > 100000000ull ? LOG_WARN : LOG_INFO, "computer: at most %.0f ms behind real time; over USB/IP the other "
                "computer waited that long, so its times include this one's speed", (double)worst_lag / 1e6);
    if (profile_path) {
        FILE *pf = fopen(profile_path, "w");
        if (!pf) perror(profile_path);
        for (int k = 0; k < 2 && pf; k++)
            for (uint64_t j = 0; j < e->core[k].prof_n; j++) fprintf(pf, "%d %08x\n", k, e->core[k].prof_pc[j]);
        if (pf) fclose(pf);
        symbols_profile(symbols, e);
    }
    symbols_report(symbols, e);
    i2s_report(s);
    i2s0_report(s);
    usbotg_report(s);
    board_report(s->board);
    uint64_t audible, frames = board_audio_frames(s->board, &audible);
    if (frames)
        emu_log(e, LOG_INFO, "audio: %llu frames from I2S1, %llu audible%s", (unsigned long long)frames,
                (unsigned long long)audible, wav_path ? " (the WAV file holds all frames, silent gaps included)" : "");
    audio_close(audio);
    if (hooks[0].log) {
        hooks_flush(&hooks[0]);
        hooks_flush(&hooks[1]);
        fclose(hooks[0].log);
    }
    int unsaved = 0;                                /* the --persist folder could not be written after all */
    for (int k = 0; k < 2; k++) {
        emu_log(e, LOG_INFO, "%s: %llu sectors read, %llu written%s", disk_name(disks[k]),
                (unsigned long long)cards[k].reads, (unsigned long long)cards[k].writes,
                persist ? "" : (cards[k].writes ? " (discarded: no --persist)" : ""));
        if (persist && disk_save_overlay(disks[k], cowpath[k], derr, sizeof derr)) { fprintf(stderr, "ap30emu: %s\n", derr); unsaved = 1; }
        if (export_path[k] && disk_export(disks[k], export_path[k], derr, sizeof derr)) fprintf(stderr, "ap30emu: %s\n", derr);
    }
    if (persist && second && disk_save_overlay(second, second_cow, derr, sizeof derr)) { fprintf(stderr, "ap30emu: %s\n", derr); unsaved = 1; }
    usbip_free(usbip);
    usbhost_report(usbhost);
    usbhost_free(usbhost);
    int rc = e->exit_code ? e->exit_code : unsaved;
    if (gt) fclose(gt);
    if (e->logf) fclose(e->logf);
    emu_free(e);
    return rc;
}
