/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * The boot loader's choice between FW1 and FW2 (soc_boot): images written to the emulated internal flash, the marker in
 * PMU_SYS_REG3, and what starts. The rules are those of the public AP30 documentation, firmware/boot_loader.md.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../src/soc/soc.h"
#include "../src/storage/layout.h"
#include "../src/storage/sdcard.h"

static emu_t *e;
static soc_t *s;
static disk_t *d;
static sdcard_t card;

#define CHECK(cond, name) do { if (!(cond)) { printf("FAIL %s (line %d): FW%u, marker %04x, id %u, stop %d\n", name, __LINE__, \
                                                     s->boot_slot, marker(), id(), e->stop); exit(1); } \
                               printf("ok %s\n", name); } while (0)
enum { CODE = 0x03050000u, DATA = 0x03004000u, SMALL = 0x2000, BIG = 0xDFC000, STAGE = 0x400, DATA_OFF = 0x800 };

static void put(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> 8 * i); }
static unsigned marker(void) { return s->pmu.reg[0x4C / 4] & 0xFFFF; }
static unsigned id(void) { uint32_t v = 0; cpu_read32(&e->core[0], CODE + 4, &v); return v; }

/* an image whose code is "b ." and a number, at a slot; the header copy at header.size = size */
static void install(uint64_t lba, unsigned n, uint32_t size)
{
    uint8_t b[SMALL] = { 0 };
    uint8_t *t = b + STAGE, *v = t + DATA_OFF;
    put(b + 0x50, 4);
    put(b + 0x6C, STAGE); put(b + 0x70, 0x1000);
    put(b + 0x1F4, size);
    memcpy(b + 0x1F8, "RKnanoFW", 8);
    put(t, CODE); put(t + 4, 1);
    put(t + 8, CODE + 0x200); put(t + 12, CODE); put(t + 16, 8);
    put(t + 20, CODE + DATA_OFF); put(t + 24, DATA); put(t + 28, 64);
    put(t + 0x200, 0xE7FEE7FE); put(t + 0x204, n);
    put(v, DATA); put(v + 4, CODE | 1);
    disk_write(d, lba, b, SMALL / SECTOR);
    disk_write(d, lba + size / SECTOR, b, 1);
}
static void spoil(uint64_t lba) { uint8_t z[SECTOR] = { 0 }; disk_write(d, lba, z, 1); }

static void boot(unsigned mark, bool power_on)
{
    s->pmu.reg[0x4C / 4] = 0xABCD0000u | mark;
    e->stop = false;
    e->exit_code = 0;
    soc_reset(s, power_on);
}
static bool started(unsigned slot, unsigned n, unsigned mark) { return !e->stop && s->boot_slot == slot && id() == n && marker() == mark; }

int main(void)
{
    const uint64_t fw1 = AP30_FW1_LBA, fw2 = AP30_FW2_LBA;
    uint8_t idb[SECTOR] = { 0 };
    idb[2] = 60;
    d = disk_new("internal flash", AP30_FLASH_SECTORS);
    disk_synth_write(d, 0x41, idb, 1);
    sdcard_init(&card, "internal", d);
    e = emu_new();
    e->log_level = -1;                          /* the refusals are expected */
    s = soc_new(e);
    static uint8_t none[1];
    s->image = none;                             /* never looked at */
    s->card[1] = &card;
    s->boot_flash = true;

    install(fw1, 1, BIG); install(fw2, 2, SMALL);
    boot(0, true);
    CHECK(started(1, 1, 0x18DF), "FW1 first");
    boot(0x18CF, false);
    CHECK(started(2, 2, 0x18CF), "0x18CF and a soft reset: FW2");
    boot(marker(), false);
    CHECK(started(2, 2, 0x18CF), "and again");
    boot(0x18CF, true);
    CHECK(started(1, 1, 0x18DF), "a power-on reset clears it");
    install(fw1, 3, BIG);
    boot(0x18DF, false);
    CHECK(started(1, 3, 0x18DF), "what the firmware wrote starts next");

    install(fw1, 1, BIG - 0x200);
    boot(0x18CF, false);
    CHECK(started(1, 1, 0x18EF), "header.size below 0xDFC000: FW2 is not found, FW1 with 0x18EF");
    boot(marker(), false);
    CHECK(e->stop && e->exit_code == 0, "then the next soft reset ends in loader mode");
    boot(0, true);
    CHECK(started(1, 1, 0x18DF), "until a power-on reset");

    spoil(fw1);
    boot(0, true);
    CHECK(started(2, 2, 0x18CF), "no FW1: FW2, also behind a small image");
    install(fw1, 1, BIG); spoil(fw1 + BIG / SECTOR);
    boot(0, true);
    CHECK(started(2, 2, 0x18CF), "FW1 without its header copy: FW2");
    install(fw1, 1, BIG); spoil(fw2 + SMALL / SECTOR);
    boot(0x18CF, false);
    CHECK(started(1, 1, 0x18EF), "FW2 without its header copy: FW1 with 0x18EF");
    spoil(fw1);
    boot(0, true);
    CHECK(e->stop && e->exit_code == 2, "neither: nothing starts");

    install(fw1, 1, BIG); install(fw2, 2, SMALL);
    const uint64_t torn[] = { 0, STAGE / SECTOR, (STAGE + 0x200) / SECTOR, (STAGE + DATA_OFF) / SECTOR, BIG / SECTOR };
    card.nbad = 1;
    for (unsigned i = 0; i < 5; i++) {
        card.bad[0] = fw1 + torn[i];
        boot(0, true);
        CHECK(started(2, 2, 0x18CF), "an unreadable sector the loader needs from FW1: FW2");
    }
    card.bad[0] = fw1 + BIG / SECTOR - 1;
    boot(0, true);
    CHECK(started(1, 1, 0x18DF), "one it doesn't read: FW1");
    card.nbad = 0;

    s->fw2_first = true;
    install(fw1, 1, SMALL);
    boot(0, true);
    CHECK(started(2, 2, 0x18CF), "--fw2: the first start, whatever FW1's size");
    boot(0, true);
    CHECK(started(1, 1, 0x18DF), "only the first");
    return 0;
}
