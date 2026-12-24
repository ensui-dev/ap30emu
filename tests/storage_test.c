/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Storage unit test: drives the EMMC host controller's registers directly (no
 * CPU program) against an SD card on a copy-on-write disk over a temporary
 * backing file. Prints "ok <name>" per check, exits 1 on the first failure.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/stat.h>
#ifdef _WIN32
#include <direct.h>
#define mkdir(path, mode) _mkdir(path)
#endif
#include "../src/util/compat.h"
#include "../src/soc/soc.h"
#include "../src/storage/disk.h"
#include "../src/storage/layout.h"
#include "../src/storage/sdcard.h"

static emu_t *e;
static soc_t *s;
static device_t *dev;

#define CHECK(cond, name) do { if (!(cond)) { printf("FAIL %s (line %d)\n", name, __LINE__); exit(1); } \
                               printf("ok %s\n", name); } while (0)

static void wr(uint32_t off, uint32_t v) { dev->write(dev->ctx, &e->core[0], off, v, 4); }
static uint32_t rd(uint32_t off) { return dev->read(dev->ctx, &e->core[0], off, 4); }
static void run_us(unsigned us) { emu_run(e, e->now + us * PS_PER_US); }

enum { START = 1u << 31, HOLD = 1u << 29, CLKUPD = 1u << 21, INIT = 1u << 15, STOP = 1u << 14, WAITPRV = 1u << 13,
       AUTOSTOP = 1u << 12, WRITE = 1u << 10, DATA = 1u << 9, LONG = 1u << 7, RESP = 1u << 6 };

static uint32_t cmd(unsigned idx, uint32_t arg, uint32_t flags)
{
    wr(0x28, arg);
    wr(0x2C, START | HOLD | WAITPRV | flags | idx);
    for (int i = 0; i < 100000 && !(rd(0x44) & 4); i++) run_us(10);
    uint32_t r = rd(0x44);
    wr(0x44, 4 | (1u << 8) | 2 | (1u << 6));     /* clear CD, RTO, RE, RCRC */
    return r;
}

static int read_words(uint32_t *buf, unsigned nwords)
{
    unsigned got = 0;
    for (int i = 0; i < 200000 && got < nwords; i++) {
        uint32_t st = rd(0x48);
        unsigned cnt = (st >> 17) & 0x1FFF;
        while (cnt-- && got < nwords) buf[got++] = rd(0x200);
        if (got < nwords) run_us(2);
    }
    for (int i = 0; i < 1000 && !(rd(0x44) & 8); i++) run_us(10);
    return got == nwords && (rd(0x44) & 8) ? 0 : -1;
}

/* push nwords words base, base + 1, ... into the FIFO as it drains */
static void push_words(unsigned nwords, uint32_t base)
{
    unsigned pushed = 0;
    for (int i = 0; i < 100000 && pushed < nwords; i++) {
        unsigned cnt = (rd(0x48) >> 17) & 0x1FFF;
        while (cnt < 32 && pushed < nwords) { wr(0x200, base + pushed++); cnt++; }
        if (pushed < nwords) run_us(2);
    }
}

/* CMD17 of one sector: us from the end of the command to DTO */
static unsigned read_us(uint32_t lba)
{
    static uint32_t b[128];
    wr(0x44, 0xFFFFFFFF);
    cmd(17, lba, RESP | DATA);
    emu_time_t t0 = e->now;
    if (read_words(b, 128) || b[0] != lba * 0x10000u) { printf("FAIL read of sector %u\n", (unsigned)lba); exit(1); }
    return (unsigned)((e->now - t0) / PS_PER_US);
}

static unsigned cuts;
static bool cut_torn;
static void on_cut(void *ctx, sdcard_t *c, bool torn) { (void)ctx; (void)c; cuts++; cut_torn = torn; }

int main(void)
{
    char dir[256];
    if (compat_temp_dir(dir, sizeof dir, "ap30emu-storage-")) { perror("temporary folder"); return 1; }
    char backing[300], cow[300];
    snprintf(backing, sizeof backing, "%s/base.img", dir);
    snprintf(cow, sizeof cow, "%s/x.cow", dir);
    FILE *f = fopen(backing, "wb");
    for (uint32_t sct = 0; sct < 8192; sct++)
        for (uint32_t w = 0; w < 128; w++) { uint32_t v = sct * 0x10000u + w; fwrite(&v, 4, 1, f); }
    fclose(f);

    e = emu_new();
    e->log_level = LOG_ERR;
    s = soc_new(e);
    char err[200];
    disk_t *d = disk_new("test", 8192);
    CHECK(disk_add_file(d, 0, backing, 0, 8192, err, sizeof err) == 0, "backing file");
    static sdcard_t card;
    sdcard_init(&card, "t", d);
    s->card[1] = &card;
    s->card_present[1] = true;
    soc_reset(s, true);                          /* no image: core A stays held, devices and events run */
    e->stop = false;
    e->exit_code = 0;
    for (unsigned i = 0; i < s->ndevs; i++) if (!strcmp(s->devs[i].name, "emmc")) dev = &s->devs[i];
    CHECK(dev != 0, "emmc device mapped");

    s->cru.clksel[7] = (1u << 15);               /* EMMC from 24 MHz, divider 1 */
    wr(0x04, 1);                                 /* card power */
    wr(0x08, 30);                                /* 24 MHz / 60 = 400 kHz */
    wr(0x10, 1);
    wr(0x2C, START | CLKUPD | WAITPRV);
    CHECK(!(rd(0x2C) & START), "clock update command completes at once");
    CHECK(cmd(0, 0, INIT) & 4, "CMD0");
    uint32_t r = cmd(8, 0x1AA, RESP);
    CHECK(!(r & (1u << 8)) && rd(0x30) == 0x1AA, "CMD8 echoes the check pattern");
    CHECK(cmd(5, 0, RESP) & (1u << 8), "CMD5 (SDIO probe) times out");
    uint32_t ocr = 0;
    for (int i = 0; i < 10 && !(ocr >> 31); i++) { cmd(55, 0, RESP); cmd(41, 0x40FF8000, RESP); ocr = rd(0x30); }
    CHECK((ocr >> 30) == 3, "ACMD41: ready, CCS (SDHC)");
    CHECK(!(cmd(2, 0, RESP | LONG) & (1u << 8)), "CMD2 CID");
    cmd(3, 0, RESP);
    uint32_t rca = rd(0x30) >> 16;
    CHECK(rca != 0, "CMD3 RCA");
    cmd(9, rca << 16, RESP | LONG);
    uint32_t c_size = ((rd(0x38) & 0x3F) << 16) | (rd(0x34) >> 16);
    CHECK(c_size == 8192 / 1024 - 1, "CSD v2 capacity");
    cmd(7, rca << 16, RESP);
    cmd(55, rca << 16, RESP);
    cmd(6, 2, RESP);                             /* ACMD6: 4 bits */
    wr(0x18, 1);
    wr(0x08, 0);                                 /* 24 MHz */
    wr(0x2C, START | CLKUPD | WAITPRV);
    wr(0x4C, 0x000F0010);                        /* RX watermark 15, TX 16 */

    static uint32_t buf[512];
    wr(0x1C, 512); wr(0x20, 512);
    cmd(17, 100, RESP | DATA);
    CHECK(read_words(buf, 128) == 0, "CMD17 data and DTO");
    CHECK(buf[0] == 100u * 0x10000 && buf[127] == 100u * 0x10000 + 127, "CMD17 content");

    /* the card's read buffer: a read that starts in the 4 KiB page of the last sector read is fast */
    card.access_ps[0] = card.access_ps[1] = 800 * PS_PER_US;
    card.buffer_ps = 200 * PS_PER_US;
    CHECK(read_us(200) > 800, "read buffer: a new page takes the access time");
    CHECK(read_us(201) < 300 && read_us(207) < 300 && read_us(201) < 300, "read buffer: the same page is fast");
    CHECK(read_us(208) > 800, "read buffer: the next page takes the access time");
    CHECK(read_us(200) > 800, "read buffer: only the last page is kept");
    wr(0x20, 1024);
    cmd(18, 214, RESP | DATA | AUTOSTOP);
    CHECK(read_words(buf, 256) == 0, "read buffer: CMD18 over sectors 214-215");
    run_us(100);
    wr(0x44, 0xFFFFFFFF);
    wr(0x20, 512);
    CHECK(read_us(213) < 300 && read_us(216) > 800, "read buffer: CMD18 leaves its last page, not the one after");
    card.access_ps[0] = card.access_ps[1] = card.buffer_ps = 0;
    wr(0x44, 0xFFFF);
    wr(0x20, 2048);
    cmd(18, 200, RESP | DATA | AUTOSTOP);
    CHECK(read_words(buf, 512) == 0, "CMD18 4 blocks + auto stop");
    CHECK(buf[128] == 201u * 0x10000 && buf[511] == 203u * 0x10000 + 127 && (rd(0x44) & (1u << 14)), "CMD18 content, ACD");
    wr(0x44, 0xFFFF);

    /* the AP30's internal chip: standard capacity, byte addressing (measured, MUNIX M6a) */
    {
        static sdcard_t sc;
        sdcard_init(&sc, "int", d);
        sdcard_set_ap30_internal(&sc);
        s->card[1] = &sc;
        wr(0x18, 0);                             /* 1-bit */
        CHECK(cmd(0, 0, INIT) & 4, "SDSC: CMD0");
        cmd(8, 0x1AA, RESP);
        uint32_t o = 0;
        for (int i = 0; i < 10 && !(o >> 31); i++) { cmd(55, 0, RESP); cmd(41, 0x00FF8000, RESP); o = rd(0x30); }
        CHECK(o == 0x80FF8000u, "SDSC: ACMD41 without HCS gets ready, OCR 0x80FF8000 (CCS 0)");
        cmd(2, 0, RESP | LONG);
        CHECK((rd(0x3C) >> 24) == 0xC8, "SDSC: CID MID 0xC8");
        cmd(3, 0, RESP);
        uint32_t ra = rd(0x30) >> 16;
        cmd(9, ra << 16, RESP | LONG);
        uint32_t cs = ((rd(0x38) & 0x3FF) << 2) | (rd(0x34) >> 30), rbl = (rd(0x38) >> 16) & 15;
        uint32_t mult = (rd(0x34) >> 15) & 7;
        CHECK((rd(0x3C) >> 30) == 0 && (uint64_t)(cs + 1) << (mult + 2 + rbl) == 8192ull * 512,
              "SDSC: CSD 1.0, capacity from C_SIZE / C_SIZE_MULT / READ_BL_LEN");
        cmd(7, ra << 16, RESP);
        cmd(16, 512, RESP);
        wr(0x1C, 512); wr(0x20, 512);
        cmd(17, 100u * 512, RESP | DATA);
        CHECK(read_words(buf, 128) == 0 && buf[0] == 100u * 0x10000 && buf[127] == 100u * 0x10000 + 127,
              "SDSC: CMD17 with a byte address reads that sector");
        wr(0x44, 0xFFFF);
        s->card[1] = &card;                      /* back to the SDHC card (still selected, 4-bit) */
        wr(0x18, 1);
    }

    /* a read stopped by CMD12: nothing to program, so no busy */
    wr(0x44, 0xFFFF);
    wr(0x20, 1024);
    cmd(18, 40, RESP | DATA);
    CHECK(read_words(buf, 256) == 0 && buf[128] == 41u * 0x10000, "CMD18: two blocks");
    cmd(12, 0, RESP | STOP);
    CHECK(!(rd(0x48) & (1u << 9)), "CMD12 after a read: no data_busy");
    wr(0x44, 0xFFFF);

    /* write sector 5 with the FIFO filled before the command (as the stock driver does) */
    wr(0x20, 512);
    for (unsigned i = 0; i < 32; i++) wr(0x200, 0xA5000000u + i);
    cmd(24, 5, RESP | DATA | WRITE);
    unsigned pushed = 32;
    for (int i = 0; i < 100000 && pushed < 128; i++) {
        unsigned cnt = (rd(0x48) >> 17) & 0x1FFF;
        while (cnt < 32 && pushed < 128) { wr(0x200, 0xA5000000u + pushed++); cnt++; }
        run_us(2);
    }
    for (int i = 0; i < 10000 && !(rd(0x44) & 8); i++) run_us(10);
    CHECK(rd(0x44) & 8, "CMD24 DTO after the program time");
    uint32_t sect[128];
    disk_read(d, 5, sect, 1);
    CHECK(sect[0] == 0xA5000000u && sect[127] == 0xA500007Fu, "written sector reads back");
    f = fopen(backing, "rb");
    fseek(f, 5 * 512, SEEK_SET);
    uint32_t orig;
    CHECK(fread(&orig, 4, 1, f) == 1 && orig == 5u * 0x10000, "backing file unchanged (copy-on-write)");
    fclose(f);
    bool warned = false;
    for (unsigned i = 0; i < e->nhwwarn; i++) if (!strcmp(e->hwwarn[i].key, "boot-area-write")) warned = true;
    CHECK(warned, "write below physical 0x2000 on the internal flash warns");

    /* the busy phase after a write: STATUS data_busy, CMD13 reports prg without READY_FOR_DATA, then tran */
    wr(0x44, 0xFFFF);
    wr(0x20, 512);
    cmd(24, 6, RESP | DATA | WRITE);
    push_words(128, 0xB6000000u);
    bool saw_busy = false, saw_prg = false;
    for (int i = 0; i < 10000 && !(rd(0x44) & 8); i++) {
        if (rd(0x48) & (1u << 9)) {
            saw_busy = true;
            cmd(13, rca << 16, RESP);
            uint32_t st = rd(0x30);
            if (((st >> 9) & 15) == 7 && !(st & (1u << 8))) saw_prg = true;
        }
        run_us(10);
    }
    CHECK(saw_busy && saw_prg, "CMD24: data_busy while programming, CMD13 state prg, READY_FOR_DATA clear");
    cmd(13, rca << 16, RESP);
    CHECK(((rd(0x30) >> 9) & 15) == 4 && (rd(0x30) & (1u << 8)) && !(rd(0x48) & (1u << 9)),
          "CMD24: tran and READY_FOR_DATA once DAT0 is released");

    /* CMD25 without auto stop: the card stays in rcv until CMD12, then programs (busy) */
    wr(0x44, 0xFFFF);
    wr(0x20, 1024);
    cmd(25, 10, RESP | DATA | WRITE);
    push_words(256, 0xCA000000u);
    for (int i = 0; i < 10000 && !(rd(0x44) & 8); i++) run_us(10);
    cmd(13, rca << 16, RESP);
    CHECK(((rd(0x30) >> 9) & 15) == 6, "CMD25: rcv after the blocks (no auto stop)");
    cmd(12, 0, RESP | STOP);
    cmd(13, rca << 16, RESP);
    CHECK(((rd(0x30) >> 9) & 15) == 7, "CMD25: CMD12 -> prg");
    for (int i = 0; i < 1000 && (rd(0x48) & (1u << 9)); i++) run_us(10);
    cmd(13, rca << 16, RESP);
    disk_read(d, 11, sect, 1);
    CHECK(((rd(0x30) >> 9) & 15) == 4 && sect[127] == 0xCA0000FFu, "CMD25: tran after the busy, both blocks written");

    /* a write command sent without CMD bit 10: no data moves, data read timeout, a warning */
    wr(0x44, 0xFFFF);
    wr(0x20, 512);
    cmd(24, 20, RESP | DATA);
    for (int i = 0; i < 100 && !(rd(0x44) & 8); i++) run_us(10);
    warned = false;
    for (unsigned i = 0; i < e->nhwwarn; i++) if (!strcmp(e->hwwarn[i].key, "sd-cmd-direction")) warned = true;
    disk_read(d, 20, sect, 1);
    CHECK(warned && (rd(0x44) & (1u << 9)) && sect[0] == 20u * 0x10000, "CMD24 without read_write: DRTO, warning, "
          "nothing written");
    cmd(12, 0, RESP | STOP);
    for (int i = 0; i < 1000 && (rd(0x48) & (1u << 9)); i++) run_us(10);

    /* power cut 100 bytes into the second block of a CMD25: block 1 written, block 2 torn, the rest lost */
    wr(0x44, 0xFFFF);
    card.torn_mode = SDCARD_TORN_ECC;
    card.cut_at = card.bytes_in + 512 + 100;
    card.on_cut = on_cut;
    wr(0x20, 2048);
    cmd(25, 30, RESP | DATA | WRITE | AUTOSTOP);
    push_words(512, 0xD0000000u);
    for (int i = 0; i < 200; i++) run_us(10);
    uint32_t s30[128], s31[128], s32[128];
    disk_read(d, 30, s30, 1);
    disk_read(d, 31, s31, 1);
    disk_read(d, 32, s32, 1);
    CHECK(cuts == 1 && cut_torn && card.dead, "power cut: on_cut once, in the middle of a sector");
    CHECK(s30[127] == 0xD000007Fu && s31[24] == 0xD0000098u && s31[25] == 31u * 0x10000 + 25 &&
          s32[0] == 32u * 0x10000, "power cut: block 1 new, block 2 new for 100 bytes then old, block 3 untouched");

    /* ECC mode: the torn sector reads back as an error until written again (the card as after power-on + init) */
    for (int i = 0; i < 1000 && (rd(0x48) & (1u << 10)); i++) run_us(10);
    card.dead = false;
    card.state = 4;
    card.data_dir = DATA_NONE;
    wr(0x44, 0xFFFF);
    wr(0x14, 0x00100040);                        /* data timeout 0x1000 card clocks */
    wr(0x20, 512);
    uint32_t r17 = cmd(17, 31, RESP | DATA);
    uint32_t resp17 = rd(0x30);
    for (int i = 0; i < 1000 && !(rd(0x44) & 8); i++) run_us(10);
    CHECK(!(r17 & (1u << 8)) && (resp17 & (1u << 19)) && (rd(0x44) & (1u << 9)) && (rd(0x44) & 8) &&
          ((rd(0x48) >> 17) & 0x1FFF) == 0, "ECC: CMD17 of the torn sector: R1 bit 19, DRTO, DTO, no data");
    wr(0x44, 0xFFFF);
    cmd(17, 30, RESP | DATA);
    CHECK(read_words(buf, 128) == 0 && buf[127] == 0xD000007Fu, "ECC: the sector before it reads normally");
    wr(0x44, 0xFFFF);
    cmd(24, 31, RESP | DATA | WRITE);
    push_words(128, 0xE1000000u);
    for (int i = 0; i < 10000 && !(rd(0x44) & 8); i++) run_us(10);
    wr(0x44, 0xFFFF);
    cmd(17, 31, RESP | DATA);
    CHECK(!(rd(0x30) & (1u << 19)) && read_words(buf, 128) == 0 && buf[0] == 0xE1000000u,
          "ECC: written again, the sector reads back");
    wr(0x14, 0xFFFFFF40u);

    /* a card that stops answering: a running read times out, commands get no response, a write no CRC status */
    wr(0x44, 0xFFFF);
    wr(0x14, 0x00100040);
    wr(0x20, 1024);
    cmd(18, 40, RESP | DATA);
    run_us(200);
    sdcard_hang(&card, true);
    for (int i = 0; i < 1000 && !(rd(0x44) & 8); i++) { while ((rd(0x48) >> 17) & 0x1FFF) rd(0x200); run_us(10); }
    CHECK((rd(0x44) & (1u << 9)) && (rd(0x44) & 8), "hung card: a running read ends with the data timeout");
    wr(0x44, 0xFFFF);
    CHECK(cmd(13, rca << 16, RESP) & (1u << 8), "hung card: no response to CMD13");
    sdcard_hang(&card, false);
    CHECK(card.state == 0, "hung card: idle again once it answers");
    wr(0x14, 0xFFFFFF40u);

    sdcard_power_cycle(&card);
    CHECK(!card.dead && card.state == 0, "power cut: the card comes back idle at power-on");

    CHECK(disk_save_overlay(d, cow, err, sizeof err) == 0, "overlay saved");
    disk_t *d2 = disk_new("test", 8192);
    disk_add_file(d2, 0, backing, 0, 8192, err, sizeof err);
    CHECK(disk_load_overlay(d2, cow, err, sizeof err) == 1, "overlay loaded");
    disk_read(d2, 5, sect, 1);
    CHECK(sect[5] == 0xA5000005u, "overlay content survives");
    disk_t *d3 = disk_new("test", 4096);
    disk_add_file(d3, 0, backing, 0, 4096, err, sizeof err);
    CHECK(disk_load_overlay(d3, cow, err, sizeof err) == -1, "overlay refused for a different base");

    disk_t *v = disk_new("vol", 1 << 20);
    fat32_make_volume(v, 0, 1 << 20, 2048, "TEST");
    uint8_t b[512];
    disk_read(v, 0, b, 1);
    CHECK(b[510] == 0x55 && b[511] == 0xAA && b[446 + 4] == 0x0C, "MBR");
    disk_read(v, 2048, b, 1);
    CHECK(!memcmp(b + 82, "FAT32   ", 8) && b[11] == 0 && b[12] == 2, "FAT32 boot sector");

    /* a volume from a host tree: nested dirs, long and non-ASCII names, a multi-cluster file */
    char tree[400], sub[460], f1[520], f2[520], img[420];
    snprintf(tree, sizeof tree, "%s/tree", dir);
    snprintf(sub, sizeof sub, "%s/Album \xc3\x89t\xc3\xa9 2026", tree);
    snprintf(f1, sizeof f1, "%s/01 - A rather long track title.wav", sub);
    snprintf(f2, sizeof f2, "%s/notes.txt", tree);
    snprintf(img, sizeof img, "%s/vol.img", dir);
    mkdir(tree, 0700); mkdir(sub, 0700);
    f = fopen(f1, "wb");
    for (uint32_t i = 0; i < 300000; i++) fputc((int)(i * 7 & 0xFF), f);
    fclose(f);
    f = fopen(f2, "wb"); fputs("hello\n", f); fclose(f);
    unsigned nfiles = 0;
    disk_t *t = disk_new("tree", 1u << 17);
    CHECK(fat32_make_volume_from_dir(t, 0, 1u << 17, 2048, tree, err, sizeof err, &nfiles) == 0 && nfiles == 2,
          "volume from a directory tree");
    {   /* read notes.txt back through the FAT (its data shares a disk chunk with the root directory) */
        uint8_t bs[512], ent[512], data[512];
        disk_read(t, 2048, bs, 1);
        unsigned spc = bs[13], rsvd = bs[14] | bs[15] << 8;
        uint32_t fatsz = bs[36] | bs[37] << 8 | bs[38] << 16 | (uint32_t)bs[39] << 24;
        uint64_t data0 = 2048 + rsvd + 2ull * fatsz;
        disk_read(t, data0, ent, 1);
        bool found = false;
        for (int i = 0; i < 512; i += 32) {
            if (ent[i] == 0) break;
            if (ent[i + 11] == 0x0F || ent[i + 11] & 0x18) continue;
            uint32_t cl = (uint32_t)(ent[i + 20] | ent[i + 21] << 8) << 16 | (uint32_t)(ent[i + 26] | ent[i + 27] << 8);
            uint32_t size = ent[i + 28] | ent[i + 29] << 8 | ent[i + 30] << 16 | (uint32_t)ent[i + 31] << 24;
            if (size != 6) continue;
            disk_read(t, data0 + (uint64_t)(cl - 2) * spc, data, 1);
            found = !memcmp(data, "hello\n", 6);
        }
        CHECK(found, "root-level file data reads back through the FAT");
    }
    f = fopen(img, "wb");
    for (uint64_t lba = 2048; lba < (1u << 17); lba++) {
        uint8_t sec[512];
        disk_read(t, lba, sec, 1);
        bool zero = true;
        for (int i = 0; i < 512 && zero; i++) zero = !sec[i];
        if (zero) fseek(f, 512, SEEK_CUR); else fwrite(sec, 512, 1, f);
    }
    fflush(f);
    if (compat_truncate(fileno(f), (uint64_t)((1u << 17) - 2048) * 512)) {}
    fclose(f);
    if (access("/usr/bin/fsck.fat", X_OK) == 0) {
        char cmd[600];
        snprintf(cmd, sizeof cmd, "/usr/bin/fsck.fat -n '%s' > /dev/null 2>&1", img);
        if (system(cmd)) { snprintf(cmd, sizeof cmd, "/usr/bin/fsck.fat -n -v '%s' 2>&1 | tail -25", img); if (system(cmd)) {} }
        snprintf(cmd, sizeof cmd, "/usr/bin/fsck.fat -n '%s' > /dev/null 2>&1", img);
        CHECK(system(cmd) == 0, "fsck.fat accepts the volume");
    } else {
        printf("skip fsck.fat (not installed)\n");
    }
    unlink(img); unlink(f1); unlink(f2); rmdir(sub); rmdir(tree);
    disk_free(t);

    unlink(backing); unlink(cow); rmdir(dir);
    /* FAT32 geometry: the FAT has an entry for every cluster (+2), and the layout fits the volume, at many sizes */
    {
        unsigned bad = 0, n = 0;
        for (uint64_t vs = 131072; vs <= 536870912ull; vs += vs / 97 + 4093, n++) {
            unsigned spc; uint32_t fatsz, cl;
            fat32_geometry(vs, &spc, &fatsz, &cl);
            if ((uint64_t)fatsz * (SECTOR / 4) < (uint64_t)cl + 2 || 32 + 2ull * fatsz + (uint64_t)cl * spc > vs) bad++;
        }
        CHECK(n > 500 && bad == 0, "FAT32 geometry: FAT covers every cluster at 64 MiB .. 256 GiB");
    }

    printf("all storage checks passed\n");
    return 0;
}
