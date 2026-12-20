/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Test firmware: a USB mass-storage device (bulk-only, SCSI) with a 32 KiB RAM disk, on the USB OTG controller in
 * device / slave mode, polled (no interrupts). Written from the controller's public register description (RK312X TRM
 * ch26) and the USB 2.0, Mass Storage Bulk-Only 1.0 and SCSI specifications. Built by tests/run_tests.py with
 * arm-none-eabi-gcc into a one-section test image; prints progress on UART1.
 */
#include <stdint.h>

#define USB 0x60080000u
#define R(off) (*(volatile uint32_t *)(USB + (off)))
#define FIFO(n) (*(volatile uint32_t *)(USB + 0x1000u * ((n) + 1)))
#define GAHBCFG R(0x008)
#define GRSTCTL R(0x010)
#define GINTSTS R(0x014)
#define GRXSTSP R(0x020)
#define GRXFSIZ R(0x024)
#define GNPTXFSIZ R(0x028)
#define DIEPTXF1 R(0x104)
#define DCFG R(0x800)
#define DCTL R(0x804)
#define DIEPCTL(n) R(0x900 + 0x20 * (n))
#define DIEPINT(n) R(0x908 + 0x20 * (n))
#define DIEPTSIZ(n) R(0x910 + 0x20 * (n))
#define DOEPCTL(n) R(0xB00 + 0x20 * (n))
#define DOEPINT(n) R(0xB08 + 0x20 * (n))
#define DOEPTSIZ(n) R(0xB10 + 0x20 * (n))
#define UART1 (*(volatile uint32_t *)0x400B0000u)

#define EPENA (1u << 31)
#define SNAK (1u << 27)
#define CNAK (1u << 26)
#define STALL (1u << 21)
#define SETD0 (1u << 28)
#define ACTIVE (1u << 15)

#define EP_IN 1                                  /* bulk IN 0x81 */
#define EP_OUT 2                                 /* bulk OUT 0x02 */
#define BLOCKS 64

static uint8_t disk[BLOCKS * 512];
static uint8_t setup[8], rxbuf[512];
static unsigned rxlen;
static uint8_t sense_key, sense_asc;

static void puts1(const char *s) { while (*s) UART1 = (uint8_t)*s++; }

static const uint8_t dev_desc[18] = {
    18, 1, 0x00, 0x02, 0, 0, 0, 64, 0x09, 0x12, 0x01, 0x00, 0x01, 0x00, 1, 2, 3, 1
};
static const uint8_t cfg_desc[32] = {
    9, 2, 32, 0, 1, 1, 0, 0x80, 50,
    9, 4, 0, 0, 2, 8, 6, 0x50, 0,
    7, 5, 0x80 | EP_IN, 2, 0x00, 0x02, 0,
    7, 5, EP_OUT, 2, 0x00, 0x02, 0,
};
static const char *const strings[4] = { 0, "ap30emu", "USB test disk", "0001" };

/* ---- endpoint 0 --------------------------------------------------------------------------------------------- */
static void fifo_write(unsigned ep, const uint8_t *d, unsigned n)
{
    for (unsigned i = 0; i < n; i += 4) {
        uint32_t w = 0;
        for (unsigned k = 0; k < 4 && i + k < n; k++) w |= (uint32_t)d[i + k] << (8 * k);
        FIFO(ep) = w;
    }
}

static void ep0_in(const uint8_t *d, unsigned n)   /* one packet at most (64 bytes) */
{
    DIEPTSIZ(0) = (1u << 19) | n;
    DIEPCTL(0) |= EPENA | CNAK;
    fifo_write(0, d, n);
}

static void ep0_arm_out(void)
{
    DOEPTSIZ(0) = (3u << 29) | (1u << 19) | 64;
    DOEPCTL(0) |= EPENA | CNAK;
}

static void ep0_stall(void)
{
    DIEPCTL(0) |= STALL;
    DOEPCTL(0) |= STALL;
}

static void bulk_arm_out(void)
{
    DOEPTSIZ(EP_OUT) = (1u << 19) | 512;
    DOEPCTL(EP_OUT) |= EPENA | CNAK;
}

static void bulk_in(const uint8_t *d, unsigned n)  /* one packet at most (512 bytes) */
{
    DIEPTSIZ(EP_IN) = (1u << 19) | n;
    DIEPCTL(EP_IN) |= EPENA | CNAK;
    fifo_write(EP_IN, d, n);
    while (!(DIEPINT(EP_IN) & 1)) {}
    DIEPINT(EP_IN) = 1;
}

static void handle_setup(void)
{
    unsigned type = setup[0], req = setup[1], val = setup[2] | setup[3] << 8, len = setup[6] | setup[7] << 8;
    uint8_t buf[64];
    if (type == 0x80 && req == 6) {              /* GET_DESCRIPTOR */
        const uint8_t *d = 0;
        unsigned n = 0;
        if ((val >> 8) == 1) { d = dev_desc; n = sizeof dev_desc; }
        else if ((val >> 8) == 2) { d = cfg_desc; n = sizeof cfg_desc; }
        else if ((val >> 8) == 3) {
            unsigned i = val & 0xFF;
            if (i == 0) { buf[0] = 4; buf[1] = 3; buf[2] = 0x09; buf[3] = 0x04; n = 4; }
            else if (i < 4) {
                const char *s = strings[i];
                for (n = 2; *s && n < 62; n += 2) { buf[n] = (uint8_t)*s++; buf[n + 1] = 0; }
                buf[0] = (uint8_t)n;
                buf[1] = 3;
            }
            d = buf;
        }
        if (!d || !n) { ep0_stall(); return; }
        ep0_in(d, n < len ? n : len);
        return;
    }
    if (type == 0x00 && req == 5) {              /* SET_ADDRESS: the address applies after the status stage */
        DCFG = (DCFG & ~(0x7Fu << 4)) | ((val & 0x7F) << 4);
        ep0_in(0, 0);
        return;
    }
    if (type == 0x00 && req == 9) {              /* SET_CONFIGURATION */
        DIEPCTL(EP_IN) = 512 | ACTIVE | (2u << 18) | ((unsigned)EP_IN << 22) | SETD0 | SNAK;
        DOEPCTL(EP_OUT) = 512 | ACTIVE | (2u << 18) | SETD0;
        bulk_arm_out();
        ep0_in(0, 0);
        puts1("configured\n");
        return;
    }
    if (type == 0xA1 && req == 0xFE) {           /* GET MAX LUN */
        buf[0] = 0;
        ep0_in(buf, 1);
        return;
    }
    if (type == 0x02 && req == 1) {              /* CLEAR_FEATURE(ENDPOINT_HALT) */
        unsigned ep = setup[4] & 15;
        if (setup[4] & 0x80) DIEPCTL(ep) = (DIEPCTL(ep) & ~STALL) | SETD0;
        else DOEPCTL(ep) = (DOEPCTL(ep) & ~STALL) | SETD0;
        ep0_in(0, 0);
        return;
    }
    ep0_stall();
}

/* ---- mass storage ------------------------------------------------------------------------------------------- */
static uint32_t be32(const uint8_t *p) { return (uint32_t)p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3]; }

static void csw(const uint8_t *cbw, uint32_t residue, uint8_t status)
{
    uint8_t c[13] = { 'U', 'S', 'B', 'S', cbw[4], cbw[5], cbw[6], cbw[7], (uint8_t)residue,
                      (uint8_t)(residue >> 8), (uint8_t)(residue >> 16), (uint8_t)(residue >> 24), status };
    bulk_in(c, 13);
}

static void scsi(const uint8_t *cbw)
{
    const uint8_t *cb = cbw + 15;
    uint32_t want = cbw[8] | cbw[9] << 8 | cbw[10] << 16 | (uint32_t)cbw[11] << 24;
    uint8_t r[36];
    unsigned n = 0;
    for (unsigned i = 0; i < sizeof r; i++) r[i] = 0;
    switch (cb[0]) {
    case 0x00: csw(cbw, 0, 0); return;           /* TEST UNIT READY */
    case 0x12: {                                 /* INQUIRY */
        static const char id[] = "AP30EMU TEST DISK       0.01";
        r[1] = 0x80; r[2] = 2; r[3] = 2; r[4] = 31;
        for (unsigned i = 0; i < 28; i++) r[8 + i] = (uint8_t)id[i];
        n = 36;
        break;
    }
    case 0x03:                                   /* REQUEST SENSE */
        r[0] = 0x70; r[2] = sense_key; r[7] = 10; r[12] = sense_asc;
        n = 18;
        sense_key = sense_asc = 0;
        break;
    case 0x25:                                   /* READ CAPACITY(10) */
        r[2] = 0; r[3] = BLOCKS - 1; r[6] = 2;
        n = 8;
        break;
    case 0x1A:                                   /* MODE SENSE(6) */
        r[0] = 3;
        n = 4;
        break;
    case 0x28: case 0x2A: {                      /* READ(10) / WRITE(10) */
        uint32_t lba = be32(cb + 2), cnt = (uint32_t)cb[7] << 8 | cb[8];
        if (lba + cnt > BLOCKS) { sense_key = 5; sense_asc = 0x21; csw(cbw, want, 1); return; }
        for (uint32_t b = 0; b < cnt; b++) {
            if (cb[0] == 0x28) bulk_in(disk + (lba + b) * 512, 512);
            else {
                bulk_arm_out();
                for (;;) {                       /* one 512-byte packet */
                    if (!(GINTSTS & (1u << 4))) continue;
                    uint32_t st = GRXSTSP;
                    unsigned bc = (st >> 4) & 0x7FF, ps = (st >> 17) & 15;
                    for (unsigned i = 0; i < bc; i += 4) {
                        uint32_t w = FIFO(0);
                        for (unsigned k = 0; k < 4 && i + k < bc; k++) disk[(lba + b) * 512 + i + k] = (uint8_t)(w >> (8 * k));
                    }
                    if (ps == 3) { DOEPINT(EP_OUT) = 1; break; }
                }
            }
        }
        csw(cbw, 0, 0);
        return;
    }
    default:
        sense_key = 5; sense_asc = 0x20;         /* ILLEGAL REQUEST, invalid command */
        if (want && (cbw[12] & 0x80)) { DIEPCTL(EP_IN) |= STALL; }
        csw(cbw, want, 1);
        return;
    }
    if (n > want) n = want;
    bulk_in(r, n);
    csw(cbw, want - n, 0);
}

/* ---- main loop --------------------------------------------------------------------------------------------------- */
int main(void)
{
    /* a FAT-like boot sector in block 0 */
    static const char oem[] = "MSDOS5.0", label[] = "TESTDISK   FAT12   ";
    disk[0] = 0xEB; disk[1] = 0x3C; disk[2] = 0x90;
    for (unsigned i = 0; i < 8; i++) disk[3 + i] = (uint8_t)oem[i];
    disk[11] = 0; disk[12] = 2; disk[13] = 1; disk[14] = 1; disk[16] = 1; disk[17] = 16; disk[19] = BLOCKS;
    disk[21] = 0xF8; disk[22] = 1; disk[38] = 0x29;
    for (unsigned i = 0; i < 19; i++) disk[43 + i] = (uint8_t)label[i];
    disk[510] = 0x55; disk[511] = 0xAA;

    DCTL |= 2;                                   /* soft disconnect while setting up */
    GRSTCTL = 1;
    while (GRSTCTL & 1) {}
    GAHBCFG = 0;                                 /* polled */
    DCFG = 0x08200000;                           /* high speed */
    GRXFSIZ = 140;                               /* a 512-byte packet + its status entries */
    GNPTXFSIZ = (16u << 16) | 140;
    DIEPTXF1 = (128u << 16) | 156;
    DCTL &= ~2u;
    puts1("usbdev up\n");

    for (;;) {
        uint32_t gi = GINTSTS;
        if (gi & (1u << 12)) {                   /* USB reset */
            GINTSTS = 1u << 12;
            DCFG &= ~(0x7Fu << 4);
            for (unsigned ep = 0; ep < 4; ep++) DOEPCTL(ep) |= SNAK;
            ep0_arm_out();
        }
        if (gi & (1u << 13)) {                   /* enumeration done */
            GINTSTS = 1u << 13;
            DIEPCTL(0) &= ~3u;                   /* 64-byte EP0 */
        }
        if (gi & (1u << 4)) {                    /* receive FIFO */
            uint32_t st = GRXSTSP;
            unsigned ep = st & 15, bc = (st >> 4) & 0x7FF, ps = (st >> 17) & 15;
            if (ps == 6) {
                uint32_t w0 = FIFO(0), w1 = FIFO(0);
                for (unsigned k = 0; k < 4; k++) { setup[k] = (uint8_t)(w0 >> (8 * k)); setup[4 + k] = (uint8_t)(w1 >> (8 * k)); }
            } else if (ps == 2) {
                rxlen = 0;
                for (unsigned i = 0; i < bc; i += 4) {
                    uint32_t w = FIFO(0);
                    for (unsigned k = 0; k < 4 && i + k < bc; k++) rxbuf[rxlen++] = (uint8_t)(w >> (8 * k));
                }
            } else if (ps == 4) {
                DOEPINT(0) = 1u << 3;
                ep0_arm_out();                   /* for the status stage and the next SETUP */
                handle_setup();
            } else if (ps == 3) {
                DOEPINT(ep) = 1;
                if (ep == 0) ep0_arm_out();
                else if (ep == EP_OUT) {
                    if (rxlen == 31 && rxbuf[0] == 'U' && rxbuf[1] == 'S' && rxbuf[2] == 'B' && rxbuf[3] == 'C') {
                        uint8_t cbw[31];
                        for (unsigned i = 0; i < 31; i++) cbw[i] = rxbuf[i];
                        scsi(cbw);
                    }
                    bulk_arm_out();
                }
            }
        }
        if (DIEPINT(0) & 1) DIEPINT(0) = 1;
    }
}
