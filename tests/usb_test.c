/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * USB OTG controller unit test, registers driven directly (no CPU program), the host's side called directly:
 * the configuration the device reports (shared transmit FIFO, fixed FIFO sizes), and shared FIFO operation:
 * EP0 and a bulk IN endpoint writing the one non-periodic FIFO, the request queue's two places, GINTSTS.NPTxFEmp
 * at half / completely empty, an IN token for an endpoint whose data is not at the top (DIEPINT.INTknEPMis), and a
 * multi-packet bulk transfer refilled packet by packet; GINTSTS.Sof and its interrupt with each (micro)frame.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../src/soc/soc.h"
#include "../src/soc/usbotg.h"

static emu_t *e;
static soc_t *s;

#define CHECK(cond, name) do { if (!(cond)) { printf("FAIL %s (line %d)\n", name, __LINE__); exit(1); } \
                               printf("ok %s\n", name); } while (0)

enum { USB = 0x60080000u, GAHBCFG = 0x008, GRSTCTL = 0x010, GINTSTS = 0x014, GINTMSK = 0x018, GRXFSIZ = 0x024, GNPTXFSIZ = 0x028,
       GNPTXSTS = 0x02C, SNPSID = 0x040, GHWCFG2 = 0x048, GHWCFG4 = 0x050, DIEPTXF1 = 0x104, DCFG = 0x800, DCTL = 0x804, DSTS = 0x808 };
#define DIEPCTL(n) (0x900 + 0x20 * (n))
#define DIEPINT(n) (0x908 + 0x20 * (n))
#define DIEPTSIZ(n) (0x910 + 0x20 * (n))
#define FIFO(n) (0x1000 * ((n) + 1))
#define NPTXFEMP (1u << 5)
#define SOF (1u << 3)
#define SUSP (1u << 11)

static void wr(uint32_t o, uint32_t v) { cpu_write32(&e->core[0], USB + o, v); }
static uint32_t rd(uint32_t o) { uint32_t v = 0; cpu_read32(&e->core[0], USB + o, &v); return v; }
static void words(unsigned ep, unsigned n, uint32_t first)
{
    for (unsigned i = 0; i < n; i++) wr(FIFO(ep), first + i);
}
static bool warned(const char *key)
{
    for (unsigned i = 0; i < e->nhwwarn; i++) if (!strcmp(e->hwwarn[i].key, key)) return true;
    return false;
}

static void run_us(unsigned us) { emu_run(e, e->now + us * PS_PER_US); }
static bool line(void) { return e->core[0].irq_level[5]; }

/* called right after an enumeration */
static void sof(uint64_t frame_us)
{
    wr(DCTL, 0);                                 /* connected */
    CHECK(!(rd(GINTSTS) & SOF), "no Sof at the end of the reset");
    run_us(frame_us + 1);
    CHECK(rd(GINTSTS) & SOF, "Sof after the first frame, interrupt masked");
    CHECK(!line(), "no interrupt while masked");
    wr(GINTSTS, SOF);
    CHECK(!(rd(GINTSTS) & SOF), "write 1 clears it");
    wr(GINTMSK, SOF); wr(GAHBCFG, 1);
    unsigned n = 0;
    uint32_t f0 = (rd(DSTS) >> 8) & 0x3FFF;
    for (unsigned t = 0; t < 10 * frame_us; t++) { run_us(1); if (line()) { n++; wr(GINTSTS, SOF); } }
    CHECK(n == 10 && ((rd(DSTS) >> 8) & 0x3FFF) - f0 == 10, "ten interrupts in ten frames, one per DSTS frame number");
    wr(DCTL, 2);
    run_us(3 * frame_us);
    CHECK(!line() && !(rd(GINTSTS) & SOF), "none with the pull-up off");
    wr(DCTL, 0);
    CHECK(!(rd(GINTSTS) & SOF), "nor for the frames missed meanwhile");
    run_us(frame_us + 1);
    CHECK(line(), "again with the pull-up on");
    wr(GINTSTS, SOF);
    usbotg_detach(s);                            /* 1 us after a SOF */
    CHECK(!(rd(GINTSTS) & (SUSP | 4)), "cable out: nothing at once");
    static bool second;
    if (!second) {                               /* MUNIX M13a on a player: neither suspend nor session end */
        second = true;
        run_us(50000);
        CHECK(!(rd(GINTSTS) & (SUSP | 4)), "no suspend, no session end after a pull");
        char err[120];
        CHECK(!timing_set(e->tm, "usb.pull_suspend", "3ms", err, sizeof err), "usb.pull_suspend");
        wr(GINTMSK, 0); wr(GAHBCFG, 0);
        wr(GINTSTS, 0xFFFFFFFFu);
        return;
    }
    run_us(2990);
    CHECK(!line() && !(rd(GINTSTS) & (SOF | SUSP)), "no more SOFs, no suspend yet");
    run_us(10);
    CHECK(rd(GINTSTS) & SUSP, "suspend 3 ms after the last SOF, with usb.pull_suspend");
    CHECK(rd(GINTSTS) & 4, "and the session ends");
    wr(GINTMSK, 0); wr(GAHBCFG, 0);
    wr(GINTSTS, 0xFFFFFFFFu); wr(0x004, 0xFFFFFFFFu);
}

int main(void)
{
    e = emu_new();
    e->log_level = LOG_ERR;
    s = soc_new(e);
    soc_reset(s, true);
    e->stop = false;

    /* identification and configuration, as read on an AP30 */
    CHECK(rd(SNPSID) == 0x4F54291Au && rd(GHWCFG2) == 0x0820CC42u && rd(GHWCFG4) == 0x09E04061u,
          "SNPSID, GHWCFG2, GHWCFG4 as on the device");
    CHECK(!(rd(GHWCFG4) & (1u << 25)), "GHWCFG4.DedFifoMode 0: shared transmit FIFO");
    CHECK(rd(GRXFSIZ) == 0x93 && rd(GNPTXFSIZ) == 0x00800093u && rd(DIEPTXF1) == 0x00100113u,
          "FIFO sizes: receive 147, non-periodic 128 at 147, periodic FIFO 1 16 at 275");
    wr(GRXFSIZ, 64); wr(GNPTXFSIZ, (16u << 16) | 64);
    CHECK(rd(GRXFSIZ) == 0x93 && rd(GNPTXFSIZ) == 0x00800093u, "FIFO sizes are fixed (writes ignored)");
    CHECK(rd(GNPTXSTS) == ((2u << 16) | 128), "GNPTXSTS: 128 words, 2 request queue places");
    CHECK(rd(GINTSTS) & NPTXFEMP, "GINTSTS.NPTxFEmp with the FIFO empty");

    /* host side: bus reset, enumerated at high speed */
    wr(DCFG, 0x08200000);
    usbotg_bus_reset(s, true);
    usbotg_bus_reset(s, false);

    /* bulk IN endpoint 1, MPS 512, TxFNum 0; one 512-byte packet */
    wr(DIEPCTL(1), 512 | (1u << 15) | (2u << 18) | (1u << 28) | (1u << 27));
    wr(DIEPTSIZ(1), (1u << 19) | 512);
    wr(DIEPCTL(1), rd(DIEPCTL(1)) | (1u << 31) | (1u << 26));
    words(1, 64, 0x100);
    CHECK(rd(GINTSTS) & NPTXFEMP, "NPTxFEmp (level half empty) with 64 of 128 words");
    wr(GAHBCFG, 1u << 7);
    CHECK(!(rd(GINTSTS) & NPTXFEMP), "not with NPTxFEmpLvl = completely empty");
    wr(GAHBCFG, 0);
    words(1, 1, 0x140);
    CHECK(!(rd(GINTSTS) & NPTXFEMP), "not with 65 of 128 words");
    uint8_t buf[512];
    unsigned len = 0;
    CHECK(usbotg_in(s, 1, buf, sizeof buf, &len) == USB_NAK && (rd(DIEPINT(1)) & (1u << 4)),
          "IN token before the whole packet is there: NAK, INTknTXFEmp");
    wr(DIEPINT(1), 1u << 4);
    words(1, 63, 0x141);
    CHECK(rd(GNPTXSTS) == (1u << 16), "a whole packet: FIFO full, one request queue place left");
    wr(DIEPTSIZ(0), (1u << 19) | 64);           /* EP0 armed, its data not written yet */
    wr(DIEPCTL(0), rd(DIEPCTL(0)) | (1u << 31) | (1u << 26));
    CHECK(usbotg_in(s, 0, buf, 64, &len) == USB_NAK, "EP0's IN token with EP1's data on top: NAK");
    CHECK(rd(DIEPINT(0)) & (1u << 5), "... DIEPINT0.INTknEPMis");
    CHECK(rd(GNPTXSTS) == (1u << 16), "EP0 armed without data takes no request queue place");
    CHECK(usbotg_in(s, 1, buf, sizeof buf, &len) == USB_ACK && len == 512 && buf[0] == 0x00 && buf[1] == 0x01 &&
          buf[508] == 0x7F && buf[509] == 0x01, "EP1's IN token takes the 512 bytes in order");
    CHECK(rd(DIEPINT(1)) & 1, "XferCompl");
    CHECK(!(rd(DIEPINT(1)) & (1u << 7)), "DIEPINT.TxFEmp does not exist in shared FIFO operation");
    CHECK(rd(GNPTXSTS) == ((2u << 16) | 128) && (rd(GINTSTS) & NPTXFEMP), "FIFO and request queue empty again");

    /* an EP0 packet and an EP1 packet: the request queue (two places) is full */
    words(0, 16, 0x200);
    CHECK(rd(GNPTXSTS) == ((1u << 16) | 112), "EP0 packet written: one request queue place left");
    wr(DIEPTSIZ(1), (1u << 19) | 64);
    wr(DIEPCTL(1), rd(DIEPCTL(1)) | (1u << 31) | (1u << 26));
    words(1, 16, 0x300);
    CHECK(rd(GNPTXSTS) == (96u), "EP0 + EP1 packets: request queue full, 96 words free");
    CHECK(!(rd(GINTSTS) & NPTXFEMP), "NPTxFEmp off with the request queue full though more than half empty");
    CHECK(!warned("usb-tx-queue-full"), "no warning so far");
    CHECK(usbotg_in(s, 1, buf, 64, &len) == USB_NAK && (rd(DIEPINT(1)) & (1u << 5)), "EP1 behind EP0's packet: NAK");
    CHECK(usbotg_in(s, 0, buf, 64, &len) == USB_ACK && len == 64 && buf[0] == 0x00 && buf[1] == 0x02, "EP0 first");
    CHECK(usbotg_in(s, 1, buf, 64, &len) == USB_ACK && len == 64 && buf[0] == 0x00 && buf[1] == 0x03, "then EP1");
    words(1, 16, 0x400);                         /* EP1 has no transfer left: no packet, no queue place */
    wr(GRSTCTL, (1u << 5) | (0u << 6));          /* flush the non-periodic FIFO */
    CHECK(rd(GNPTXSTS) == ((2u << 16) | 128), "TxFFlsh empties it");

    /* a bulk CSW queued before EP0's status-stage zero-length packet (clearing a halt): the ZLP has no data to
     * fetch, so EP1's words on top do not hold it up */
    wr(DIEPTSIZ(1), (1u << 19) | 13);
    wr(DIEPCTL(1), rd(DIEPCTL(1)) | (1u << 31) | (1u << 26));
    words(1, 4, 0x600);
    wr(DIEPTSIZ(0), 1u << 19);
    wr(DIEPCTL(0), rd(DIEPCTL(0)) | (1u << 31) | (1u << 26));
    CHECK(usbotg_in(s, 0, buf, 64, &len) == USB_ACK && len == 0, "EP0 zero-length status packet behind EP1's data");
    CHECK(usbotg_in(s, 1, buf, 64, &len) == USB_ACK && len == 13 && buf[0] == 0x00 && buf[1] == 0x06,
          "then EP1's 13 bytes");

    /* the request queue overrun is a hardware warning */
    wr(DIEPTSIZ(1), (4u << 19) | 256);
    wr(DIEPCTL(1), rd(DIEPCTL(1)) | (1u << 31) | (1u << 26));
    wr(DIEPCTL(1), (rd(DIEPCTL(1)) & ~0x7FFu) | 64);
    words(1, 48, 0x500);
    CHECK(warned("usb-tx-queue-full"), "a third packet with the request queue full: usb-tx-queue-full");
    wr(GRSTCTL, 1u << 5);

    /* the transfer counters are 11 / 4 bits (GHWCFG3): 2048 bytes do not fit, the controller keeps 0 */
    CHECK(!warned("usb-xfer-too-big"), "no usb-xfer-too-big so far");
    wr(DIEPTSIZ(1), (4u << 19) | 2048);
    CHECK(warned("usb-xfer-too-big") && (rd(DIEPTSIZ(1)) & 0x1FFFFFFFu) == (4u << 19),
          "2048 bytes: usb-xfer-too-big, the size reads back 0");

    /* multi-packet bulk IN, refilled one packet at a time (as on NPTxFEmp): the largest whole-packet transfer */
    wr(DIEPCTL(1), (rd(DIEPCTL(1)) & ~0x7FFu) | 512);
    wr(DIEPTSIZ(1), (3u << 19) | 1536);
    wr(DIEPCTL(1), rd(DIEPCTL(1)) | (1u << 31) | (1u << 26));
    wr(DIEPINT(1), 0xFF);
    unsigned got = 0;
    for (unsigned p = 0; p < 3; p++) {
        CHECK((rd(GINTSTS) & NPTXFEMP) && (rd(GNPTXSTS) & 0xFFFF) == 128, "NPTxFEmp: room for the next packet");
        words(1, 128, 0x1000 * (p + 1));
        if (usbotg_in(s, 1, buf, sizeof buf, &len) == USB_ACK) got += len;
    }
    CHECK(got == 1536 && (rd(DIEPINT(1)) & 1) && !(rd(DIEPTSIZ(1)) & 0x1FFFFFFFu), "1536 bytes in 3 packets, XferCompl");

    usbotg_bus_reset(s, true); usbotg_bus_reset(s, false);
    sof(125);                                    /* high speed: a microframe */
    wr(DCFG, 0x08200001);
    usbotg_bus_reset(s, true); usbotg_bus_reset(s, false);
    sof(1000);                                   /* full speed */
    return 0;
}
