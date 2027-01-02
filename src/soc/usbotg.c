/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * USB OTG 2.0 controller (0x60080000, IRQ 5), device mode in slave mode (the CPU moves every word through the
 * FIFOs; no DMA). Sources: RKNanoD TRM V1.0 ch14 (features: EP0 + 3 device endpoints, one periodic IN endpoint,
 * 308 x 35-bit data FIFO, AHB slave only) and, for the register layout and behaviour, the public register chapter
 * of the same controller family in Rockchip's RK312X TRM (ch26 USB OTG 2.0). The configuration registers as read on
 * an AP30 after reset [measured: MUNIX M13a]: SNPSID 4F54291A, GHWCFG1-4 0x40 / 0x0820CC42 / 0x01340480 / 0x09E04061:
 * shared transmit FIFO (GHWCFG4.DedFifoMode 0), fixed FIFO sizes (GHWCFG2.DynFifoSizing 0: "reads return the
 * power-on value"), a non-periodic request queue of 2 (GHWCFG2.NPTxQDepth 0), one periodic IN endpoint.
 *
 * What is modelled:
 *  - global, device and endpoint registers; interrupts on IRQ 5 (GAHBCFG.GlblIntrMsk, GINTSTS & GINTMSK);
 *  - the receive FIFO: per OUT / SETUP packet a status entry (GRXSTSR / GRXSTSP) followed by its data words, a
 *    "transfer completed" / "SETUP done" entry that raises DOEPINT.XferCompl / SetUp when the firmware pops it;
 *  - shared FIFO operation: every non-periodic IN endpoint (EP0 and bulk) writes the one non-periodic transmit
 *    FIFO (128 words); each word remembers the endpoint window it was written through, and an IN token takes
 *    min(MPS, bytes left) from the top of it when the top belongs to that endpoint (DIEPINT.INTknEPMis otherwise)
 *    and a whole packet is there (DIEPINT.INTknTXFEmp otherwise). Complete packets take the request queue's two
 *    places (GNPTXSTS.NPTxQSpcAvail). GINTSTS.NPTxFEmp is the level "half / completely empty (GAHBCFG.NPTxFEmpLvl)
 *    and a request queue place free"; periodic IN endpoints use periodic FIFO 1 (16 words, GINTSTS.PTxFEmp);
 *    DIEPINT.TxFEmp and DTXFSTS do not exist in this mode;
 *  - NAK / STALL / endpoint enable / disable, SETUP sets NAK on both directions of EP0 and clears STALL;
 *  - bus reset (USBRst) and enumeration (EnumDone) at the speed DCFG.DevSpd asks for (DSTS.EnumSpd), the DSTS frame
 *    number from time, and GINTSTS.Sof with each new (micro)frame while the bus runs [RK312X TRM ch26 GINTSTS]; the
 *    bit is worked out when it is read, an event per frame exists only while the interrupt is unmasked;
 *  - suspend (ErlySusp + USBSusp) when the host leaves the bus idle for 3 ms after the pull-up comes on, as it does
 *    during its connect debounce [USB 2.0 7.1.7.3 / 7.1.7.6]; the stock firmware's attach detection waits for it.
 *    Not after a cable pull: a player showed neither suspend nor session end, for a reason not known [measured: MUNIX
 *    M13a, one pull]. usb.pull_suspend gives both, so long after the last SOF;
 * Not modelled: host mode, DMA, suspend / resume / remote wake-up by a host that stays connected, isochronous timing, LPM.
 * Every place where real hardware would lose data (FIFO overrun, a packet larger than the endpoint allows) is a
 * hardware warning.
 */
#include <string.h>
#include "soc.h"
#include "usbotg.h"
#include "../state.h"
#include "../board/board.h"

#define NEP 4                                    /* EP0 + 3 [TRM ch14.1.1] */
#define DFIFO_WORDS 308                          /* [TRM ch14.1.1]; GHWCFG3 0x134 on the device */
/* fixed FIFO layout (power-on values, read on the device): receive 147 words, non-periodic transmit 128 words at
 * 147, periodic FIFO 1 16 words at 275; DIEPTXF2 / 3 read 0x03000000 (not configured) */
#define GRXFSIZ_V   0x00000093u
#define GNPTXFSIZ_V 0x00800093u
#define NTXF 2
#define NPTXQ_DEPTH 2                            /* GHWCFG2.NPTxQDepth 0 = 2 entries [RK312X TRM ch26 GHWCFG2] */
static const uint32_t dieptxf_v[NEP] = { 0, 0x00100113u, 0x03000000u, 0x03000000u };
#define USB_IRQ 5

/* GINTSTS bits */
#define GI_OTGINT    (1u << 2)
#define GI_SOF       (1u << 3)
#define GI_RXFLVL    (1u << 4)
#define GI_NPTXFEMP  (1u << 5)
#define GI_GINNAKEFF (1u << 6)
#define GI_GOUTNAKEFF (1u << 7)
#define GI_ERLYSUSP  (1u << 10)
#define GI_USBSUSP   (1u << 11)
#define GI_USBRST    (1u << 12)
#define GI_ENUMDONE  (1u << 13)
#define GI_IEPINT    (1u << 18)
#define GI_OEPINT    (1u << 19)
#define GI_DISCONN   (1u << 29)
#define GI_PTXFEMP   (1u << 26)
#define GI_SESSREQ   (1u << 30)
#define GI_WKUP      (1u << 31)
#define GI_LATCHED   (0xFFFFFFFFu & ~(GI_OTGINT | GI_RXFLVL | GI_NPTXFEMP | GI_GINNAKEFF | GI_GOUTNAKEFF | GI_IEPINT | \
                                    GI_OEPINT | GI_PTXFEMP | 1u))

/* DxEPCTL bits */
#define EP_ENA    (1u << 31)
#define EP_DIS    (1u << 30)
#define EP_SETD1  (1u << 29)
#define EP_SETD0  (1u << 28)
#define EP_SNAK   (1u << 27)
#define EP_CNAK   (1u << 26)
#define EP_STALL  (1u << 21)
#define EP_NAKSTS (1u << 17)
#define EP_DPID   (1u << 16)
#define EP_ACTIVE (1u << 15)

/* DIEPINT / DOEPINT bits */
#define EI_XFERCOMPL (1u << 0)
#define EI_EPDISBLD  (1u << 1)
#define EI_SETUP     (1u << 3)                   /* OUT */
#define EI_INTKNTXFEMP (1u << 4)                 /* IN */
#define EI_INTKNEPMIS (1u << 5)                  /* IN, shared FIFO: the top of the FIFO is another endpoint's */
#define EI_B2BSETUP  (1u << 6)                   /* OUT */

/* receive status: PktSts */
enum { PS_GOUTNAK = 1, PS_OUT_DATA = 2, PS_OUT_DONE = 3, PS_SETUP_DONE = 4, PS_SETUP_DATA = 6 };

typedef struct usb_ep { uint32_t ctl, intr, tsiz, dma; } usb_ep_t;

typedef struct usbotg {
    soc_t *soc;
    void (*kick)(void *arg, uint64_t when);
    void *kick_arg;

    uint32_t gotgctl, gotgint, gahbcfg, gusbcfg, gintsts, gintmsk, gpvndctl, guid;
    uint32_t gi2cctl, gpwrdn, pcgcctl;
    uint32_t dcfg, dctl, diepmsk, doepmsk, daintmsk, diepempmsk, dthrctl, dvbusdis, dvbuspulse;
    bool noted_fifo_size, noted_dtxfsts;
    uint32_t host_regs[0x100];                   /* 0x400..0x7FC: kept, not modelled */
    usb_ep_t in[NEP], out[NEP];
    bool out_done[NEP];                          /* an OUT transfer completed; NAK until the firmware re-arms */
    bool ginnak, goutnak;                        /* global non-periodic IN NAK / global OUT NAK in effect */

    uint32_t rx[DFIFO_WORDS];                    /* status entries and data words, in order */
    unsigned rx_head, rx_n;                      /* words held */
    unsigned rx_entries;                         /* status entries not yet popped */
    unsigned rx_left;                            /* data words of the popped entry not yet read */
    uint32_t tx[NTXF][DFIFO_WORDS];             /* transmit FIFOs: 0 non-periodic, 1 periodic */
    uint8_t tx_ep[DFIFO_WORDS];                  /* FIFO 0: the endpoint each word was written for */
    unsigned tx_head[NTXF], tx_n[NTXF];
    unsigned np_words[NEP];                      /* FIFO 0 words held per endpoint */

    bool irq_level;
    bool enumerated;                             /* bus reset done */
    bool was_enum;                               /* at least once since the reset of the block */
    uint8_t enum_spd;                            /* DSTS.EnumSpd: 0 high speed, 1 / 3 full speed, 2 low speed */
    uint64_t t_enum;                             /* time of EnumDone (frame numbers count from here) */
    uint64_t sof_n;                              /* the last SOF GINTSTS.Sof was set for */
    event_t sof_ev;                              /* the next SOF, while its interrupt is unmasked */
    event_t idle_ev;                             /* cable out: 3 ms without a SOF */
    uint64_t packets_in, packets_out, setups;
} usbotg_t;

static usbotg_t g_usb;

/* ---- helpers ------------------------------------------------------------------------------------------------ */
static unsigned ep_mps(const usbotg_t *u, unsigned ep, bool in)
{
    uint32_t ctl = in ? u->in[ep].ctl : u->out[ep].ctl;
    if (ep == 0) { static const unsigned m[4] = { 64, 32, 16, 8 }; return m[ctl & 3]; }
    return ctl & 0x7FF;
}

/* Endpoint 1-3 transfer size registers: GHWCFG3 0x01340480 has XferSizeWidth (bits 3:0) 0 = an 11-bit transfer
 * size and PktSizeWidth (bits 6:4) 0 = a 4-bit packet count [RK312X TRM ch26 GHWCFG3]: one transfer is at most
 * 2047 bytes and 15 packets, the bits above are not there (a 64 KiB transfer programmed in one go keeps 0 bytes,
 * 0 packets: MUNIX M13a R2's multi-packet IN hang on the device) */
#define TSIZ_XFER_M 0x7FFu
#define TSIZ_PKT_M 0xFu
#define TSIZ_EP_M (TSIZ_XFER_M | TSIZ_PKT_M << 19 | 3u << 29)   /* + MC / RxDPID (30:29) */
static unsigned tsiz_xfer(unsigned ep, uint32_t t) { return ep ? t & TSIZ_XFER_M : t & 0x7F; }
static unsigned tsiz_pkts(unsigned ep, bool in, uint32_t t)
{
    if (ep) return (t >> 19) & TSIZ_PKT_M;
    return in ? (t >> 19) & 3 : (t >> 19) & 1;
}
static uint32_t tsiz_set(unsigned ep, bool in, uint32_t t, unsigned xfer, unsigned pkts)
{
    if (ep) return (t & ~0x1FFFFFFFu) | (xfer & TSIZ_XFER_M) | ((pkts & TSIZ_PKT_M) << 19);
    uint32_t pmask = in ? (3u << 19) : (1u << 19);
    return (t & ~(0x7Fu | pmask)) | (xfer & 0x7F) | ((pkts << 19) & pmask);
}

static unsigned rx_depth(const usbotg_t *u) { (void)u; return GRXFSIZ_V & 0xFFFF; }

/* shared FIFO operation: the transmit FIFO an IN endpoint uses. Non-periodic endpoints (EP0, bulk, and interrupt
 * endpoints with TxFNum 0) use the non-periodic FIFO, periodic ones (isochronous, interrupt) the periodic FIFO
 * DIEPCTL.TxFNum names; there is one [RK312X TRM ch26 DIEPCTLn.TxFNum; GHWCFG4.NumDevPerioEps 1] */
static unsigned ep_fifo(const usbotg_t *u, unsigned ep)
{
    if (!ep) return 0;
    unsigned type = (u->in[ep].ctl >> 18) & 3, f = (u->in[ep].ctl >> 22) & 0xF;
    return (type == 1 || type == 3) && f == 1 ? 1 : 0;
}

static unsigned fifo_depth(unsigned f) { return (f ? dieptxf_v[1] : GNPTXFSIZ_V) >> 16; }

static unsigned fifo_free(const usbotg_t *u, unsigned f)
{
    unsigned d = fifo_depth(f);
    return d > u->tx_n[f] ? d - u->tx_n[f] : 0;
}

/* complete packets of the endpoint in the non-periodic FIFO, by its transfer size and MPS */
static unsigned np_packets_of(const usbotg_t *u, unsigned ep)
{
    unsigned w = u->np_words[ep], n = 0, mps = ep_mps(u, ep, true);
    unsigned rem = tsiz_xfer(ep, u->in[ep].tsiz);
    while (rem && mps) {
        unsigned p = rem < mps ? rem : mps, pw = (p + 3) / 4;
        if (w < pw) break;
        w -= pw; rem -= p; n++;
    }
    return n;
}

static unsigned np_queue_free(const usbotg_t *u)
{
    unsigned n = 0;
    for (unsigned ep = 0; ep < NEP; ep++) n += np_packets_of(u, ep);
    return n < NPTXQ_DEPTH ? NPTXQ_DEPTH - n : 0;
}

/* GINTSTS.NPTxFEmp / PTxFEmp: half or completely empty (GAHBCFG bit 7 / 8) [RK312X TRM ch26 GINTSTS, GAHBCFG] */
static bool tx_empty_level(const usbotg_t *u, unsigned f)
{
    unsigned depth = fifo_depth(f), free = fifo_free(u, f);
    bool full_lvl = (u->gahbcfg >> (f ? 8 : 7)) & 1;
    return (full_lvl ? free == depth : free * 2 >= depth) && (f || np_queue_free(u));
}

/* (micro)frames since the bus reset; SOF n comes at its start */
static uint64_t frame_ps(const usbotg_t *u) { return u->enum_spd ? PS_PER_MS : 125 * PS_PER_US; }
static uint64_t frame_no(const usbotg_t *u, uint64_t now)
{
    return u->enumerated && now > u->t_enum ? (now - u->t_enum) / frame_ps(u) : 0;
}

/* GINTSTS.Sof for the SOFs up to now; none reach a device that has taken its pull-up away */
static void sof_catch_up(usbotg_t *u, uint64_t now)
{
    uint64_t n = frame_no(u, now);
    if (n <= u->sof_n) return;
    u->sof_n = n;
    if (usbotg_pullup(u->soc)) u->gintsts |= GI_SOF;
}

static uint32_t daint(const usbotg_t *u)
{
    uint32_t r = 0;
    for (unsigned ep = 0; ep < NEP; ep++) {
        if (u->in[ep].intr & u->diepmsk) r |= 1u << ep;
        if (u->out[ep].intr & u->doepmsk) r |= 1u << (16 + ep);
    }
    return r;
}

/* The controller's role. GUSBCFG bit 30 forces device, bit 29 host (not modelled further); else the ID input: GRF_UOC_CON1 bit 10
 * if its bit 9 selects that [TRM ch4], else the PHY's ID line, which reads as a device's only with GRF_UOC_CON2 bit 3
 * (utmi_idpullup) set [measured: MUNIX T40: with it clear GINTSTS bit 0 is 1, D+ isn't pulled up and no bus reset arrives] */
static bool host_role(const usbotg_t *u)
{
    const uint32_t *g = u->soc->grf.reg;
    if (u->gusbcfg & (1u << 30)) return false;
    if (g[0xB4 / 4] & (1u << 9)) return !(g[0xB4 / 4] & (1u << 10));
    return !(g[0xB8 / 4] & 8);
}

static uint32_t gintsts(const usbotg_t *u)
{
    uint32_t r = u->gintsts & GI_LATCHED & ~1u;
    if (host_role(u)) r |= 1;                    /* CurMod */
    if (u->gotgint) r |= GI_OTGINT;
    if (u->rx_entries) r |= GI_RXFLVL;
    if (tx_empty_level(u, 0)) r |= GI_NPTXFEMP;
    if (tx_empty_level(u, 1)) r |= GI_PTXFEMP;
    if (u->ginnak) r |= GI_GINNAKEFF;
    if (u->goutnak) r |= GI_GOUTNAKEFF;
    uint32_t d = daint(u) & u->daintmsk;
    if (d & 0xFFFF) r |= GI_IEPINT;
    if (d >> 16) r |= GI_OEPINT;
    return r;
}

static void update(usbotg_t *u)
{
    bool level = (u->gahbcfg & 1) && (gintsts(u) & u->gintmsk);
    if (level != u->irq_level)
        emu_log(u->soc->emu, LOG_DEBUG, "usb: IRQ %d %s (GINTSTS 0x%08x)", USB_IRQ, level ? "raised" : "lowered", gintsts(u));
    u->irq_level = level;
    irq_set(u->soc->emu, USB_IRQ, level);
    if (u->enumerated && (u->gahbcfg & 1) && (u->gintmsk & ~u->gintsts & GI_SOF) && usbotg_pullup(u->soc)) {
        uint64_t next = u->t_enum + (u->sof_n + 1) * frame_ps(u);
        if (!event_queued(&u->sof_ev) || u->sof_ev.when != next) event_schedule(u->soc->emu, &u->sof_ev, next);
    } else if (event_queued(&u->sof_ev)) event_cancel(u->soc->emu, &u->sof_ev);
}

static void sof_event(emu_t *e, void *arg)
{
    usbotg_t *u = arg;
    sof_catch_up(u, emu_now(e));
    update(u);
}

static void kick(usbotg_t *u, uint64_t when)
{
    if (u->kick) u->kick(u->kick_arg, when);
}

static uint64_t now_of(usbotg_t *u, core_t *c) { return c ? core_now(c) : emu_now(u->soc->emu); }

/* ---- receive FIFO ---------------------------------------------------------------------------------------------- */
static bool rx_room(const usbotg_t *u, unsigned words) { return u->rx_n + words <= rx_depth(u); }

static void rx_push(usbotg_t *u, uint32_t w)
{
    u->rx[(u->rx_head + u->rx_n) % DFIFO_WORDS] = w;
    u->rx_n++;
}

static uint32_t rx_take(usbotg_t *u)
{
    if (!u->rx_n) return 0;
    uint32_t w = u->rx[u->rx_head];
    u->rx_head = (u->rx_head + 1) % DFIFO_WORDS;
    u->rx_n--;
    return w;
}

static void rx_entry(usbotg_t *u, unsigned ep, unsigned sts, unsigned dpid, const uint8_t *d, unsigned len)
{
    rx_push(u, ep | (len << 4) | (dpid << 15) | (sts << 17));
    u->rx_entries++;
    for (unsigned i = 0; i < len; i += 4) {
        uint32_t w = 0;
        for (unsigned k = 0; k < 4 && i + k < len; k++) w |= (uint32_t)d[i + k] << (8 * k);
        rx_push(u, w);
    }
}

/* GRXSTSP: pop a status entry; completion entries take effect now */
static uint32_t rx_pop_status(usbotg_t *u, core_t *c)
{
    if (!u->rx_entries) return 0;
    if (u->rx_left) {
        emu_hwwarn(u->soc->emu, "usb-rx-data-left", "usb: GRXSTSP with %u data words of the previous packet unread "
                   "(pc 0x%08x): the FIFO would be out of step", u->rx_left, c ? c->insn_pc : 0);
        while (u->rx_left) { rx_take(u); u->rx_left--; }
    }
    uint32_t st = rx_take(u);
    u->rx_entries--;
    unsigned ep = st & 15, sts = (st >> 17) & 15, bcnt = (st >> 4) & 0x7FF;
    if (sts == PS_OUT_DATA || sts == PS_SETUP_DATA) u->rx_left = (bcnt + 3) / 4;
    if (ep < NEP) {
        if (sts == PS_OUT_DONE) {
            u->out[ep].intr |= EI_XFERCOMPL;
            u->out[ep].ctl = (u->out[ep].ctl & ~EP_ENA) | EP_NAKSTS;
        } else if (sts == PS_SETUP_DONE) {
            u->out[0].intr |= EI_SETUP;
            u->out[0].ctl &= ~EP_ENA;
        }
    }
    kick(u, now_of(u, c));                       /* room in the FIFO */
    return st;
}

/* ---- transmit FIFOs -------------------------------------------------------------------------------------------- */
static void tx_flush(usbotg_t *u, unsigned f)  /* f = FIFO number, 0x10 = all */
{
    for (unsigned k = 0; k < NTXF; k++)
        if (f == 0x10 || f == k) u->tx_n[k] = u->tx_head[k] = 0;
    if (f == 0x10 || f == 0) memset(u->np_words, 0, sizeof u->np_words);
}

static void tx_write(usbotg_t *u, core_t *c, unsigned ep, uint32_t v)
{
    if (ep >= NEP) {
        emu_hwwarn(u->soc->emu, "usb-fifo-no-ep", "usb: write to the FIFO of IN endpoint %u, which the controller "
                   "does not have (pc 0x%08x)", ep, c->insn_pc);
        return;
    }
    unsigned f = ep_fifo(u, ep);
    if (!fifo_free(u, f)) {
        emu_hwwarn(u->soc->emu, "usb-tx-overrun", "usb: transmit FIFO %u (IN endpoint %u) full at %u words: the word "
                   "is lost (pc 0x%08x)", f, ep, fifo_depth(f), c->insn_pc);
        return;
    }
    if (ep && f == 0 && ((u->in[ep].ctl >> 22) & 0xF) && !(((u->in[ep].ctl >> 18) & 3) & 1))
        emu_hwwarn(u->soc->emu, "usb-txfnum-nonperiodic", "usb: IN endpoint %u is non-periodic with DIEPCTL.TxFNum %u: "
                   "in shared FIFO operation non-periodic endpoints must set it to 0 (pc 0x%08x)", ep,
                   (u->in[ep].ctl >> 22) & 0xF, c->insn_pc);
    unsigned at = (u->tx_head[f] + u->tx_n[f]) % DFIFO_WORDS;
    u->tx[f][at] = v;
    u->tx_n[f]++;
    if (f == 0) {
        unsigned qfree = np_queue_free(u), had = np_packets_of(u, ep);
        u->tx_ep[at] = (uint8_t)ep;
        u->np_words[ep]++;
        if (!qfree && np_packets_of(u, ep) > had)   /* this word completed a packet with no request queue place */
            emu_hwwarn(u->soc->emu, "usb-tx-queue-full", "usb: a packet for IN endpoint %u completed in the "
                       "non-periodic FIFO with its request queue full (%u packets; GNPTXSTS.NPTxQSpcAvail 0) "
                       "(pc 0x%08x)", ep, NPTXQ_DEPTH, c->insn_pc);
    }
}

/* ---- soft reset / bus reset ------------------------------------------------------------------------------------ */
static void flush_all(usbotg_t *u)
{
    u->rx_head = u->rx_n = u->rx_entries = u->rx_left = 0;
    tx_flush(u, 0x10);
}

static void core_soft_reset(usbotg_t *u)
{
    flush_all(u);
    u->gintsts = 0;
    u->gotgint = 0;
    u->ginnak = u->goutnak = false;
    for (unsigned ep = 0; ep < NEP; ep++) {
        u->in[ep].ctl &= ~(EP_ENA | EP_DIS);
        u->out[ep].ctl &= ~(EP_ENA | EP_DIS);
        u->in[ep].intr = u->out[ep].intr = 0;
        u->out_done[ep] = false;
    }
    u->enumerated = false;
}

/* ---- register access ------------------------------------------------------------------------------------------- */
static uint32_t ep_read(usbotg_t *u, core_t *c, bool in, unsigned ep, unsigned r)
{
    usb_ep_t *e = in ? &u->in[ep] : &u->out[ep];
    switch (r) {
    case 0x00: return e->ctl | (ep == 0 ? EP_ACTIVE : 0);
    case 0x08: return e->intr;
    case 0x10: return e->tsiz;
    case 0x14: return e->dma;
    case 0x18:
        if (in && !u->noted_dtxfsts) {
            u->noted_dtxfsts = true;
            emu_log(u->soc->emu, LOG_WARN, "usb: DTXFSTS%u read (pc 0x%08x): dedicated-FIFO register, this controller "
                    "runs shared FIFOs (GHWCFG4.DedFifoMode 0); reads 0 here, use GNPTXSTS", ep, c->insn_pc);
        }
        return 0;
    default: return 0;
    }
}

static void ep_ctl_write(usbotg_t *u, core_t *c, bool in, unsigned ep, uint32_t v)
{
    usb_ep_t *e = in ? &u->in[ep] : &u->out[ep];
    uint32_t keep_rw = ep == 0 ? (3u | (in ? (0xFu << 22) : 0) | (1u << 20)) :
                       (0x7FFu | EP_ACTIVE | (3u << 18) | (in ? (0xFu << 22) : (1u << 20)));
    uint32_t ctl = (e->ctl & ~keep_rw) | (v & keep_rw);
    if (v & EP_SNAK) ctl |= EP_NAKSTS;
    if (v & EP_CNAK) { ctl &= ~EP_NAKSTS; if (!in) u->out_done[ep] = false; }
    if (v & EP_STALL) ctl |= EP_STALL;
    else if (ep != 0 && !(v & EP_STALL) && (e->ctl & EP_STALL)) ctl &= ~EP_STALL;   /* non-control: the app clears */
    if (v & EP_SETD0) ctl &= ~EP_DPID;
    if (v & EP_SETD1) ctl |= EP_DPID;
    if (v & EP_ENA) { ctl |= EP_ENA; if (!in) u->out_done[ep] = false; }
    if ((v & EP_DIS) && (ctl & EP_ENA)) {        /* disable: takes effect at once here */
        ctl &= ~(EP_ENA | EP_DIS);
        e->intr |= EI_EPDISBLD;
        if (in) tx_flush(u, ep_fifo(u, ep));
    }
    e->ctl = ctl & ~(EP_SNAK | EP_CNAK | EP_SETD0 | EP_SETD1 | EP_DIS);
    if (ep == 0) e->ctl &= ~((3u << 18));        /* EP0: control, always active */
    kick(u, now_of(u, c));
}

static uint32_t usb_read(void *ctx, core_t *c, uint32_t off, int size)
{
    usbotg_t *u = ctx;
    uint32_t r = 0, o = off & ~3u;
    if (o >= 0x1000 && o < 0x11000) {            /* FIFO window: pops the receive FIFO */
        if (!u->rx_left) {
            emu_hwwarn(u->soc->emu, "usb-rx-underrun", "usb: receive FIFO read with no packet data popped "
                       "(pc 0x%08x)", c->insn_pc);
            return 0;
        }
        u->rx_left--;
        r = rx_take(u);
        if (!u->rx_left) kick(u, core_now(c));
        return r;
    }
    switch (o) {
    case 0x000: {
        bool vbus = board_vbus_line(u->soc->board);
        r = (u->gotgctl & 0x0F0F) | (host_role(u) ? 0 : 1u << 16) | (vbus ? (3u << 18) : 0);   /* ConIDSts: 1 = B-device; session valid with VBUS */
        break;
    }
    case 0x004: r = u->gotgint; break;
    case 0x008: r = u->gahbcfg; break;
    case 0x00C: r = u->gusbcfg; break;
    case 0x010: r = 0x80000000u; break;          /* AHB idle; resets and flushes finish at once */
    case 0x014: sof_catch_up(u, core_now(c)); r = gintsts(u); break;
    case 0x018: r = u->gintmsk; break;
    case 0x01C: r = u->rx_entries && !u->rx_left ? u->rx[u->rx_head] : 0; break;
    case 0x020: r = rx_pop_status(u, c); update(u); break;
    case 0x024: r = GRXFSIZ_V; break;
    case 0x028: r = GNPTXFSIZ_V; break;
    case 0x02C: r = (np_queue_free(u) << 16) | fifo_free(u, 0); break;
    case 0x030: r = u->gi2cctl; break;
    case 0x034: r = u->gpvndctl; break;
    case 0x03C: r = u->guid; break;
    /* identification and configuration as read on the device [measured: MUNIX M13a] */
    case 0x040: r = 0x4F54291Au; break;          /* SNPSID: core 2.91a */
    case 0x044: r = 0x00000040u; break;          /* GHWCFG1: EP3 IN only, the others bidirectional */
    case 0x048: r = 0x0820CC42u; break;          /* GHWCFG2: non-HNP/SRP OTG, slave only, UTMI+, 3 device
                                                  * endpoints, 4 host channels, fixed FIFO sizes, queues of 2 */
    case 0x04C: r = 0x01340480u; break;          /* GHWCFG3: 308-word data FIFO */
    case 0x050: r = 0x09E04061u; break;          /* GHWCFG4: shared transmit FIFO, one periodic IN endpoint */
    case 0x058: r = u->gpwrdn; break;
    case 0x800: r = u->dcfg; break;
    case 0x804: r = u->dctl; break;
    case 0x808: {
        /* before the first enumeration since its reset: 0x7FF02 [measured: T40] */
        r = !u->was_enum ? 0x7FF02u : (uint32_t)((frame_no(u, core_now(c)) & 0x3FFF) << 8) | ((uint32_t)u->enum_spd << 1);
        break;
    }
    case 0x810: r = u->diepmsk; break;
    case 0x814: r = u->doepmsk; break;
    case 0x818: r = daint(u); break;
    case 0x81C: r = u->daintmsk; break;
    case 0x828: r = u->dvbusdis; break;
    case 0x82C: r = u->dvbuspulse; break;
    case 0x830: r = u->dthrctl; break;
    case 0x834: r = u->diepempmsk; break;
    case 0xE00: r = u->pcgcctl; break;
    default:
        if (o >= 0x104 && o < 0x104 + 4 * (NEP - 1)) r = dieptxf_v[1 + (o - 0x104) / 4];
        else if (o >= 0x400 && o < 0x800) r = u->host_regs[(o - 0x400) / 4];
        else if (o >= 0x900 && o < 0x900 + 0x20 * NEP) r = ep_read(u, c, true, (o - 0x900) / 0x20, o & 0x1F);
        else if (o >= 0xB00 && o < 0xB00 + 0x20 * NEP) r = ep_read(u, c, false, (o - 0xB00) / 0x20, o & 0x1F);
        break;
    }
    if (size != 4) r = (r >> ((off & 3) * 8)) & (size == 2 ? 0xFFFFu : 0xFFu);
    return r;
}

/* a transfer size or packet count wider than the counters (GHWCFG3) is cut on the device: the transfer is not the
 * one the firmware meant */
static void tsiz_check(usbotg_t *u, core_t *c, bool in, unsigned ep, uint32_t v)
{
    if (!ep || !(v & 0x1FFFFFFFu & ~TSIZ_EP_M)) return;
    emu_hwwarn(u->soc->emu, "usb-xfer-too-big", "usb: %s %u = 0x%08x (pc 0x%08x): %u bytes / %u packets, but the "
               "counters are 11 / 4 bits wide (GHWCFG3): the controller keeps %u bytes / %u packets",
               in ? "DIEPTSIZ" : "DOEPTSIZ", ep, v, c ? c->insn_pc : 0, v & 0x7FFFF, (v >> 19) & 0x3FF,
               v & TSIZ_XFER_M, (v >> 19) & TSIZ_PKT_M);
}

static void usb_write(void *ctx, core_t *c, uint32_t off, uint32_t v, int size)
{
    usbotg_t *u = ctx;
    uint32_t o = off & ~3u;
    if (size != 4) {
        emu_hwwarn(u->soc->emu, "usb-narrow-write", "usb: %d-bit write to +0x%x (pc 0x%08x): the controller takes "
                   "32-bit accesses", size * 8, off, c->insn_pc);
        return;
    }
    if (o >= 0x1000 && o < 0x11000) {            /* FIFO window n: push to IN endpoint n's transmit FIFO */
        tx_write(u, c, o / 0x1000 - 1, v);
        update(u);
        kick(u, core_now(c));
        return;
    }
    bool pullup0 = usbotg_pullup(u->soc);
    if (o == 0x008 || o == 0x014 || o == 0x018 || o == 0x804 || o == 0xE00) sof_catch_up(u, core_now(c));
    switch (o) {
    case 0x000: u->gotgctl = v; break;
    case 0x004: u->gotgint &= ~v; break;
    case 0x008: u->gahbcfg = v; break;
    case 0x00C:
        u->gusbcfg = v;
        if (v & (1u << 29))
            emu_hwwarn(u->soc->emu, "usb-host-mode", "usb: host mode forced (GUSBCFG.ForceHstMode): not modelled");
        break;
    case 0x010:
        if (v & 1) core_soft_reset(u);
        if (v & (1u << 4)) { u->rx_head = u->rx_n = u->rx_entries = u->rx_left = 0; }
        if (v & (1u << 5)) tx_flush(u, (v >> 6) & 0x1F);
        break;
    case 0x014: u->gintsts &= ~(v & GI_LATCHED); break;
    case 0x018: u->gintmsk = v; break;
    case 0x030: u->gi2cctl = v; break;
    case 0x034: u->gpvndctl = v; break;
    case 0x03C: u->guid = v; break;
    case 0x058: u->gpwrdn = v; break;
    case 0x800: u->dcfg = v; break;
    case 0x804:
        u->dctl = v & ~((1u << 7) | (1u << 8) | (1u << 9) | (1u << 10));
        if (v & (1u << 7)) u->ginnak = true;
        if (v & (1u << 8)) u->ginnak = false;
        if (v & (1u << 9)) u->goutnak = true;
        if (v & (1u << 10)) u->goutnak = false;
        if (!(v & 2) && host_role(u))
            emu_hwwarn(u->soc->emu, "usb-host-role", "usb: connecting as a device (DCTL.SftDiscon 0, pc 0x%08x), but the controller "
                       "runs as a host: no computer will see it. GRF_UOC_CON2 bit 3 (utmi_idpullup) must be 1", c->insn_pc);
        break;
    case 0x810: u->diepmsk = v; break;
    case 0x814: u->doepmsk = v; break;
    case 0x81C: u->daintmsk = v; break;
    case 0x828: u->dvbusdis = v; break;
    case 0x82C: u->dvbuspulse = v; break;
    case 0x830: u->dthrctl = v; break;
    case 0x834: u->diepempmsk = v; break;
    case 0xE00: u->pcgcctl = v; break;
    default:
        if (o >= 0x104 && o < 0x104 + 4 * (NEP - 1)) {}
        else if (o >= 0x400 && o < 0x800) u->host_regs[(o - 0x400) / 4] = v;
        else if (o >= 0x900 && o < 0x900 + 0x20 * NEP) {
            unsigned ep = (o - 0x900) / 0x20, r = o & 0x1F;
            if (r == 0x00) ep_ctl_write(u, c, true, ep, v);
            else if (r == 0x08) u->in[ep].intr &= ~v;
            else if (r == 0x10) { tsiz_check(u, c, true, ep, v); u->in[ep].tsiz = ep ? v & TSIZ_EP_M : v; }
            else if (r == 0x14) u->in[ep].dma = v;
        } else if (o >= 0xB00 && o < 0xB00 + 0x20 * NEP) {
            unsigned ep = (o - 0xB00) / 0x20, r = o & 0x1F;
            if (r == 0x00) ep_ctl_write(u, c, false, ep, v);
            else if (r == 0x08) u->out[ep].intr &= ~v;
            else if (r == 0x10) { tsiz_check(u, c, false, ep, v); u->out[ep].tsiz = ep ? v & TSIZ_EP_M : v; }
            else if (r == 0x14) u->out[ep].dma = v;
        }
        break;
    }
    if (o == 0x024 || o == 0x028 || (o >= 0x104 && o < 0x104 + 4 * (NEP - 1))) {
        uint32_t fixed = o == 0x024 ? GRXFSIZ_V : o == 0x028 ? GNPTXFSIZ_V : dieptxf_v[1 + (o - 0x104) / 4];
        if (v != fixed && !u->noted_fifo_size) {
            u->noted_fifo_size = true;
            emu_log(u->soc->emu, LOG_WARN, "usb: write 0x%08x to the FIFO size register +0x%03x ignored: the sizes are "
                    "fixed on this controller (GHWCFG2.DynFifoSizing 0), it reads 0x%08x (pc 0x%08x)", v, o, fixed,
                    c->insn_pc);
        }
    }
    update(u);
    if (pullup0 != usbotg_pullup(u->soc) || o == 0x804) kick(u, core_now(c));
}

/* ---- the host's side ------------------------------------------------------------------------------------------- */
bool usbotg_pullup(soc_t *s)
{
    usbotg_t *u = &g_usb;
    if (s->cru.softrst[0] & 7) return false;     /* controller, PHY or both held in reset */
    return !(u->dctl & 2) && !(u->pcgcctl & 1) && !host_role(u);
}

void usbotg_role_changed(soc_t *s)
{
    usbotg_t *u = &g_usb;
    u->gintsts |= 1u << 28;                      /* ConIDStsChng */
    if (host_role(u)) u->enumerated = false;
    emu_log(s->emu, LOG_DEBUG, "usb: the controller's role: %s", host_role(u) ? "host" : "device");
    update(u);
    kick(u, emu_now(s->emu));
}

void usbotg_bus_reset(soc_t *s, bool start)
{
    usbotg_t *u = &g_usb;
    if (start) {
        sof_catch_up(u, emu_now(s->emu));
        event_cancel(s->emu, &u->idle_ev);
        u->enumerated = false;
        u->gintsts |= GI_USBRST;
        for (unsigned ep = 0; ep < NEP; ep++) u->out_done[ep] = false;
        u->ginnak = u->goutnak = false;
        emu_log(s->emu, LOG_DEBUG, "usb: bus reset");
    } else {
        static const uint8_t spd[4] = { 0, 1, 2, 3 };   /* DCFG.DevSpd: HS, FS (HS PHY), LS, FS (48 MHz) */
        u->enum_spd = spd[u->dcfg & 3];
        u->enumerated = u->was_enum = true;
        u->t_enum = emu_now(s->emu);
        u->sof_n = 0;
        u->gintsts |= GI_ENUMDONE;
        emu_log(s->emu, LOG_DEBUG, "usb: enumerated at %s speed", u->enum_spd == 0 ? "high" : u->enum_spd == 2 ? "low" : "full");
    }
    update(u);
}

void usbotg_bus_idle(soc_t *s)
{
    usbotg_t *u = &g_usb;
    u->gintsts |= GI_ERLYSUSP | GI_USBSUSP;
    emu_log(s->emu, LOG_DEBUG, "usb: bus idle 3 ms: suspend");
    update(u);
}

static void idle_event(emu_t *e, void *arg)
{
    usbotg_t *u = arg;
    (void)e;
    u->gotgint |= 1u << 2;                       /* session end detected */
    if (usbotg_pullup(u->soc)) usbotg_bus_idle(u->soc);
    update(u);
}

void usbotg_detach(soc_t *s)
{
    usbotg_t *u = &g_usb;
    sof_catch_up(u, emu_now(s->emu));
    emu_time_t idle = TM_USE(s->emu, PULL_SUSPEND);
    if (u->enumerated && idle) event_schedule(s->emu, &u->idle_ev, u->t_enum + u->sof_n * frame_ps(u) + idle);
    u->enumerated = false;
    update(u);
}

unsigned usbotg_speed(soc_t *s)
{
    (void)s;
    return g_usb.enum_spd == 0 ? 0 : g_usb.enum_spd == 2 ? 2 : 1;
}

unsigned usbotg_mps(soc_t *s, unsigned ep, bool in)
{
    (void)s;
    return ep < NEP ? ep_mps(&g_usb, ep, in) : 0;
}

usb_res_t usbotg_setup(soc_t *s, const uint8_t pkt[8])
{
    usbotg_t *u = &g_usb;
    if (!u->enumerated) return USB_NAK;
    u->setups++;
    unsigned sup = (u->out[0].tsiz >> 29) & 3;
    if (sup) u->out[0].tsiz = (u->out[0].tsiz & ~(3u << 29)) | ((sup - 1) << 29);
    else u->out[0].intr |= EI_B2BSETUP;
    if (!rx_room(u, 1 + 2 + 1)) {
        emu_hwwarn(s->emu, "usb-rx-overrun", "usb: SETUP packet with the receive FIFO full (%u of %u words): lost",
                   u->rx_n, rx_depth(u));
        return USB_ACK;                          /* SETUP is always acknowledged */
    }
    rx_entry(u, 0, PS_SETUP_DATA, 0, pkt, 8);
    rx_entry(u, 0, PS_SETUP_DONE, 0, 0, 0);
    u->in[0].ctl = (u->in[0].ctl | EP_NAKSTS) & ~EP_STALL;
    u->out[0].ctl = (u->out[0].ctl | EP_NAKSTS) & ~EP_STALL;
    u->out_done[0] = false;
    update(u);
    return USB_ACK;
}

usb_res_t usbotg_out(soc_t *s, unsigned ep, const uint8_t *data, unsigned len)
{
    usbotg_t *u = &g_usb;
    if (!u->enumerated || ep >= NEP) return USB_NAK;
    usb_ep_t *e = &u->out[ep];
    if (e->ctl & EP_STALL) return USB_STALL;
    if (!(e->ctl & EP_ENA) || (e->ctl & EP_NAKSTS) || u->goutnak || u->out_done[ep]) return USB_NAK;
    unsigned pkts = tsiz_pkts(ep, false, e->tsiz), xfer = tsiz_xfer(ep, e->tsiz), mps = ep_mps(u, ep, false);
    if (!pkts) return USB_NAK;
    if (1 + (len + 3) / 4 + 1 > rx_depth(u))
        emu_hwwarn(s->emu, "usb-rx-too-small", "usb: a %u-byte OUT packet on endpoint %u can never fit the %u-word "
                   "receive FIFO (GRXFSIZ): it is NAKed for good", len, ep, rx_depth(u));
    if (!rx_room(u, 1 + (len + 3) / 4 + 1)) return USB_NAK;
    if (len > mps)
        emu_hwwarn(s->emu, "usb-babble", "usb: %u-byte OUT packet on endpoint %u with max packet size %u", len, ep, mps);
    rx_entry(u, ep, PS_OUT_DATA, (e->ctl & EP_DPID) ? 2 : 0, data, len);
    e->ctl ^= EP_DPID;
    u->packets_out++;
    xfer = len > xfer ? 0 : xfer - len;
    pkts--;
    e->tsiz = tsiz_set(ep, false, e->tsiz, xfer, pkts);
    if (!pkts || len < mps) {
        rx_entry(u, ep, PS_OUT_DONE, 0, 0, 0);
        u->out_done[ep] = true;
    }
    update(u);
    return USB_ACK;
}

/* the size of the packet an IN token would get now, -1: none */
int usbotg_in_ready(soc_t *s, unsigned ep)
{
    usbotg_t *u = &g_usb;
    (void)s;
    if (!u->enumerated || ep >= NEP) return -1;
    const usb_ep_t *e = &u->in[ep];
    if (!(e->ctl & EP_ENA) || (e->ctl & (EP_NAKSTS | EP_STALL)) || u->ginnak || !tsiz_pkts(ep, true, e->tsiz)) return -1;
    unsigned xfer = tsiz_xfer(ep, e->tsiz), mps = ep_mps(u, ep, true), n = xfer < mps ? xfer : mps, words = (n + 3) / 4, f = ep_fifo(u, ep);
    if (f == 0 && words && u->tx_n[0] && u->tx_ep[u->tx_head[0]] != ep) return -1;
    return (f == 0 ? u->np_words[ep] : u->tx_n[f]) < words ? -1 : (int)n;
}

usb_res_t usbotg_in(soc_t *s, unsigned ep, uint8_t *buf, unsigned max, unsigned *len)
{
    usbotg_t *u = &g_usb;
    *len = 0;
    if (!u->enumerated || ep >= NEP) return USB_NAK;
    usb_ep_t *e = &u->in[ep];
    if (e->ctl & EP_STALL) return USB_STALL;
    if (!(e->ctl & EP_ENA) || (e->ctl & EP_NAKSTS) || u->ginnak) return USB_NAK;
    unsigned pkts = tsiz_pkts(ep, true, e->tsiz), xfer = tsiz_xfer(ep, e->tsiz), mps = ep_mps(u, ep, true);
    if (!pkts) return USB_NAK;
    unsigned n = xfer < mps ? xfer : mps, words = (n + 3) / 4, f = ep_fifo(u, ep);
    /* the top of the FIFO is another endpoint's data: INTknEPMis, NAK [RK312X TRM ch26 DIEPINTn]. A zero-length
     * packet fetches no data, so it is not held up [assumption: the TRM defines the mismatch by FIFO data] */
    if (f == 0 && words && u->tx_n[0] && u->tx_ep[u->tx_head[0]] != ep) {
        e->intr |= EI_INTKNEPMIS;
        update(u);
        return USB_NAK;
    }
    if ((f == 0 ? u->np_words[ep] : u->tx_n[f]) < words) {
        e->intr |= EI_INTKNTXFEMP;
        update(u);
        return USB_NAK;
    }
    if (n > max) {
        emu_hwwarn(s->emu, "usb-babble", "usb: IN packet of %u bytes on endpoint %u, the host asked for at most %u",
                   n, ep, max);
    }
    for (unsigned i = 0; i < words; i++) {
        uint32_t w = u->tx[f][u->tx_head[f]];
        u->tx_head[f] = (u->tx_head[f] + 1) % DFIFO_WORDS;
        u->tx_n[f]--;
        if (f == 0) u->np_words[ep]--;
        for (unsigned k = 0; k < 4; k++)
            if (4 * i + k < n && 4 * i + k < max) buf[4 * i + k] = (uint8_t)(w >> (8 * k));
    }
    *len = n < max ? n : max;
    e->ctl ^= EP_DPID;
    u->packets_in++;
    xfer -= n;
    pkts--;
    e->tsiz = tsiz_set(ep, true, e->tsiz, xfer, pkts);
    if (!pkts) {
        e->ctl &= ~EP_ENA;
        e->intr |= EI_XFERCOMPL;
    }
    update(u);
    return USB_ACK;
}

void usbotg_set_host(soc_t *s, void (*fn)(void *arg, uint64_t when), void *arg)
{
    (void)s;
    g_usb.kick = fn;
    g_usb.kick_arg = arg;
}

/* ---- construction ---------------------------------------------------------------------------------------------- */
static void regs_reset(usbotg_t *u)
{
    void (*k)(void *, uint64_t) = u->kick;
    void *ka = u->kick_arg;
    soc_t *s = u->soc;
    event_cancel(s->emu, &u->sof_ev);
    event_cancel(s->emu, &u->idle_ev);
    event_t sof = u->sof_ev, idle = u->idle_ev;
    memset(u, 0, sizeof *u);
    u->sof_ev = sof;
    u->idle_ev = idle;
    u->soc = s;
    u->kick = k;
    u->kick_arg = ka;
    u->gusbcfg = 0x1400;                         /* reset values: RK312X TRM ch26 register summary */
    u->dcfg = 0x08200000;
    u->dctl = 2;                                 /* SftDiscon: no pull-up until the firmware connects [MUNIX T40, read after the block's own reset] */
    u->in[0].ctl = EP_ACTIVE;
}

void usbotg_init(soc_t *s, device_t *d)
{
    usbotg_t *u = &g_usb;
    memset(u, 0, sizeof *u);
    u->soc = s;
    event_init(&u->sof_ev, sof_event, u);
    event_init(&u->idle_ev, idle_event, u);
    regs_reset(u);
    d->name = "usb"; d->base = 0x60080000u; d->size = 0x40000; d->ctx = u;
    d->read = usb_read; d->write = usb_write;
}

void usbotg_soft_reset(soc_t *s, bool regs)
{
    usbotg_t *u = &g_usb;
    if (regs) {
        regs_reset(u);
        update(u);
    }
    kick(u, emu_now(s->emu));                    /* the host sees the pull-up go or come */
}

void usbotg_reset(soc_t *s)
{
    usbotg_t *u = &g_usb;
    bool was_up = usbotg_pullup(s);
    regs_reset(u);
    update(u);
    if (was_up) kick(u, emu_now(s->emu));
}

void usbotg_report(soc_t *s)
{
    usbotg_t *u = &g_usb;
    if (u->setups || u->packets_in || u->packets_out)
        emu_log(s->emu, LOG_INFO, "usb: %llu SETUP, %llu IN and %llu OUT data packets", (unsigned long long)u->setups,
                (unsigned long long)u->packets_in, (unsigned long long)u->packets_out);
}

void usbotg_state(st_t *st)
{
    ST_STRUCT(st, "usb", &g_usb, ST_KEEP(usbotg_t, soc), ST_KEEP(usbotg_t, kick), ST_KEEP(usbotg_t, kick_arg),
              ST_KEEP(usbotg_t, sof_ev.fn), ST_KEEP(usbotg_t, sof_ev.arg),
              ST_KEEP(usbotg_t, idle_ev.fn), ST_KEEP(usbotg_t, idle_ev.arg));
}
