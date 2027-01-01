/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * USB OTG controller, device side, as the host sees it. A host model (src/usb/) calls these at emulated time,
 * one transaction at a time; the controller answers as the device's hardware would (ACK, NAK, STALL), from the
 * state the firmware set up. Packets carry no PIDs or CRCs: only the token's endpoint, direction and payload.
 */
#ifndef AP30EMU_USBOTG_H
#define AP30EMU_USBOTG_H

#include <stdbool.h>
#include <stdint.h>

struct soc;

typedef enum { USB_ACK, USB_NAK, USB_STALL } usb_res_t;

/* the device presents its D+ pull-up: soft connect (DCTL.SftDiscon = 0) on a powered core */
bool usbotg_pullup(struct soc *s);
/* bus reset by the host: start = SE0 begins (USBRst), end = reset over and high-speed chirp done (EnumDone) */
void usbotg_bus_reset(struct soc *s, bool start);
/* the bus has been idle for 3 ms (no reset, no SOF) with the pull-up on: the device sees suspend [USB 2.0 7.1.7.6]:
 * ErlySusp and USBSusp */
void usbotg_bus_idle(struct soc *s);
/* the speed the device enumerated at, from DCFG.DevSpd at the end of the bus reset: 0 high, 1 full, 2 low */
unsigned usbotg_speed(struct soc *s);
/* the host went away (cable out): the session ends */
void usbotg_detach(struct soc *s);

/* transactions; ep = endpoint number 0..3 */
usb_res_t usbotg_setup(struct soc *s, const uint8_t pkt[8]);
usb_res_t usbotg_out(struct soc *s, unsigned ep, const uint8_t *data, unsigned len);
/* IN: up to max bytes into buf; *len = the packet's length on ACK */
int usbotg_in_ready(soc_t *s, unsigned ep);      /* size of the packet an IN token would get, -1: none */
usb_res_t usbotg_in(struct soc *s, unsigned ep, uint8_t *buf, unsigned max, unsigned *len);
/* max packet size the firmware set for an endpoint (0 = not active) */
unsigned usbotg_mps(struct soc *s, unsigned ep, bool in);

/* the host model's hook: the device side changed in a way that may let a NAKed transaction go through now (an
 * endpoint enabled, NAK cleared, FIFO data written or room made) or the pull-up changed; `when` is the time of
 * the change (the accessing core's time, at or after the global clock) */
void usbotg_set_host(struct soc *s, void (*kick)(void *arg, uint64_t when), void *arg);

#endif
