/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * The host's transfer engine for a client that drives the device itself (USB/IP, usbip.c). One transfer at a time;
 * the callback comes at emulated time when it ends. No timeouts: the client gives up on its own and cancels.
 */
#ifndef AP30EMU_USB_HOST_INT_H
#define AP30EMU_USB_HOST_INT_H

#include <stdbool.h>
#include <stdint.h>
#include "host.h"

enum { USBHOST_OK = 0, USBHOST_STALL = -32, USBHOST_TIMEOUT = -110, USBHOST_GONE = -19 };   /* Linux errno values */
typedef void (*usbhost_done_fn)(void *ctx, int status, unsigned actual);

/* control transfer: the 8-byte SETUP; buf holds wLength bytes (data in or out) */
void usbhost_control(usbhost_t *h, const uint8_t setup[8], uint8_t *buf, usbhost_done_fn fn, void *ctx);
/* bulk or interrupt transfer; zlp: end an OUT transfer of whole packets with a zero-length packet */
void usbhost_bulk(usbhost_t *h, bool in, unsigned ep, uint8_t *buf, unsigned len, bool zlp, usbhost_done_fn fn,
                  void *ctx);
bool usbhost_ready(const usbhost_t *h);          /* addressed and described, nothing has reset it since */
bool usbhost_busy(const usbhost_t *h);           /* a transfer is running */
void usbhost_cancel(usbhost_t *h);               /* stop the running transfer; no callback */
const uint8_t *usbhost_device_desc(const usbhost_t *h);                      /* 18 bytes */
const uint8_t *usbhost_config_desc(const usbhost_t *h, unsigned *len);       /* the whole configuration */
/* called with true when the device is ready to export, false when it goes away */
void usbhost_set_listener(usbhost_t *h, void (*fn)(void *ctx, bool ready), void *ctx);

#endif
