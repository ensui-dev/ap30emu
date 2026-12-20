/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * USB/IP server (`--usbip [ADDR:]PORT`): exports the emulated player's USB device to a real computer, which attaches
 * it as if it were plugged in (Linux: `usbip attach -r HOST -b 1-1`; Windows: usbip-win2). One client at a time; the
 * device is exported once the player has connected and been addressed (the cable in, the USB mode chosen).
 */
#ifndef AP30EMU_USB_USBIP_H
#define AP30EMU_USB_USBIP_H

#include <stdbool.h>
#include <stddef.h>
#include "host.h"

struct soc;
typedef struct usbip usbip_t;

/* addr: "PORT" (127.0.0.1) or "ADDR:PORT"; port 0 picks a free one; NULL + a message in err on failure */
usbip_t *usbip_new(struct soc *s, usbhost_t *h, const char *addr, char *err, size_t n);
void usbip_free(usbip_t *u);

#endif
