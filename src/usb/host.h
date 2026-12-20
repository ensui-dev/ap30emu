/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * A USB host on the other end of the cable (`--usb pc`): when VBUS comes up it waits for the device's pull-up,
 * resets the bus, enumerates the device as a PC would, logs its descriptors and, for a mass-storage device, probes
 * every LUN (INQUIRY, TEST UNIT READY, READ CAPACITY, block 0). Deterministic: it runs at emulated time.
 */
#ifndef AP30EMU_USB_HOST_H
#define AP30EMU_USB_HOST_H

#include <stdbool.h>

struct soc;
typedef struct usbhost usbhost_t;

/* probe: the built-in PC (configure, probe mass storage); else export mode for USB/IP: address the device, read
 * its descriptors and leave the rest to the client */
usbhost_t *usbhost_new(struct soc *s, bool probe);
void usbhost_free(usbhost_t *h);
void usbhost_report(usbhost_t *h);

/* save states: 0 no host (charger), 1 the built-in PC, 2 USB/IP export; the host's part of a state */
struct st;
int usbhost_mode(void);
void usbhost_state(struct st *st);

#endif
