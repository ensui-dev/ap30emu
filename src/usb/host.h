/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * A USB host on the other end of the cable (`--usb pc`): when VBUS comes up it waits for the device's pull-up,
 * resets the bus, enumerates the device as a PC would, logs its descriptors and, for a mass-storage device, probes
 * every LUN (INQUIRY, TEST UNIT READY, READ CAPACITY, block 0). Deterministic: it runs at emulated time.
 */
#ifndef AP30EMU_USB_HOST_H
#define AP30EMU_USB_HOST_H

struct soc;
typedef struct usbhost usbhost_t;

usbhost_t *usbhost_new(struct soc *s);
void usbhost_free(usbhost_t *h);
void usbhost_report(usbhost_t *h);

#endif
