/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* The boot loader in the internal flash's IDB area (physical sectors 0x40-0x1FFF), and the mask ROM's part in starting it. */
#ifndef AP30EMU_IDB_H
#define AP30EMU_IDB_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct soc;
struct disk;

/* put a boot loader on the internal flash: a dump of the IDB area (from physical sector 0x40 on, or from 0), or plain code
 * linked at 0x03000000; false with a message */
bool idb_install(struct disk *d, const uint8_t *file, size_t size, char *err, size_t errlen);
/* the mask ROM: finds the first good copy, unscrambles the main loader into RAM and starts core A in it; false: none is good */
bool idb_start(struct soc *s);

#endif
