/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Names for addresses, from the firmware's ELF files (`--symbols FILE`, repeatable). A function is named only where the
 * memory holds that function's code at that moment, so overlays and modules that share memory don't get each other's
 * names, and neither does the file of another build. A file linked at address 0 (a module that is placed when it is
 * loaded) is looked for in memory.
 */
#ifndef AP30EMU_SYMBOLS_H
#define AP30EMU_SYMBOLS_H

#include "../emu_int.h"

typedef struct symbols symbols_t;

/* spec: FILE, or FILE@ADDR: it was loaded so much higher than linked. *s is made on the first call; false + err */
bool symbols_add(symbols_t **s, const char *spec, char *err, size_t n);
void symbols_free(symbols_t *s);
/* the function c has at addr ("name+0x1c"); false: none known */
bool symbols_code(symbols_t *s, core_t *c, uint32_t addr, char *out, size_t n);
/* an address list's next entry: a number, NAME or NAME+NUMBER, up to a comma or the end; *p moves behind it */
bool symbols_parse(const symbols_t *s, const char **p, uint32_t *addr, char *err, size_t n);
/* a log line with the names behind its code addresses: "pc 0x03050502 <idle+0x12>" */
void symbols_annotate(symbols_t *s, emu_t *e, const char *in, char *out, size_t n);
/* where the samples of --profile fell, by function */
void symbols_profile(symbols_t *s, emu_t *e);
/* at the end: a file whose code was never where it should be */
void symbols_report(const symbols_t *s, emu_t *e);

#endif
