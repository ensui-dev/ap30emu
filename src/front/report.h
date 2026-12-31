/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* --report FILE (JSON) and --expect "NAME < VALUE": a run in figures, and judged by them. */
#ifndef AP30EMU_REPORT_H
#define AP30EMU_REPORT_H

#include <stdio.h>
#include "../soc/soc.h"
#include "../storage/sdcard.h"

typedef struct report report_t;

report_t *report_new(void);
void report_list(FILE *f);                       /* the figures there are */
bool report_expect(report_t *r, const char *what, char *err, size_t n);
void report_start(report_t *r, soc_t *s, const sdcard_t *cards);   /* the two: microSD, internal */
/* at the end: log each expectation; how many there are, and how many weren't met */
void report_judge(report_t *r, unsigned *all, unsigned *failed);
void report_timings(report_t *r);                /* --timing-report, to the log */
/* path "-": standard output. 0, or what is wrong */
const char *report_write(report_t *r, const char *path, const char *version, const char *image, int status);
void report_free(report_t *r);

#endif
