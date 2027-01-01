/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Save states: the whole machine (both cores, RAMs, devices, panel, DAC, cards and what the firmware wrote to them,
 * pending events) in one file, restored exactly: a run that loads a state continues bit for bit as the run that
 * saved it. A state belongs to one emulator build and one image (both checked). Host-side things (window, sound
 * device, WAV / trace files, input script) are not part of it.
 *
 * File: a header, then named chunks in a fixed order (name, size, bytes); a loader that meets another name or size
 * refuses the file. Each module serializes its own state: structs are written whole and, on load, their host
 * pointers and event callbacks are put back from the live object (ST_STRUCT's keep list).
 */
#ifndef AP30EMU_STATE_H
#define AP30EMU_STATE_H
#include <stddef.h>
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>

typedef struct st {
    FILE *f;
    bool load;
    bool err;
    bool changed;                                /* loading has started to overwrite the machine */
    char msg[256];
} st_t;

typedef struct { size_t off, size; } st_keep_t;
#define ST_KEEP(type, field) { offsetof(type, field), sizeof(((type *)0)->field) }

/* raw bytes as one named chunk */
void st_bytes(st_t *st, const char *name, void *p, size_t n);
/* a whole struct; on load the fields in `keep` keep their live values */
void st_struct(st_t *st, const char *name, void *obj, size_t n, const st_keep_t *keep, size_t nkeep);
#define ST_STRUCT(st, name, obj, ...) do {                                                       \
        static const st_keep_t st_keep_[] = { __VA_ARGS__ };                                   \
        st_struct(st, name, obj, sizeof *(obj), st_keep_, sizeof st_keep_ / sizeof st_keep_[0]); \
    } while (0)
void st_fail(st_t *st, const char *fmt, ...);

struct emu;
struct soc;
struct core;
struct board;
struct sdcard;
struct disk;

/* save / load the machine; 0 on success, else a message in err */
int state_save(struct emu *e, struct soc *s, struct disk *disks[2], const char *path, char *err, int errlen);
int state_load(struct emu *e, struct soc *s, struct disk *disks[2], const char *path, char *err, int errlen);

/* per-module parts (in the module's own file) */
void emu_state(st_t *st, struct emu *e);
unsigned emu_machine_events(void);
void emu_events_state(st_t *st, struct emu *e);
void cpu_state(st_t *st, struct core *c);
void soc_state(st_t *st, struct soc *s);
void accel_state(st_t *st);
void dmac_state(st_t *st);
void i2c_state(st_t *st);
void i2s_state(st_t *st);
void i2s0_state(st_t *st);
void sfc_state(st_t *st);
void mshc_state(st_t *st);
void mailbox_state(st_t *st);
void usbotg_state(st_t *st);
void vop_state(st_t *st);
void board_state(st_t *st, struct board *b);
struct panel;
void panel_state(st_t *st, struct panel *p);
void sdcard_state(st_t *st, struct sdcard *c);
void disk_state(st_t *st, struct disk *d);
#endif
