/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include "state.h"
#include "emu_int.h"
#include "soc/soc.h"
#include "board/board.h"
#include "storage/disk.h"
#include "storage/sdcard.h"
#include "usb/host.h"
#include "util/compat.h"

#define STATE_MAGIC   "AP30EMU-STATE\0\0"
#define STATE_FORMAT  26u

void st_fail(st_t *st, const char *fmt, ...)
{
    if (st->err) return;
    st->err = true;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(st->msg, sizeof st->msg, fmt, ap);
    va_end(ap);
}

/* a chunk: 24-byte name, 8-byte size, the bytes */
static bool chunk_head(st_t *st, const char *name, uint64_t n)
{
    char nm[24] = { 0 };
    snprintf(nm, sizeof nm, "%s", name);
    if (!st->load) {
        if (fwrite(nm, 1, sizeof nm, st->f) != sizeof nm || fwrite(&n, sizeof n, 1, st->f) != 1)
            st_fail(st, "write failed");
        return !st->err;
    }
    char got[24];
    uint64_t gn;
    if (fread(got, 1, sizeof got, st->f) != sizeof got || fread(&gn, sizeof gn, 1, st->f) != 1) {
        st_fail(st, "truncated at '%s'", name);
        return false;
    }
    if (memcmp(got, nm, sizeof nm) || gn != n) {
        got[sizeof got - 1] = 0;
        st_fail(st, "'%s' (%llu bytes) where '%s' (%llu) was expected: a state from another emulator build",
                got, (unsigned long long)gn, name, (unsigned long long)n);
        return false;
    }
    return true;
}

void st_bytes(st_t *st, const char *name, void *p, size_t n)
{
    if (st->err || !chunk_head(st, name, n)) return;
    size_t r = st->load ? fread(p, 1, n, st->f) : fwrite(p, 1, n, st->f);
    if (r != n) st_fail(st, "%s '%s' failed", st->load ? "reading" : "writing", name);
}

void st_struct(st_t *st, const char *name, void *obj, size_t n, const st_keep_t *keep, size_t nkeep)
{
    if (!st->load) { st_bytes(st, name, obj, n); return; }
    uint8_t *tmp = malloc(n), *live = obj;
    if (!tmp) { st_fail(st, "out of memory"); return; }
    st_bytes(st, name, tmp, n);
    if (!st->err) {
        for (size_t k = 0; k < nkeep; k++)          /* pointers and callbacks stay as they are in this process */
            memcpy(tmp + keep[k].off, live + keep[k].off, keep[k].size);
        memcpy(obj, tmp, n);
    }
    free(tmp);
}

static void ram_state(st_t *st, ram_t *r)
{
    st_bytes(st, r->name, r->data, r->size);
    struct { bool powered, lost; uint8_t wait; bool unclocked; uint32_t gated_banks; } v =
        { r->powered, r->lost, r->wait, r->unclocked, r->gated_banks };
    st_bytes(st, "ram flags", &v, sizeof v);
    if (st->load && !st->err) {
        r->powered = v.powered; r->lost = v.lost; r->wait = v.wait; r->unclocked = v.unclocked;
        r->gated_banks = v.gated_banks;
    }
    /* saving and loading both start the code caches cold, so the run that saved and the run that loads continue
     * identically (warm caches and the JIT end a step at another instruction boundary; time stays exact) */
    ram_code_reset(r);
}

/* identifies the build (struct layouts) and the image the state belongs to */
static void header(st_t *st, emu_t *e, soc_t *s)
{
    struct {
        char magic[16];
        uint32_t format, sz_core, sz_soc, sz_emu;
        uint64_t image_hash;
    } h = { STATE_MAGIC, STATE_FORMAT, sizeof(core_t), sizeof(soc_t), sizeof(emu_t), 0xcbf29ce484222325ull };
    for (size_t i = 0; i < s->image_size; i++) { h.image_hash ^= s->image[i]; h.image_hash *= 0x100000001b3ull; }
    (void)e;
    if (!st->load) { st_bytes(st, "header", &h, sizeof h); return; }
    __typeof__(h) g;
    st_bytes(st, "header", &g, sizeof g);
    if (st->err) { st->err = false; st_fail(st, "not an ap30emu state file, or from another build"); return; }
    if (memcmp(g.magic, h.magic, sizeof h.magic)) st_fail(st, "not an ap30emu state file");
    else if (g.format != h.format || g.sz_core != h.sz_core || g.sz_soc != h.sz_soc || g.sz_emu != h.sz_emu)
        st_fail(st, "saved by another emulator build");
    else if (g.image_hash != h.image_hash) st_fail(st, "saved with another firmware image");
}

static disk_t *second_disk(const soc_t *s)       /* --second-microsd, wherever it is now */
{
    const sdcard_t *c = s->card[0];
    return !c ? 0 : c->second ? c->disk : c->other;
}

/* everything a state must match in this run, checked before anything is changed */
static void compat(st_t *st, soc_t *s, disk_t *disks[2])
{
    struct { uint8_t card[2], disk[2]; uint64_t disk_id[3]; uint32_t nstubs, nevents, usb; } c = { { 0 }, { 0 }, { 0 }, 0, 0, 0 };
    for (int k = 0; k < 2; k++) {
        c.card[k] = s->card[k] != 0;
        c.disk[k] = disks[k] != 0;
        c.disk_id[k] = disks[k] ? disk_base_id(disks[k]) : 0;
    }
    c.disk_id[2] = second_disk(s) ? disk_base_id(second_disk(s)) : 0;
    c.nstubs = s->nstubs;
    c.nevents = emu_machine_events();
    c.usb = (uint32_t)usbhost_mode();
    if (!st->load) { st_bytes(st, "compat", &c, sizeof c); return; }
    __typeof__(c) g;
    st_bytes(st, "compat", &g, sizeof g);
    if (st->err) return;
    static const char *const usb[] = { "--usb charger", "--usb pc", "--usbip" };
    if (g.usb != c.usb)
        st_fail(st, "saved with %s, this run has %s", g.usb < 3 ? usb[g.usb] : "another USB setting", usb[c.usb]);
    else if (memcmp(g.card, c.card, 2) || memcmp(g.disk, c.disk, 2))
        st_fail(st, "saved with other cards (--microsd / --sd / --sd-dir / --emmc / --internal-dir)");
    else if (g.disk_id[0] != c.disk_id[0])
        st_fail(st, "saved with another microSD (other card image or folder contents)");
    else if (g.disk_id[2] != c.disk_id[2])
        st_fail(st, "saved with another second microSD (--second-microsd)");
    else if (g.disk_id[1] != c.disk_id[1])
        st_fail(st, "saved with another internal flash (other image or dump)");
    else if (g.nstubs != c.nstubs || g.nevents != c.nevents)
        st_fail(st, "saved by another emulator build");
}

static void machine(st_t *st, emu_t *e, soc_t *s, disk_t *disks[2])
{
    header(st, e, s);
    compat(st, s, disks);
    st->changed = st->load && !st->err;
    uint64_t tm[TM_COUNT];                       /* the timings it was saved with; this run's stay in force */
    memcpy(tm, e->tm, sizeof tm);
    st_bytes(st, "timings", tm, sizeof tm);
    if (st->load && !st->err && memcmp(tm, e->tm, sizeof tm)) {
        emu_log(e, LOG_WARN, "state: saved with other timings, it continues with this run's");
        timing_log(e, tm, "now");
    }
    emu_state(st, e);
    for (int k = 0; k < 2; k++) cpu_state(st, &e->core[k]);
    ram_t *rams[] = { s->rom, s->sysram0, s->sysram1, s->pmusram, s->highram0, s->highram1 };
    for (size_t k = 0; k < sizeof rams / sizeof rams[0]; k++) ram_state(st, rams[k]);
    soc_state(st, s);
    accel_state(st);
    dmac_state(st);
    i2c_state(st);
    i2s_state(st);
    i2s0_state(st);
    sfc_state(st);
    mshc_state(st);
    mailbox_state(st);
    usbotg_state(st);
    vop_state(st);
    board_state(st, s->board);
    for (int k = 0; k < 2; k++) {
        bool have = s->card[k] != 0;
        st_bytes(st, "card present", &have, sizeof have);
        if (have != (s->card[k] != 0)) st_fail(st, "saved with a different set of cards (--microsd / --sd)");
        if (s->card[k]) sdcard_state(st, s->card[k]);
        if (disks[k]) disk_state(st, disks[k]);
    }
    if (second_disk(s)) disk_state(st, second_disk(s));
    usbhost_state(st);                           /* after the board: a USB/IP export plugs in again if VBUS is on */
    if (st->load) timing_apply(e);
    emu_events_state(st, e);                     /* last: the modules' events are restored by now */
}

int state_save(emu_t *e, soc_t *s, disk_t *disks[2], const char *path, char *err, int errlen)
{
    char tmp[4200];
    snprintf(tmp, sizeof tmp, "%s.tmp", path);
    st_t st = { .f = fopen(tmp, "wb"), .load = false };
    if (!st.f) { snprintf(err, (size_t)errlen, "%s: cannot write", tmp); return -1; }
    machine(&st, e, s, disks);
    if (fclose(st.f) && !st.err) st_fail(&st, "write failed");
    if (!st.err && compat_rename_replace(tmp, path)) st_fail(&st, "cannot rename to %s", path);
    if (st.err) { snprintf(err, (size_t)errlen, "%s: %s", path, st.msg); remove(tmp); return -1; }
    return 0;
}

int state_load(emu_t *e, soc_t *s, disk_t *disks[2], const char *path, char *err, int errlen)
{
    st_t st = { .f = fopen(path, "rb"), .load = true };
    if (!st.f) { snprintf(err, (size_t)errlen, "%s: cannot open", path); return -1; }
    machine(&st, e, s, disks);
    fclose(st.f);
    if (st.err) {                                /* after the compatibility checks only a damaged file fails */
        snprintf(err, (size_t)errlen, "%s: %s%s", path, st.msg,
                 st.changed ? " (the machine is in an undefined state now)" : "");
        return -1;
    }
    return 0;
}
