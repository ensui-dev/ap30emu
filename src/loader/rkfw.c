/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
#include <stdio.h>
#include <string.h>
#include "rkfw.h"

static uint32_t rd32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }
static unsigned bcd(unsigned v) { return ((v >> 12) & 15) * 1000 + ((v >> 8) & 15) * 100 + ((v >> 4) & 15) * 10 + (v & 15); }

int rkfw_parse(rkfw_t *f, const uint8_t *img, size_t size, char *err, size_t errlen)
{
    memset(f, 0, sizeof *f);
    f->img = img;
    f->size = size;
    if (size < 0x200 || memcmp(img + 0x1F8, "RKnanoFW", 8)) {
        snprintf(err, errlen, "not an RKnanoFW image (no magic at 0x1F8)");
        return -1;
    }
    f->header_size = rd32(img + 0x1F4);
    if ((size_t)f->header_size + 0x200 > size || memcmp(img, img + f->header_size, 0x200)) {
        snprintf(err, errlen, "header copy at 0x%x missing or different (the loader would reject this image)",
                 f->header_size);
        return -1;
    }
    memcpy(f->vendor, img + 0x10, 32);
    memcpy(f->model, img + 0x30, 32);
    f->year = bcd(rd16(img));
    f->day = bcd(img[2]);
    f->month = bcd(img[3]);
    f->major = bcd(rd16(img + 4));
    f->minor = bcd(rd16(img + 6));
    f->rev = bcd(rd16(img + 8));
    uint32_t nstage = rd32(img + 0x50);
    if (nstage < 4) {
        snprintf(err, errlen, "image has %u stages, the code stage (stage 3) is missing", nstage);
        return -1;
    }
    f->stage3_off = rd32(img + 0x6C);
    f->stage3_size = rd32(img + 0x70);
    if ((size_t)f->stage3_off + f->stage3_size > size || f->stage3_size < 8) {
        snprintf(err, errlen, "code stage outside the file");
        return -1;
    }
    const uint8_t *st = img + f->stage3_off;
    f->base = rd32(st);
    f->nsections = rd32(st + 4);
    if ((uint64_t)f->nsections * 32 + 8 > f->stage3_size) {
        snprintf(err, errlen, "section table (%u entries) larger than the code stage", f->nsections);
        return -1;
    }
    f->sections = st + 8;
    return 0;
}

void rkfw_section(const rkfw_t *f, unsigned i, rkfw_section_t *s)
{
    const uint8_t *p = f->sections + 32u * i;
    s->code_va = rd32(p); s->code_pa = rd32(p + 4); s->code_sz = rd32(p + 8);
    s->data_va = rd32(p + 12); s->data_pa = rd32(p + 16); s->data_sz = rd32(p + 20);
    s->bss_pa = rd32(p + 24); s->bss_sz = rd32(p + 28);
}

const uint8_t *rkfw_va(const rkfw_t *f, uint32_t va, uint32_t len)
{
    if (va < f->base) return 0;
    uint64_t off = (uint64_t)va - f->base;
    if (off + len > f->stage3_size) return 0;
    return f->img + f->stage3_off + off;
}
