/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * RKnanoFW container and code-stage (stage3) parsing, as the boot loader
 * checks it: magic "RKnanoFW" at 0x1F8, image size at 0x1F4, and a copy of the
 * 0x200-byte header at that size. No CRC is checked (the loader does not).
 * Layout: hidizs-ap30-docs formats/rknanofw_container.md and stage3_sections.md.
 */
#ifndef AP30EMU_RKFW_H
#define AP30EMU_RKFW_H

#include <stddef.h>
#include <stdint.h>

typedef struct rkfw_section {
    uint32_t code_va, code_pa, code_sz, data_va, data_pa, data_sz, bss_pa, bss_sz;
} rkfw_section_t;

typedef struct rkfw {
    const uint8_t *img;
    size_t size;
    uint32_t header_size;                        /* header.size: offset of the header copy */
    uint32_t stage3_off, stage3_size;            /* stage[3] blob in the file */
    uint32_t base;                               /* stage3 load base (file va origin) */
    uint32_t nsections;
    const uint8_t *sections;                     /* nsections x 8 u32 */
    char vendor[33], model[33];
    unsigned year, month, day, major, minor, rev;
} rkfw_t;

/* 0 on success, else a message in err */
int rkfw_parse(rkfw_t *f, const uint8_t *img, size_t size, char *err, size_t errlen);
void rkfw_section(const rkfw_t *f, unsigned i, rkfw_section_t *s);
/* file pointer for a stage3 virtual address range, NULL if outside the blob */
const uint8_t *rkfw_va(const rkfw_t *f, uint32_t va, uint32_t len);

#endif
