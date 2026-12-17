/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * SD memory card, physical layer spec 2.0 (simplified spec, public): SDHC,
 * block-addressed, 1/4-bit, default and high speed. Models what a host sees on
 * CMD/DAT: responses, the card state machine, data blocks. Used for the AP30's
 * internal SD-NAND and for the microSD card.
 */
#ifndef AP30EMU_SDCARD_H
#define AP30EMU_SDCARD_H

#include "disk.h"

enum { RESP_NONE, RESP_SHORT, RESP_LONG };
enum { DATA_NONE, DATA_READ, DATA_WRITE };

typedef struct sdcard {
    disk_t *disk;
    char name[16];
    unsigned state;                              /* SD current_state: 0 idle .. 8 dis */
    bool app_cmd, ccs, hs, width4, selected, inactive;
    uint16_t rca;
    uint32_t rca_seed;                           /* each CMD3 publishes a new RCA (SD spec 4.2.2) */
    unsigned acmd41_polls;                       /* the card reports busy for the first polls */
    uint32_t status_err;                         /* error bits for the next R1 */
    /* current data transfer */
    int data_dir;
    uint64_t lba;
    bool multi;
    uint8_t blk[512];
    unsigned blk_len, blk_pos;
    uint64_t blocks_done;
    unsigned ext_len;                            /* non-block data (SCR, switch status): bytes */
    uint64_t reads, writes;                      /* sectors, for the exit report */
    uint64_t block_gap_ps;                       /* card-side pause before each further block of a multi-block read */
} sdcard_t;

void sdcard_init(sdcard_t *c, const char *name, disk_t *d);
void sdcard_power_cycle(sdcard_t *c);
/* a command on CMD; returns RESP_*; *busy = R1b; the data direction the command starts (DATA_*) */
int sdcard_cmd(sdcard_t *c, unsigned idx, uint32_t arg, uint32_t resp[4], bool *busy, int *data_dir);
/* data phase, one byte at a time per direction (the host moves 4-byte words); false = no data */
bool sdcard_read_byte(sdcard_t *c, uint8_t *b);
bool sdcard_write_byte(sdcard_t *c, uint8_t b);
/* the host ended the data phase (block count reached / stop command) */
void sdcard_data_end(sdcard_t *c);

#endif
