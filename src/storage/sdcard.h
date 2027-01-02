/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * SD memory card, physical layer spec 2.0 (simplified spec, public): 1/4-bit, default and high speed. Models what a
 * host sees on CMD/DAT: responses, the card state machine, data blocks. The microSD card is SDHC (block addressing);
 * the AP30's internal SD-NAND is a standard-capacity card (byte addressing) with the registers measured on a device
 * (sdcard_set_ap30_internal).
 */
#ifndef AP30EMU_SDCARD_H
#define AP30EMU_SDCARD_H

#include "disk.h"

enum { RESP_NONE, RESP_SHORT, RESP_LONG };
enum { DATA_NONE, DATA_READ, DATA_WRITE };
/* a torn sector after a power cut: the bytes received over the old contents, the old contents, or unreadable
 * (reads end without data, R1 bit 19 ERROR) until it is written again */
enum { SDCARD_TORN_MIX, SDCARD_TORN_OLD, SDCARD_TORN_ECC };

typedef struct sdcard {
    disk_t *disk;
    disk_t *other;                               /* the card lying next to the player (--second-microsd) */
    bool second;                                 /* that one is in: disk and other have changed places */
    char name[16];
    unsigned state;                              /* SD current_state: 0 idle .. 8 dis */
    bool app_cmd, ccs, hs, width4, selected, inactive;
    bool sdsc;                                   /* standard capacity: CSD 1.0, CCS 0, byte addressing */
    uint8_t cid_reg[16], csd_v1[16], scr_reg[8];
    uint16_t rca;
    uint32_t rca_seed;                           /* each CMD3 publishes a new RCA (SD spec 4.2.2) */
    unsigned acmd41_polls;                       /* the card reports busy for the first polls */
    uint64_t erase_from, erase_to;               /* CMD32 / 33 */
    uint8_t erase_step;                          /* 1 after CMD32, 2 after CMD33 */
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
    uint64_t access_ps[2];                       /* read access time of the first block: default / high speed mode */
    uint32_t access_clk;                         /* + this many card clocks (the SD spec's NSAC part) */
    /* the card's read buffer: it keeps the 4 KiB page of the last sector read, and a read command that starts in
     * that page takes buffer_ps instead of the access time (0 = no such buffer). A write empties it. */
    uint64_t buffer_ps;
#define SDCARD_PAGE 8                            /* sectors */
    uint64_t buffer_page;                        /* page number + 1, 0 = empty */
    /* the card loads its address table in parts of SDCARD_REGION and keeps the last few: a read command in a part that
     * isn't loaded takes region_ps more [fitted: MUNIX T38; that it is the address table is inferred]. After
     * wake_after without data the next read command takes wake_ps more, once [measured: T38, T42] */
#define SDCARD_REGION 4096                       /* sectors: 2 MiB [measured: reads 1 MiB apart, every second one slow] */
#define SDCARD_REGIONS 2                         /* kept [measured: MUNIX T42, reads at 1 to 8 places in turn: quick at 2, slow from 3 on] */
    uint64_t region_ps, wake_ps, wake_after;
    uint64_t place_ps;                           /* added to every read command: a slower area of the card */
    /* a read command that starts where something was once written takes written_ps more, and low_ps on top of it below the
     * first cluster (boot area, FAT) [measured: one card, in a computer's reader and over the player's USB] */
    uint64_t written_ps, low_ps;
    uint64_t again_ps;                           /* busy for so long after data: a read command that comes sooner waits [inferred: T38 reads 102 us
                                                  * after a pause and 125 without one, T42 with more work in between is never slowed] */
    uint64_t region[SDCARD_REGIONS];             /* number + 1, the last used first */
    uint64_t last_use;                           /* when data was last moved or programmed */
    bool buffer_hit;                             /* the read command in progress started in the buffer */
    /* programming after a write command's last block, D0 held low: busy_ps + busy_sector_ps for each sector, or long_ps:
     * every long_every-th write command (0 = never), or with a seed at random, once in long_every on average */
    uint64_t busy_ps, busy_sector_ps, long_ps;
    uint32_t long_every, long_seed;
    /* A flash that takes a write which doesn't go on where the last one in its 256 KiB block ended into a log, and
     * tidies the block up when the log is full: tidy_ps for that write, rest_ps more for the next one in the block
     * [measured: MUNIX T28; that it is a log is inferred]. tidy_after: single sectors the log takes, 0 = no such flash */
    uint64_t tidy_ps, rest_ps;
    uint32_t tidy_after;
#define SDCARD_BLOCK 512                         /* sectors */
#define SDCARD_LOGS 16                           /* blocks it keeps track of; the one unused longest is forgotten [assumed] */
    struct { uint64_t block, next, used; uint32_t log; bool rest; } logs[SDCARD_LOGS];   /* block: number + 1; log: thirds of a sector */
    uint64_t last_lba, last_n;                   /* the last write command: the same again costs no log */
    uint64_t pause_ps;                           /* the next write command takes this long, once (script `write_pause`) */
    uint64_t write_cmds;                         /* write commands that programmed something */
    /* the last write command's sectors and when they are programmed: CMD0 or a power-off before that may destroy them */
    uint64_t prog_lba, prog_n, prog_end;
    bool abort_lose;                             /* and it does: they can't be read until written again (--sd-write-abort lose) */
    /* power cut (--power-cut): after cut_at bytes of write data (0 = none) the card loses power: the sector in
     * progress keeps the bytes it received over its old contents, everything after is lost; then on_cut runs */
    uint64_t bytes_in, cut_at;
    bool dead;
    bool hung;                                   /* answers nothing though inserted (input script `microsd hang`) */
    bool restarted;                              /* back from that as after power-up, and the host hasn't sent CMD0 since */
    unsigned bad_crc, no_start;                  /* so many of the next read blocks arrive damaged / without a start bit
                                                  * (input script `microsd bad_crc`, `microsd no_start`) */
    uint8_t torn_mode;                           /* SDCARD_TORN_*: what the sector in progress holds after a cut */
    bool ecc_fail;                               /* the last block load hit an unreadable sector */
    unsigned nbad;
#define SDCARD_BAD 256
    uint64_t bad[SDCARD_BAD];                    /* sectors that read back as uncorrectable: torn (SDCARD_TORN_ECC), or a script's */
    unsigned bad_next;                           /* so many of the next sectors read turn out to be such */
    unsigned read_fails;                         /* so many of the next attempts to read a sector fail, then it works again */
    unsigned write_fails;                        /* so many of the next sectors written are lost: the data is taken, R1 bit 19 follows */
    bool read_only;                              /* the card protects itself for good: writes are lost, R1 bit 26, CSD bit 13 */
    uint64_t lost, lost_lba;                     /* sectors lost that way, and the last one */
    void (*on_cut)(void *ctx, struct sdcard *c, bool torn);
    /* each sector written (--write-log) */
    void (*on_write)(void *ctx, struct sdcard *c, uint64_t lba);
    void *cb_ctx;
} sdcard_t;

void sdcard_init(sdcard_t *c, const char *name, disk_t *d);
void sdcard_power_cycle(sdcard_t *c);
/* put the other card in the slot's place, with its own serial number; only while no card is inserted */
void sdcard_swap(sdcard_t *c);
/* one of these sectors cannot be read (torn by a power cut, SDCARD_TORN_ECC) */
bool sdcard_unreadable(const sdcard_t *c, uint64_t lba, uint64_t n);
/* sectors `lba` to `last` can't be read until they are written again; false = no room for so many */
bool sdcard_spoil(sdcard_t *c, uint64_t lba, uint64_t last);
/* the card stops answering (no response, no data, no CRC status) or comes back as after power-up */
void sdcard_hang(sdcard_t *c, bool on);
/* the AP30's internal chip as measured (MUNIX M6a): SD 2.0 standard capacity, byte addressing */
void sdcard_set_ap30_internal(sdcard_t *c);
/* a command on CMD; returns RESP_*; *busy = R1b; the data direction the command starts (DATA_*) */
int sdcard_cmd(sdcard_t *c, unsigned idx, uint32_t arg, uint32_t resp[4], bool *busy, int *data_dir);
/* data phase, one byte at a time per direction (the host moves 4-byte words); false = no data */
bool sdcard_read_byte(sdcard_t *c, uint8_t *b);
bool sdcard_write_byte(sdcard_t *c, uint8_t b);
/* the host ended the data phase (block count reached / stop command) */
void sdcard_data_end(sdcard_t *c);
/* how long the card programs after the write command that just ended; how: 0 the usual time, 1 one of its own pauses, 2 a script's */
/* a read command starts at lba now: what the address table and waking up add to its access time */
uint64_t sdcard_written_ps(sdcard_t *c, bool *written, bool *low);
uint64_t sdcard_read_more_ps(sdcard_t *c, uint64_t now, bool *region, bool *wake);
uint64_t sdcard_prog_ps(sdcard_t *c, int *how);
/* the card's busy phase after a write / erase ended (DAT0 high again): prg -> tran */
void sdcard_prog_done(sdcard_t *c);

#endif
