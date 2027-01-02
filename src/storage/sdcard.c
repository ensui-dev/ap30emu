/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
#include <string.h>
#include "sdcard.h"
#include "../state.h"

enum { ST_IDLE, ST_READY, ST_IDENT, ST_STBY, ST_TRAN, ST_DATA, ST_RCV, ST_PRG, ST_DIS };
#define R1_ILLEGAL_COMMAND  (1u << 22)
#define R1_ADDRESS_ERROR    (1u << 30)
#define R1_OUT_OF_RANGE     (1u << 31)
#define R1_APP_CMD          (1u << 5)
#define R1_READY_FOR_DATA   (1u << 8)
#define R1_ERROR            (1u << 19)
#define R1_WP_VIOLATION     (1u << 26)
#define R1_ERASE_PARAM      (1u << 27)
#define R1_ERASE_SEQ_ERROR  (1u << 28)
#define R1_WP_ERASE_SKIP    (1u << 15)
#define R1_ERASE_RESET      (1u << 13)

void sdcard_init(sdcard_t *c, const char *name, disk_t *d)
{
    memset(c, 0, sizeof *c);
    c->disk = d;
    snprintf(c->name, sizeof c->name, "%s", name);
    c->rca_seed = 0x9E3779B9u;
    for (const char *p = name; *p; p++) c->rca_seed = c->rca_seed * 31 + (uint8_t)*p;
    static const uint8_t cid0[16] = { 0x00, 'E', 'M', 'A', 'P', '3', '0', 'E', 0x10, 0x12, 0x34, 0x56, 0x78, 0x01, 0x9A, 0 };
    static const uint8_t scr0[8] = { 0x02, 0x35, 0x80, 0, 0, 0, 0, 0 };   /* SD 2.0, bus widths 1 and 4 */
    memcpy(c->cid_reg, cid0, 16);
    memcpy(c->scr_reg, scr0, 8);
    sdcard_power_cycle(c);
}

static void swap_disks(sdcard_t *c)
{
    disk_t *d = c->disk;
    c->disk = c->other;
    c->other = d;
}

void sdcard_swap(sdcard_t *c)
{
    if (!c->other) return;
    swap_disks(c);
    c->second = !c->second;
    c->cid_reg[12] ^= 1;                         /* the serial number's last byte */
    c->rca_seed ^= 0x5bd1e995u;
    memset(c->region, 0, sizeof c->region);
    c->buffer_page = 0;
    c->nbad = 0;
    c->read_only = false;
}

/* MUNIX M6a on an AP30 (munix tests/results/2026-11-30-m6a-ap30.toml; AP30 storage.md § Internal storage): OCR
 * 0x80FF8000 (CCS 0), CSD 007F0032 535A80EF EEBBFF9F 168000BF (structure 1.0, READ_BL_LEN 10, C_SIZE 959,
 * C_SIZE_MULT 7: 983 040 sectors), CID MID 0xC8 OID 0x55AA PNM "APPSD" PRV 0xC8 MDT 0xA55 (the unit's serial number
 * is not copied: PSN 0 here), SCR 02A50000 00000000. */
void sdcard_set_ap30_internal(sdcard_t *c)
{
    static const uint8_t cid1[16] = { 0xC8, 0x55, 0xAA, 'A', 'P', 'P', 'S', 'D', 0xC8, 0, 0, 0, 0, 0xAA, 0x55, 0 };
    static const uint8_t csd1[16] = { 0x00, 0x7F, 0x00, 0x32, 0x53, 0x5A, 0x80, 0xEF,
                                      0xEE, 0xBB, 0xFF, 0x9F, 0x16, 0x80, 0x00, 0 };
    static const uint8_t scr1[8] = { 0x02, 0xA5, 0, 0, 0, 0, 0, 0 };
    c->sdsc = true;
    memcpy(c->cid_reg, cid1, 16);
    memcpy(c->csd_v1, csd1, 16);
    memcpy(c->scr_reg, scr1, 8);
}

void sdcard_power_cycle(sdcard_t *c)
{
    c->state = ST_IDLE;
    c->app_cmd = c->ccs = c->hs = c->width4 = c->selected = c->inactive = false;
    c->rca = 0;
    c->acmd41_polls = 0;
    c->erase_step = 0;
    c->status_err = 0;
    c->data_dir = DATA_NONE;
    c->buffer_page = 0;
    c->buffer_hit = false;
    memset(c->region, 0, sizeof c->region);
    c->restarted = false;
    c->dead = c->ecc_fail = false;               /* torn sectors stay unreadable until written */
}

void sdcard_hang(sdcard_t *c, bool on)
{
    if (c->hung == on) return;
    c->hung = on;
    if (on) return;
    sdcard_power_cycle(c);
    c->restarted = true;
}

static uint32_t r1(sdcard_t *c)
{
    /* READY_FOR_DATA is clear while the card programs (state prg, DAT0 busy) */
    uint32_t v = c->status_err | ((uint32_t)c->state << 9) | (c->state == ST_PRG ? 0 : R1_READY_FOR_DATA) |
                 (c->app_cmd ? R1_APP_CMD : 0);
    c->status_err = 0;
    return v;
}

/* 128-bit register into RESP0..3 (RESP3 = bits 127:96), CRC7 + end bit in bits 7:0 */
static uint8_t crc7(const uint8_t *p, unsigned n)
{
    uint8_t crc = 0;
    for (unsigned i = 0; i < n; i++)
        for (int b = 7; b >= 0; b--) {
            unsigned bit = ((p[i] >> b) & 1) ^ ((crc >> 6) & 1);
            crc = (uint8_t)((crc << 1) & 0x7F);
            if (bit) crc ^= 0x09;
        }
    return crc;
}

static void long_resp(uint8_t reg[16], uint32_t resp[4])
{
    reg[15] = (uint8_t)(crc7(reg, 15) << 1 | 1);
    for (int w = 0; w < 4; w++) {
        const uint8_t *p = reg + 12 - 4 * w;
        resp[w] = (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
    }
}

static void set_bits(uint8_t reg[16], unsigned hi, unsigned lo, uint32_t v)
{
    for (unsigned b = lo; b <= hi; b++) {
        unsigned byte = 15 - b / 8, bit = b % 8;
        if ((v >> (b - lo)) & 1) reg[byte] |= (uint8_t)(1u << bit);
        else reg[byte] &= (uint8_t)~(1u << bit);
    }
}

static void cid(sdcard_t *c, uint32_t resp[4])
{
    uint8_t r[16];
    memcpy(r, c->cid_reg, 16);
    long_resp(r, resp);
}

static void csd(sdcard_t *c, uint32_t resp[4])
{
    uint8_t r[16] = { 0 };
    if (c->sdsc) {                               /* CSD 1.0: capacity = (C_SIZE + 1) x 2^(C_SIZE_MULT + 2) x 2^READ_BL_LEN */
        memcpy(r, c->csd_v1, 16);
        set_bits(r, 73, 62, (uint32_t)(disk_sectors(c->disk) / 1024) - 1);   /* READ_BL_LEN 10, C_SIZE_MULT 7 */
        set_bits(r, 103, 96, c->hs ? 0x5A : 0x32);
        if (c->read_only) set_bits(r, 13, 13, 1);
        long_resp(r, resp);
        return;
    }
    uint32_t c_size = (uint32_t)(disk_sectors(c->disk) / 1024) - 1;
    set_bits(r, 127, 126, 1);                    /* CSD version 2.0 */
    set_bits(r, 119, 112, 0x0E);                 /* TAAC 1 ms */
    set_bits(r, 103, 96, c->hs ? 0x5A : 0x32);   /* TRAN_SPEED 50 / 25 MHz */
    set_bits(r, 95, 84, 0x5B5);                  /* CCC */
    set_bits(r, 83, 80, 9);                      /* READ_BL_LEN 512 */
    set_bits(r, 69, 48, c_size);
    set_bits(r, 46, 46, 1);                      /* ERASE_BLK_EN */
    set_bits(r, 45, 39, 0x7F);                   /* SECTOR_SIZE */
    set_bits(r, 28, 26, 2);                      /* R2W_FACTOR */
    set_bits(r, 25, 22, 9);                      /* WRITE_BL_LEN 512 */
    if (c->read_only) set_bits(r, 13, 13, 1);    /* PERM_WRITE_PROTECT */
    long_resp(r, resp);
}

static void start_ext(sdcard_t *c, const uint8_t *data, unsigned len)
{
    memcpy(c->blk, data, len);
    c->blk_len = len;
    c->blk_pos = 0;
    c->ext_len = len;
    c->buffer_hit = false;
    c->data_dir = DATA_READ;
    c->state = ST_DATA;
}

static int bad_index(const sdcard_t *c, uint64_t lba)
{
    for (unsigned i = 0; i < c->nbad; i++) if (c->bad[i] == lba) return (int)i;
    return -1;
}

bool sdcard_unreadable(const sdcard_t *c, uint64_t lba, uint64_t n)
{
    for (unsigned i = 0; i < c->nbad; i++) if (c->bad[i] >= lba && c->bad[i] - lba < n) return true;
    return false;
}

bool sdcard_spoil(sdcard_t *c, uint64_t lba, uint64_t last)
{
    for (; lba <= last; lba++) {
        if (bad_index(c, lba) >= 0) continue;
        if (c->nbad == SDCARD_BAD) return false;
        c->bad[c->nbad++] = lba;
    }
    return true;
}

static bool load_block(sdcard_t *c)
{
    if (c->lba >= disk_sectors(c->disk)) {
        c->status_err |= R1_OUT_OF_RANGE;
        return false;
    }
    c->ecc_fail = false;
    if (c->bad_next) {
        c->bad_next--;
        (void)sdcard_spoil(c, c->lba, c->lba);
    }
    bool passing = c->read_fails > 0;
    if (passing) c->read_fails--;
    if (passing || bad_index(c, c->lba) >= 0) {  /* uncorrectable: no data, the error in the next R1 */
        c->ecc_fail = true;
        c->status_err |= R1_ERROR;
        c->blk_len = c->blk_pos = 0;
        return false;
    }
    disk_read(c->disk, c->lba, c->blk, 1);
    c->reads++;
    c->buffer_page = c->lba / SDCARD_PAGE + 1;
    c->blk_len = 512;
    c->blk_pos = 0;
    return true;
}

int sdcard_cmd(sdcard_t *c, unsigned idx, uint32_t arg, uint32_t resp[4], bool *busy, int *data_dir)
{
    *busy = false;
    *data_dir = DATA_NONE;
    memset(resp, 0, 16);
    if (c->inactive || c->hung) return RESP_NONE;
    bool acmd = c->app_cmd;
    c->app_cmd = false;
    if (c->erase_step && idx != 13 && (acmd || (idx != 32 && idx != 33 && idx != 38))) {   /* another command between: start again */
        c->erase_step = 0;
        c->status_err |= R1_ERASE_RESET;
    }
    if (acmd) {
        switch (idx) {
        case 6:                                  /* SET_BUS_WIDTH */
            if (c->state != ST_TRAN) break;
            c->width4 = (arg & 3) == 2;
            c->app_cmd = true; resp[0] = r1(c); c->app_cmd = false;
            return RESP_SHORT;
        case 13: {                               /* SD_STATUS */
            if (c->state != ST_TRAN) break;
            c->app_cmd = true; resp[0] = r1(c); c->app_cmd = false;
            uint8_t st[64] = { 0 };
            st[0] = c->width4 ? 0x80 : 0x00;
            st[8] = 2;                           /* speed class 4 */
            start_ext(c, st, 64);
            *data_dir = DATA_READ;
            return RESP_SHORT;
        }
        case 22: case 23: case 42:               /* NUM_WR_BLOCKS / SET_WR_BLK_ERASE_COUNT / SET_CLR_CARD_DETECT */
            if (c->state != ST_TRAN) break;
            c->app_cmd = true; resp[0] = r1(c); c->app_cmd = false;
            return RESP_SHORT;
        case 41:                                 /* SD_SEND_OP_COND */
            if (c->state != ST_IDLE && c->state != ST_READY) break;
            if ((arg & 0x00FF8000) == 0 && arg != 0) { c->inactive = true; return RESP_NONE; }
            if (arg == 0) { resp[0] = 0x00FF8000; return RESP_SHORT; }   /* inquiry */
            if (++c->acmd41_polls < 3 || (!c->sdsc && !(arg & (1u << 30)))) {   /* SDHC needs HCS; else stays busy */
                resp[0] = 0x00FF8000;
                return RESP_SHORT;
            }
            c->ccs = !c->sdsc;                   /* a standard-capacity card answers CCS 0 whatever the host offers */
            c->state = ST_READY;
            resp[0] = 0x80000000u | (c->ccs ? 0x40000000u : 0) | 0x00FF8000u;
            return RESP_SHORT;
        case 51: {                               /* SEND_SCR */
            if (c->state != ST_TRAN) break;
            c->app_cmd = true; resp[0] = r1(c); c->app_cmd = false;
            start_ext(c, c->scr_reg, 8);
            *data_dir = DATA_READ;
            return RESP_SHORT;
        }
        default: break;
        }
        /* not an application command: handled as the plain command of the same number below */
    }
    switch (idx) {
    case 0:
        sdcard_power_cycle(c);
        return RESP_NONE;
    case 2:
        if (c->state != ST_READY) break;
        c->state = ST_IDENT;
        cid(c, resp);
        return RESP_LONG;
    case 3:
        if (c->state != ST_IDENT && c->state != ST_STBY) break;
        do {                                     /* a new, non-zero RCA each time */
            c->rca_seed = c->rca_seed * 1103515245u + 12345u;
            c->rca = (uint16_t)(c->rca_seed >> 16);
        } while (!c->rca);
        c->state = ST_STBY;
        resp[0] = (uint32_t)c->rca << 16 | (c->state << 9) | R1_READY_FOR_DATA;
        return RESP_SHORT;
    case 6: {                                    /* SWITCH_FUNC */
        if (c->state != ST_TRAN) break;
        resp[0] = r1(c);
        unsigned fn = arg & 0xF;
        uint8_t st[64] = { 0 };
        st[1] = 0x64;                            /* 100 mA */
        st[12] = 0x80; st[13] = 0x03;            /* group 1 supports 0 (default) and 1 (high speed) */
        st[16] = (uint8_t)(fn <= 1 ? fn : 0xF);
        if (fn == 0xF) st[16] = c->hs ? 1 : 0;   /* no change: report the current one */
        if ((arg & 0x80000000u) && fn <= 1) c->hs = fn == 1;
        start_ext(c, st, 64);
        *data_dir = DATA_READ;
        return RESP_SHORT;
    }
    case 7:                                      /* SELECT / DESELECT */
        if ((arg >> 16) == c->rca && c->rca && (c->state == ST_STBY || c->state == ST_DIS)) {
            resp[0] = r1(c);
            c->state = ST_TRAN;
            *busy = true;
            return RESP_SHORT;
        }
        if ((arg >> 16) != c->rca && (c->state == ST_TRAN || c->state == ST_DATA)) c->state = ST_STBY;
        return RESP_NONE;
    case 8:                                      /* SEND_IF_COND */
        if (c->state != ST_IDLE) break;
        if (((arg >> 8) & 0xF) != 1) return RESP_NONE;
        resp[0] = arg & 0xFFF;
        return RESP_SHORT;
    case 9: case 10:
        if (c->state != ST_STBY || (arg >> 16) != c->rca) break;
        if (idx == 9) csd(c, resp); else cid(c, resp);
        return RESP_LONG;
    case 12:                                     /* STOP_TRANSMISSION */
        if (c->state != ST_DATA && c->state != ST_RCV) { c->status_err |= R1_ILLEGAL_COMMAND; break; }
        resp[0] = r1(c);
        {
            bool wr = c->state == ST_RCV;
            sdcard_data_end(c);
            if (wr) c->state = ST_PRG;           /* the received blocks are programmed: busy, then tran */
            *busy = wr;                          /* a stopped read has nothing to program: no busy */
        }
        return RESP_SHORT;
    case 13:
        if ((arg >> 16) != c->rca) break;
        resp[0] = r1(c);
        return RESP_SHORT;
    case 15:
        c->inactive = true;
        return RESP_NONE;
    case 16:
        if (c->state != ST_TRAN) break;
        resp[0] = r1(c);
        return RESP_SHORT;
    case 17: case 18:
        if (c->state != ST_TRAN) break;
        c->lba = c->ccs ? arg : arg / 512;
        if (c->lba >= disk_sectors(c->disk)) { c->status_err |= R1_OUT_OF_RANGE | R1_ADDRESS_ERROR; resp[0] = r1(c); return RESP_SHORT; }
        c->multi = idx == 18;
        c->blocks_done = 0;
        c->ext_len = 0;
        c->buffer_hit = c->buffer_ps && c->buffer_page == c->lba / SDCARD_PAGE + 1;
        load_block(c);                           /* an unreadable first block: R1 bit 19 in this response */
        resp[0] = r1(c);
        c->data_dir = DATA_READ;
        /* one unreadable block: the card is done with a CMD17 and takes the next command, however long the host still
         * waits for the data [assumption: not measured]; a CMD18 stays in the data state until CMD12 */
        c->state = c->ecc_fail && !c->multi ? ST_TRAN : ST_DATA;
        *data_dir = DATA_READ;
        return RESP_SHORT;
    case 24: case 25:
        if (c->state != ST_TRAN) break;
        c->lba = c->ccs ? arg : arg / 512;
        if (c->lba >= disk_sectors(c->disk)) { c->status_err |= R1_OUT_OF_RANGE | R1_ADDRESS_ERROR; resp[0] = r1(c); return RESP_SHORT; }
        resp[0] = r1(c);
        c->multi = idx == 25;
        c->blocks_done = 0;
        c->ext_len = 0;
        c->blk_len = 512;
        c->blk_pos = 0;
        c->data_dir = DATA_WRITE;
        c->state = ST_RCV;
        *data_dir = DATA_WRITE;
        return RESP_SHORT;
    case 32: case 33: {                          /* ERASE_WR_BLK_START / END: the first and the last sector */
        if (c->state != ST_TRAN) break;
        uint64_t at = c->ccs ? arg : arg / 512;
        if (at >= disk_sectors(c->disk)) { c->status_err |= R1_OUT_OF_RANGE; c->erase_step = 0; }
        else if (idx == 32) { c->erase_from = at; c->erase_step = 1; }
        else if (!c->erase_step) c->status_err |= R1_ERASE_SEQ_ERROR;
        else { c->erase_to = at; c->erase_step = 2; }
        resp[0] = r1(c);
        return RESP_SHORT;
    }
    case 38: {                                   /* ERASE (and DISCARD, arg 1: the same here) */
        if (c->state != ST_TRAN) break;
        bool go = c->erase_step == 2 && c->erase_from <= c->erase_to;
        if (c->erase_step != 2) c->status_err |= R1_ERASE_SEQ_ERROR;
        else if (!go) c->status_err |= R1_ERASE_PARAM;
        else if (c->read_only) { c->status_err |= R1_WP_ERASE_SKIP; go = false; }
        c->erase_step = 0;
        resp[0] = r1(c);
        if (!go) return RESP_SHORT;
        /* SCR bit 55: what an erased sector reads as. That it is as quick to read as one never written is an assumption */
        disk_erase(c->disk, c->erase_from, c->erase_to - c->erase_from + 1, c->scr_reg[1] & 0x80 ? 0xff : 0);
        c->buffer_page = 0;
        c->state = ST_PRG;
        *busy = true;
        return RESP_SHORT;
    }
    case 55:                                     /* APP_CMD */
        if (c->state != ST_IDLE && (arg >> 16) != c->rca) break;
        c->app_cmd = true;
        resp[0] = r1(c);
        c->app_cmd = true;
        return RESP_SHORT;
    default:
        break;
    }
    /* illegal in this state or unknown (CMD1, CMD5, ...): no response; flagged in the next R1 */
    c->status_err |= R1_ILLEGAL_COMMAND;
    return RESP_NONE;
}

bool sdcard_read_byte(sdcard_t *c, uint8_t *b)
{
    if (c->data_dir != DATA_READ || c->ecc_fail || c->hung) return false;
    if (c->blk_pos == c->blk_len) {
        if (c->ext_len || !c->multi) return false;
        c->lba++;
        if (!load_block(c)) return false;
    }
    *b = c->blk[c->blk_pos++];
    if (c->blk_pos == c->blk_len) {
        c->blocks_done++;
        if (!c->multi && !c->ext_len) { c->state = ST_TRAN; }
        if (c->ext_len) { c->state = ST_TRAN; c->data_dir = DATA_NONE; c->ext_len = 0; c->blk_len = 0; }
    }
    return true;
}

bool sdcard_write_byte(sdcard_t *c, uint8_t b)
{
    if (c->dead || c->hung) return true;         /* no power / no answer: the data goes nowhere */
    if (c->data_dir != DATA_WRITE) return false;
    c->blk[c->blk_pos++] = b;
    c->bytes_in++;
    if (c->blk_pos == 512) {
        if (c->lba < disk_sectors(c->disk) && (c->read_only || c->write_fails)) {
            /* the old contents stay; the host learns it from the next R1 (CMD12, CMD13) */
            if (!c->read_only) c->write_fails--;
            c->status_err |= c->read_only ? R1_WP_VIOLATION : R1_ERROR;
            c->lost++;
            c->lost_lba = c->lba;
        } else if (c->lba < disk_sectors(c->disk)) {
            disk_write(c->disk, c->lba, c->blk, 1);
            c->writes++;
            c->buffer_page = 0;
            int bi = bad_index(c, c->lba);
            if (bi >= 0) c->bad[bi] = c->bad[--c->nbad];   /* written again: readable */
            if (c->on_write) c->on_write(c->cb_ctx, c, c->lba);
        } else c->status_err |= R1_OUT_OF_RANGE;
        c->lba++;
        c->blk_pos = 0;
        c->blocks_done++;
        if (!c->multi) { c->state = ST_PRG; c->data_dir = DATA_NONE; }
    }
    if (c->cut_at && c->bytes_in >= c->cut_at) {
        bool torn = c->blk_pos != 0;
        if (torn && c->lba < disk_sectors(c->disk) && c->torn_mode != SDCARD_TORN_OLD && !c->read_only) {
            uint8_t old[512];                    /* the bytes received so far over the old contents */
            disk_read(c->disk, c->lba, old, 1);
            memcpy(old, c->blk, c->blk_pos);
            disk_write(c->disk, c->lba, old, 1);
            if (c->on_write) c->on_write(c->cb_ctx, c, c->lba);
            if (c->torn_mode == SDCARD_TORN_ECC && bad_index(c, c->lba) < 0 && c->nbad < SDCARD_BAD) c->bad[c->nbad++] = c->lba;
        }
        c->cut_at = 0;
        c->dead = true;
        if (c->on_cut) c->on_cut(c->cb_ctx, c, torn);
    }
    return true;
}

void sdcard_data_end(sdcard_t *c)
{
    if (c->state == ST_DATA || c->state == ST_RCV) c->state = ST_TRAN;
    c->data_dir = DATA_NONE;
    c->blk_pos = c->blk_len = 0;
    c->ext_len = 0;
}

/* what a read command takes more because of what lies where it starts */
uint64_t sdcard_written_ps(sdcard_t *c, bool *written, bool *low)
{
    *written = (c->written_ps || c->low_ps) && disk_written(c->disk, c->lba);
    *low = *written && c->low_ps && c->lba < disk_first_cluster(c->disk);
    return (*written ? c->written_ps : 0) + (*low ? c->low_ps : 0);
}

uint64_t sdcard_read_more_ps(sdcard_t *c, uint64_t now, bool *region, bool *wake)
{
    uint64_t want = c->lba / SDCARD_REGION + 1, have = want;
    unsigned i = 0;
    while (i < SDCARD_REGIONS && c->region[i] != want) i++;
    *region = i == SDCARD_REGIONS;
    for (unsigned k = 0; k <= i && k < SDCARD_REGIONS; k++) { uint64_t t = c->region[k]; c->region[k] = have; have = t; }
    *wake = now - c->last_use >= c->wake_after;
    uint64_t since = now - c->last_use;
    return c->place_ps + (*region ? c->region_ps : 0) + (*wake ? c->wake_ps : 0) + (since < c->again_ps ? c->again_ps - since : 0);
}

/* a write command's share of the log (sdcard.h, tidy_ps): a third of a sector for the command and two for each of its sectors
 * [fitted: T28, a tidy-up every 33 to 36 writes of 1 sector and every 6 of 8] */
static uint64_t tidy(sdcard_t *c)
{
    uint64_t lba = c->lba - c->blocks_done, n = c->blocks_done, ps = 0;
    bool again = lba == c->last_lba && n == c->last_n, first = true;
    c->last_lba = lba;
    c->last_n = n;
    while (n && !again) {
        uint64_t b = lba / SDCARD_BLOCK + 1, k = SDCARD_BLOCK - lba % SDCARD_BLOCK;
        if (k > n) k = n;
        unsigned at = 0;
        for (unsigned i = 0; i < SDCARD_LOGS; i++) {
            if (c->logs[i].block == b) { at = i; break; }
            if (c->logs[i].used < c->logs[at].used) at = i;
        }
        if (c->logs[at].block != b) { memset(&c->logs[at], 0, sizeof c->logs[at]); c->logs[at].block = b; }
        if (c->logs[at].rest) { ps += c->rest_ps; c->logs[at].rest = false; }
        if (c->logs[at].next != lba && lba % SDCARD_BLOCK) {   /* from a block's start on: written anew */
            c->logs[at].log += first + 2 * (uint32_t)k;
            if (c->logs[at].log >= 3 * c->tidy_after) { ps += c->tidy_ps; c->logs[at].log = 0; c->logs[at].rest = true; }
        }
        c->logs[at].next = lba + k;
        c->logs[at].used = c->write_cmds;
        lba += k;
        n -= k;
        first = false;
    }
    return ps;
}

uint64_t sdcard_prog_ps(sdcard_t *c, int *how)
{
    uint64_t ps = c->busy_ps + c->busy_sector_ps * c->blocks_done;
    uint64_t n = ++c->write_cmds;
    *how = 0;
    if (c->long_every) {
        if (c->long_seed) {                      /* splitmix64 of the seed and the command's number: repeats exactly */
            n += (uint64_t)c->long_seed * 0x9E3779B97F4A7C15ull;
            n = (n ^ n >> 30) * 0xBF58476D1CE4E5B9ull;
            n = (n ^ n >> 27) * 0x94D049BB133111EBull;
            n ^= n >> 31;
        }
        if (n % c->long_every == 0) { ps = c->long_ps; *how = 1; }
    } else if (c->tidy_after) {
        uint64_t more = tidy(c);
        if (more) { ps += more; *how = 3; }
    }
    if (c->pause_ps) { ps = c->pause_ps; *how = 2; }
    c->pause_ps = 0;
    return ps;
}

void sdcard_prog_done(sdcard_t *c)
{
    if (c->state == ST_PRG) c->state = ST_TRAN;
}

void sdcard_state(st_t *st, sdcard_t *c)
{
    bool was = c->second;
    ST_STRUCT(st, "card", c, ST_KEEP(sdcard_t, disk), ST_KEEP(sdcard_t, other), ST_KEEP(sdcard_t, on_cut), ST_KEEP(sdcard_t, on_write),
              ST_KEEP(sdcard_t, cb_ctx), ST_KEEP(sdcard_t, busy_ps), ST_KEEP(sdcard_t, busy_sector_ps),
              ST_KEEP(sdcard_t, long_ps), ST_KEEP(sdcard_t, long_every), ST_KEEP(sdcard_t, long_seed),
              ST_KEEP(sdcard_t, region_ps), ST_KEEP(sdcard_t, wake_ps), ST_KEEP(sdcard_t, wake_after), ST_KEEP(sdcard_t, again_ps), ST_KEEP(sdcard_t, place_ps), ST_KEEP(sdcard_t, written_ps), ST_KEEP(sdcard_t, low_ps), ST_KEEP(sdcard_t, tidy_ps), ST_KEEP(sdcard_t, rest_ps), ST_KEEP(sdcard_t, tidy_after),
              ST_KEEP(sdcard_t, abort_lose));
    if (c->second != was) swap_disks(c);
}
