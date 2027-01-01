/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
#ifndef AP30EMU_BTMODULE_H
#define AP30EMU_BTMODULE_H

#include <stdbool.h>
#include <stdint.h>
#include "../emu.h"

#define BT_DEVICES  6
#define BT_NAME_MAX 31
#define BT_QUEUE    16
#define BT_FRAME    48

struct soc;
typedef struct { uint8_t addr[6]; char name[BT_NAME_MAX + 1]; } bt_device_t;
typedef enum { BT_REMOTE_PLAY, BT_REMOTE_NEXT, BT_REMOTE_PREVIOUS } bt_remote_t;

typedef struct btmodule {
    struct soc *soc;
    bt_device_t dev[BT_DEVICES];                 /* what is in reach (--bluetooth) */
    unsigned ndev;
    bool absent;                                 /* --bluetooth none: no module, or a dead one */
    bool away;                                   /* the headphones are switched off (input script) */
    bool power, ready;
    uint8_t state, target, found, stream;
    emu_time_t scan_end;
    bool turn;                                   /* the play key's next word is CCOK, not CPOK */
    bool again;                                  /* the attempt in progress came as CH, not CL */
    uint8_t in[BT_FRAME];                        /* the frame being received */
    unsigned nin;
    bool baud_noted, pins_noted;
    struct { emu_time_t at; uint8_t b[BT_FRAME]; uint8_t n : 7, raw : 1; } q[BT_QUEUE];   /* frames to send; raw: no silence before */
    unsigned qhead, qn, qpos;
    event_t rx_ev, tx_ev, ev;
} btmodule_t;

void bt_init(btmodule_t *m, struct soc *s);
/* "NAME" or "NAME=AA:BB:CC:DD:EE:FF", or "none"; false: not understood, or too many */
bool bt_add(btmodule_t *m, const char *spec);
void bt_power(btmodule_t *m, bool on, emu_time_t t);
void bt_byte(btmodule_t *m, uint8_t b, double baud, emu_time_t t);
void bt_remote(btmodule_t *m, bt_remote_t key);     /* a button on the headphones */
void bt_set_away(btmodule_t *m, bool away);
void bt_send(btmodule_t *m, const void *p, unsigned n);   /* these bytes at once, up to BT_FRAME, in any state */
bool bt_streaming(const btmodule_t *m);
struct st;
void bt_state(struct st *st, btmodule_t *m);

#endif
