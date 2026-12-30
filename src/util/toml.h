/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Minimal TOML subset for the configuration file: [tables], key = value with
 * values "string", integer, true / false and arrays of strings; # comments.
 */
#ifndef AP30EMU_TOML_H
#define AP30EMU_TOML_H

#include <stdbool.h>

#define TOML_MAX_ENTRIES 128
#define TOML_MAX_ITEMS   32
#define TOML_ITEM        72

typedef struct toml_entry {
    char table[32], key[48];
    int type;                                    /* 's' string, 'i' integer, 'b' bool, 'a' array of strings */
    char str[128];
    long num;
    char items[TOML_MAX_ITEMS][TOML_ITEM];
    int nitems;
} toml_entry_t;

typedef struct toml {
    toml_entry_t e[TOML_MAX_ENTRIES];
    int n;
} toml_t;

/* 0 on success, else -1 with a message (line number) in err */
int toml_parse(toml_t *t, const char *text, char *err, int errlen);
const toml_entry_t *toml_get(const toml_t *t, const char *table, const char *key);

#endif
