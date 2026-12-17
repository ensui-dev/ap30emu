/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "toml.h"

static const char *skip_ws(const char *p)
{
    while (*p == ' ' || *p == '\t') p++;
    return p;
}

/* parse "..." with \" \\ \n escapes; returns the position after the closing quote or NULL */
static const char *parse_string(const char *p, char *out, size_t outlen)
{
    if (*p != '"') return 0;
    p++;
    size_t n = 0;
    while (*p && *p != '"' && *p != '\n') {
        char ch = *p++;
        if (ch == '\\') {
            ch = *p++;
            if (ch == 'n') ch = '\n';
            else if (ch == 't') ch = '\t';
            else if (ch != '"' && ch != '\\') return 0;
        }
        if (n + 1 < outlen) out[n++] = ch;
    }
    out[n] = 0;
    return *p == '"' ? p + 1 : 0;
}

static const char *end_of_value(const char *p)
{
    p = skip_ws(p);
    if (*p == '#' || *p == '\n' || *p == '\r' || !*p) return p;
    return 0;
}

int toml_parse(toml_t *t, const char *text, char *err, int errlen)
{
    memset(t, 0, sizeof *t);
    char table[32] = "";
    int line = 0;
    const char *p = text;
    while (*p) {
        line++;
        const char *eol = strchr(p, '\n');
        if (!eol) eol = p + strlen(p);
        const char *q = skip_ws(p);
        if (*q == '#' || q >= eol || *q == '\r') { p = *eol ? eol + 1 : eol; continue; }
        if (*q == '[') {
            const char *e = strchr(q, ']');
            if (!e || e > eol || (size_t)(e - q - 1) >= sizeof table) goto bad;
            memcpy(table, q + 1, (size_t)(e - q - 1));
            table[e - q - 1] = 0;
            if (!end_of_value(e + 1)) goto bad;
            p = *eol ? eol + 1 : eol;
            continue;
        }
        if (t->n >= TOML_MAX_ENTRIES) { snprintf(err, (size_t)errlen, "line %d: too many entries", line); return -1; }
        toml_entry_t *en = &t->e[t->n];
        snprintf(en->table, sizeof en->table, "%s", table);
        size_t k = 0;
        while (q < eol && (isalnum((unsigned char)*q) || *q == '_' || *q == '-') && k + 1 < sizeof en->key)
            en->key[k++] = *q++;
        en->key[k] = 0;
        q = skip_ws(q);
        if (!k || *q != '=') goto bad;
        q = skip_ws(q + 1);
        if (*q == '"') {
            en->type = 's';
            if (!(q = parse_string(q, en->str, sizeof en->str))) goto bad;
        } else if (*q == '[') {
            en->type = 'a';
            q = skip_ws(q + 1);
            while (*q != ']') {
                if (en->nitems >= TOML_MAX_ITEMS) goto bad;
                if (!(q = parse_string(q, en->items[en->nitems], sizeof en->items[0]))) goto bad;
                en->nitems++;
                q = skip_ws(q);
                if (*q == ',') q = skip_ws(q + 1);
                else if (*q != ']') goto bad;
            }
            q++;
        } else if (!strncmp(q, "true", 4) || !strncmp(q, "false", 5)) {
            en->type = 'b';
            en->num = *q == 't';
            q += *q == 't' ? 4 : 5;
        } else {
            char *e;
            en->num = strtol(q, &e, 0);
            if (e == q) goto bad;
            en->type = 'i';
            q = e;
        }
        if (!end_of_value(q)) goto bad;
        t->n++;
        p = *eol ? eol + 1 : eol;
        continue;
bad:
        snprintf(err, (size_t)errlen, "line %d: not understood (supported: [table], key = \"text\" | number | "
                 "true | false | [\"a\", \"b\"])", line);
        return -1;
    }
    return 0;
}

const toml_entry_t *toml_get(const toml_t *t, const char *table, const char *key)
{
    for (int i = t->n - 1; i >= 0; i--)
        if (!strcmp(t->e[i].table, table) && !strcmp(t->e[i].key, key))
            return &t->e[i];
    return 0;
}
