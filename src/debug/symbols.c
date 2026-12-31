/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* ELF symbol tables (32-bit little-endian ARM: ELF specification, "ELF for the Arm Architecture"). See symbols.h. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include "symbols.h"
#include "../cpu/cpu.h"

typedef struct { uint32_t addr, size; const char *name; const uint8_t *code; } sym_t;    /* code = 0: data */
typedef struct {
    char *path;
    uint8_t *data;
    size_t size;
    sym_t *sym;                                  /* by address; the functions don't overlap */
    unsigned nsym, sig;                          /* sig: the function to look for in memory */
    uint32_t *rel;                               /* words the loader changes, by address */
    unsigned nrel;
    bool floating, placed;                       /* linked at 0; found at base */
    uint32_t base;
    unsigned fails;                              /* searches in a row that didn't find it: the last in this region, then */
    const region_t *fail_in;
    emu_time_t fail_at;
    uint64_t named, differed;
} file_t;
struct symbols { file_t *f; unsigned n; };

static uint32_t rd32(const uint8_t *p) { return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static uint32_t rd16(const uint8_t *p) { return p[0] | (uint32_t)p[1] << 8; }

/* ---- reading a file ----------------------------------------------------------------------------------------------------- */
enum { SHT_PROGBITS = 1, SHT_SYMTAB = 2, SHT_REL = 9, SHF_ALLOC = 2, SHF_EXEC = 4 };
enum { STT_NOTYPE, STT_OBJECT, STT_FUNC };
enum { R_ARM_ABS32 = 2 };
typedef struct { uint32_t type, flags, addr, off, size, link, info; } sect_t;

static bool section(const file_t *f, uint32_t i, sect_t *s)
{
    uint32_t shoff = rd32(f->data + 32), entsize = rd16(f->data + 46), num = rd16(f->data + 48);
    if (i >= num || entsize < 40 || (uint64_t)shoff + (uint64_t)(i + 1) * entsize > f->size) return false;
    const uint8_t *p = f->data + shoff + i * entsize;
    *s = (sect_t){ rd32(p + 4), rd32(p + 8), rd32(p + 12), rd32(p + 16), rd32(p + 20), rd32(p + 24), rd32(p + 28) };
    return s->type == 8 || (uint64_t)s->off + s->size <= f->size;    /* 8: NOBITS, nothing in the file */
}

/* functions with a size first, then the ones without, then plain labels */
static int rank(const sym_t *s) { return s->size ? 0 : 1; }
static int by_addr(const void *a, const void *b)
{
    const sym_t *x = a, *y = b;
    if (x->addr != y->addr) return x->addr < y->addr ? -1 : 1;
    if (rank(x) != rank(y)) return rank(x) - rank(y);
    return strcmp(x->name, y->name);
}
static int by_value(const void *a, const void *b) { uint32_t x = *(const uint32_t *)a, y = *(const uint32_t *)b; return (x > y) - (x < y); }

static const char *read_elf(file_t *f)           /* 0, or what is wrong */
{
    if (f->size < 52 || memcmp(f->data, "\177ELF\1\1", 6) || rd16(f->data + 18) != 40) return "not a 32-bit ARM ELF file";
    sect_t tab, str, s;
    uint32_t t = 0, num = rd16(f->data + 48), first = 0;
    bool code = false;
    for (uint32_t i = 0; i < num; i++) {
        if (!section(f, i, &s)) return "damaged";
        if (s.type == SHT_SYMTAB && !t) t = i;
        if (s.type == SHT_PROGBITS && (s.flags & SHF_EXEC) && s.size && (!code || s.addr < first)) { first = s.addr; code = true; }
    }
    if (!t || !section(f, t, &tab) || !section(f, tab.link, &str) || !str.size) return "it has no symbols (stripped?)";
    if (f->data[str.off + str.size - 1]) return "damaged";
    f->floating = code && !first;
    unsigned n = tab.size / 16, k = 0;
    if (!(f->sym = calloc(n + 1, sizeof *f->sym))) return "no memory";
    for (unsigned i = 0; i < n; i++) {
        const uint8_t *p = f->data + tab.off + 16 * i;
        uint32_t name = rd32(p), addr = rd32(p + 4), size = rd32(p + 8), type = p[12] & 15, sh = rd16(p + 14);
        if (name >= str.size || !section(f, sh, &s) || !(s.flags & SHF_ALLOC) || type > STT_FUNC) continue;
        const char *nm = (const char *)f->data + str.off + name;
        if (!*nm || *nm == '$') continue;        /* $t, $d: mapping symbols */
        bool ex = s.flags & SHF_EXEC && s.type == SHT_PROGBITS;
        if (type == STT_FUNC) addr &= ~1u;       /* the Thumb bit */
        if (addr < s.addr || addr - s.addr >= s.size) continue;    /* an end mark */
        if (type == STT_NOTYPE && !ex) continue;
        if (size > s.size - (addr - s.addr)) size = s.size - (addr - s.addr);
        if (type == STT_OBJECT && !size) continue;
        f->sym[k++] = (sym_t){ addr, size, nm, type != STT_OBJECT && ex ? f->data + s.off + (addr - s.addr) : 0 };
    }
    qsort(f->sym, k, sizeof *f->sym, by_addr);
    uint32_t end = 0;
    unsigned m = 0;
    bool any = false;
    for (unsigned i = 0; i < k; i++) {           /* one name per place; a label inside a function isn't one */
        sym_t *x = &f->sym[i];
        if (any && x->addr < end) continue;
        if (!x->size) {                          /* assembler code without a size: up to the next symbol, or the section's end */
            uint32_t to = 0;
            for (uint32_t j = 0; j < num; j++)
                if (section(f, j, &s) && s.flags & SHF_EXEC && x->addr >= s.addr && x->addr - s.addr < s.size) to = s.addr + s.size;
            for (unsigned j = i + 1; j < k; j++) if (f->sym[j].addr > x->addr) { if (f->sym[j].addr < to) to = f->sym[j].addr; break; }
            if (to <= x->addr) continue;
            x->size = to - x->addr;
        }
        end = x->addr + x->size;
        any = true;
        f->sym[m++] = *x;
    }
    f->nsym = m;
    if (!m) return "it has no symbols (stripped?)";
    for (int pass = 0; pass < 2; pass++) {       /* the words with absolute addresses, if the linker kept the list */
        unsigned c = 0;
        for (uint32_t i = 0; i < num; i++) {
            sect_t of;
            if (!section(f, i, &s) || s.type != SHT_REL || !section(f, s.info, &of) || !(of.flags & SHF_EXEC)) continue;
            for (uint32_t j = 0; j + 8 <= s.size; j += 8)
                if ((rd32(f->data + s.off + j + 4) & 0xFF) == R_ARM_ABS32) { if (pass) f->rel[c] = rd32(f->data + s.off + j); c++; }
        }
        if (!pass && !(f->rel = calloc(c + 1, sizeof *f->rel))) return "no memory";
        f->nrel = c;
    }
    qsort(f->rel, f->nrel, sizeof *f->rel, by_value);
    for (unsigned i = 0; i < m; i++)             /* the longest function is the easiest to recognise */
        if (f->sym[i].code && (!f->sym[f->sig].code || f->sym[i].size > f->sym[f->sig].size)) f->sig = i;
    return 0;
}

bool symbols_add(symbols_t **ps, const char *spec, char *err, size_t n)
{
    symbols_t *s = *ps ? *ps : (*ps = calloc(1, sizeof *s));
    file_t *g = s ? realloc(s->f, (s->n + 1) * sizeof *g) : 0;
    if (!g) { snprintf(err, n, "--symbols: no memory"); return false; }
    s->f = g;
    file_t *f = &g[s->n];
    memset(f, 0, sizeof *f);
    if (!(f->path = malloc(strlen(spec) + 1))) { snprintf(err, n, "--symbols: no memory"); return false; }
    strcpy(f->path, spec);
    s->n++;
    char *at = strrchr(f->path, '@'), *end;
    if (at && at[1]) {
        f->base = (uint32_t)strtoul(at + 1, &end, 0);
        if (*end) at = 0; else *at = 0;          /* a file name with an @ */
    } else at = 0;
    FILE *h = fopen(f->path, "rb");
    if (!h) { snprintf(err, n, "--symbols: %s: %s", f->path, strerror(errno)); return false; }
    fseek(h, 0, SEEK_END);
    long len = ftell(h);
    rewind(h);
    const char *bad = 0;
    if (len <= 0 || !(f->data = malloc((size_t)len))) bad = "not a 32-bit ARM ELF file";
    else if (fread(f->data, 1, (size_t)len, h) != (size_t)len) bad = "cannot read it";
    fclose(h);
    f->size = bad ? 0 : (size_t)len;
    if (!bad) bad = read_elf(f);
    if (bad) { snprintf(err, n, "--symbols: %s: %s", f->path, bad); return false; }
    if (at) f->floating = false;
    else f->base = 0;
    return true;
}

void symbols_free(symbols_t *s)
{
    if (!s) return;
    for (unsigned i = 0; i < s->n; i++) { free(s->f[i].path); free(s->f[i].data); free(s->f[i].sym); free(s->f[i].rel); }
    free(s->f);
    free(s);
}

/* ---- addresses to names --------------------------------------------------------------------------------------------------- */
static const sym_t *covering(const file_t *f, uint32_t a)    /* a: as linked */
{
    unsigned lo = 0, hi = f->nsym;
    while (lo < hi) { unsigned mid = (lo + hi) / 2; if (f->sym[mid].addr <= a) lo = mid + 1; else hi = mid; }
    return lo && a - f->sym[lo - 1].addr < f->sym[lo - 1].size ? &f->sym[lo - 1] : 0;
}

/* does the memory at p hold the function? The words the loader changes don't count */
static bool same_code(const file_t *f, const sym_t *x, const uint8_t *p, uint32_t n)
{
    unsigned r = 0;
    if (f->nrel) {
        unsigned hi = f->nrel;
        while (r < hi) { unsigned mid = (r + hi) / 2; if (f->rel[mid] < x->addr) r = mid + 1; else hi = mid; }
    }
    for (uint32_t i = 0; i < n; ) {
        uint32_t to = r < f->nrel && f->rel[r] - x->addr < n ? f->rel[r] - x->addr : n;
        if (to > i && memcmp(p + i, x->code + i, to - i)) return false;
        i = to < n ? to + 4 : n;
        r++;
    }
    return true;
}

static const uint8_t *memory(core_t *c, uint32_t addr, uint32_t n, region_t **pr)
{
    region_t *r = bus_lookup(c->map, addr);
    if (pr) *pr = r;
    if (!r || (r->kind != REG_RAM && r->kind != REG_ROM) || addr - r->base > r->size || n > r->size - (addr - r->base)) return 0;
    return r->ram->data + r->ram_off + (addr - r->base);
}

#define COMPARE 64u                              /* bytes of a function that are compared */

static const sym_t *in_file(file_t *f, core_t *c, uint32_t addr)
{
    const sym_t *x = covering(f, addr - f->base);
    if (!x || !x->code) return 0;
    uint32_t n = x->size < COMPARE ? x->size : COMPARE;
    const uint8_t *p = memory(c, x->addr + f->base, n, 0);
    if (p && same_code(f, x, p, n)) return x;
    f->differed++;
    return 0;
}

/* a module: where in the memory around addr is its longest function? A search takes about a millisecond, and a module that
   isn't loaded can be asked for at every line of a trace: after a failure it waits, longer each time, up to 1 ms of the
   player's time */
static bool place(file_t *f, core_t *c, uint32_t addr)
{
    const sym_t *x = &f->sym[f->sig];
    region_t *r;
    if (!x->code || !memory(c, addr, 1, &r) || r->size < x->size) return false;
    emu_time_t now = c->emu->now, wait = (emu_time_t)(f->fails < 100 ? f->fails : 100) * (PS_PER_S / 100000);
    if (f->fails && r == f->fail_in && now >= f->fail_at && now - f->fail_at < wait) return false;
    uint32_t n = x->size < 256 ? x->size : 256;
    const uint8_t *m = r->ram->data + r->ram_off;
    for (uint32_t o = 0; o <= r->size - x->size; o += 2)
        if (same_code(f, x, m + o, n) && r->base + o >= x->addr && covering(f, addr - (r->base + o - x->addr))) {
            f->base = r->base + o - x->addr;
            f->placed = true;
            f->fails = 0;
            return true;
        }
    f->fails++;
    f->fail_in = r;
    f->fail_at = now;
    return false;
}

static const sym_t *code_at(symbols_t *s, core_t *c, uint32_t addr, file_t **in)
{
    for (int pass = 0; pass < 2; pass++)
        for (unsigned i = 0; i < s->n; i++) {
            file_t *f = &s->f[i];
            if (pass ? !f->floating || !place(f, c, addr) : f->floating && !f->placed) continue;
            const sym_t *x = in_file(f, c, addr);
            if (x) { f->named++; *in = f; return x; }
        }
    return 0;
}

static void put_name(char *out, size_t n, const sym_t *x, uint32_t off)
{
    if (off) snprintf(out, n, "%s+0x%x", x->name, off);
    else snprintf(out, n, "%s", x->name);
}

bool symbols_code(symbols_t *s, core_t *c, uint32_t addr, char *out, size_t n)
{
    file_t *f;
    const sym_t *x = s ? code_at(s, c, addr, &f) : 0;
    if (x) put_name(out, n, x, addr - f->base - x->addr);
    return x != 0;
}

static bool data_at(const symbols_t *s, uint32_t addr, char *out, size_t n)    /* a variable, if just one file has one there */
{
    const sym_t *x = 0;
    uint32_t off = 0;
    for (unsigned i = 0; i < s->n; i++) {
        const file_t *f = &s->f[i];
        const sym_t *y = f->floating ? 0 : covering(f, addr - f->base);
        if (!y || y->code) continue;
        if (x) return false;
        x = y;
        off = addr - f->base - y->addr;
    }
    if (x) put_name(out, n, x, off);
    return x != 0;
}

/* ---- log lines -------------------------------------------------------------------------------------------------------------- */
static bool hex8(const char *p, uint32_t *v)     /* eight digits and no ninth */
{
    *v = 0;
    for (int i = 0; i < 9; i++) {
        char c = p[i];
        int d = c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1;
        if (i == 8) return d < 0;
        if (d < 0) return false;
        *v = *v << 4 | (uint32_t)d;
    }
    return false;
}

void symbols_annotate(symbols_t *s, emu_t *e, const char *in, char *out, size_t n)
{
    static const char *const word[] = { "pc ", "lr ", "at ", "watch ", "read ", "write " };    /* the first two: code only */
    core_t *c = strstr(in, "coreB") ? &e->core[1] : strstr(in, "coreA") ? &e->core[0] : e->cur_core ? e->cur_core : &e->core[0];
    size_t k = 0;
    for (const char *p = in; *p && k + 1 < n; ) {
        unsigned w = 0;
        if (p == in || p[-1] == ' ' || p[-1] == '(')
            while (w < 6 && strncmp(p, word[w], strlen(word[w]))) w++;
        else w = 6;
        uint32_t v;
        const char *q = w < 6 ? p + strlen(word[w]) : p;
        if (w < 6 && q[0] == '0' && q[1] == 'x') q += 2;
        if (w == 6 || !hex8(q, &v)) { out[k++] = *p++; continue; }
        char name[200];
        /* a return address is behind its call, which can be a function's last instruction */
        uint32_t a = w == 1 ? (v & ~1u) - 1 : v;
        file_t *f;
        const sym_t *x = code_at(s, c, a, &f);
        bool ok = x || (w > 1 && data_at(s, v, name, sizeof name));
        if (x) put_name(name, sizeof name, x, (w == 1 ? v & ~1u : v) - f->base - x->addr);
        q += 8;
        int m = ok ? snprintf(out + k, n - k, "%.*s <%s>", (int)(q - p), p, name) : snprintf(out + k, n - k, "%.*s", (int)(q - p), p);
        k += (size_t)m < n - k ? (size_t)m : n - k - 1;
        p = q;
    }
    out[k] = 0;
}

/* ---- names to addresses ------------------------------------------------------------------------------------------------------ */
bool symbols_parse(const symbols_t *s, const char **pp, uint32_t *addr, char *err, size_t n)
{
    const char *p = *pp;
    size_t len = strcspn(p, ",");
    *pp = p + len + (p[len] == ',');
    char *end;
    if (*p >= '0' && *p <= '9') {
        *addr = (uint32_t)strtoul(p, &end, 0);
        if (end == p + len) return true;
        snprintf(err, n, "\"%.*s\" is not an address", (int)len, p);
        return false;
    }
    size_t nl = strcspn(p, ",+");
    uint32_t off = 0;
    if (p[nl] == '+') {
        off = (uint32_t)strtoul(p + nl + 1, &end, 0);
        if (end != p + len || end == p + nl + 1) { snprintf(err, n, "\"%.*s\" is not an address", (int)len, p); return false; }
    }
    if (!s) { snprintf(err, n, "\"%.*s\" is not an address; a name needs --symbols FILE.elf", (int)len, p); return false; }
    unsigned found = 0;
    bool floating = false;
    for (unsigned i = 0; i < s->n; i++)
        for (unsigned j = 0; j < s->f[i].nsym; j++) {
            const sym_t *x = &s->f[i].sym[j];
            if (strncmp(x->name, p, nl) || x->name[nl]) continue;
            if (s->f[i].floating) { floating = true; continue; }
            if (!found || *addr != x->addr + s->f[i].base + off) found++;
            *addr = x->addr + s->f[i].base + off;
        }
    if (found == 1) return true;
    if (found) snprintf(err, n, "%.*s is in %u places: give the address", (int)nl, p, found);
    else if (floating) snprintf(err, n, "%.*s is in a module that gets its address when it is loaded: give --symbols FILE@ADDRESS", (int)nl, p);
    else snprintf(err, n, "no %.*s in the --symbols files", (int)nl, p);
    return false;
}

/* ---- at the end ------------------------------------------------------------------------------------------------------------- */
typedef struct { char name[80]; uint64_t n; } count_t;
static int by_count(const void *a, const void *b) { const count_t *x = a, *y = b; return x->n != y->n ? x->n < y->n ? 1 : -1 : strcmp(x->name, y->name); }

void symbols_profile(symbols_t *s, emu_t *e)
{
    enum { MAX = 4096 };
    count_t *t = calloc(MAX, sizeof *t);
    for (int k = 0; k < 2 && t && s; k++) {
        core_t *c = &e->core[k];
        unsigned n = 0;
        uint64_t unknown = 0;
        for (uint64_t i = 0; i < c->prof_n; i++) {
            file_t *f;
            const sym_t *x = code_at(s, c, c->prof_pc[i], &f);
            if (!x) { unknown++; continue; }
            unsigned j = 0;
            while (j < n && strncmp(t[j].name, x->name, sizeof t[j].name - 1)) j++;
            if (j == n) { if (n == MAX) { unknown++; continue; } snprintf(t[n].name, sizeof t[n].name, "%s", x->name); t[n++].n = 0; }
            t[j].n++;
        }
        if (!c->prof_n) continue;
        qsort(t, n, sizeof *t, by_count);
        emu_log(e, LOG_INFO, "profile: %s, %llu samples of its running time", c->name, (unsigned long long)c->prof_n);
        for (unsigned j = 0; j < n && j < 15; j++)
            emu_log(e, LOG_INFO, "profile:   %5.1f %%  %s", 100.0 * (double)t[j].n / (double)c->prof_n, t[j].name);
        if (unknown) emu_log(e, LOG_INFO, "profile:   %5.1f %%  not in the --symbols files", 100.0 * (double)unknown / (double)c->prof_n);
    }
    free(t);
}

void symbols_report(const symbols_t *s, emu_t *e)
{
    for (unsigned i = 0; s && i < s->n; i++)
        if (!s->f[i].named && s->f[i].differed)
            emu_log(e, LOG_WARN, "symbols: %s: the memory never held its code where an address was looked up: from another build?", s->f[i].path);
}
