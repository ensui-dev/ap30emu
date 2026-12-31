/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * GDB remote serial protocol (GDB manual, appendix "Remote Protocol"), all-stop mode. See gdb.h; what stops the cores
 * is in cpu/debug.c. The server runs only inside serve(), while the machine is stopped, plus one look at the socket
 * per emulated millisecond.
 *
 * A step moves one core by one instruction; the other one runs on in that time, as the two do in hardware.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include "gdb.h"
#include "symbols.h"
#include "../cpu/cpu_int.h"
#include "../cpu/debug.h"
#include "../util/compat.h"
#include "../util/net.h"

#define PACKET 0x4000                            /* the longest packet, both ways */

struct gdb {
    emu_t *e;
    net_t lsock, csock;
    bool (*idle)(void *ctx);
    void *idle_ctx;
    bool wait;                                   /* hold the machine until someone connects */
    bool noack, running, resume, quit;
    bool reset_reply;                            /* `monitor reset halt`: its answer waits for the reset */
    bool lockup_told[2];
    core_t *cur;                                 /* the thread registers and memory belong to */
    uint64_t stopped_ns;
    char stop[80];                               /* the last stop reply */
    char in[PACKET + 8], out[2 * PACKET + 8];
    size_t nin;
};

#define LOGI(g, ...) emu_log((g)->e, LOG_INFO, "gdb: " __VA_ARGS__)

static const char HEX[] = "0123456789abcdef";
static int nib(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; }
static size_t to_hex(char *o, const void *p, size_t n)
{
    for (size_t i = 0; i < n; i++) { uint8_t b = ((const uint8_t *)p)[i]; o[2 * i] = HEX[b >> 4]; o[2 * i + 1] = HEX[b & 15]; }
    o[2 * n] = 0;
    return 2 * n;
}
static size_t from_hex(uint8_t *o, const char *p, size_t max)
{
    size_t n = 0;
    while (n < max && nib(p[0]) >= 0 && nib(p[1]) >= 0) { o[n++] = (uint8_t)(nib(p[0]) << 4 | nib(p[1])); p += 2; }
    return n;
}
static uint32_t num(const char **p)              /* a hexadecimal number; *p moves behind it */
{
    uint32_t v = 0;
    while (nib(**p) >= 0) v = v << 4 | (uint32_t)nib(*(*p)++);
    return v;
}
static bool skip(const char **p, char c) { if (**p != c) return false; ++*p; return true; }

/* ---- the connection ------------------------------------------------------------------------------------------------- */
static void drop(gdb_t *g, const char *why)
{
    if (g->csock == NET_NONE) return;
    LOGI(g, "%s; the player runs on", why);
    net_close(g->csock);
    g->csock = NET_NONE;
    g->nin = 0;
    g->resume = true;
    g->running = g->reset_reply = g->e->dbg_reset_halt = false;
    dbg_clear(g->e);
    g->e->dbg_stop = 0;
}

static void reply(gdb_t *g, const char *s)
{
    if (g->csock == NET_NONE) return;
    size_t n = strlen(s);
    uint8_t sum = 0;
    for (size_t i = 0; i < n; i++) sum = (uint8_t)(sum + (uint8_t)s[i]);
    static char p[2 * PACKET + 16];              /* replies are hexadecimal or plain text without $ # } */
    int k = snprintf(p, sizeof p, "$%s#%02x", s, sum);
    if (!net_send(g->csock, p, (size_t)k)) drop(g, "GDB stopped reading");
}

static void replyf(gdb_t *g, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void replyf(gdb_t *g, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(g->out, sizeof g->out, fmt, ap);
    va_end(ap);
    reply(g, g->out);
}

static void reply_text(gdb_t *g, const char *text) { to_hex(g->out, text, strlen(text)); reply(g, g->out); }

/* part of a document: qXfer's OFFSET,LENGTH */
static void reply_part(gdb_t *g, const char *doc, const char *p)
{
    size_t len = strlen(doc), off = num(&p);
    skip(&p, ',');
    size_t n = num(&p);
    if (off > len) off = len;
    if (n > PACKET - 8) n = PACKET - 8;
    bool last = off + n >= len;
    if (last) n = len - off;
    replyf(g, "%c%.*s", last ? 'l' : 'm', (int)n, doc + off);
}

/* ---- registers -------------------------------------------------------------------------------------------------------- */
enum { R_XPSR = 16, R_MSP, R_PSP, R_PRIMASK, R_BASEPRI, R_FAULTMASK, R_CONTROL, R_COUNT };

static const char TARGET_XML[] =
    "<?xml version=\"1.0\"?><!DOCTYPE target SYSTEM \"gdb-target.dtd\"><target version=\"1.0\"><architecture>arm</architecture>"
    "<feature name=\"org.gnu.gdb.arm.m-profile\">"
    "<reg name=\"r0\" bitsize=\"32\" regnum=\"0\"/><reg name=\"r1\" bitsize=\"32\"/><reg name=\"r2\" bitsize=\"32\"/><reg name=\"r3\" bitsize=\"32\"/>"
    "<reg name=\"r4\" bitsize=\"32\"/><reg name=\"r5\" bitsize=\"32\"/><reg name=\"r6\" bitsize=\"32\"/><reg name=\"r7\" bitsize=\"32\"/>"
    "<reg name=\"r8\" bitsize=\"32\"/><reg name=\"r9\" bitsize=\"32\"/><reg name=\"r10\" bitsize=\"32\"/><reg name=\"r11\" bitsize=\"32\"/>"
    "<reg name=\"r12\" bitsize=\"32\"/><reg name=\"sp\" bitsize=\"32\" type=\"data_ptr\"/><reg name=\"lr\" bitsize=\"32\"/>"
    "<reg name=\"pc\" bitsize=\"32\" type=\"code_ptr\"/><reg name=\"xpsr\" bitsize=\"32\"/></feature>"
    "<feature name=\"org.gnu.gdb.arm.m-system\"><reg name=\"msp\" bitsize=\"32\" type=\"data_ptr\"/><reg name=\"psp\" bitsize=\"32\" type=\"data_ptr\"/>"
    "<reg name=\"primask\" bitsize=\"32\"/><reg name=\"basepri\" bitsize=\"32\"/><reg name=\"faultmask\" bitsize=\"32\"/><reg name=\"control\" bitsize=\"32\"/>"
    "</feature></target>";

static uint32_t reg_get(const core_t *c, unsigned n)
{
    bool psp = !c->ipsr && (c->control & 2);     /* the stack pointer in use is in r[13] */
    switch (n) {
    case 15: return dbg_pc(c);
    case R_XPSR: return cpu_xpsr(c);
    case R_MSP: return psp ? c->msp : c->r[13];
    case R_PSP: return psp ? c->r[13] : c->psp;
    case R_PRIMASK: return c->primask;
    case R_BASEPRI: return c->basepri;
    case R_FAULTMASK: return c->faultmask;
    case R_CONTROL: return c->control;
    default: return n < 15 ? c->r[n] : 0;
    }
}

static void reg_set(core_t *c, unsigned n, uint32_t v)
{
    static const uint8_t sysm[] = { [R_MSP] = 8, [R_PSP] = 9, [R_PRIMASK] = 16, [R_BASEPRI] = 17, [R_FAULTMASK] = 19, [R_CONTROL] = 20 };
    if (reg_get(c, n) == v) return;              /* GDB writes back what it read: no side effects from that */
    if (n == 13) c->r[13] = v & ~3u;
    else if (n < 15) c->r[n] = v;
    else if (n == 15) dbg_set_pc(c, v);
    else if (n == R_XPSR) {                      /* the flags, Thumb bit, IT state; not the exception number */
        apsr_set(c, v);
        c->tbit = v >> 24 & 1;
        c->itstate = (uint8_t)((v >> 25 & 3) | (v >> 8 & 0xFC));
        c->arb = true;
    } else if (n < R_COUNT) {
        uint32_t npriv = c->control & 1;         /* the debugger may, whatever the code may */
        c->control &= ~1u;
        if (n != R_CONTROL) { cpu_msr(c, sysm[n], 0, v); c->control |= npriv; }
        else cpu_msr(c, sysm[n], 0, v);
    }
}

/* ---- packets ----------------------------------------------------------------------------------------------------------- */
static core_t *thread(gdb_t *g, const char *p) { return *p == '2' ? &g->e->core[1] : *p == '1' ? &g->e->core[0] : g->cur; }

static void go(gdb_t *g) { g->resume = g->running = true; }

/* a core that doesn't run can't step: tell so at once, instead of waiting for ever */
static void step(gdb_t *g, core_t *c, uint32_t lo, uint32_t hi)
{
    if (c->state != CORE_RUN && c->state != CORE_SLEEP) { reply(g, g->stop); return; }
    dbg_step(c, lo, hi);
    go(g);
}

static void v_cont(gdb_t *g, const char *p)      /* vCont;ACTION[:THREAD];...: the first step in it, else go on */
{
    for (; *p == ';'; ) {
        char a = *++p;
        uint32_t lo = 0, hi = 0;
        if (*p) p++;
        if (a == 'r') { lo = num(&p); skip(&p, ','); hi = num(&p); }
        else if (a == 'S' || a == 'C') num(&p);  /* a signal: there are none here */
        core_t *c = skip(&p, ':') ? thread(g, p) : g->cur;
        while (*p && *p != ';') p++;
        if (a == 's' || a == 'S' || a == 'r') { step(g, c, lo, hi); return; }
    }
    go(g);
}

static void monitor(gdb_t *g, const char *hex)
{
    char cmd[128], t[900], name[160];
    cmd[from_hex((uint8_t *)cmd, hex, sizeof cmd - 1)] = 0;
    emu_t *e = g->e;
    if (!strcmp(cmd, "info")) {
        int k = snprintf(t, sizeof t, "emulated time %.9f s\n", (double)core_now(g->cur) / PS_PER_S);
        for (int i = 0; i < 2; i++) {
            core_t *c = &e->core[i];
            bool named = symbols_code(e->symbols, c, dbg_pc(c), name, sizeof name);
            k += snprintf(t + k, sizeof t - (size_t)k, "%s (thread %d): %s, pc 0x%08x%s%s%s, %llu instructions, %.3f MHz\n", c->name, i + 1,
                          cpu_state_name(c->state), dbg_pc(c), named ? " <" : "", named ? name : "", named ? ">" : "", (unsigned long long)c->insn_count, (double)c->hz / 1e6);
        }
        reply_text(g, t);
    } else if (!strcmp(cmd, "reset") || !strcmp(cmd, "reset run") || !strcmp(cmd, "reset halt") || !strcmp(cmd, "reset init")) {
        /* at the end of the step under way, which is now; then core A stops before its first instruction */
        emu_request_reset(e, "GDB");
        emu_shrink_step(e, core_now(g->cur));
        if (!strcmp(cmd, "reset") || !strcmp(cmd, "reset run")) { reply(g, "OK"); return; }    /* when the user goes on */
        g->reset_reply = e->dbg_reset_halt = g->resume = true;
    } else if (!strcmp(cmd, "quit")) {
        reply(g, "OK");
        g->quit = e->stop = g->resume = true;
    } else {
        reply_text(g, !strcmp(cmd, "help") || !*cmd ?
                   "info        emulated time, both cores' state\n"
                   "reset       a system reset, when the player goes on (RAM keeps its contents)\n"
                   "reset halt  the same now; core A stops before its first instruction (then: maintenance flush register-cache)\n"
                   "quit        end the emulator\n"
                   : "unknown; `monitor help` lists the commands\n");
    }
}

static void query(gdb_t *g, const char *p)
{
    if (!strncmp(p, "qSupported", 10))
        replyf(g, "PacketSize=%x;QStartNoAckMode+;qXfer:features:read+;qXfer:threads:read+;vContSupported+", PACKET);
    else if (!strcmp(p, "QStartNoAckMode")) { reply(g, "OK"); g->noack = true; }
    else if (!strncmp(p, "qXfer:features:read:target.xml:", 31)) reply_part(g, TARGET_XML, p + 31);
    else if (!strncmp(p, "qXfer:threads:read::", 20)) {
        char t[400];
        snprintf(t, sizeof t, "<?xml version=\"1.0\"?><threads><thread id=\"1\" core=\"0\" name=\"core A\">%s</thread>"
                 "<thread id=\"2\" core=\"1\" name=\"core B\">%s</thread></threads>", cpu_state_name(g->e->core[0].state),
                 cpu_state_name(g->e->core[1].state));
        reply_part(g, t, p + 20);
    }
    else if (!strcmp(p, "qC")) replyf(g, "QC%u", g->cur->id + 1);
    else if (!strcmp(p, "qfThreadInfo")) reply(g, "m1,2");
    else if (!strcmp(p, "qsThreadInfo")) reply(g, "l");
    else if (!strncmp(p, "qThreadExtraInfo,", 17)) {
        core_t *c = thread(g, p + 17);
        char t[40];
        snprintf(t, sizeof t, "%s, %s", c->name, cpu_state_name(c->state));
        reply_text(g, t);
    }
    else if (!strncmp(p, "qAttached", 9)) reply(g, "1");    /* GDB's quit detaches, the player runs on */
    else if (!strncmp(p, "qRcmd,", 6)) monitor(g, p + 6);
    else if (!strncmp(p, "qSymbol", 7)) reply(g, "OK");
    else reply(g, "");
}

static void point(gdb_t *g, const char *p)       /* [Zz]TYPE,ADDR,LENGTH */
{
    bool add = *p++ == 'Z';
    unsigned type = (unsigned)(*p - '0');
    if (type > 4) { reply(g, ""); return; }
    p++;
    skip(&p, ',');
    uint32_t addr = num(&p);
    skip(&p, ',');
    uint32_t len = num(&p);
    enum dbg_kind kind = type < 2 ? DBG_CODE : (enum dbg_kind)(type - 1);
    if (add && !dbg_add(g->e, kind, addr, len)) { reply(g, "E0e"); return; }
    if (!add) dbg_remove(g->e, kind, addr, len);
    reply(g, "OK");
}

static void packet(gdb_t *g, char *s, size_t n)
{
    static uint8_t buf[PACKET];
    const char *p = s + 1;
    core_t *c = g->cur;
    switch (*s) {
    case '?': reply(g, g->stop); return;
    case 'g': {
        size_t k = 0;
        for (unsigned i = 0; i < R_COUNT; i++) { uint32_t v = reg_get(c, i); k += to_hex(g->out + k, &v, 4); }
        reply(g, g->out);
        return;
    }
    case 'G':
        for (unsigned i = 0; i < R_COUNT; i++, p += 8) { uint32_t v; if (from_hex((uint8_t *)&v, p, 4) == 4) reg_set(c, i, v); else break; }
        reply(g, "OK");
        return;
    case 'p': {
        uint32_t r = num(&p), v;
        if (r >= R_COUNT) { reply(g, "E01"); return; }
        v = reg_get(c, r);
        to_hex(g->out, &v, 4);
        reply(g, g->out);
        return;
    }
    case 'P': {
        uint32_t r = num(&p), v;
        if (r >= R_COUNT || !skip(&p, '=') || from_hex((uint8_t *)&v, p, 4) != 4) { reply(g, "E01"); return; }
        reg_set(c, r, v);
        reply(g, "OK");
        return;
    }
    case 'm': {
        uint32_t a = num(&p);
        skip(&p, ',');
        uint32_t want = num(&p), k;
        if (want > PACKET / 2) want = PACKET / 2;
        k = dbg_read(c, a, buf, want);
        if (!k && want) { reply(g, "E0e"); return; }
        to_hex(g->out, buf, k);
        reply(g, g->out);
        return;
    }
    case 'M': case 'X': {
        uint32_t a = num(&p);
        skip(&p, ',');
        uint32_t want = num(&p), k = 0;
        if (want > sizeof buf || !skip(&p, ':')) { reply(g, "E01"); return; }
        if (*s == 'M') k = (uint32_t)from_hex(buf, p, want);
        else
            for (; p < s + n && k < want; p++) buf[k++] = *p == '}' && p + 1 < s + n ? (uint8_t)(*++p ^ 0x20) : (uint8_t)*p;
        reply(g, k == want && dbg_write(c, a, buf, k) == k ? "OK" : "E0e");
        return;
    }
    case 'c': case 'C': case 's': case 'S':
        if (*s == 'C' || *s == 'S') { num(&p); skip(&p, ';'); }
        if (nib(*p) >= 0) dbg_set_pc(c, num(&p));
        if (*s == 's' || *s == 'S') step(g, c, 0, 0);
        else go(g);
        return;
    case 'H':
        if (*p == 'g') g->cur = thread(g, p + 1);
        reply(g, "OK");
        return;
    case 'T': reply(g, *p == '1' || *p == '2' ? "OK" : "E01"); return;
    case 'q': case 'Q': query(g, s); return;
    case 'Z': case 'z': point(g, s); return;
    case 'D': reply(g, "OK"); drop(g, "GDB has detached"); return;
    case 'k': g->quit = g->e->stop = g->resume = true; return;
    case 'v':
        if (!strcmp(s, "vCont?")) reply(g, "vCont;c;C;s;S;r");
        else if (!strncmp(s, "vCont;", 6)) v_cont(g, s + 5);
        else if (!strncmp(s, "vKill", 5)) { reply(g, "OK"); g->quit = g->e->stop = g->resume = true; }
        else reply(g, "");
        return;
    default: reply(g, ""); return;
    }
}

/* the bytes that have come in: whole packets are carried out, until one lets the machine go on; true = Ctrl-C */
static bool take(gdb_t *g)
{
    while (g->nin && g->csock != NET_NONE) {
        size_t used = 1;
        char c = g->in[0];
        if (c == 3) { memmove(g->in, g->in + 1, --g->nin); return true; }
        if (c == '$') {
            char *hash = memchr(g->in, '#', g->nin);
            if (!hash || (size_t)(hash - g->in) + 3 > g->nin) {
                if (g->nin >= sizeof g->in) drop(g, "a packet that is too long");
                return false;
            }
            if (g->running) { drop(g, "a command while the player runs"); return false; }
            size_t n = (size_t)(hash - g->in) - 1;
            uint8_t sum = 0;
            for (size_t i = 0; i < n; i++) sum = (uint8_t)(sum + (uint8_t)g->in[1 + i]);
            bool ok = nib(hash[1]) == sum >> 4 && nib(hash[2]) == (sum & 15);
            if (!g->noack && !net_send(g->csock, ok ? "+" : "-", 1)) { drop(g, "GDB has gone"); return false; }
            used = n + 4;
            if (ok) { *hash = 0; packet(g, g->in + 1, n); }
        }                                        /* else an acknowledgement */
        if (g->csock == NET_NONE) return false;
        memmove(g->in, g->in + used, g->nin -= used);
        if (g->resume) return false;
    }
    return false;
}

static bool receive(gdb_t *g)                    /* false: gone */
{
    long k = net_recv(g->csock, g->in + g->nin, sizeof g->in - g->nin);
    if (k > 0) g->nin += (size_t)k;
    if (k < 0) drop(g, "GDB has gone");
    return k >= 0;
}

/* stopped: answer until the user goes on */
static void serve(gdb_t *g)
{
    uint64_t t0 = compat_monotonic_ns();
    g->resume = false;
    if (g->reset_reply) { g->reset_reply = false; reply(g, "OK"); }
    else if (g->running) reply(g, g->stop);
    g->running = false;
    take(g);                                     /* what came with the last packet */
    while (!g->resume && g->csock != NET_NONE && !g->e->stop) {
        net_wait(g->csock, 20);
        if (receive(g)) take(g);
        if (g->idle && !g->idle(g->idle_ctx)) g->quit = g->e->stop = true;
    }
    if (g->e->stop) emu_shrink_step(g->e, core_now(g->cur));
    g->stopped_ns += compat_monotonic_ns() - t0;
}

/* ---- stops ------------------------------------------------------------------------------------------------------------- */
static void on_stop(void *ctx, core_t *c, int why)
{
    gdb_t *g = ctx;
    unsigned t = c->id + 1;
    g->cur = c;
    switch (why) {
    case DBG_USER: snprintf(g->stop, sizeof g->stop, "T02thread:%u;", t); break;
    case DBG_BREAK: snprintf(g->stop, sizeof g->stop, "T05thread:%u;", t); break;
    case DBG_WATCH:
        snprintf(g->stop, sizeof g->stop, "T05thread:%u;%s:%x;", t, c->dbg_kind == DBG_WRITE ? "watch" : c->dbg_kind == DBG_READ ? "rwatch" : "awatch",
                 c->dbg_watch);
        if (c->dbg_dma) LOGI(g, "the DMA controller %s the watched 0x%08x, not the code at the stop", c->dbg_kind == DBG_READ ? "read" :
                             c->dbg_kind == DBG_WRITE ? "wrote" : "read or wrote", c->dbg_watch);
        break;
    case DBG_LOCKUP: snprintf(g->stop, sizeof g->stop, "T0bthread:%u;", t); break;
    default: snprintf(g->stop, sizeof g->stop, "T05thread:%u;", t); break;
    }
    serve(g);
}

void gdb_poll(gdb_t *g)
{
    if (!g || g->e->stop) return;
    emu_t *e = g->e;
    while (g->csock == NET_NONE) {
        if ((g->csock = net_accept(g->lsock)) != NET_NONE) {
            LOGI(g, "connected, the player is stopped at %.6f s", (double)e->now / PS_PER_S);
            g->wait = g->noack = g->running = false;
            g->nin = 0;
            e->dbg_stop = on_stop;
            e->dbg_ctx = g;
            on_stop(g, &e->core[0], DBG_BKPT);   /* a debugger that connects expects it stopped */
            break;
        }
        if (!g->wait) return;
        uint64_t t0 = compat_monotonic_ns();
        net_wait(g->lsock, 20);
        g->stopped_ns += compat_monotonic_ns() - t0;
        if (g->idle && !g->idle(g->idle_ctx)) { g->quit = e->stop = true; return; }
    }
    if (g->csock == NET_NONE || e->stop) return;
    if (g->reset_reply) return;                  /* GDB waits for the reset */
    for (int k = 0; k < 2 && g->csock != NET_NONE; k++) {
        core_t *c = &e->core[k];
        if (c->state != CORE_LOCKUP) g->lockup_told[k] = false;
        else if (!g->lockup_told[k]) { g->lockup_told[k] = true; on_stop(g, c, DBG_LOCKUP); }
        if (c->state != CORE_RUN && (c->dbg & DBG_HALT)) dbg_before(c);    /* asleep, and DMA wrote a watched word */
    }
    if (g->csock != NET_NONE && !e->stop && receive(g) && take(g)) on_stop(g, &e->core[0], DBG_USER);
}

/* ---- set up ------------------------------------------------------------------------------------------------------------- */
gdb_t *gdb_new(emu_t *e, const char *addr, bool wait, char *err, size_t n)
{
    char where[80];
    net_t l = net_listen("--gdb", addr, where, err, n);
    if (l == NET_NONE) return 0;
    gdb_t *g = calloc(1, sizeof *g);
    if (!g) { net_close(l); snprintf(err, n, "--gdb: no memory"); return 0; }
    g->e = e;
    g->lsock = l;
    g->csock = NET_NONE;
    g->cur = &e->core[0];
    g->wait = wait;
    LOGI(g, "listening; in GDB: target remote %s%s", where, wait ? " (the player starts when you `continue`)" : "");
    return g;
}

void gdb_free(gdb_t *g)
{
    if (!g) return;
    if (g->csock != NET_NONE) {
        if (g->running) reply(g, "W00");
        net_close(g->csock);
    }
    g->e->dbg_stop = 0;
    net_close(g->lsock);
    free(g);
}

void gdb_set_idle(gdb_t *g, bool (*idle)(void *ctx), void *ctx) { g->idle = idle; g->idle_ctx = ctx; }
uint64_t gdb_stopped_ns(const gdb_t *g) { return g ? g->stopped_ns : 0; }
bool gdb_wants_quit(const gdb_t *g) { return g && g->quit; }
