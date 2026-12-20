/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * USB/IP server (see usbip.h). Protocol: USB/IP version 1.1.1 as documented for the Linux kernel (usbip_protocol):
 * OP_REQ_DEVLIST / OP_REQ_IMPORT before the import, then USBIP_CMD_SUBMIT / CMD_UNLINK with RET_SUBMIT / RET_UNLINK
 * replies, all fields big-endian. URBs are carried out one at a time, in order, through the host's transfer engine
 * at emulated time; the socket is polled every emulated millisecond (a host event, not part of the machine). The
 * client's SET_ADDRESS never reaches the device (the server addressed it). Isochronous URBs are refused.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "usbip.h"
#include "host_int.h"
#include "../soc/soc.h"
#include "../soc/usbotg.h"

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
typedef SOCKET sock_t;
#define BAD_SOCK INVALID_SOCKET
#define close_sock closesocket
static bool would_block(void) { return WSAGetLastError() == WSAEWOULDBLOCK; }
static void set_nonblock(sock_t s) { u_long on = 1; ioctlsocket(s, FIONBIO, &on); }
#else
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>
typedef int sock_t;
#define BAD_SOCK (-1)
#define close_sock close
static bool would_block(void) { return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR; }
static void set_nonblock(sock_t s) { fcntl(s, F_SETFL, fcntl(s, F_GETFL, 0) | O_NONBLOCK); }
#endif

#include "../util/compat.h"

enum { OP_REQ_DEVLIST = 0x8005, OP_REP_DEVLIST = 0x0005, OP_REQ_IMPORT = 0x8003, OP_REP_IMPORT = 0x0003 };
enum { CMD_SUBMIT = 1, CMD_UNLINK = 2, RET_SUBMIT = 3, RET_UNLINK = 4 };
#define USBIP_VERSION 0x0111
#define BUSID "1-1"
#define MAX_URB_LEN (16u << 20)
#define ECONNRESET_NEG (-104)

typedef struct urb {
    uint32_t seqnum, dir, ep, flags, len;
    uint8_t setup[8];
    uint8_t *buf;
    struct urb *next;
} urb_t;

struct usbip {
    soc_t *s;
    emu_t *e;
    usbhost_t *h;
    event_t ev;
    sock_t lsock, csock;
    bool imported;
    uint8_t *rx;
    size_t rx_n, rx_cap;
    urb_t *head, *tail, *cur;
    uint64_t urbs, bytes;
};

#define LOGI(u, ...) emu_log((u)->e, LOG_INFO, "usbip: " __VA_ARGS__)
#define LOGD(u, ...) emu_log((u)->e, LOG_DEBUG, "usbip: " __VA_ARGS__)

static void put16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static void put32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v; }
static uint32_t get16(const uint8_t *p) { return (uint32_t)p[0] << 8 | p[1]; }
static uint32_t get32(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }

/* ---- the client connection --------------------------------------------------------------------------------------- */
static void free_urbs(usbip_t *u)
{
    if (u->cur) { usbhost_cancel(u->h); free(u->cur->buf); free(u->cur); u->cur = 0; }
    while (u->head) { urb_t *n = u->head->next; free(u->head->buf); free(u->head); u->head = n; }
    u->tail = 0;
}

static void drop_client(usbip_t *u, const char *why)
{
    if (u->csock == BAD_SOCK) return;
    LOGI(u, "client %s%s", why, u->imported ? " (the device is detached from it)" : "");
    close_sock(u->csock);
    u->csock = BAD_SOCK;
    u->imported = false;
    u->rx_n = 0;
    free_urbs(u);
}

/* blocking send of a whole reply (the client reads promptly; give up after 5 s) */
static bool send_all(usbip_t *u, const uint8_t *p, size_t n)
{
    uint64_t t0 = compat_monotonic_ns();
    while (n) {
        long k = (long)send(u->csock, (const char *)p, (int)(n > 1u << 30 ? 1u << 30 : n), 0);
        if (k > 0) { p += k; n -= (size_t)k; continue; }
        if (k < 0 && would_block() && compat_monotonic_ns() - t0 < 5000000000ull) { compat_sleep_us(200); continue; }
        drop_client(u, "stopped reading");
        return false;
    }
    return true;
}

/* the usbip_usb_device record: path, busid, bus/dev numbers, speed, ids, classes, configuration */
static void device_record(usbip_t *u, uint8_t *p)
{
    unsigned cfg_len;
    const uint8_t *d = usbhost_device_desc(u->h), *c = usbhost_config_desc(u->h, &cfg_len);
    memset(p, 0, 312);
    snprintf((char *)p, 256, "/sys/devices/ap30emu/usb1/" BUSID);
    snprintf((char *)p + 256, 32, BUSID);
    put32(p + 288, 1);                           /* busnum */
    put32(p + 292, 1);                           /* devnum = the address the server gave it */
    put32(p + 296, usbotg_speed(u->s) == 0 ? 3 : usbotg_speed(u->s) == 1 ? 2 : 1);   /* USB_SPEED_HIGH / FULL / LOW */
    put16(p + 300, (uint32_t)(d[8] | d[9] << 8));
    put16(p + 302, (uint32_t)(d[10] | d[11] << 8));
    put16(p + 304, (uint32_t)(d[12] | d[13] << 8));
    p[306] = d[4]; p[307] = d[5]; p[308] = d[6];
    p[309] = cfg_len >= 9 ? c[5] : 0;            /* bConfigurationValue */
    p[310] = d[17];
    p[311] = cfg_len >= 9 ? c[4] : 0;            /* bNumInterfaces */
}

static void reply_devlist(usbip_t *u)
{
    uint8_t out[12 + 312 + 4 * 32];
    memset(out, 0, sizeof out);
    put16(out, USBIP_VERSION);
    put16(out + 2, OP_REP_DEVLIST);
    size_t n = 12;
    if (usbhost_ready(u->h)) {
        put32(out + 8, 1);
        device_record(u, out + 12);
        n += 312;
        unsigned cfg_len, nif = 0;
        const uint8_t *c = usbhost_config_desc(u->h, &cfg_len);
        for (unsigned i = 0; i + 2 <= cfg_len && c[i] >= 2 && nif < 32; i += c[i])
            if (c[i + 1] == 4 && c[i] >= 9 && c[i + 3] == 0) {   /* alternate setting 0 of each interface */
                out[n] = c[i + 5]; out[n + 1] = c[i + 6]; out[n + 2] = c[i + 7];
                n += 4;
                nif++;
            }
    }
    LOGD(u, "device list: %u device(s)", usbhost_ready(u->h) ? 1u : 0u);
    send_all(u, out, n);
}

static void reply_import(usbip_t *u, const char *busid)
{
    uint8_t out[8 + 312];
    memset(out, 0, sizeof out);
    put16(out, USBIP_VERSION);
    put16(out + 2, OP_REP_IMPORT);
    bool ok = !strcmp(busid, BUSID) && usbhost_ready(u->h);
    if (!ok) {
        put32(out + 4, 1);
        LOGI(u, "import of %s refused (%s)", busid, strcmp(busid, BUSID) ? "no such bus id" :
             "the player is not connected yet: plug the cable in and choose the USB mode");
        send_all(u, out, 8);
        return;
    }
    device_record(u, out + 8);
    if (!send_all(u, out, sizeof out)) return;
    const uint8_t *d = usbhost_device_desc(u->h);
    u->imported = true;
    LOGI(u, "device %04x:%04x attached by the client", d[8] | d[9] << 8, d[10] | d[11] << 8);
}

/* ---- URBs ------------------------------------------------------------------------------------------------------- */
static void send_ret_submit(usbip_t *u, const urb_t *r, int status, unsigned actual)
{
    uint8_t hdr[48];
    memset(hdr, 0, sizeof hdr);
    put32(hdr, RET_SUBMIT);
    put32(hdr + 4, r->seqnum);
    put32(hdr + 20, (uint32_t)status);
    put32(hdr + 24, actual);
    bool in = r->dir == 1;
    if (!send_all(u, hdr, sizeof hdr)) return;
    if (in && actual) send_all(u, r->buf, actual);
    u->urbs++;
    u->bytes += actual;
}

static void start_next(usbip_t *u);

static void urb_done(void *ctx, int status, unsigned actual)
{
    usbip_t *u = ctx;
    urb_t *r = u->cur;
    u->cur = 0;
    if (!r) return;
    LOGD(u, "URB %u ep %u %s: status %d, %u of %u bytes", r->seqnum, r->ep, r->dir ? "in" : "out", status, actual, r->len);
    if (u->csock != BAD_SOCK) send_ret_submit(u, r, status, actual);
    free(r->buf);
    free(r);
    start_next(u);
}

static void start_next(usbip_t *u)
{
    if (u->cur || !u->head || !usbhost_ready(u->h) || usbhost_busy(u->h)) return;
    urb_t *r = u->head;
    u->head = r->next;
    if (!u->head) u->tail = 0;
    u->cur = r;
    if (r->ep == 0) {
        if ((r->setup[0] & 0x7F) == 0 && r->setup[1] == 5) {   /* SET_ADDRESS: the server addressed the device */
            urb_done(u, 0, 0);
            return;
        }
        usbhost_control(u->h, r->setup, r->buf, urb_done, u);
    } else {
        usbhost_bulk(u->h, r->dir == 1, r->ep, r->buf, r->len, (r->flags & 0x40) != 0, urb_done, u);
    }
}

static bool handle_unlink(usbip_t *u, const uint8_t *p)
{
    uint32_t seq = get32(p + 4), target = get32(p + 20);
    int status = 0;
    if (u->cur && u->cur->seqnum == target) {
        usbhost_cancel(u->h);
        free(u->cur->buf);
        free(u->cur);
        u->cur = 0;
        status = ECONNRESET_NEG;
    } else {
        for (urb_t **pp = &u->head, *prev = 0; *pp; prev = *pp, pp = &(*pp)->next)
            if ((*pp)->seqnum == target) {
                urb_t *r = *pp;
                *pp = r->next;
                if (u->tail == r) u->tail = prev;
                free(r->buf);
                free(r);
                status = ECONNRESET_NEG;
                break;
            }
    }
    LOGD(u, "unlink of URB %u: %s", target, status ? "cancelled" : "already done");
    uint8_t out[48];
    memset(out, 0, sizeof out);
    put32(out, RET_UNLINK);
    put32(out + 4, seq);
    put32(out + 20, (uint32_t)status);
    if (!send_all(u, out, sizeof out)) return false;
    start_next(u);
    return true;
}

/* parse what has arrived; false when the connection was dropped */
static bool parse(usbip_t *u)
{
    for (;;) {
        uint8_t *p = u->rx;
        size_t used;
        if (!u->imported) {
            if (u->rx_n < 8) return true;
            uint32_t code = get16(p + 2);
            if (code == OP_REQ_DEVLIST) {
                used = 8;
                reply_devlist(u);
            } else if (code == OP_REQ_IMPORT) {
                if (u->rx_n < 40) return true;
                char busid[33];
                memcpy(busid, p + 8, 32);
                busid[32] = 0;
                used = 40;
                reply_import(u, busid);
            } else {
                drop_client(u, "sent an unknown request");
                return false;
            }
        } else {
            if (u->rx_n < 48) return true;
            uint32_t cmd = get32(p);
            if (cmd == CMD_SUBMIT) {
                uint32_t dir = get32(p + 12), ep = get32(p + 16), len = get32(p + 24), npk = get32(p + 32);
                if (len > MAX_URB_LEN || ep > 15) { drop_client(u, "sent a malformed URB"); return false; }
                size_t need = 48 + (dir == 0 ? len : 0);
                if (u->rx_n < need) return true;
                urb_t *r = calloc(1, sizeof *r);
                r->seqnum = get32(p + 4);
                r->dir = dir;
                r->ep = ep;
                r->flags = get32(p + 20);
                r->len = len;
                memcpy(r->setup, p + 40, 8);
                r->buf = calloc(1, len ? len : 1);
                if (dir == 0 && len) memcpy(r->buf, p + 48, len);
                used = need;
                if (npk != 0 && npk != 0xFFFFFFFFu) {   /* isochronous: not supported */
                    send_ret_submit(u, r, -18, 0);    /* -EXDEV */
                    free(r->buf);
                    free(r);
                } else {
                    if (u->tail) u->tail->next = r; else u->head = r;
                    u->tail = r;
                }
            } else if (cmd == CMD_UNLINK) {
                used = 48;
                if (!handle_unlink(u, p)) return false;
            } else {
                drop_client(u, "sent an unknown command");
                return false;
            }
        }
        if (u->csock == BAD_SOCK) return false;
        memmove(u->rx, u->rx + used, u->rx_n - used);
        u->rx_n -= used;
    }
}

/* ---- polling ---------------------------------------------------------------------------------------------------- */
static void service(emu_t *e, void *arg)
{
    usbip_t *u = arg;
    if (u->csock == BAD_SOCK) {
        struct sockaddr_in a;
        socklen_t al = sizeof a;
        sock_t c = accept(u->lsock, (struct sockaddr *)&a, &al);
        if (c != BAD_SOCK) {
            int one = 1;
            setsockopt(c, IPPROTO_TCP, TCP_NODELAY, (const char *)&one, sizeof one);
            set_nonblock(c);
            u->csock = c;
            u->rx_n = 0;
            char ip[64];
            inet_ntop(AF_INET, &a.sin_addr, ip, sizeof ip);
            LOGD(u, "client %s connected", ip);
        }
    }
    if (u->csock != BAD_SOCK) {
        for (;;) {
            if (u->rx_cap - u->rx_n < 65536) {
                u->rx_cap = u->rx_cap ? 2 * u->rx_cap : 1u << 20;
                u->rx = realloc(u->rx, u->rx_cap);
            }
            long k = (long)recv(u->csock, (char *)u->rx + u->rx_n, (int)(u->rx_cap - u->rx_n), 0);
            if (k > 0) { u->rx_n += (size_t)k; continue; }
            if (k == 0) { drop_client(u, "disconnected"); break; }
            if (!would_block()) drop_client(u, "connection failed");
            break;
        }
        if (u->csock != BAD_SOCK && parse(u)) start_next(u);
    }
    event_schedule(e, &u->ev, emu_now(e) + PS_PER_MS);
}

static void on_device(void *ctx, bool ready)
{
    usbip_t *u = ctx;
    if (ready) {
        const uint8_t *d = usbhost_device_desc(u->h);
        LOGI(u, "device %04x:%04x ready to attach as bus id " BUSID, d[8] | d[9] << 8, d[10] | d[11] << 8);
    } else if (u->imported)
        drop_client(u, "lost the device (unplugged or reset)");
}

usbip_t *usbip_new(soc_t *s, usbhost_t *h, const char *addr, char *err, size_t n)
{
#ifdef _WIN32
    static bool wsa;
    if (!wsa) { WSADATA w; if (WSAStartup(MAKEWORD(2, 2), &w)) { snprintf(err, n, "--usbip: no Winsock"); return 0; } wsa = true; }
#endif
    char host[64] = "127.0.0.1";
    const char *colon = strrchr(addr, ':');
    if (colon) {
        size_t hl = (size_t)(colon - addr);
        if (hl >= sizeof host) { snprintf(err, n, "--usbip: bad address \"%s\"", addr); return 0; }
        memcpy(host, addr, hl);
        host[hl] = 0;
    }
    char *end;
    long port = strtol(colon ? colon + 1 : addr, &end, 10);
    struct sockaddr_in a;
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    if (*end || port < 0 || port > 65535 || inet_pton(AF_INET, host, &a.sin_addr) != 1) {
        snprintf(err, n, "--usbip: give PORT or IPv4-ADDRESS:PORT, not \"%s\"", addr);
        return 0;
    }
    a.sin_port = htons((uint16_t)port);
    sock_t l = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    setsockopt(l, SOL_SOCKET, SO_REUSEADDR, (const char *)&one, sizeof one);
    if (l == BAD_SOCK || bind(l, (struct sockaddr *)&a, sizeof a) || listen(l, 2)) {
        snprintf(err, n, "--usbip: cannot listen on %s:%ld (in use?)", host, port);
        if (l != BAD_SOCK) close_sock(l);
        return 0;
    }
    socklen_t al = sizeof a;
    getsockname(l, (struct sockaddr *)&a, &al);
    set_nonblock(l);
    usbip_t *u = calloc(1, sizeof *u);
    u->s = s;
    u->e = s->emu;
    u->h = h;
    u->lsock = l;
    u->csock = BAD_SOCK;
    usbhost_set_listener(h, on_device, u);
    event_init(&u->ev, service, u);
    event_host(&u->ev);
    event_schedule(u->e, &u->ev, emu_now(u->e) + PS_PER_MS);
    LOGI(u, "listening on %s:%u", host, (unsigned)ntohs(a.sin_port));
    return u;
}

void usbip_free(usbip_t *u)
{
    if (!u) return;
    if (u->urbs) LOGI(u, "%llu URBs, %llu bytes to the client", (unsigned long long)u->urbs, (unsigned long long)u->bytes);
    drop_client(u, "closed");
    usbhost_set_listener(u->h, 0, 0);
    event_cancel(u->e, &u->ev);
    close_sock(u->lsock);
    free(u->rx);
    free(u);
}
