/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "net.h"
#include "compat.h"

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#define close_sock closesocket
static bool would_block(void) { return WSAGetLastError() == WSAEWOULDBLOCK; }
static void set_nonblock(SOCKET s) { u_long on = 1; ioctlsocket(s, FIONBIO, &on); }
#else
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
typedef int SOCKET;
#define INVALID_SOCKET (-1)
#define close_sock close
static bool would_block(void) { return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR; }
static void set_nonblock(SOCKET s) { fcntl(s, F_SETFL, fcntl(s, F_GETFL, 0) | O_NONBLOCK); }
#endif
#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif

net_t net_listen(const char *what, const char *addr, char *where, char *err, size_t n)
{
#ifdef _WIN32
    static bool wsa;
    if (!wsa) { WSADATA w; if (WSAStartup(MAKEWORD(2, 2), &w)) { snprintf(err, n, "%s: no Winsock", what); return NET_NONE; } wsa = true; }
#endif
    char host[64] = "127.0.0.1";
    const char *colon = strrchr(addr, ':');
    if (colon) {
        size_t hl = (size_t)(colon - addr);
        if (hl >= sizeof host) { snprintf(err, n, "%s: bad address \"%s\"", what, addr); return NET_NONE; }
        memcpy(host, addr, hl);
        host[hl] = 0;
    }
    const char *digits = colon ? colon + 1 : addr;
    char *end;
    long port = strtol(digits, &end, 10);
    struct sockaddr_in a;
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    if (!*digits || *end || port < 0 || port > 65535 || inet_pton(AF_INET, host, &a.sin_addr) != 1) {
        snprintf(err, n, "%s: give PORT or IPv4-ADDRESS:PORT, not \"%s\"", what, addr);
        return NET_NONE;
    }
    a.sin_port = htons((uint16_t)port);
    SOCKET l = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    if (l != INVALID_SOCKET) setsockopt(l, SOL_SOCKET, SO_REUSEADDR, (const char *)&one, sizeof one);
    if (l == INVALID_SOCKET || bind(l, (struct sockaddr *)&a, sizeof a) || listen(l, 2)) {
        snprintf(err, n, "%s: cannot listen on %s:%ld (in use?)", what, host, port);
        if (l != INVALID_SOCKET) close_sock(l);
        return NET_NONE;
    }
    socklen_t al = sizeof a;
    getsockname(l, (struct sockaddr *)&a, &al);
    set_nonblock(l);
    snprintf(where, 80, "%s:%u", host, (unsigned)ntohs(a.sin_port));
    return (net_t)l;
}

net_t net_accept(net_t l)
{
    SOCKET s = accept((SOCKET)l, 0, 0);
    if (s == INVALID_SOCKET) return NET_NONE;
    int one = 1;
    setsockopt(s, IPPROTO_TCP, TCP_NODELAY, (const char *)&one, sizeof one);
#ifdef SO_NOSIGPIPE
    setsockopt(s, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof one);
#endif
    set_nonblock(s);
    return (net_t)s;
}

long net_recv(net_t s, void *buf, size_t n)
{
    long k = (long)recv((SOCKET)s, buf, (int)(n > 1u << 30 ? 1u << 30 : n), 0);
    if (k > 0) return k;
    return k < 0 && would_block() ? 0 : -1;
}

bool net_send(net_t s, const void *buf, size_t n)
{
    const char *p = buf;
    uint64_t t0 = compat_monotonic_ns();
    while (n) {
        long k = (long)send((SOCKET)s, p, (int)(n > 1u << 30 ? 1u << 30 : n), MSG_NOSIGNAL);
        if (k > 0) { p += k; n -= (size_t)k; t0 = compat_monotonic_ns(); continue; }
        if (!(k < 0 && would_block()) || compat_monotonic_ns() - t0 > 5000000000ull) return false;
        compat_sleep_us(200);
    }
    return true;
}

void net_wait(net_t s, unsigned ms)
{
    fd_set r;
    FD_ZERO(&r);
    FD_SET((SOCKET)s, &r);
    struct timeval tv = { (long)(ms / 1000), (long)(ms % 1000) * 1000 };
    select((int)s + 1, &r, 0, 0, &tv);
}

void net_close(net_t s) { if (s != NET_NONE) close_sock((SOCKET)s); }
