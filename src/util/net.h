/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* TCP servers for one client at a time (USB/IP, GDB): the same calls on Windows and elsewhere. */
#ifndef AP30EMU_NET_H
#define AP30EMU_NET_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef intptr_t net_t;                          /* a socket */
#define NET_NONE ((net_t)-1)

/* listen on "PORT" (127.0.0.1) or "ADDR:PORT"; port 0 picks a free one. The address in use goes to where (at least 80
 * bytes). NET_NONE and a message in err, which starts with what, on failure */
net_t net_listen(const char *what, const char *addr, char *where, char *err, size_t n);
/* a waiting client, or NET_NONE; never blocks. Neither do later calls on it */
net_t net_accept(net_t l);
/* bytes read, 0 = nothing there now, -1 = the client is gone */
long net_recv(net_t s, void *buf, size_t n);
/* all of it; false = gone, or it read nothing for 5 s */
bool net_send(net_t s, const void *buf, size_t n);
/* wait until s can be read (a client waits, for a listening one), at most ms */
void net_wait(net_t s, unsigned ms);
void net_close(net_t s);

#endif
