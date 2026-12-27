/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Host file helpers: POSIX on Linux / macOS / BSD, Win32 on Windows (MinGW-w64).
 * Offsets and sizes are 64-bit everywhere (Windows' off_t is 32-bit).
 */
#ifndef COMPAT_H
#define COMPAT_H

#include <stddef.h>
#include <stdint.h>
#include <time.h>

int     compat_open_read(const char *path);                       /* binary, read-only; -1 + errno on error */
int     compat_open_write(const char *path);                      /* binary, created / truncated */
int     compat_close(int fd);
int64_t compat_pread(int fd, void *buf, size_t n, uint64_t off);  /* bytes read, 0 at the end, -1 on error */
int64_t compat_pwrite(int fd, const void *buf, size_t n, uint64_t off);
int     compat_truncate(int fd, uint64_t size);                   /* 0 on success */
int64_t compat_file_size(int fd);                                 /* -1 on error */
int     compat_rename_replace(const char *from, const char *to);  /* rename over an existing file; 0 on success */

/* make a folder, and the ones above it, unless it is there. 0 if it is a folder that can be written to, else -1 + errno */
int     compat_make_dirs(const char *path);

/* a new empty folder in the system's temporary folder (TMPDIR, /tmp; Windows: %TEMP%), named PREFIX + a
 * unique suffix; its path in buf. 0 on success */
int     compat_temp_dir(char *buf, size_t n, const char *prefix);

/* replace this process with `path` (searched on PATH; on Windows the C runtime starts it and exits) */
int     compat_execv(const char *path, char *const argv[]);

/* gmtime_r / localtime_r / timegm (not in the Windows C runtime) */
void    compat_gmtime(time_t t, struct tm *tm);
void    compat_localtime(time_t t, struct tm *tm);
time_t  compat_timegm(struct tm *tm);

/* wall time for pacing: a monotonic clock in ns, and a sleep */
uint64_t compat_monotonic_ns(void);
void    compat_sleep_us(unsigned us);

#endif
