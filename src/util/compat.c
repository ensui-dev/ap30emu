/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
#include "compat.h"

#include <errno.h>
#include <string.h>

#ifdef _WIN32
#include <direct.h>
#include <fcntl.h>
#include <io.h>
#include <process.h>
#include <stdio.h>
#include <sys/stat.h>
#include <windows.h>

int compat_open_read(const char *path) { return _open(path, _O_RDONLY | _O_BINARY | _O_NOINHERIT); }

int compat_open_write(const char *path)
{
    return _open(path, _O_WRONLY | _O_CREAT | _O_TRUNC | _O_BINARY | _O_NOINHERIT, _S_IREAD | _S_IWRITE);
}

int compat_close(int fd) { return _close(fd); }

/* ReadFile / WriteFile with an OVERLAPPED offset on a synchronous handle = pread / pwrite */
int64_t compat_pread(int fd, void *buf, size_t n, uint64_t off)
{
    HANDLE h = (HANDLE)_get_osfhandle(fd);
    OVERLAPPED o = { 0 };
    o.Offset = (DWORD)off;
    o.OffsetHigh = (DWORD)(off >> 32);
    DWORD got = 0;
    if (!ReadFile(h, buf, (DWORD)n, &got, &o)) return GetLastError() == ERROR_HANDLE_EOF ? 0 : -1;
    return got;
}

int64_t compat_pwrite(int fd, const void *buf, size_t n, uint64_t off)
{
    HANDLE h = (HANDLE)_get_osfhandle(fd);
    OVERLAPPED o = { 0 };
    o.Offset = (DWORD)off;
    o.OffsetHigh = (DWORD)(off >> 32);
    DWORD put = 0;
    if (!WriteFile(h, buf, (DWORD)n, &put, &o)) return -1;
    return put;
}

int compat_truncate(int fd, uint64_t size) { return _chsize_s(fd, (__int64)size) ? -1 : 0; }

int64_t compat_file_size(int fd) { return _filelengthi64(fd); }

int compat_rename_replace(const char *from, const char *to)
{
    if (MoveFileExA(from, to, MOVEFILE_REPLACE_EXISTING)) return 0;
    errno = EACCES;
    return -1;
}

static int make_dir(const char *path) { return _mkdir(path); }
static int is_sep(char c) { return c == '/' || c == '\\'; }
static int writable(const char *path) { return _access(path, 2); }

int compat_temp_dir(char *buf, size_t n, const char *prefix)
{
    char base[MAX_PATH + 1];
    DWORD len = GetTempPathA(sizeof base, base);
    if (!len || len > MAX_PATH) return -1;
    for (unsigned i = 0; i < 100; i++) {
        snprintf(buf, n, "%s%s%08lx%02u", base, prefix, (unsigned long)GetTickCount() ^ GetCurrentProcessId(), i);
        if (CreateDirectoryA(buf, 0)) return 0;
        if (GetLastError() != ERROR_ALREADY_EXISTS) return -1;
    }
    return -1;
}

int compat_execv(const char *path, char *const argv[])
{
    return (int)_execvp(path, (const char *const *)argv);
}

void compat_gmtime(time_t t, struct tm *tm) { gmtime_s(tm, &t); }
void compat_localtime(time_t t, struct tm *tm) { localtime_s(tm, &t); }
time_t compat_timegm(struct tm *tm) { return _mkgmtime(tm); }


uint64_t compat_monotonic_ns(void)
{
    static LARGE_INTEGER f;
    LARGE_INTEGER c;
    if (!f.QuadPart) QueryPerformanceFrequency(&f);
    QueryPerformanceCounter(&c);
    return (uint64_t)((double)c.QuadPart * 1e9 / (double)f.QuadPart);
}

void compat_sleep_us(unsigned us) { Sleep(us >= 1000 ? us / 1000 : 1); }

#else
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

int compat_open_read(const char *path) { return open(path, O_RDONLY | O_CLOEXEC); }
int compat_open_write(const char *path) { return open(path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644); }
int compat_close(int fd) { return close(fd); }
int64_t compat_pread(int fd, void *buf, size_t n, uint64_t off) { return pread(fd, buf, n, (off_t)off); }
int64_t compat_pwrite(int fd, const void *buf, size_t n, uint64_t off) { return pwrite(fd, buf, n, (off_t)off); }
int compat_truncate(int fd, uint64_t size) { return ftruncate(fd, (off_t)size); }

int64_t compat_file_size(int fd)
{
    struct stat st;
    return fstat(fd, &st) ? -1 : (int64_t)st.st_size;
}

int compat_rename_replace(const char *from, const char *to) { return rename(from, to); }

static int make_dir(const char *path) { return mkdir(path, 0777); }
static int is_sep(char c) { return c == '/'; }
static int writable(const char *path) { return access(path, W_OK | X_OK); }

int compat_temp_dir(char *buf, size_t n, const char *prefix)
{
    const char *base = getenv("TMPDIR");
    if (!base || !*base) base = "/tmp";
    if ((size_t)snprintf(buf, n, "%s/%sXXXXXX", base, prefix) >= n) return -1;
    return mkdtemp(buf) ? 0 : -1;
}

int compat_execv(const char *path, char *const argv[]) { return execvp(path, argv); }

void compat_gmtime(time_t t, struct tm *tm) { gmtime_r(&t, tm); }
void compat_localtime(time_t t, struct tm *tm) { localtime_r(&t, tm); }
time_t compat_timegm(struct tm *tm) { return timegm(tm); }

uint64_t compat_monotonic_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

void compat_sleep_us(unsigned us)
{
    struct timespec ts = { (time_t)(us / 1000000u), (long)(us % 1000000u) * 1000L };
    nanosleep(&ts, 0);
}

#endif

int compat_make_dirs(const char *path)
{
    char p[1024];
    size_t n = strlen(path);
    if (!n || n >= sizeof p) { errno = n ? ENAMETOOLONG : ENOENT; return -1; }
    memcpy(p, path, n + 1);
    while (n > 1 && is_sep(p[n - 1])) p[--n] = 0;   /* Windows' stat does not take "dir/" */
    for (size_t i = 1; i < n; i++) {                /* the folders above it; the last step reports what went wrong */
        if (!is_sep(p[i]) || is_sep(p[i - 1])) continue;
        char c = p[i];
        p[i] = 0;
        make_dir(p);
        p[i] = c;
    }
    struct stat st;
    int why = make_dir(p) ? errno : 0;
    if (stat(p, &st)) { errno = why; return -1; }
    if ((st.st_mode & S_IFMT) != S_IFDIR) { errno = ENOTDIR; return -1; }
    return writable(p);
}
