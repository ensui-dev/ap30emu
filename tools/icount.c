/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * Developer tool (Linux): run a command and print the user-mode instructions it retired, counted by the
 * CPU through perf_event_open (children included). Deterministic to about 1e-7 for the same input, and
 * runs at native speed, unlike valgrind; wall time on a shared host is not comparable between runs.
 *   cc -O2 -o build/icount tools/icount.c
 *   build/icount build/ap30emu IMAGE --headless --until 20s --rtc "2026-11-25 12:00:00" --log-level 0
 * Needs kernel.perf_event_paranoid <= 2.
 */
#define _GNU_SOURCE
#include <linux/perf_event.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <unistd.h>
int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: icount COMMAND [ARGS...]\n"); return 2; }
    struct perf_event_attr a; memset(&a, 0, sizeof a);
    a.type = PERF_TYPE_HARDWARE; a.size = sizeof a; a.config = PERF_COUNT_HW_INSTRUCTIONS;
    a.disabled = 1; a.exclude_kernel = 1; a.exclude_hv = 1; a.inherit = 1; a.enable_on_exec = 1;
    int go[2]; if (pipe(go)) return 1;
    pid_t p = fork();
    if (!p) { char ch; close(go[1]); if (read(go[0], &ch, 1) < 0) _exit(127); execvp(argv[1], argv + 1); _exit(127); }
    int fd = (int)syscall(SYS_perf_event_open, &a, p, -1, -1, 0);
    if (fd < 0) { perror("perf_event_open"); return 1; }
    close(go[0]); if (write(go[1], "x", 1) < 0) return 1; close(go[1]);
    int st; waitpid(p, &st, 0);
    uint64_t n = 0; if (read(fd, &n, sizeof n) != sizeof n) return 1;
    fprintf(stderr, "user instructions: %llu\n", (unsigned long long)n);
    return 0;
}
