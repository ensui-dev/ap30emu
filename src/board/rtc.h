/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
#ifndef AP30EMU_RTC_H
#define AP30EMU_RTC_H

#include <time.h>
#include "../soc/soc.h"

typedef struct rtc {
    soc_t *soc;
    i2c_slave_t slave;
    uint8_t reg[16];
    unsigned ptr;
    bool first;
    time_t base;                                 /* clock fields (as UTC) at emulated time base_emu */
    emu_time_t base_emu;
} rtc_t;

/* start: seconds since 1970 of the clock fields, or -1 for the host's local time */
void rtc_init(rtc_t *r, soc_t *s, long long start);

#endif
