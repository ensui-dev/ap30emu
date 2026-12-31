/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Test firmware for --timing-report: three ADC conversions, one after the other. */
#include <stdint.h>
#define R(a) (*(volatile uint32_t *)(a))
#define ADC 0x400D0000u

int main(void)
{
    for (int i = 0; i < 3; i++) {
        R(ADC + 8) = 0;
        R(ADC + 8) = 1u << 3 | 1u << 4;
        while (R(ADC + 4) & 1) { }
    }
    for (;;) { }
}
