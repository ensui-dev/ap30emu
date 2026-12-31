/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Test firmware for the key signal: reads the key line all the time and leaves its code, Power (bit 16) and the wheel's A (17)
 * and B (18) at one address for --watch. */
#include <stdint.h>
#define R(a) (*(volatile uint32_t *)(a))
#define ADC 0x400D0000u
#define GPIO2 0x50030000u
#define PINS R(GPIO2 + 0x50u)

int main(void)
{
    for (;;) {
        R(ADC + 8) = 0;
        R(ADC + 8) = 1u << 3 | 1u << 4 | 1u;
        while (R(ADC + 4) & 1) { }
        uint32_t p = PINS;
        R(0x03080000u) = R(ADC) | (p >> 5 & 1) << 16 | (p & 1) << 17 | (p >> 9 & 1) << 18;
    }
}
