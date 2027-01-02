/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Test firmware for the script lines `irq`, `dmac1 N stall` and `i2c0 nak`: RESULT ends as 1 if all went well, else as the
 * line. Interrupts are masked and read from the NVIC's pending bits. The script's times: see the test. */
#include <stdint.h>
#define R(a) (*(volatile uint32_t *)(a))
#define RESULT R(0x03080000u)
#define T1 0x400E0020u                           /* timer 1, counts down at 24 MHz */
#define CHEN R(0x600003A0u)
#define RAW_TFR R(0x600002C0u)
#define SRC 0x03060000u
#define DST 0x03070000u
#define ISER R(0xE000E100u)
#define ICER R(0xE000E180u)
#define ISPR R(0xE000E200u)
#define ICPR R(0xE000E280u)
#define DMA_IRQ (1u << 6)
#define I2C0 0x40040000u
#define NAK 64u
#define DONE 4u
#define CHECK(x) do { if (!(x)) { RESULT = __LINE__; for (;;) { } } } while (0)

static void until_us(uint32_t us) { while (0xFFFFFFFFu - R(T1 + 8) < us * 24u) { } }

static void start(void)                          /* channel 0, one word, with its interrupt */
{
    R(DST) = 0;
    R(0x60000000u) = SRC; R(0x60000008u) = DST; R(0x60000018u) = 1u | (2u << 1) | (2u << 4); R(0x6000001Cu) = 1;
    R(0x60000040u) = 0xC00; R(0x60000044u) = 0;
    CHEN = 0x101;
}

static int copy(void)                            /* did its interrupt arrive? */
{
    start();
    while (CHEN & 1) { }
    CHECK(R(DST) == R(SRC) && (RAW_TFR & 1));
    for (volatile int i = 0; i < 20; i++) { }
    int came = (ISPR & DMA_IRQ) != 0;
    ICPR = DMA_IRQ;                              /* the channel still asks: what is pending stays (ARM DUI 0552A, 4.2.9) */
    CHECK(((ISPR & DMA_IRQ) != 0) == came);
    R(0x60000338u) = 1;                          /* the cause cleared, then what is pending */
    ICPR = DMA_IRQ;
    CHECK(!(ISPR & DMA_IRQ));
    return came;
}

/* starts a copy whose interrupt comes 3 ms late: 0 if it is there at `us` but wasn't 1 ms before */
static int copy_late(uint32_t us, int clear)
{
    ICPR = DMA_IRQ;                              /* what earlier steps left */
    start();
    while (CHEN & 1) { }
    if (clear) R(0x60000338u) = 1;
    until_us(us - 1000);
    CHECK(!(ISPR & DMA_IRQ));
    until_us(us + 1000);
    return !(ISPR & DMA_IRQ);
}

static uint32_t ask_rtc(void)
{
    R(I2C0) = 1;
    R(I2C0 + 0x1C) = 0x7F;
    R(I2C0 + 0x100) = 0x00A2;                    /* the clock chip's address, register 0 */
    R(I2C0 + 0x10) = 2;
    while (!(R(I2C0 + 0x1C) & (NAK | DONE))) { }
    uint32_t r = R(I2C0 + 0x1C) & (NAK | DONE);
    R(I2C0) = 1u | 16u;                          /* STOP */
    R(I2C0) = 0;
    if (r & NAK) { R(0x401800C4u) = 0x04000400u; R(0x401800C4u) = 0x04000000u; }   /* the block hangs after a NAK */
    return r;
}

int main(void)
{
    RESULT = 0;
    __asm__ volatile("cpsid i");
    R(T1) = 0xFFFFFFFFu; R(T1 + 4) = 0; R(T1 + 0x10) = 1;
    R(SRC) = 0x5A5A1234;
    R(0x60000398u) = 1;
    R(0x60000310u) = 0x101;                      /* transfer interrupt of channel 0 */
    ISER = DMA_IRQ;
    CHECK(copy());
    until_us(6000);                              /* 5 ms: the next two get lost */
    ICER = DMA_IRQ;
    CHECK(!(ISPR & DMA_IRQ));
    start();                                     /* one that nobody waits for isn't counted */
    while (CHEN & 1) { }
    R(0x60000338u) = 1;
    ICPR = DMA_IRQ;
    ISER = DMA_IRQ;
    CHECK(!copy());
    until_us(9000);
    CHECK(!copy());
    CHECK(copy());
    until_us(12000);                             /* 11 ms: one without a cause */
    CHECK((ISPR & DMA_IRQ) && !RAW_TFR);
    ICPR = DMA_IRQ;
    until_us(16000);                             /* 15 ms: channel 0 moves nothing for 5 ms */
    start();
    until_us(19000);
    CHECK((CHEN & 1) && !R(DST) && !RAW_TFR);
    until_us(21000);
    CHECK(!(CHEN & 1) && R(DST) == R(SRC));
    R(0x60000338u) = 1;
    until_us(26000);                             /* 25 ms: for good; but it can be disabled */
    start();
    until_us(30000);
    CHECK((CHEN & 1) && !R(DST));
    CHEN = 0x100;
    CHECK(!(CHEN & 1));
    CHECK(ask_rtc() == DONE);
    until_us(36000);                             /* 35 ms: two addresses without an answer */
    CHECK(ask_rtc() == NAK);
    CHECK(ask_rtc() == NAK);
    CHECK(ask_rtc() == DONE);
    until_us(41000);                             /* 40 ms: the next three arrive 3 ms late */
    CHECK(!copy_late(44000, 0) && (RAW_TFR & 1));   /* the cause still there */
    R(0x60000338u) = 1;
    ICPR = DMA_IRQ;
    until_us(45500);
    CHECK(!copy_late(48500, 1) && !RAW_TFR);     /* the cause cleared meanwhile: it arrives all the same */
    ICPR = DMA_IRQ;
    start();
    while (CHEN & 1) { }
    R(0x60000338u) = 1;
    ICPR = DMA_IRQ;                              /* cleared in the NVIC as well: it doesn't */
    until_us(54000);
    CHECK(!(ISPR & DMA_IRQ));
    CHECK(copy());
    RESULT = 1;
    for (;;) { }
}
