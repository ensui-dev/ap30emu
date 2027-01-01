/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * The board's serial link and the USB audio chip, registers driven directly (no CPU program): the UART's timing, FIFOs
 * and interrupts, the Bluetooth module's protocol over it, and a WAV file played through the USB audio chip.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../src/soc/soc.h"
#include "../src/board/board.h"
#include "../src/board/btmodule.h"
#include "../src/board/usbaudio.h"

static emu_t *e;
static soc_t *s;

#define CHECK(cond, name) do { if (!(cond)) { printf("FAIL %s (line %d)\n", name, __LINE__); exit(1); } \
                               printf("ok %s\n", name); } while (0)

enum { UART = 0x400B0000u, CRU = 0x50000000u, GRF = 0x50010000u, RBR = 0, IER = 4, IIR = 8, LCR = 0xC, LSR = 0x14, USR = 0x7C, TFL = 0x80,
       RFL = 0x84, SRR = 0x88, IRQ = 25 };
static const uint32_t gpio_base[3] = { 0x40160000u, 0x40170000u, 0x50030000u };

static void wr(uint32_t a, uint32_t v) { cpu_write32(&e->core[0], a, v); }
static uint32_t rd(uint32_t a) { uint32_t v = 0; cpu_read32(&e->core[0], a, &v); return v; }
static void uw(uint32_t o, uint32_t v) { wr(UART + o, v); }
static uint32_t ur(uint32_t o) { return rd(UART + o); }
static void run_us(unsigned us) { emu_run(e, e->now + us * PS_PER_US); }
static bool line(void) { return e->core[0].irq_level[IRQ]; }
static void pin(unsigned bank, unsigned n, bool on)
{
    wr(gpio_base[bank], on ? rd(gpio_base[bank]) | 1u << n : rd(gpio_base[bank]) & ~(1u << n));
    wr(gpio_base[bank] + 4, rd(gpio_base[bank] + 4) | 1u << n);
}
static void setup(unsigned divisor)              /* 24 MHz, 8N1, FIFOs on, receive trigger at half */
{
    s->cru.clksel[9] = (s->cru.clksel[9] & ~0xFFu) | 0x40;
    uw(LCR, 0x83); uw(0, divisor & 255); uw(4, divisor >> 8); uw(LCR, 3);
    uw(IIR, 0x87);
}

static uint8_t in[256];
static unsigned nin;
static void listen(unsigned ms)
{
    nin = 0;
    for (unsigned t = 0; t < ms * 2; t++) {
        run_us(500);
        while ((ur(LSR) & 1) && nin < sizeof in) in[nin++] = (uint8_t)ur(RBR);
    }
}
static bool heard(const char *f) { return nin == strlen(f) && !memcmp(in, f, nin); }
static void send(const void *p, unsigned n) { for (unsigned i = 0; i < n; i++) uw(0, ((const uint8_t *)p)[i]); }

static void uart_tests(void)
{
    CHECK(ur(TFL) == 19 && (ur(USR) & 1) && ur(LCR) == 3, "UART1 still sends the loader's last line");
    run_us(2000);
    setup(13);
    CHECK(fabs(uart_baud(&s->uart[1]) - 115384.6) < 1, "24 MHz / 16 / 13: 115385 baud");
    CHECK((ur(LSR) & 0x60) == 0x60 && ur(USR) == 6 && (ur(IIR) & 0xCF) == 0xC1, "idle: LSR, USR, IIR");
    for (unsigned i = 0; i < 33; i++) uw(0, 'a');    /* one on the line, 32 waiting */
    CHECK(ur(TFL) == 32 && ur(USR) == 1 && !(ur(LSR) & 0x60), "33 bytes: the FIFO is full");
    run_us(87);
    CHECK(ur(TFL) == 31, "a character takes 86.7 us");
    uw(IER, 2);
    CHECK(!line(), "no interrupt while the FIFO holds bytes");
    run_us(87 * 31);
    CHECK(ur(TFL) == 0 && line() && (ur(IIR) & 15) == 2 && !line(), "FIFO empty: interrupt, gone once IIR is read");
    CHECK((ur(LSR) & 0x60) == 0x20, "THRE before TEMT: the last character is still on the line");
    run_us(87);
    CHECK((ur(LSR) & 0x60) == 0x60, "TEMT");
    uw(IER, 0);

    uw(IER, 1);
    for (unsigned i = 0; i < 15; i++) uart_receive(s, 1, (uint8_t)i, e->now);
    CHECK(!line() && ur(RFL) == 15, "15 bytes received: below the trigger level");
    uart_receive(s, 1, 15, e->now);
    CHECK(line() && (ur(IIR) & 15) == 4, "16: received data available");
    for (unsigned i = 0; i < 10; i++) if (ur(RBR) != i) CHECK(0, "bytes in order");
    CHECK(!line(), "read below the level: quiet");
    run_us(330);
    CHECK(!line(), "not yet four character times");
    run_us(30);
    CHECK(line() && (ur(IIR) & 15) == 12, "character timeout");
    ur(RBR);
    CHECK(!line(), "a read ends it");
    uw(IER, 5);
    for (unsigned i = 0; i < 40; i++) uart_receive(s, 1, 1, e->now);
    CHECK((ur(IIR) & 15) == 6 && (ur(LSR) & 2) && !(ur(LSR) & 2), "overrun: line status, cleared by reading LSR");
    uw(SRR, 1);
    CHECK(!line() && !ur(RFL) && !ur(LCR), "SRR resets the UART");
}

static void bluetooth_tests(void)
{
    btmodule_t *m = board_bluetooth(s->board);
    CHECK(bt_add(m, "Cans=11:22:33:44:55:66") && bt_add(m, "Bud=s=AA:bb:CC:dd:EE:ff") && bt_add(m, "Plain"), "devices");
    CHECK(!bt_add(m, "x=11:22:33") && !bt_add(m, "") && !bt_add(m, "12345678901234567890123456789012") && m->ndev == 3,
          "bad devices refused");
    setup(13);
    wr(GRF + 0x48, 0x000F0005);                  /* GPIO2_16 / 17: UART1A */
    pin(2, 7, true);
    listen(400);
    CHECK(nin == 0, "silent while the module starts");
    listen(1000);
    CHECK(heard("CV13"), "CV13 after power-on");
    send("CQ00", 5); listen(120);
    CHECK(heard("CQIOK"), "poll: idle");
    send("CS00", 5); listen(120);
    CHECK(heard("CKKK"), "a search begins");
    send("CQ00", 5); listen(120);
    CHECK(heard("CQSOK"), "poll: scanning");
    listen(500);
    CHECK(nin == 14 && !memcmp(in, "CS10\x11\x22\x33\x44\x55\x66" "Cans", 14), "first scan result");
    listen(1500);
    CHECK(nin == 15 + 15 && !memcmp(in, "CS11\xAA\xBB\xCC\xDD\xEE\xFF" "Bud=s", 15), "the others, one name with an =");
    listen(24000);
    CHECK(heard("CSEN"), "scan over");
    send("CL06\x01\x02\x03\x04\x05\x06", 10); listen(4000);
    CHECK(heard("CKKK"), "an unknown address: the module tries");
    send("CQ00", 5); listen(120);
    CHECK(heard("CQL"), "poll: linking");
    listen(1500);
    CHECK(heard("CLER"), "and gives up");
    send("CL06\x11\x22\x33\x44\x55\x66", 10); listen(1500);
    CHECK(heard("CKKKCLOK"), "connected");
    send("CY0\x14", 4); listen(120);
    CHECK(bt_streaming(m) && heard("CKKKCYOK"), "stream on");
    send("CQ00", 5); listen(120);
    CHECK(nin == 15 && !memcmp(in, "CQO10\x11\x22", 7), "poll: connected, with address and name");
    bt_remote(m, BT_REMOTE_NEXT); listen(20);
    CHECK(heard("CBOK"), "next on the headphones");
    bt_set_away(m, true); listen(20);
    CHECK(!bt_streaming(m) && heard("CTOK"), "headphones switched off");
    bt_set_away(m, false);
    bt_send(m, "\0C\xFF" "9", 4); listen(20);
    CHECK(nin == 4 && !memcmp(in, "\0C\xFF" "9", 4), "bytes from the script");
    bt_send(m, "CQ", 2); listen(3);
    CHECK(heard("CQ"), "half a frame, at once");
    bt_send(m, "I", 1); listen(1);
    CHECK(heard("I"), "the rest 3 ms later");
    send("CH06\x11\x22\x33\x44\x55\x66", 10); listen(2000);
    CHECK(nin == 22 && !memcmp(in, "CKKKCH10\x11\x22\x33\x44\x55\x66" "CansCHOK", 22), "reconnected");
    setup(26);
    send("CQ00", 5); listen(120);
    CHECK(nin == 0, "at half the rate the module hears nothing");
    pin(2, 7, false);
    setup(13);
    send("CQ00", 5); listen(120);
    CHECK(nin == 0 && m->state == 0, "no power, no answer");
    bt_send(m, "CV1", 3); listen(20);
    CHECK(nin == 0, "nor bytes from the script");
    CHECK(bt_add(m, "none"), "a module that says nothing");
    pin(2, 7, true);
    listen(2000);
    send("CQ00", 5); listen(120);
    CHECK(nin == 0, "none: silent");
    bt_send(m, "CV1", 3); listen(20);
    CHECK(heard("CV1"), "none: only what the script sends");
}

static unsigned nsink;
static float last_l, last_r;
static double last_fs;
static void sink(void *ctx, double fs, float l, float r) { (void)ctx; nsink++; last_fs = fs; last_l = l; last_r = r; }

static void usb_audio_tests(const char *path)
{
    static const uint8_t head[44] = { 'R','I','F','F', 0xE4,2,0,0, 'W','A','V','E','f','m','t',' ', 16,0,0,0, 1,0, 2,0,
                                      0x80,0xBB,0,0, 0,0xEE,2,0, 4,0, 16,0, 'd','a','t','a', 0xC0,2,0,0 };
    usbaudio_t *u = board_usbaudio(s->board);
    const char *why;
    FILE *f = fopen(path, "wb");
    if (!f) { perror(path); exit(1); }
    fwrite(head, 1, 44, f);
    for (unsigned i = 0; i < 176; i++) { static const uint8_t v[4] = { 0, 0x40, 0, 0xE0 }; fwrite(v, 1, 4, f); }
    fclose(f);
    CHECK(usbaudio_open(u, path, &why) && u->total == 176, "a 16-bit stereo file at 48 kHz");
    board_set_audio_sink(s->board, sink, 0);
    pin(0, 12, false); pin(1, 4, true); pin(2, 1, false);
    usbaudio_connect(u, e->now);
    run_us(1100);
    CHECK(nsink == 0, "GPIO0_12 low: the CS43198 is the source, nothing comes out");
    pin(0, 12, true);
    run_us(1000);
    CHECK(nsink == 48 && last_fs == 48000 && fabsf(last_l - 0.5f * 0.47f) < 1e-6f && fabsf(last_r + 0.25f * 0.47f) < 1e-6f, "GPIO0_12 high: 48 frames per millisecond, at 47 %");
    pin(2, 1, true);
    run_us(1000);
    CHECK(nsink == 96 && last_l == 0, "GPIO2_1 high: muted");
    pin(2, 1, false);
    run_us(3000);
    CHECK(nsink == 128 && !u->playing, "the last 32 frames, then it stops");
    usbaudio_connect(u, e->now);
    run_us(1100);
    usbaudio_disconnect(u);
    run_us(5000);
    CHECK(nsink == 176, "unplugged: it stops");
    usbaudio_close(u);
    remove(path);
}

int main(int argc, char **argv)
{
    char path[512];
    (void)argc;
    snprintf(path, sizeof path, "%s.wav", argv[0]);
    e = emu_new();
    e->log_level = LOG_ERR;
    s = soc_new(e);
    soc_reset(s, true);
    e->stop = false;
    uart_tests();
    bluetooth_tests();
    usb_audio_tests(path);
    return 0;
}
