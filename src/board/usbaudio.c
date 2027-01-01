/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * The AP30's USB audio chip (ALC5686): the sound card a PC sees in USB Audio mode, once GPIO0_14 gives it the data
 * lines. It runs by itself, so the firmware only routes its analog output: GPIO0_12 selects it instead of the
 * CS43198 [inferred: measured is only that it takes the CS43198 off the jacks], GPIO1_4 is the amplifier, GPIO2_1
 * mutes (board.c).
 * The built-in PC (--usb pc) plays a WAV file to it (--usb-audio): 48 kHz, one packet of 48 frames per millisecond, at
 * the PC's full volume, cut to 24 bits, the most the chip takes. 1.0 is the CS43198's full scale
 * (2 Vrms); this chip's is 0.94 Vrms by its datasheet, so its samples come out at 47 % (sound.usb_level), taking the
 * amplifier's gain to be the same for both [inferred].
 * Not modelled: the chip's USB descriptors and other rates, its microphone, its HID part, its volume control.
 */
#include <math.h>
#include <string.h>
#include "../soc/soc.h"
#include "../state.h"
#include "board.h"
#include "usbaudio.h"

#define RATE   48000u
#define PACKET (RATE / 1000)

static uint32_t le(const uint8_t *p, unsigned n)
{
    uint32_t v = 0;
    for (unsigned i = 0; i < n; i++) v |= (uint32_t)p[i] << (8 * i);
    return v;
}

static float sample(const usbaudio_t *u, const uint8_t *p)
{
    if (u->is_float) {
        uint32_t v = le(p, 4);
        float f;
        memcpy(&f, &v, sizeof f);
        if (!(f > -1)) f = f <= -1 ? -1 : 0;     /* NaN: silence */
        if (f > 8388607.0f / 8388608.0f) f = 8388607.0f / 8388608.0f;
        return roundf(f * 8388608.0f) / 8388608.0f;
    }
    int32_t v = (int32_t)(le(p, u->bits / 8) << (32 - u->bits));
    return (float)(v >> 8) / 8388608.0f;
}

static void packet(emu_t *e, void *arg)
{
    usbaudio_t *u = arg;
    emu_time_t t = u->ev.when;
    uint8_t b[PACKET * 8];
    unsigned size = u->channels * u->bits / 8, n = 0;
    if (!u->file) { u->playing = false; return; }
    if (u->pos < u->total && !fseek(u->file, u->data + (long)u->pos * (long)size, SEEK_SET))
        n = (unsigned)fread(b, size, u->total - u->pos < PACKET ? u->total - u->pos : PACKET, u->file);
    if (!n) {
        u->playing = false;
        emu_log(e, LOG_INFO, "usb audio: the PC has played the file (%.3f s)", (double)u->pos / RATE);
        return;
    }
    bool heard = false;
    float level = (float)TM_USE(e, USB_LEVEL) / 100;
    for (unsigned i = 0; i < n; i++) {
        float l = level * sample(u, b + i * size), r = u->channels == 2 ? level * sample(u, b + i * size + size / 2) : l;
        heard = board_usb_audio_frame(u->soc->board, RATE, l, r);
    }
    if (heard != u->sounded || !u->silent_noted) {
        emu_log(e, LOG_INFO, "usb audio: %s", heard ? "the chip's sound reaches the jacks" :
                "the chip plays, but the board's switches keep its sound from the jacks");
        u->sounded = heard;
        u->silent_noted = true;
    }
    u->pos += n;
    event_schedule(e, &u->ev, t + PS_PER_MS);
}

void usbaudio_connect(usbaudio_t *u, emu_time_t t)
{
    if (!u->file) return;
    u->playing = true;
    u->pos = 0;
    u->sounded = u->silent_noted = false;
    emu_log(u->soc->emu, LOG_INFO, "usb audio: the PC starts to play (%.3f s, %u bit)", (double)u->total / RATE, u->bits);
    event_schedule(u->soc->emu, &u->ev, t + PS_PER_MS);
}

void usbaudio_disconnect(usbaudio_t *u)
{
    if (u->playing) emu_log(u->soc->emu, LOG_INFO, "usb audio: the sound card is gone, playback stops");
    u->playing = false;
    event_cancel(u->soc->emu, &u->ev);
}

bool usbaudio_open(usbaudio_t *u, const char *path, const char **err)
{
    uint8_t h[40];
    FILE *f = fopen(path, "rb");
    *err = "can't be opened";
    if (!f) return false;
    *err = "not a WAV file";
    unsigned rate = 0, format = 0;
    if (fread(h, 1, 12, f) != 12 || memcmp(h, "RIFF", 4) || memcmp(h + 8, "WAVE", 4)) goto bad;
    for (;;) {
        if (fread(h, 1, 8, f) != 8) goto bad;
        uint32_t n = le(h + 4, 4);
        if (!memcmp(h, "data", 4)) {
            if (!rate) goto bad;
            u->data = ftell(f);
            if (u->data < 0 || fseek(f, 0, SEEK_END)) goto bad;
            long end = ftell(f);
            if (end < u->data) goto bad;
            uint32_t have = (uint32_t)(end - u->data);
            u->total = (n < have ? n : have) / (u->channels * u->bits / 8);
            break;
        }
        long next = ftell(f) + (long)n + (long)(n & 1);
        if (!memcmp(h, "fmt ", 4)) {
            unsigned k = n < sizeof h ? n : (unsigned)sizeof h;
            if (k < 16 || fread(h, 1, k, f) != k) goto bad;
            format = le(h, 2);
            if (format == 0xFFFE && k >= 26) format = le(h + 24, 2);     /* extensible: the subformat */
            u->channels = le(h + 2, 2); rate = le(h + 4, 4); u->bits = le(h + 14, 2);
            u->is_float = format == 3;
            *err = "only 48 kHz, mono or stereo, 16 / 24 / 32-bit integer or 32-bit float WAV files can be played";
            if (rate != RATE || !u->channels || u->channels > 2 ||
                !(format == 3 ? u->bits == 32 : format == 1 && (u->bits == 16 || u->bits == 24 || u->bits == 32))) goto bad;
            *err = "not a WAV file";
        }
        if (fseek(f, next, SEEK_SET)) goto bad;
    }
    u->file = f;
    return true;
bad:
    fclose(f);
    return false;
}

void usbaudio_close(usbaudio_t *u)
{
    if (u->file) fclose(u->file);
    u->file = 0;
}

void usbaudio_init(usbaudio_t *u, soc_t *s)
{
    memset(u, 0, sizeof *u);
    u->soc = s;
    event_init(&u->ev, packet, u);
}

/* the file belongs to the run, not to the state: a loaded run plays its own from the saved place on */
void usbaudio_state(st_t *st, usbaudio_t *u)
{
    ST_STRUCT(st, "usb audio", u, ST_KEEP(usbaudio_t, soc), ST_KEEP(usbaudio_t, file), ST_KEEP(usbaudio_t, data),
              ST_KEEP(usbaudio_t, total), ST_KEEP(usbaudio_t, channels), ST_KEEP(usbaudio_t, bits),
              ST_KEEP(usbaudio_t, is_float), ST_KEEP(usbaudio_t, ev.fn), ST_KEEP(usbaudio_t, ev.arg));
}
