/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "audio.h"
#ifdef HAVE_SDL
#include <SDL3/SDL.h>
#endif

#define BUF_FRAMES 4096

/* a stereo WAV of 32-bit samples (float or integer); a sample-rate change starts FILE-2.wav, ... */
typedef struct {
    char path[400];
    FILE *f;
    unsigned rate, index, format;                /* format: 3 = float, 1 = integer */
    uint64_t frames;
} wav_t;

struct audio {
    wav_t dac, i2s;                              /* what the DAC puts out, what I2S1 sent it */
    /* SDL */
    void *stream;
    unsigned sdl_rate;
    float buf[BUF_FRAMES * 2];
    unsigned nbuf;
    uint64_t frames;
};

audio_t *audio_new(void) { return calloc(1, sizeof(audio_t)); }

static void put32(FILE *f, uint32_t v) { fputc((int)(v & 0xFF), f); fputc((int)(v >> 8 & 0xFF), f); fputc((int)(v >> 16 & 0xFF), f); fputc((int)(v >> 24), f); }
static void put16(FILE *f, uint32_t v) { fputc((int)(v & 0xFF), f); fputc((int)(v >> 8 & 0xFF), f); }

static void wav_header(const wav_t *w, uint64_t frames)
{
    FILE *f = w->f;
    uint32_t data = (uint32_t)(frames * 8);
    fwrite("RIFF", 1, 4, f); put32(f, 36 + data); fwrite("WAVEfmt ", 1, 8, f);
    put32(f, 16); put16(f, w->format); put16(f, 2); put32(f, w->rate); put32(f, w->rate * 8); put16(f, 8); put16(f, 32);
    fwrite("data", 1, 4, f); put32(f, data);
}

static void wav_finish(wav_t *w)
{
    if (!w->f) return;
    fseek(w->f, 0, SEEK_SET);
    wav_header(w, w->frames);
    fclose(w->f);
    w->f = 0;
}

static int wav_start(wav_t *w, unsigned rate)
{
    char name[420];
    if (w->index == 0) snprintf(name, sizeof name, "%s", w->path);
    else {
        const char *dot = strrchr(w->path, '.');
        int stem = dot ? (int)(dot - w->path) : (int)strlen(w->path);
        snprintf(name, sizeof name, "%.*s-%u%s", stem, w->path, w->index + 1, dot ? dot : ".wav");
    }
    w->index++;
    w->f = fopen(name, "wb");
    if (!w->f) return -1;
    w->rate = rate;
    w->frames = 0;
    wav_header(w, 0);
    return 0;
}

static void wav_frame(wav_t *w, unsigned rate, const void *lr)   /* lr: two 32-bit samples */
{
    if (!w->path[0]) return;
    if (!w->f || rate != w->rate) { wav_finish(w); if (wav_start(w, rate)) w->path[0] = 0; }
    if (w->f) { fwrite(lr, 8, 1, w->f); w->frames++; }
}

static int wav_open(wav_t *w, const char *path, unsigned format)
{
    snprintf(w->path, sizeof w->path, "%s", path);
    w->format = format;
    FILE *f = fopen(path, "wb");                 /* check now that it can be written */
    if (!f) return -1;
    fclose(f);
    return 0;
}

int audio_open_wav(audio_t *a, const char *path) { return wav_open(&a->dac, path, 3); }
int audio_open_i2s_wav(audio_t *a, const char *path) { return wav_open(&a->i2s, path, 1); }

#ifdef HAVE_SDL
bool audio_open_sdl(audio_t *a)
{
    if (!SDL_InitSubSystem(SDL_INIT_AUDIO)) return false;
    SDL_AudioSpec spec = { SDL_AUDIO_F32, 2, 48000 };
    SDL_AudioStream *st = SDL_OpenAudioDeviceStream(SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK, &spec, 0, 0);
    if (!st) return false;
    a->stream = st;
    a->sdl_rate = 48000;
    SDL_ResumeAudioStreamDevice(st);
    return true;
}

void audio_flush(audio_t *a)
{
    if (a->stream && a->nbuf) SDL_PutAudioStreamData(a->stream, a->buf, (int)(a->nbuf * 2 * sizeof(float)));
    a->nbuf = 0;
}

static void sdl_rate(audio_t *a, unsigned rate)
{
    if (!a->stream || rate == a->sdl_rate) return;
    audio_flush(a);
    SDL_AudioSpec spec = { SDL_AUDIO_F32, 2, (int)rate };
    SDL_SetAudioStreamFormat(a->stream, &spec, 0);
    a->sdl_rate = rate;
}
#else
bool audio_open_sdl(audio_t *a) { (void)a; return false; }
void audio_flush(audio_t *a) { a->nbuf = 0; }
static void sdl_rate(audio_t *a, unsigned rate) { (void)a; (void)rate; }
#endif

void audio_sink(void *ctx, double fs, float l, float r)
{
    audio_t *a = ctx;
    unsigned rate = (unsigned)lround(fs);
    if (!rate) return;
    a->frames++;
    float v[2] = { l, r };
    wav_frame(&a->dac, rate, v);
    if (a->stream) {
        sdl_rate(a, rate);
        a->buf[2 * a->nbuf] = l;
        a->buf[2 * a->nbuf + 1] = r;
        if (++a->nbuf == BUF_FRAMES) audio_flush(a);
    }
}

void audio_i2s_sink(void *ctx, double fs, int32_t l, int32_t r)
{
    audio_t *a = ctx;
    unsigned rate = (unsigned)lround(fs);
    int32_t v[2] = { l, r };
    if (rate) wav_frame(&a->i2s, rate, v);
}

void audio_close(audio_t *a)
{
    if (!a) return;
    wav_finish(&a->dac);
    wav_finish(&a->i2s);
#ifdef HAVE_SDL
    if (a->stream) {
        audio_flush(a);
        SDL_DestroyAudioStream(a->stream);
        SDL_QuitSubSystem(SDL_INIT_AUDIO);
        if (!SDL_WasInit(0)) SDL_Quit();
    }
#endif
    free(a);
}

uint64_t audio_frames(const audio_t *a) { return a->frames; }
