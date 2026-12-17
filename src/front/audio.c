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

struct audio {
    /* WAV */
    char path[400];
    FILE *wav;
    unsigned wav_rate, wav_index;
    uint64_t wav_frames;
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

static void wav_header(FILE *f, unsigned rate, uint64_t frames)
{
    uint32_t data = (uint32_t)(frames * 8);
    fwrite("RIFF", 1, 4, f); put32(f, 36 + data); fwrite("WAVEfmt ", 1, 8, f);
    put32(f, 16); put16(f, 3); put16(f, 2); put32(f, rate); put32(f, rate * 8); put16(f, 8); put16(f, 32);
    fwrite("data", 1, 4, f); put32(f, data);
}

static void wav_finish(audio_t *a)
{
    if (!a->wav) return;
    fseek(a->wav, 0, SEEK_SET);
    wav_header(a->wav, a->wav_rate, a->wav_frames);
    fclose(a->wav);
    a->wav = 0;
}

static int wav_start(audio_t *a, unsigned rate)
{
    char name[420];
    if (a->wav_index == 0) snprintf(name, sizeof name, "%s", a->path);
    else {
        const char *dot = strrchr(a->path, '.');
        int stem = dot ? (int)(dot - a->path) : (int)strlen(a->path);
        snprintf(name, sizeof name, "%.*s-%u%s", stem, a->path, a->wav_index + 1, dot ? dot : ".wav");
    }
    a->wav_index++;
    a->wav = fopen(name, "wb");
    if (!a->wav) return -1;
    a->wav_rate = rate;
    a->wav_frames = 0;
    wav_header(a->wav, rate, 0);
    return 0;
}

int audio_open_wav(audio_t *a, const char *path)
{
    snprintf(a->path, sizeof a->path, "%s", path);
    FILE *f = fopen(path, "wb");                 /* check now that it can be written */
    if (!f) return -1;
    fclose(f);
    return 0;
}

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
    if (a->path[0]) {
        if (!a->wav || rate != a->wav_rate) { wav_finish(a); if (wav_start(a, rate)) a->path[0] = 0; }
        if (a->wav) { float v[2] = { l, r }; fwrite(v, sizeof v, 1, a->wav); a->wav_frames++; }
    }
    if (a->stream) {
        sdl_rate(a, rate);
        a->buf[2 * a->nbuf] = l;
        a->buf[2 * a->nbuf + 1] = r;
        if (++a->nbuf == BUF_FRAMES) audio_flush(a);
    }
}

void audio_close(audio_t *a)
{
    if (!a) return;
    wav_finish(a);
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
