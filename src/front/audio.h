/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Audio output: the DAC's frames to a WAV file and / or the host's sound device (SDL3). */
#ifndef AP30EMU_AUDIO_H
#define AP30EMU_AUDIO_H

#include <stdbool.h>
#include <stdint.h>

typedef struct audio audio_t;

audio_t *audio_new(void);
/* 32-bit float stereo WAV; a sample-rate change starts FILE-2.wav, FILE-3.wav, ... */
int audio_open_wav(audio_t *a, const char *path);
/* the samples as I2S1 sends them to the DAC, before its volume: 32-bit integer stereo WAV, each sample left-aligned */
int audio_open_i2s_wav(audio_t *a, const char *path);
/* host playback through SDL3 (window mode); false when unavailable */
bool audio_open_sdl(audio_t *a);
void audio_sink(void *ctx, double fs, float l, float r);   /* board_set_audio_sink callback */
void audio_i2s_sink(void *ctx, double fs, int32_t l, int32_t r);   /* board_set_i2s_sink callback */
void audio_flush(audio_t *a);                              /* hand buffered frames to SDL */
void audio_pause(audio_t *a);                              /* the silence that follows is meant */
unsigned audio_gaps(audio_t *a);                           /* how often the sound device ran empty while the player played */
void audio_close(audio_t *a);                              /* finish the WAV headers */
uint64_t audio_frames(const audio_t *a);

#endif
