/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Loaded before SDL (LD_PRELOAD) by the test of --record: presses random keys in the window, then S, then closes it. */
#define _GNU_SOURCE
#include <SDL3/SDL.h>
#include <dlfcn.h>
#include <stdlib.h>

static const SDL_Keycode keys[] = { SDLK_UP, SDLK_DOWN, SDLK_X, SDLK_Z, SDLK_LEFT, SDLK_RIGHT, SDLK_SPACE, SDLK_PAGEUP, SDLK_PAGEDOWN, SDLK_F6, SDLK_F9 };
#define NKEYS (int)(sizeof keys / sizeof keys[0])

bool SDL_PollEvent(SDL_Event *e)
{
    static bool (*real)(SDL_Event *);
    static Uint64 t0, next;
    static int down = -1, last;
    static unsigned seed = 1;
    if (!real) {
        *(void **)&real = dlsym(RTLD_NEXT, "SDL_PollEvent");
        t0 = SDL_GetTicksNS();
        next = t0 + 100000000;
    }
    Uint64 now = SDL_GetTicksNS();
    if (!e || now < next) return real(e);
    SDL_zerop(e);
    if (now - t0 > 2500000000ull) {
        next = now + 50000000;
        e->type = last++ ? SDL_EVENT_QUIT : SDL_EVENT_KEY_DOWN;
        e->key.key = SDLK_S;
        return true;
    }
    int i = down < 0 ? rand_r(&seed) % NKEYS : down;
    e->type = down < 0 ? SDL_EVENT_KEY_DOWN : SDL_EVENT_KEY_UP;
    e->key.key = keys[i];
    down = down < 0 ? i : -1;
    next = now + (Uint64)(rand_r(&seed) % 60) * 1000000;
    return true;
}
