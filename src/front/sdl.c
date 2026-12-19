/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * SDL3 window: the panel picture (backlight applied) at integer zoom, AP30 inputs
 * on keys, overlays, screenshots. Emulation is paced to wall time (x speed);
 * when the emulator cannot keep up it runs as fast as it can and the title
 * shows the achieved speed.
 */
#include <stdio.h>
#include <string.h>
#include "front.h"
#include "../state.h"
#include "../board/board.h"
#include "../board/panel.h"
#include "../util/png.h"
#include "input.h"
#include "audio.h"

#ifdef HAVE_SDL
#include <SDL3/SDL.h>
#define SDL_MAIN_HANDLED                         /* main() is ours */
#include <SDL3/SDL_main.h>

bool gui_available(void) { return true; }

/* the window's part of SDL; audio (audio_close) quits its own, the last one out quits SDL. A plain SDL_Quit
 * here freed the audio stream under audio_close (crash on closing the window with sound on) */
static void gui_quit_video(void)
{
    SDL_QuitSubSystem(SDL_INIT_VIDEO);
    if (!SDL_WasInit(0)) SDL_Quit();
}

typedef struct bind { SDL_Keycode key; int mouse; action_t a; } bind_t;   /* mouse: +1 wheel up, -1 down */

static unsigned build_binds(const config_t *cfg, bind_t *out, unsigned max, emu_t *e)
{
    unsigned n = 0;
    for (int a = 0; a < A_COUNT; a++)
        for (int k = 0; k < BIND_MAX && cfg->binds[a][k][0] && n < max; k++) {
            const char *name = cfg->binds[a][k];
            bind_t b = { SDLK_UNKNOWN, 0, (action_t)a };
            if (!SDL_strcasecmp(name, "MouseWheelUp")) b.mouse = 1;
            else if (!SDL_strcasecmp(name, "MouseWheelDown")) b.mouse = -1;
            else if ((b.key = SDL_GetKeyFromName(name)) == SDLK_UNKNOWN) {
                emu_log(e, LOG_WARN, "keys: '%s' (for %s) is not a key name SDL knows", name, action_name((action_t)a));
                continue;
            }
            out[n++] = b;
        }
    return n;
}

int gui_run(emu_t *e, soc_t *s, const gui_opts_t *o)
{
    SDL_SetMainReady();                          /* our own main(), not SDL_main */
    if (!SDL_Init(SDL_INIT_VIDEO)) {
        fprintf(stderr, "ap30emu: SDL_Init: %s\n", SDL_GetError());
        return 1;
    }
    unsigned zoom = o->zoom ? o->zoom : 3, overlays = o->overlays;
    SDL_Window *win;
    SDL_Renderer *ren;
    if (!SDL_CreateWindowAndRenderer("ap30emu", SCREEN_W * (int)zoom, SCREEN_H * (int)zoom, SDL_WINDOW_RESIZABLE,
                                     &win, &ren)) {
        fprintf(stderr, "ap30emu: window: %s\n", SDL_GetError());
        gui_quit_video();
        return 1;
    }
    SDL_SetRenderLogicalPresentation(ren, SCREEN_W * (int)zoom, SCREEN_H * (int)zoom, SDL_LOGICAL_PRESENTATION_INTEGER_SCALE);
    SDL_Texture *tex = SDL_CreateTexture(ren, SDL_PIXELFORMAT_XRGB8888, SDL_TEXTUREACCESS_STREAMING, SCREEN_W, SCREEN_H);
    SDL_SetTextureScaleMode(tex, SDL_SCALEMODE_NEAREST);
    static uint32_t frame[SCREEN_W * SCREEN_H];
    bool quit = false, paused = false, show_help = true;
    static bind_t binds[A_COUNT * BIND_MAX];
    unsigned nbinds = build_binds(o->cfg, binds, sizeof binds / sizeof binds[0], e);
    static char help[A_COUNT][64];
    unsigned nhelp = 0;
    for (int a = 0; a < A_COUNT; a++) {
        char keys[40] = "";
        for (int k = 0; k < BIND_MAX && o->cfg->binds[a][k][0]; k++)
            SDL_snprintf(keys + SDL_strlen(keys), sizeof keys - SDL_strlen(keys), "%s%s", k ? "/" : "", o->cfg->binds[a][k]);
        SDL_snprintf(help[nhelp++], sizeof help[0], "%-16.16s %s", keys, action_help((action_t)a));
    }
    uint64_t wall0 = SDL_GetTicksNS();
    emu_time_t emu0 = e->now;
    double speed = o->speed > 0 ? o->speed : 1.0, shown_speed = 0;
    uint64_t last_title = 0;
    emu_time_t last_emu = e->now;
    unsigned shots = 0;
    int rc = 0;

    while (!quit) {
        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            if (ev.type == SDL_EVENT_QUIT) quit = true;
            if (ev.type == SDL_EVENT_MOUSE_WHEEL && ev.wheel.y != 0) {
                for (unsigned i = 0; i < nbinds; i++)
                    if (binds[i].mouse && (binds[i].mouse > 0) == (ev.wheel.y > 0))
                        input_apply(s, binds[i].a, true);
            }
            if (ev.type == SDL_EVENT_KEY_DOWN || ev.type == SDL_EVENT_KEY_UP) {
                bool down = ev.type == SDL_EVENT_KEY_DOWN;
                for (unsigned i = 0; i < nbinds; i++) {
                    if (binds[i].key != ev.key.key) continue;
                    action_t a = binds[i].a;
                    if (a <= A_POWER) { if (!ev.key.repeat) input_apply(s, a, down); continue; }
                    if (!down) continue;
                    if (a == A_WHEEL_UP || a == A_WHEEL_DOWN) { input_apply(s, a, true); continue; }   /* repeats spin */
                    if (ev.key.repeat) continue;
                    switch (a) {
                    case A_QUIT: quit = true; break;
                    case A_HELP: show_help = !show_help; break;
                    case A_MASK: overlays ^= OVL_MASK; break;
                    case A_LINES: overlays ^= OVL_LINES; break;
                    case A_PAUSE:
                        paused = !paused;
                        wall0 = SDL_GetTicksNS();
                        emu0 = e->now;
                        break;
                    case A_SAVE_STATE: case A_LOAD_STATE: {
                        char err[512];
                        bool save = a == A_SAVE_STATE;
                        int r = save ? state_save(e, s, o->disks, o->state_path, err, sizeof err)
                                     : state_load(e, s, o->disks, o->state_path, err, sizeof err);
                        if (r) emu_log(e, LOG_ERR, "%s", err);
                        else emu_log(e, LOG_INFO, "state %s %s (emulated time %.3f s)", save ? "saved to" : "loaded from",
                                     o->state_path, (double)e->now / PS_PER_S);
                        wall0 = SDL_GetTicksNS();        /* pace on from the (loaded) moment */
                        emu0 = e->now;
                        break;
                    }
                    case A_SCREENSHOT: {
                        char name[64];
                        SDL_snprintf(name, sizeof name, "ap30emu-%03u.png", shots++);
                        front_compose(s, e->now, frame, overlays);
                        if (!png_write(name, frame, SCREEN_W, SCREEN_H)) emu_log(e, LOG_INFO, "screenshot %s", name);
                        break;
                    }
                    default: input_apply(s, a, true); break;
                    }
                }
            }
        }
        if (!paused && !e->stop) {
            uint64_t wall = SDL_GetTicksNS();
            emu_time_t target = emu0 + (emu_time_t)((double)(wall - wall0) * 1000.0 * speed);
            if (o->until && target > o->until) target = o->until;
            uint64_t budget_end = wall + 30000000ull;          /* at most 30 ms of emulation per frame */
            while (e->now < target && !e->stop && SDL_GetTicksNS() < budget_end) {
                emu_time_t step = e->now + PS_PER_MS;
                emu_run(e, step < target ? step : target);
            }
            if (e->now < target) {                               /* behind: do not try to catch up */
                wall0 = SDL_GetTicksNS();
                emu0 = e->now;
            }
            if (board_powered_off(s->board)) { emu_log(e, LOG_INFO, "powered off"); rc = 6; quit = true; }
        }
        uint64_t now = SDL_GetTicksNS();
        if (now - last_title > 500000000ull) {
            shown_speed = (double)(e->now - last_emu) / ((double)(now - last_title) * 1000.0) * 100.0;
            char title[160];
            snprintf(title, sizeof title, "ap30emu  %.1f s  %.0f%%%s  backlight %u%%%s", (double)e->now / PS_PER_S,
                     shown_speed, paused ? " (paused)" : "", board_backlight(s->board) / 10,
                     e->core[0].state == CORE_LOCKUP ? "  CORE A LOCKUP" : "");
            SDL_SetWindowTitle(win, title);
            last_title = now;
            last_emu = e->now;
        }
        front_compose(s, e->now, frame, overlays);
        SDL_UpdateTexture(tex, 0, frame, SCREEN_W * 4);
        SDL_SetRenderDrawColor(ren, 0, 0, 0, 255);
        SDL_RenderClear(ren);
        SDL_RenderTexture(ren, tex, 0, 0);
        if (show_help) {
            SDL_SetRenderDrawColor(ren, 0, 0, 0, 180);
            SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
            SDL_FRect bg = { 8, 8, 8 * 44 + 8, 10.0f * (float)nhelp + 8 };
            SDL_RenderFillRect(ren, &bg);
            SDL_SetRenderDrawColor(ren, 255, 255, 255, 255);
            for (unsigned i = 0; i < nhelp; i++)
                SDL_RenderDebugText(ren, 12, 12 + 10.0f * (float)i, help[i]);
        }
        SDL_RenderPresent(ren);
        if (o->audio) audio_flush(o->audio);
        SDL_Delay(5);
    }
    SDL_DestroyTexture(tex);
    SDL_DestroyRenderer(ren);
    SDL_DestroyWindow(win);
    gui_quit_video();
    return rc ? rc : e->exit_code;
}

#else
bool gui_available(void) { return false; }
int gui_run(emu_t *e, soc_t *s, const gui_opts_t *o) { (void)e; (void)s; (void)o; return 1; }
#endif
