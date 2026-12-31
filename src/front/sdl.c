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
#include "../util/gif.h"
#include "../board/board.h"
#include "../board/panel.h"
#include "../util/png.h"
#include "input.h"
#include "session.h"
#include "audio.h"

#ifdef HAVE_SDL
#include <SDL3/SDL.h>
#define SDL_MAIN_HANDLED                         /* main() is ours */
#include <SDL3/SDL_main.h>

bool gui_available(void) { return true; }
void gui_message(const char *title, const char *text) { SDL_ShowSimpleMessageBox(SDL_MESSAGEBOX_ERROR, title, text, 0); }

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

/* stopped in GDB: the window stays alive (and can be closed), its picture as it was */
typedef struct { SDL_Window *win; SDL_Renderer *ren; SDL_Texture *tex; const bind_t *binds; unsigned nbinds; bool told; uint64_t since; } hold_t;

static bool gui_hold(void *ctx)
{
    hold_t *h = ctx;
    SDL_Event ev;
    while (SDL_PollEvent(&ev)) {
        if (ev.type == SDL_EVENT_QUIT) return false;
        if (ev.type == SDL_EVENT_KEY_DOWN)
            for (unsigned i = 0; i < h->nbinds; i++)
                if (h->binds[i].key == ev.key.key && h->binds[i].a == A_QUIT) return false;
    }
    if (!h->since) h->since = SDL_GetTicksNS();
    if (!h->told && SDL_GetTicksNS() - h->since > 200000000ull) {   /* not for every step */
        SDL_SetWindowTitle(h->win, "ap30emu  stopped in GDB");
        h->told = true;
    }
    SDL_RenderClear(h->ren);
    SDL_RenderTexture(h->ren, h->tex, 0, 0);
    SDL_RenderPresent(h->ren);
    return true;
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
    bool quit = false, paused = false, show_help = true, show_status = false, show_computer = o->show_computer;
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
    hostmon_t *mon = o->mon;
    hostmon_init(mon, speed, wall0, e->now);
    emu_time_t last_emu = e->now;
    unsigned shots = 0, clips = 0, sessions = 0;
    emu_time_t grid0 = e->now;                   /* whole milliseconds from here, as without a window */
    gif_t *rec = 0;                              /* R: recording the composed screen */
    uint64_t rec_last = 0;
    int rc = 0;
    hold_t hold = { win, ren, tex, binds, nbinds, false, 0 };
    if (o->gdb) gdb_set_idle(o->gdb, gui_hold, &hold);
    uint64_t in_gdb = 0;                         /* wall time stopped there so far */

    while (!quit) {
        if (o->gdb) {
            gdb_poll(o->gdb);
            if (e->stop && gdb_wants_quit(o->gdb)) break;
        }
        bool late = false;                       /* more to emulate than there was time for */
        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            if (ev.type == SDL_EVENT_QUIT) quit = true;
            if (ev.type == SDL_EVENT_DROP_FILE && ev.drop.data) {    /* a state loads here, an image restarts */
                const char *path = ev.drop.data;
                size_t n = SDL_strlen(path);
                if (n > 6 && !SDL_strcasecmp(path + n - 6, ".state")) {
                    char err[512];
                    if (state_load(e, s, o->disks, path, err, sizeof err)) emu_log(e, LOG_ERR, "%s", err);
                    else {
                        session_break(o->session, "a state was loaded");
                        emu_log(e, LOG_INFO, "state loaded from %s (emulated time %.3f s)", path, (double)e->now / PS_PER_S);
                    }
                    grid0 = e->now;
                    wall0 = SDL_GetTicksNS();
                    emu0 = e->now;
                    hostmon_skip(mon, wall0, emu0);
                } else if (o->drop_image && n < o->drop_cap) {
                    SDL_strlcpy(o->drop_image, path, o->drop_cap);
                    emu_log(e, LOG_INFO, "restarting with %s", path);
                    quit = true;
                }
            }
            if (ev.type == SDL_EVENT_MOUSE_WHEEL && ev.wheel.y != 0) {
                for (unsigned i = 0; i < nbinds; i++)
                    if (binds[i].mouse && (binds[i].mouse > 0) == (ev.wheel.y > 0))
                        session_input(o->session, binds[i].a, true);
            }
            if (ev.type == SDL_EVENT_KEY_DOWN || ev.type == SDL_EVENT_KEY_UP) {
                bool down = ev.type == SDL_EVENT_KEY_DOWN;
                for (unsigned i = 0; i < nbinds; i++) {
                    if (binds[i].key != ev.key.key) continue;
                    action_t a = binds[i].a;
                    if (a <= A_POWER) { if (!ev.key.repeat) session_input(o->session, a, down); continue; }
                    if (!down) continue;
                    if (a == A_WHEEL_UP || a == A_WHEEL_DOWN) { session_input(o->session, a, true); continue; }   /* repeats spin */
                    if (ev.key.repeat) continue;
                    switch (a) {
                    case A_QUIT: quit = true; break;
                    case A_HELP: show_help = !show_help; break;
                    case A_STATUS: show_status = !show_status; break;
                    case A_COMPUTER: show_computer = !show_computer; break;
                    case A_MASK: overlays ^= OVL_MASK; break;
                    case A_LINES: overlays ^= OVL_LINES; break;
                    case A_PAUSE:
                        paused = !paused;
                        wall0 = SDL_GetTicksNS();
                        emu0 = e->now;
                        hostmon_skip(mon, wall0, emu0);
                        break;
                    case A_SAVE_STATE: case A_LOAD_STATE: {
                        char err[512];
                        bool save = a == A_SAVE_STATE;
                        int r = save ? state_save(e, s, o->disks, o->state_path, err, sizeof err)
                                     : state_load(e, s, o->disks, o->state_path, err, sizeof err);
                        if (r) emu_log(e, LOG_ERR, "%s", err);
                        else emu_log(e, LOG_INFO, "state %s %s (emulated time %.3f s)", save ? "saved to" : "loaded from",
                                     o->state_path, (double)e->now / PS_PER_S);
                        if (!save && !r) session_break(o->session, "a state was loaded");
                        if (!save) grid0 = e->now;
                        wall0 = SDL_GetTicksNS();        /* pace on from the (loaded) moment */
                        emu0 = e->now;
                        hostmon_skip(mon, wall0, emu0);
                        break;
                    }
                    case A_RECORD:
                        if (rec) {
                            unsigned n = gif_frames(rec);
                            if (gif_close(rec)) emu_log(e, LOG_ERR, "recording: write failed");
                            else emu_log(e, LOG_INFO, "recording stopped: %u frames", n);
                            rec = 0;
                        } else {
                            char name[64];
                            SDL_snprintf(name, sizeof name, "ap30emu-%03u.gif", clips++);
                            rec = gif_open(name, SCREEN_W, SCREEN_H);
                            rec_last = 0;
                            if (rec) emu_log(e, LOG_INFO, "recording to %s (R again to stop)", name);
                            else emu_log(e, LOG_ERR, "%s: cannot write", name);
                        }
                        break;
                    case A_SAVE_SESSION: {
                        char name[64];
                        SDL_snprintf(name, sizeof name, "ap30emu-%03u.txt", sessions++);
                        const char *bad = session_save(o->session, name);
                        if (bad) emu_log(e, LOG_ERR, "%s: not saved: %s", name, bad);
                        else emu_log(e, LOG_INFO, "keys so far saved to %s (play it back with --input; its first lines say how)", name);
                        break;
                    }
                    case A_SCREENSHOT: {
                        char name[64];
                        SDL_snprintf(name, sizeof name, "ap30emu-%03u.png", shots++);
                        front_compose(s, e->now, frame, overlays);
                        if (!png_write(name, frame, SCREEN_W, SCREEN_H)) emu_log(e, LOG_INFO, "screenshot %s", name);
                        break;
                    }
                    default: session_input(o->session, a, true); break;
                    }
                }
            }
        }
        if (!paused && !e->stop) {
            uint64_t wall = SDL_GetTicksNS();
            emu_time_t target = emu0 + (emu_time_t)((double)(wall - wall0) * 1000.0 * speed);
            target = session_grid(grid0, target);
            if (o->until && target > o->until) target = o->until;
            /* at most so much emulation per picture. A computer only a little faster than the player needs the 80 ms: with
             * less, drawing takes the time it lacks */
            uint64_t budget_end = wall + 80000000ull;
            while (e->now < target && !e->stop && SDL_GetTicksNS() < budget_end) {
                emu_time_t step = e->now + PS_PER_MS;
                emu_run(e, step < target ? step : target);
                if (o->gdb) {
                    gdb_poll(o->gdb);
                    if (gdb_stopped_ns(o->gdb) != in_gdb) break;
                }
            }
            uint64_t after = SDL_GetTicksNS();
            if (gdb_stopped_ns(o->gdb) != in_gdb) {              /* real time went on, the player's didn't */
                in_gdb = gdb_stopped_ns(o->gdb);
                hold.told = false;
                hold.since = 0;
                wall0 = after;
                emu0 = e->now;
                hostmon_skip(mon, after, e->now);
                if (o->audio) audio_pause(o->audio);
                target = e->now;
                if (gdb_wants_quit(o->gdb)) quit = true;
            } else hostmon_tick(mon, after, e->now, after - wall);
            if (e->now < target && !e->stop) {                   /* behind: do not try to catch up */
                uint64_t due = wall0 + (uint64_t)((double)(e->now - emu0) / 1000.0 / speed);   /* when e->now should have been */
                hostmon_lost(mon, after, after > due ? after - due : 0);
                late = true;
                wall0 = after;
                emu0 = e->now;
            }
            if (board_powered_off(s->board)) { emu_log(e, LOG_INFO, "powered off"); rc = 6; quit = true; }
        }
        uint64_t now = SDL_GetTicksNS();
        if (now - last_title > 500000000ull) {
            shown_speed = (double)(e->now - last_emu) / ((double)(now - last_title) * 1000.0) * 100.0;
            char title[160];
            snprintf(title, sizeof title, "ap30emu  %.1f s  %.0f%%%s  backlight %u%%%s%s", (double)e->now / PS_PER_S,
                     shown_speed, paused ? " (paused)" : "", board_backlight(s->board) / 10,
                     e->core[0].state == CORE_LOCKUP ? "  CORE A LOCKUP" : "",
                     timing_changed(e->tm) ? "  not AP30 timing" : "");
            SDL_SetWindowTitle(win, title);
            last_title = now;
            last_emu = e->now;
        }
        front_compose(s, e->now, frame, overlays);
        if (rec) {                               /* 25 frames per second of wall time, each with its real delay */
            uint64_t t = SDL_GetTicksNS();
            if (!rec_last || t - rec_last >= 40000000ull) {
                unsigned cs = rec_last ? (unsigned)((t - rec_last + 5000000ull) / 10000000ull) : 4;
                if (gif_frame(rec, frame, cs)) { emu_log(e, LOG_ERR, "recording: write failed"); gif_close(rec); rec = 0; }
                rec_last = t;
            }
        }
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
        if (show_computer) {
            static char text[HOSTMON_LINES][HOSTMON_WIDTH];
            unsigned n = hostmon_lines(mon, e, SDL_GetTicksNS(), text);
            SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
            if (hostmon_behind(mon, SDL_GetTicksNS())) SDL_SetRenderDrawColor(ren, 140, 0, 0, 200);
            else SDL_SetRenderDrawColor(ren, 0, 0, 0, 180);
            float y = show_help ? 20.0f + 10.0f * (float)nhelp : 8.0f;
            SDL_FRect bg = { 8, y, 8 * (HOSTMON_WIDTH - 1) + 8, 10.0f * (float)n + 8 };
            SDL_RenderFillRect(ren, &bg);
            SDL_SetRenderDrawColor(ren, 255, 255, 255, 255);
            for (unsigned i = 0; i < n; i++) SDL_RenderDebugText(ren, 12, y + 4 + 10.0f * (float)i, text[i]);
        }
        if (show_status) {                       /* one line at the bottom: what the title bar does not show */
            char line[160];
            double fs = i2s_out_rate(s);
            char rate[24];
            if (fs > 0) snprintf(rate, sizeof rate, "%.1f kHz", fs / 1000.0); else snprintf(rate, sizeof rate, "no audio");
            snprintf(line, sizeof line, "%.1f s %3.0f%%  %s  USB %s  SD %s  3.5 %s  core B %s%s", (double)e->now / PS_PER_S,
                     shown_speed, rate, board_vbus(s->board) ? "on" : "off", board_sd(s->board) ? "in" : "out",
                     board_headphone(s->board, 0) ? "in" : "out", cpu_state_name(e->core[1].state),
                     paused ? "  PAUSED" : "");
            int w = 0, h = 0;
            SDL_GetRenderOutputSize(ren, &w, &h);
            SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
            if (hostmon_behind(mon, SDL_GetTicksNS())) SDL_SetRenderDrawColor(ren, 140, 0, 0, 200);   /* the computer is too slow */
            else SDL_SetRenderDrawColor(ren, 0, 0, 0, 180);
            SDL_FRect bar = { 0, (float)h - 14, (float)w, 14 };
            SDL_RenderFillRect(ren, &bar);
            SDL_SetRenderDrawColor(ren, 255, 255, 255, 255);
            SDL_RenderDebugText(ren, 4, (float)h - 11, line);
        }
        SDL_RenderPresent(ren);
        if (o->audio) {
            if (paused) audio_pause(o->audio);
            audio_flush(o->audio);
            mon->gaps = audio_gaps(o->audio);
        }
        if (!late) SDL_Delay(5);
    }
    if (rec) {
        unsigned n = gif_frames(rec);
        if (!gif_close(rec)) emu_log(e, LOG_INFO, "recording stopped: %u frames", n);
    }
    SDL_DestroyTexture(tex);
    SDL_DestroyRenderer(ren);
    SDL_DestroyWindow(win);
    gui_quit_video();
    return rc ? rc : e->exit_code;
}

#else
bool gui_available(void) { return false; }
void gui_message(const char *title, const char *text) { (void)title; (void)text; }
int gui_run(emu_t *e, soc_t *s, const gui_opts_t *o) { (void)e; (void)s; (void)o; return 1; }
#endif
