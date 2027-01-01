# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
#
#   make            build build/ap30emu (SDL3 window if pkg-config finds sdl3; HEADLESS=1 to leave it out;
#                   SDL_STATIC=1 links a static SDL3, as the release builds do; CC=x86_64-w64-mingw32-gcc
#                   builds build/ap30emu.exe for Windows)
#   make test       unit and instruction tests (make test-c: the C unit tests only)
#   make check MUNIX=../munix   run the built MUNIX test images headless
#   make check-official IMAGE=...   boot your own copy of an official image to its main menu
#   make clean

CC      ?= cc
CFLAGS  ?= -O3 -g
CFLAGS  += -fno-semantic-interposition -std=c11 -D_DEFAULT_SOURCE -Wall -Wextra -Wshadow -Wno-unused-parameter
BUILD   := build
MUNIX   ?= ../munix
PKG_CONFIG ?= pkg-config
VERSION ?= $(shell git describe --tags --always --dirty 2>/dev/null || echo unknown)

TARGET  := $(shell $(CC) -dumpmachine)
ifneq ($(findstring mingw,$(TARGET)),)
EXE     := .exe
CFLAGS  += -D_FILE_OFFSET_BITS=64
LDFLAGS += -static -B$(BUILD)/win/
# libcputest.so: Python would not find the compiler's DLLs
SOFLAGS := -static
LDLIBS  += -lws2_32
WINDRES ?= $(if $(filter %gcc,$(CC)),$(patsubst %gcc,%windres,$(CC)),windres)
# The manifest (src/win: UTF-8 code page, long paths) is linked as default-manifest.o from $(BUILD)/win/: the
# MinGW driver links a file of that name when it finds one (-B is searched first), so it takes the place of a
# toolchain's default manifest instead of clashing with it.
MANIFEST := $(BUILD)/win/default-manifest.o
endif

HAVE_SDL := $(if $(HEADLESS),,$(shell $(PKG_CONFIG) --exists sdl3 && echo 1))
ifeq ($(HAVE_SDL),1)
CFLAGS  += -DHAVE_SDL $(shell $(PKG_CONFIG) --cflags sdl3)
LDLIBS  += $(shell $(PKG_CONFIG) $(if $(SDL_STATIC),--static) --libs sdl3)
endif
LDLIBS  += -lm

SRCS := src/main.c src/front/compose.c src/front/hostmon.c src/front/sdl.c src/front/input.c src/front/session.c src/front/report.c src/util/toml.c src/timing.c src/loader/idb.c src/emu.c src/bus.c src/cpu/cpu.c src/cpu/dwt.c src/cpu/fpb.c src/cpu/debug.c src/debug/gdb.c src/debug/symbols.c src/util/net.c src/cpu/exec.c src/cpu/fetch.c src/cpu/jit_x64.c src/cpu/jit_arm64.c \
        src/soc/soc.c src/soc/cru.c src/soc/sysctl.c src/soc/timer.c src/soc/gpio.c \
        src/soc/uart.c src/soc/saradc.c src/soc/pwm.c src/soc/vop.c src/soc/dmac.c src/soc/accel.c src/soc/synth_window.c src/soc/mailbox.c src/soc/usbotg.c src/usb/host.c src/usb/usbip.c src/soc/mshc.c src/soc/i2c.c src/soc/i2s.c src/soc/i2s0.c src/soc/sfc.c src/soc/acodec.c src/storage/disk.c src/storage/sdcard.c src/storage/layout.c src/storage/exfat.c src/board/board.c \
        src/board/panel.c src/board/cs43198.c src/board/btmodule.c src/board/usbaudio.c src/board/rtc.c src/front/audio.c src/loader/rkfw.c src/util/png.c src/util/png_read.c src/util/gif.c src/util/compat.c src/state.c
OBJS := $(SRCS:%.c=$(BUILD)/%.o)

LIBSRCS := $(filter-out src/main.c,$(SRCS)) tests/cputest.c
PICOBJS := $(LIBSRCS:%.c=$(BUILD)/pic/%.o)

all: $(BUILD)/ap30emu$(EXE)

$(BUILD)/ap30emu$(EXE): $(OBJS) $(MANIFEST)
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $(OBJS) $(LDLIBS)

$(BUILD)/win/default-manifest.o: src/win/ap30emu.rc src/win/ap30emu.manifest
	@mkdir -p $(dir $@)
	$(WINDRES) -O coff -I src/win -i $< -o $@

# objects built for another configuration (window / headless, static SDL, target) are rebuilt
CONFIG_STAMP := $(BUILD)/.config-$(if $(HAVE_SDL),sdl,headless)$(if $(SDL_STATIC),-static)-$(TARGET)
$(CONFIG_STAMP):
	@mkdir -p $(BUILD)
	@rm -f $(BUILD)/.config-*
	@touch $@
$(OBJS) $(PICOBJS): $(CONFIG_STAMP)

VERSION_STAMP := $(BUILD)/.version-$(VERSION)
$(VERSION_STAMP):
	@mkdir -p $(BUILD)
	@rm -f $(BUILD)/.version-*
	@touch $@
$(BUILD)/src/main.o: $(VERSION_STAMP)
$(BUILD)/src/main.o: CFLAGS += -DAP30EMU_VERSION=\"$(VERSION)\"

$(BUILD)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -MMD -MP -c $< -o $@

$(BUILD)/pic/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -fPIC -MMD -MP -c $< -o $@

# shared library for the Python-driven CPU tests
$(BUILD)/libcputest.so: $(PICOBJS)
	$(CC) $(CFLAGS) -shared $(SOFLAGS) -o $@ $^ $(LDLIBS)

$(BUILD)/storage_test$(EXE): tests/storage_test.c $(filter-out $(BUILD)/src/main.o,$(OBJS))
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $^ $(LDLIBS)

$(BUILD)/link_test$(EXE): tests/link_test.c $(filter-out $(BUILD)/src/main.o,$(OBJS))
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $^ $(LDLIBS)

$(BUILD)/slot_test$(EXE): tests/slot_test.c $(filter-out $(BUILD)/src/main.o,$(OBJS))
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $^ $(LDLIBS)

$(BUILD)/audio_test$(EXE): tests/audio_test.c $(filter-out $(BUILD)/src/main.o,$(OBJS))
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $^ $(LDLIBS)

$(BUILD)/usb_test$(EXE): tests/usb_test.c $(filter-out $(BUILD)/src/main.o,$(OBJS))
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $^ $(LDLIBS)

$(BUILD)/hostmon_test$(EXE): tests/hostmon_test.c $(filter-out $(BUILD)/src/main.o,$(OBJS))
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $^ $(LDLIBS)

$(BUILD)/panel_test$(EXE): tests/panel_test.c $(filter-out $(BUILD)/src/main.o,$(OBJS))
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $^ $(LDLIBS)

# the C unit tests alone (no Python or binutils needed; the macOS and Windows release builds run them, and
# tests/jit_smoke.py and tests/jit_loops.py)
test-c: $(BUILD)/ap30emu$(EXE) $(BUILD)/storage_test$(EXE) $(BUILD)/audio_test$(EXE) $(BUILD)/panel_test$(EXE) \
        $(BUILD)/usb_test$(EXE) $(BUILD)/link_test$(EXE) $(BUILD)/slot_test$(EXE) $(BUILD)/hostmon_test$(EXE)
	$(BUILD)/storage_test$(EXE)
	$(BUILD)/audio_test$(EXE)
	$(BUILD)/panel_test$(EXE)
	$(BUILD)/usb_test$(EXE)
	$(BUILD)/link_test$(EXE)
	$(BUILD)/slot_test$(EXE)
	$(BUILD)/hostmon_test$(EXE)

# the tests use this build's emulator and library, unless $AP30EMU names another emulator command
TESTENV := AP30EMU="$${AP30EMU:-$(BUILD)/ap30emu$(EXE)}" AP30EMU_CPUTEST="$(BUILD)/libcputest.so"

test: test-c $(BUILD)/libcputest.so
	$(TESTENV) python3 -I tests/run_tests.py

check: $(BUILD)/ap30emu$(EXE)
	$(TESTENV) python3 -I tests/check_munix.py --munix $(MUNIX)

# optional, with your own copy of an official image: make check-official IMAGE=/path/to/HIFIYF18.IMG
check-official: $(BUILD)/ap30emu$(EXE)
	$(TESTENV) python3 -I tests/check_official.py $(IMAGE)

-include $(OBJS:.o=.d) $(PICOBJS:.o=.d)

clean:
	rm -rf $(BUILD)

.PHONY: all clean test test-c check check-official
