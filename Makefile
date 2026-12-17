# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
#
#   make            build build/ap30emu (SDL3 window if pkg-config finds sdl3; HEADLESS=1 to leave it out)
#   make test       unit and instruction tests
#   make check MUNIX=../munix   run the built MUNIX test images headless
#   make check-official IMAGE=...   boot your own copy of an official image to its main menu
#   make clean

CC      ?= cc
CFLAGS  ?= -O3 -g
CFLAGS  += -fno-semantic-interposition -std=c11 -D_DEFAULT_SOURCE -Wall -Wextra -Wshadow -Wno-unused-parameter
BUILD   := build
MUNIX   ?= ../munix

HAVE_SDL := $(if $(HEADLESS),,$(shell pkg-config --exists sdl3 && echo 1))
ifeq ($(HAVE_SDL),1)
CFLAGS  += -DHAVE_SDL $(shell pkg-config --cflags sdl3)
LDLIBS  += $(shell pkg-config --libs sdl3)
endif
LDLIBS  += -lm

SRCS := src/main.c src/front/compose.c src/front/sdl.c src/front/input.c src/util/toml.c src/emu.c src/bus.c src/cpu/cpu.c src/cpu/exec.c src/cpu/jit_x64.c \
        src/soc/soc.c src/soc/cru.c src/soc/sysctl.c src/soc/timer.c src/soc/gpio.c \
        src/soc/uart.c src/soc/saradc.c src/soc/pwm.c src/soc/vop.c src/soc/dmac.c src/soc/accel.c src/soc/synth_window.c src/soc/mailbox.c src/soc/mshc.c src/soc/i2c.c src/soc/i2s.c src/soc/i2s0.c src/soc/acodec.c src/storage/disk.c src/storage/sdcard.c src/storage/layout.c src/board/board.c \
        src/board/panel.c src/board/cs43198.c src/board/rtc.c src/front/audio.c src/loader/rkfw.c src/util/png.c
OBJS := $(SRCS:%.c=$(BUILD)/%.o)

LIBSRCS := $(filter-out src/main.c,$(SRCS)) tests/cputest.c
PICOBJS := $(LIBSRCS:%.c=$(BUILD)/pic/%.o)

all: $(BUILD)/ap30emu

$(BUILD)/ap30emu: $(OBJS)
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

$(BUILD)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -MMD -MP -c $< -o $@

$(BUILD)/pic/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -fPIC -MMD -MP -c $< -o $@

# shared library for the Python-driven CPU tests
$(BUILD)/libcputest.so: $(PICOBJS)
	$(CC) $(CFLAGS) -shared -o $@ $^ $(LDLIBS)

$(BUILD)/storage_test: tests/storage_test.c $(filter-out $(BUILD)/src/main.o,$(OBJS))
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

$(BUILD)/audio_test: tests/audio_test.c $(filter-out $(BUILD)/src/main.o,$(OBJS))
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

$(BUILD)/panel_test: tests/panel_test.c $(filter-out $(BUILD)/src/main.o,$(OBJS))
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

test: $(BUILD)/ap30emu $(BUILD)/libcputest.so $(BUILD)/storage_test $(BUILD)/audio_test $(BUILD)/panel_test
	$(BUILD)/storage_test
	$(BUILD)/audio_test
	$(BUILD)/panel_test
	python3 -I tests/run_tests.py

check: $(BUILD)/ap30emu
	python3 -I tests/check_munix.py --munix $(MUNIX)

# optional, with your own copy of an official image: make check-official IMAGE=/path/to/HIFIYF18.IMG
check-official: $(BUILD)/ap30emu
	python3 -I tests/check_official.py $(IMAGE)

-include $(OBJS:.o=.d) $(PICOBJS:.o=.d)

clean:
	rm -rf $(BUILD)

.PHONY: all clean test check
