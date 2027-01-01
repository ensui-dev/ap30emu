/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
#ifndef AP30EMU_CS43198_H
#define AP30EMU_CS43198_H

#include "../soc/soc.h"

#define DAC_REGS 64
enum { DAC_PDN_DONE, DAC_XTAL_READY };
#define DAC_NEVER UINT64_MAX

typedef struct cs43198 {
    soc_t *soc;
    i2c_slave_t slave;
    uint32_t addr[DAC_REGS];                     /* sparse register file: 24-bit address -> value */
    uint8_t val[DAC_REGS];
    unsigned nregs;
    uint8_t hdr[4];                              /* MAP high/mid/low, control */
    unsigned nhdr;
    uint32_t ptr;                                /* register pointer */
    bool autoinc;
    uint8_t int_status;                          /* sticky, read clears (0x0F0000) */
    emu_time_t xtal_on_at;
    bool powered;                                /* supply on (board switch) */
    bool hp_pin;                                 /* HP_DETECT level: true = high (no plug) */
    uint8_t hp_status;                           /* 0x0D0001: PLUG_DBC (6) / UNPLUG_DBC (5) */
    event_t hp_ev;
    event_t pdn_ev;                              /* PDN_DONE after PDN_HP */
    /* volume / mute soft ramp, per channel: attenuation in dB (MUTE_DB = muted) moving from att0 at ramp_t0
     * towards att_target */
    double att0[2], att_target[2];
    emu_time_t ramp_t0[2];
    bool ramp_soft[2];
    bool lrck;                                   /* the serial clocks run (I2S1 TX on): the ramp steps with them */
    bool pdn_wait;                               /* PDN_HP set, PDN_DONE still to come */
    /* a script's `dac pdn_done` / `dac xtal_ready`, by DAC_PDN_DONE / DAC_XTAL_READY: the status bit comes so much later (0 = as
     * it should, DAC_NEVER); everything else goes on as usual */
    emu_time_t hold[2];
    bool hold_used[2];
    event_t late_ev[2];
    bool warned_outfs, warned_reserved;
    /* ASP_SPRATE against the LRCK rate: stretches of output frames that disagree (a transient at a rate change or
     * a lasting mismatch), reported as they start and end and summed up at exit */
    bool rate_bad;
    emu_time_t rate_bad_t0, rate_bad_t1, rate_bad_longest;   /* current stretch: first / last frame */
    uint64_t rate_bad_frames;
    unsigned rate_bad_runs, rate_bad_loud;       /* stretches; frames with sound in the current one */
} cs43198_t;

void cs43198_init(cs43198_t *d, soc_t *s);
void cs43198_reset(cs43198_t *d);
/* supply switched on / off; off -> NAK, on -> reset values */
void cs43198_power(cs43198_t *d, bool on);
/* from now on status bit `which` (DAC_PDN_DONE, DAC_XTAL_READY) is set so much later than it should, or DAC_NEVER; 0: no fault */
void cs43198_hold(cs43198_t *d, int which, emu_time_t later);
/* HP_DETECT pin level (true = high: floating or no plug) */
void cs43198_hp_pin(cs43198_t *d, bool high);
/* the serial clocks (SCLK / LRCK, from the SoC) start or stop at time t */
void cs43198_lrck(cs43198_t *d, bool on, emu_time_t t);
/* at exit: the ASP_SPRATE / LRCK summary, if they ever disagreed */
void cs43198_report(cs43198_t *d);
uint8_t cs43198_get(const cs43198_t *d, uint32_t reg);
/* one frame from the serial port (left-aligned 32-bit samples) -> output gain applied, or false when silent */
bool cs43198_output(cs43198_t *d, emu_time_t t, double fs, int32_t l, int32_t r, float *ol, float *or_);

#endif
