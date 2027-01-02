/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * RKNanoD SoC: memories, per-core address maps and the peripheral models.
 * Register layouts: RKNanoD TRM V1.0 and the AP30 hardware specifications.
 */
#ifndef AP30EMU_SOC_H
#define AP30EMU_SOC_H

#include "../emu_int.h"

/* ---- CRU ------------------------------------------------------------------------- */
typedef struct cru {
    uint32_t apll_con[3], mode_con, clksel[13], fracdiv[2], gate[10], softrst[4], stclk[2], glb_cnt_th;
    emu_time_t source_at;                        /* the system clock changed its source or divider last */
    emu_time_t lock_at;                          /* PLL lock bit rises at this time */
    uint64_t pll_hz, sys_hz, coreb_hz, pclk_hz;
} cru_t;

/* ---- GRF / PMU ---------------------------------------------------------------------- */
typedef struct grf {
    uint32_t reg[0x40];                          /* 0x00..0xFC */
} grf_t;

typedef struct pmu {
    uint32_t reg[0x14];                          /* 0x00..0x4C */
    event_t pd_event;
} pmu_t;

/* ---- TIMER ---------------------------------------------------------------------------- */
typedef struct timer_ch {
    uint64_t load;
    uint32_t ctrl, status;
    emu_time_t start;                            /* time the counter was (re)loaded */
    uint64_t held;                               /* where it stands while its clock is off */
    event_t ev;
    unsigned irq;
    struct soc *soc;
} timer_ch_t;

/* ---- WDT ---------------------------------------------------------------------------------- */
typedef struct wdt {
    uint32_t cr, torr, stat;
    unsigned torr_active;
    emu_time_t start;                            /* last restart */
    emu_time_t held;                             /* time since then when its clock went off */
    uint64_t done, hz;                           /* ticks counted before `start`, at other clocks; the clock now */
    bool irq_raised;
    event_t ev;
    struct soc *soc;
} wdt_t;

/* ---- GPIO ------------------------------------------------------------------------------------ */
typedef struct gpio {
    unsigned bank;
    uint32_t dr, ddr, inten, intmask, inttype, intpol, rawint, debounce, ls_sync;
    uint32_t input;                              /* levels driven from outside (board) */
    uint32_t last_ext;
    unsigned irq;
    struct soc *soc;
} gpio_t;

/* ---- UART -------------------------------------------------------------------------------------- */
#define UART_FIFO 32
typedef struct uart_fifo { uint8_t b[UART_FIFO]; unsigned head, n; } uart_fifo_t;
typedef struct uart {
    unsigned n;
    uint32_t lcr, ier, mcr, dll, dlh, scr, fcr;
    uart_fifo_t tx, rx;
    uint8_t shift;                               /* the character on the line */
    bool shifting, thre, overrun, rx_timeout;    /* thre: the transmit FIFO ran empty and nobody has looked yet */
    bool lost_noted;
    uint8_t quiet;                               /* so many of the characters being sent are the loader's: not logged */
    event_t tx_ev, rx_ev;
    char line[256];
    unsigned len;
    struct soc *soc;
} uart_t;

/* ---- SAR-ADC ------------------------------------------------------------------------------------ */
typedef struct saradc {
    uint32_t ctrl, data;
    emu_time_t done_at;
    uint16_t level[8];                           /* 10-bit codes per channel, driven by the board */
    event_t ev;
    struct soc *soc;
} saradc_t;

/* ---- PWM --------------------------------------------------------------------------------------------- */
typedef struct pwm {
    uint32_t period[4], duty[4], ctrl[4];
    struct soc *soc;
} pwm_t;

/* ---- ACODEC (PLL only) --------------------------------------------------------------------------- */
typedef struct acodec {
    uint32_t reg[0x400];                         /* first 4 KiB */
    bool running, warned_vco;
    double vco_hz, out_hz;
    emu_time_t lock_at;
} acodec_t;

/* ---- generic register file for blocks not modelled yet ------------------------------------------------- */
typedef struct stub {
    const char *name;
    uint32_t reg[0x400];                         /* first 4 KiB of the block */
    bool warned;
    struct soc *soc;
} stub_t;

/* a device on an I2C bus (7-bit address); callbacks return ACK */
typedef struct i2c_slave {
    uint8_t addr7;
    void *ctx;
    bool (*start)(void *ctx, bool read);         /* addressed after a (repeated) START */
    bool (*write)(void *ctx, uint8_t byte);
    uint8_t (*read)(void *ctx);
    void (*stop)(void *ctx);
} i2c_slave_t;

typedef struct board board_t;
struct sdcard;

typedef struct soc {
    emu_t *emu;
    ram_t *rom, *sysram0, *sysram1, *pmusram, *highram0, *highram1;

    cru_t cru;
    grf_t grf;
    pmu_t pmu;
    timer_ch_t timer[2];
    bool timer_lost_noted[2];                    /* a store lost to the channel's reset was logged */
    wdt_t wdt;
    gpio_t gpio[3];
    uart_t uart[6];
    saradc_t saradc;
    acodec_t acodec;
    pwm_t pwm[2];
    stub_t stubs[24];
    unsigned nstubs;

    device_t devs[48];
    unsigned ndevs;

    board_t *board;
    struct sdcard *card[2];                      /* 0 = microSD on SDMMC, 1 = internal SD-NAND on EMMC */
    bool card_present[2];
    uint8_t usb_off_at_reset;                     /* a reset with the USB off: bit 0 (SYSRESETREQ) clocks gated or held in reset
                                                  * (CRU), bit 1 the PHY's GRF controls away from their reset values,
                                                  * bit 2 GRF_UOC_CON2 bit 3 at 0: the controller is a host */
    bool noted_coreb_cycle;

    /* boot */
    uint8_t *image;                              /* RKnanoFW image (whole file) */
    size_t image_size;
    unsigned boot_slot;                          /* 1 = FW1, 2 = FW2 */
    bool run_loader;                             /* the boot loader's own code runs, from the internal flash (loader/idb.c) */
    bool boot_flash;                             /* the loader reads FW1 / FW2 on the internal flash, else it takes image */
    bool fw2_first;                              /* --fw2: the first start is FW2's */
} soc_t;

soc_t *soc_new(emu_t *e);
void soc_free(soc_t *s);
/* power_on: true = cold start (PMU-SRAM and PMU registers cleared); false = system reset */
void soc_reset(soc_t *s, bool power_on);
/* the supply is gone: RAM and every device lose their state and both cores stand still until a power-on reset */
void soc_power_off(soc_t *s);
uint64_t soc_stclk_hz(soc_t *s, unsigned core);
/* recompute clocks after a CRU change and push them to the cores and devices */
void soc_clocks_changed(soc_t *s);
void soc_cross_costs(soc_t *s);                /* after a clock or an SRAM response-cycle change */
/* core B reset line from CRU SOFTRST3 bit 2 */
void soc_coreb_reset(soc_t *s, bool hold);
/* the blocks' software resets, CRU SOFTRST0-3 (id = 16 * register + bit): after a write that changed SOFTRST<reg> */
void soc_soft_resets(soc_t *s, unsigned reg, uint32_t old, uint32_t now);
void soc_clock_gates(soc_t *s, unsigned reg, uint32_t old, uint32_t now, emu_time_t t);
void timer_clock_gate(soc_t *s, unsigned n, bool off, emu_time_t now);
void wdt_clock_gate(soc_t *s, bool off, emu_time_t now);
static inline bool soc_gated(const soc_t *s, unsigned id) { return (s->cru.gate[id >> 4] >> (id & 15)) & 1; }
static inline bool soc_in_reset(const soc_t *s, unsigned id) { return (s->cru.softrst[id >> 4] >> (id & 15)) & 1; }
/* the boot loader's job: copy the image's sections, set the handoff state, start core A */
bool soc_boot(soc_t *s);

/* device constructors (each fills a device_t) */
void cru_init(soc_t *s, device_t *d);
void cru_reset(soc_t *s);
void grf_init(soc_t *s, device_t *d);
void grf_reset(soc_t *s);
void pmu_init(soc_t *s, device_t *d);
void pmu_reset(soc_t *s, bool power_on);
void pmu_sync(soc_t *s, emu_time_t now);
void timer_init(soc_t *s, device_t *d);
void timer_reset(soc_t *s);
void timer_ch_reset(soc_t *s, unsigned n);
void wdt_init(soc_t *s, device_t *d);
void wdt_reset(soc_t *s);
void wdt_clock_changed(soc_t *s);
void gpio_init(soc_t *s, device_t *d, unsigned bank, uint32_t base, unsigned irq);
void gpio_reset(gpio_t *g);
void gpio_soft_reset(soc_t *s, unsigned bank);
void gpio_set_input(soc_t *s, unsigned bank, unsigned pin, bool level);
bool gpio_output_level(soc_t *s, unsigned bank, unsigned pin, bool *is_output);
void uart_init(soc_t *s, device_t *d, unsigned n, uint32_t base);
void uart_reset(soc_t *s, unsigned n);
void uart_loader(soc_t *s, emu_time_t tail);
double uart_baud(const uart_t *u);                /* 0 with the divisor latch at 0 */
/* a character arrives at UARTn's receive pin, its stop bit over at time t */
void uart_receive(soc_t *s, unsigned n, uint8_t b, emu_time_t t);
void saradc_init(soc_t *s, device_t *d);
void saradc_reset(soc_t *s);
void pwm_init(soc_t *s, device_t *d, unsigned n, uint32_t base);
void pwm_reset(soc_t *s);
void pwm_block_reset(soc_t *s, unsigned n);
bool pwm_output(soc_t *s, unsigned n, unsigned ch, unsigned *high_pm, emu_time_t *pulse_ps);
void mailbox_init(soc_t *s, device_t *d);
void mailbox_reset(soc_t *s);
/* recompute which HIGHRAM banks are reachable from the CRU gates / resets and PD_HIGH */
void soc_highram_access(soc_t *s);
void accel_init(soc_t *s, device_t *imdct, device_t *synth, device_t *hifi);   /* accel.c */
void accel_reset(soc_t *s);
/* a script's fault: HIFIACC's run number `run` (1 = the first since power-on) stalls, or every run from it on; runs so far */
void hifiacc_stall(uint32_t run, bool always);
uint32_t hifiacc_runs(uint32_t *stall, bool *came);
void accel_block_reset(soc_t *s, unsigned which);   /* registers only: 0 IMDCT36, 1 SYNTH, 2 HIFIACC */
void dmac_init(soc_t *s, device_t *d, unsigned which);
void dmac_reset(soc_t *s, unsigned which);
/* a fault: for `dur` (0: until the controller is reset) channel `ch` ignores CFG.CH_SUSP and / or being disabled in
 * ChEnReg and goes on moving data; false: no such channel */
/* DMAC_STALL: it moves nothing and never ends, but can be disabled */
enum { DMAC_NO_SUSPEND = 1, DMAC_NO_DISABLE = 2, DMAC_STALL = 4 };
bool dmac_stick(soc_t *s, unsigned which, unsigned ch, unsigned what, emu_time_t dur);
/* hardware handshaking interface (TRM ch. 8, CFGx.HS_SEL_SRC / HS_SEL_DST = 0): the peripheral on `line` answers
 * whether it requests now; a channel without a request waits until the peripheral calls dmac_hs_request */
enum { DMA_REQ_NONE, DMA_REQ_SINGLE, DMA_REQ_BURST,
       DMA_REQ_PACED };                          /* go on; the peripheral holds each item back itself (bus_wait) */
typedef int (*dma_req_fn)(void *ctx);
void dmac_hs_connect(unsigned which, unsigned line, dma_req_fn fn, void *ctx);
void dmac_hs_request(soc_t *s, unsigned which, unsigned line, emu_time_t now);
void i2c_init(soc_t *s, device_t *d, unsigned n);
void i2c_reset(soc_t *s, unsigned n);
/* a fault: the next `count` chips addressed on this bus don't answer */
void i2c_deaf(unsigned n, uint32_t count);
uint32_t i2c_deaf_left(unsigned n);
void i2c_attach(soc_t *s, unsigned n, i2c_slave_t *slave);
void acodec_init(soc_t *s, device_t *d);
void acodec_reset(soc_t *s);
double acodec_pll_hz(soc_t *s, emu_time_t now, bool *locked);
void i2s_init(soc_t *s, device_t *d);
void i2s0_init(soc_t *s, device_t *d);
void i2s0_reset(soc_t *s);
void sfc_init(soc_t *s, device_t *d);
void sfc_reset(soc_t *s);
void i2s0_report(soc_t *s);
void i2s_reset(soc_t *s);
void i2s_report(soc_t *s);
double i2s_out_rate(soc_t *s);                   /* the I2S1 frame rate while it runs, else 0 */
/* CRU / ACODEC clock change: I2S1 recomputes its rate */
void soc_audio_clock_changed(soc_t *s);
void mshc_init(soc_t *s, device_t *d, unsigned which);
void mshc_reset(soc_t *s, unsigned which);
static inline struct sdcard *soc_card(soc_t *s, unsigned which) { return s->card_present[which] ? s->card[which] : 0; }
void vop_init(soc_t *s, device_t *d);
void vop_reset(soc_t *s);
void stub_init(soc_t *s, device_t *d, const char *name, uint32_t base, uint32_t size);
void usbotg_init(soc_t *s, device_t *d);   /* usbotg.c; the host's side in usbotg.h */
void usbotg_reset(soc_t *s);
void usbotg_soft_reset(soc_t *s, bool regs);     /* a change of its reset lines; regs: the controller's own */
void usbotg_role_changed(soc_t *s);              /* after a write to the GRF bits that decide it */
void usbotg_report(soc_t *s);

/* tracing helper: log an access when the device's trace bit is set */
void soc_trace(soc_t *s, const char *dev, bool write, uint32_t off, uint32_t val, int size);

#endif
