/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/*
 * ARMv7-M (Cortex-M3 r2p0) core: registers, exception model, NVIC, SysTick,
 * system control block. Source: ARMv7-M Architecture Reference Manual, Cortex-M3
 * Technical Reference Manual (behaviour, not code).
 */
#ifndef AP30EMU_CPU_H
#define AP30EMU_CPU_H

#include "../emu.h"
#include "../bus.h"

#define EXC_RESET      1
#define EXC_NMI        2
#define EXC_HARDFAULT  3
#define EXC_MEMMANAGE  4
#define EXC_BUSFAULT   5
#define EXC_USAGEFAULT 6
#define EXC_SVCALL     11
#define EXC_DEBUGMON   12
#define EXC_PENDSV     14
#define EXC_SYSTICK    15
#define EXC_IRQ0       16
#define EXC_COUNT      (EXC_IRQ0 + IRQ_LINES)

/* CFSR bits */
#define CFSR_IACCVIOL    (1u << 0)
#define CFSR_MMARVALID   (1u << 7)
#define CFSR_IBUSERR     (1u << 8)
#define CFSR_PRECISERR   (1u << 9)
#define CFSR_UNSTKERR    (1u << 11)
#define CFSR_STKERR      (1u << 12)
#define CFSR_BFARVALID   (1u << 15)
#define CFSR_UNDEFINSTR  (1u << 16)
#define CFSR_INVSTATE    (1u << 17)
#define CFSR_INVPC       (1u << 18)
#define CFSR_NOCP        (1u << 19)
#define CFSR_UNALIGNED   (1u << 24)
#define CFSR_DIVBYZERO   (1u << 25)
#define CFSR_IMPRECISERR (1u << 10)
#define HFSR_VECTTBL     (1u << 1)
#define HFSR_FORCED      (1u << 30)
#define ACTLR_DISMCYCINT (1u << 0)               /* a divide is not abandoned for an exception */
#define ACTLR_DISDEFWBUF (1u << 1)               /* no write buffer: every bus fault is precise */
#define DFSR_BKPT        (1u << 1)
#define DFSR_DWTTRAP     (1u << 2)
#define DEMCR_MON_EN     (1u << 16)
#define DWT_COMPS        4
#define FPB_COMPS        8

typedef enum { CORE_RUN, CORE_SLEEP, CORE_HELD, CORE_LOCKUP, CORE_STALL } core_state_t;

struct core {
    emu_t *emu;
    unsigned id;                                 /* 0 = core A, 1 = core B */
    const char *name;

    /* registers */
    uint32_t r[16];                              /* r13 = current SP, r15 = PC of the next instruction */
    uint32_t msp, psp;                           /* banked SPs (the inactive one is kept here) */
    uint8_t fn, fz, fc, fv, fq;                  /* APSR flags, one byte each (packed only when read) */
    uint32_t ipsr;                               /* 0 = thread mode */
    uint8_t itstate;
    bool it_written;                             /* the current instruction wrote ITSTATE (IT, exception return) */
    bool tbit;
    uint32_t primask, faultmask, basepri, control;

    /* exception state */
    uint8_t pri[EXC_COUNT];                      /* configured priority byte */
    bool pending[EXC_COUNT], active[EXC_COUNT], enabled[EXC_COUNT];
    bool irq_level[IRQ_LINES];
    bool irq_lost[IRQ_LINES];                    /* a script's fault: this rise of the line never arrived; until it falls */
    emu_time_t irq_due[IRQ_LINES];               /* a script's fault: a rise of the line that arrives only then (0 = none) */
    bool irq_in[IRQ_LINES];                      /* the line meanwhile */
    uint32_t irq_late[IRQ_LINES];                /* how many more to delay, for both cores (core A's copy counts), and by how long */
    emu_time_t irq_late_by[IRQ_LINES];
    uint32_t irq_lose[IRQ_LINES];                /* how many more to lose, for both cores (core A's copy counts) */
    uint32_t vtor, aircr_prigroup, scr, ccr, shcsr, cfsr, hfsr, mmfar, bfar, actlr;
    uint32_t dfsr, demcr;
    bool dhcsr_reset;                            /* DHCSR.S_RESET_ST: a reset since the last read */

    /* data watchpoints (dwt.c); a bit per comparator that watches loads, stores, instructions */
    struct { uint32_t comp, mask, fn; } dwt[DWT_COMPS];
    uint8_t dwt_rd, dwt_wr, dwt_pc, dwt_said;
    /* breakpoints (fpb.c); a bit per comparator that is on */
    uint32_t fpb_comp[FPB_COMPS], fpb_remap;
    bool fpb_enable;
    uint8_t fpb_on;
    /* events behind their instruction (LATE_*): a bit each; << 4: noted by the instruction under way, no date yet */
    uint8_t late;
    uint32_t late_delay[2];
    uint64_t late_due[2];                        /* the cycle it arrives at */
    unsigned prio_bits;                          /* implemented priority bits (5 on the RKNanoD) */
    bool event_reg;                              /* WFE / SEV */
    bool arb;                                    /* exception state changed: re-arbitrate before the next instruction */

    /* SysTick */
    uint32_t syst_csr, syst_rvr, syst_cvr;
    emu_time_t syst_base_time;                   /* time when the counter was syst_cvr */
    uint64_t syst_frac;                          /* the tick in progress at syst_base_time, in ps x Hz (< 1 s x Hz
                                                  * / Hz = PS_PER_S): re-basing keeps it, so reads lose nothing */
    event_t syst_event;
    uint64_t syst_set_hz;                        /* the core clock when the reload value was written */
    uint8_t syst_stale;                          /* periods since the core clock changed from that; a warning after 3 */

    /* exclusive monitor (local only: the SoC has no global monitor) */
    bool excl_valid;
    uint32_t excl_addr;

    /* bus */
    bus_map_t *map;

    /* timing: local time = time_base + (cycles - cycles_base) * 1e12 / hz */
    uint64_t cycles, cycles_base;
    emu_time_t time_base;
    uint64_t hz;
    uint64_t ps_per_cycle_fx;                    /* picoseconds per cycle, 32.32 fixed point */
    uint64_t cycles_per_ps_fx;                   /* cycles per picosecond, 0.64 fixed point (hz < 1 THz) */

    /* fetch fast path: the last RAM/ROM region an instruction came from */
    const uint8_t *fetch_ptr;                    /* host pointer for address fetch_base */
    uint32_t fetch_base, fetch_size;
    uint8_t fetch_wait;                          /* wait cycles of that region */
    struct dc_entry *fetch_dc;                   /* decoded entries for address fetch_base (or NULL) */
    struct ram *fetch_ram;
    bool fetch_plain;                            /* its words can be read without bus_access: no bridge, all banks clocked */
    /* data fast path: the last RAM region a load / store went to */
    uint8_t *data_ptr;                           /* data fast path: two RAM regions, most recent first */
    uint32_t data_base, data_size;
    uint8_t data_wait;
    bool data_writable;
    struct ram *data_ram;                        /* for decoded-instruction invalidation on stores */
    uint32_t data_ramoff;
    uint8_t *data2_ptr;
    uint32_t data2_base, data2_size;
    uint8_t data2_wait;
    bool data2_writable;
    struct ram *data2_ram;
    uint32_t data2_ramoff;
    uint16_t data_var, data2_var;                /* for the JITs: (wait, + 2 for the region the code runs from) * 256 */
    bool unalign_trp;                            /* CCR.UNALIGN_TRP: misaligned accesses take the slow path */
    unsigned ntrace;                             /* --trace-pc: addresses that log the registers when reached */
#define CPU_MAX_TRACE 32
    uint32_t trace_pc[CPU_MAX_TRACE];
    unsigned trace_hits;
    uint64_t run_target;                         /* cycle target of the current exec_run (busy-loop skipping) */
    uint64_t loops_skipped;                      /* countdown-loop passes skipped */
    /* the last load / store (T10's rules, exec.c): the cycle it ended at (= the next instruction's start when that
     * follows it directly), what it was (LS_*), the register a single load loaded */
    uint64_t ls_end;
    uint64_t far_at;                             /* the last load across the bridge: when its instruction started */
    uint8_t far_alone;                           /* such a load costs so much more when it isn't pipelined (soc_cross_costs) */
    uint8_t ls_kind, ls_rt;
    uint8_t fs, fev;                             /* the fetch unit's state, what the instruction did (cpu_int.h) */
    uint32_t *prof_pc;                           /* --profile: PC samples every ~1000 cycles */
    uint64_t prof_n, prof_cap;
    uint64_t prof_left;                          /* --profile: running cycles until the next sample (0 = a full period) */
    unsigned nwatch;                             /* --watch: words whose changes are logged (no RAM fast path) */
#define CPU_MAX_WATCH 16
    uint32_t watch[CPU_MAX_WATCH];
    struct { struct ram *ram; uint32_t off; } watch_at[CPU_MAX_WATCH][2];   /* the RAM word at each address in core
                                                  * A's and core B's map (cpu_watch_resolve): stores through an alias
                                                  * (core B's HIGHRAM0 at 0) match too; no RAM = a device register */
    uint32_t stall;                              /* extra cycles accumulated by the current instruction */
    uint32_t apb_grid, apb_cross;                /* core B's register reads, hundredths of its cycles: a pclk, the way over the bridge (soc_clocks_changed) */
    uint8_t apb_rd_extra;                        /* extra cycles of a read from an APB peripheral (set by the SoC) */
    uint8_t apb_occ;                             /* cycles the APB bridge stays busy with a store (core A; 0 = not
                                                  * modelled: core B's crossings carry their own fit) */
    uint64_t apb_busy;                           /* the cycle the last APB store finishes at */
    uint8_t exit_pending;                        /* exception return cost not charged yet (tail-chaining replaces it) */

    core_state_t state;
    bool bus_err;
    bool bus_wait;                               /* DMA master: the peripheral did not take the item (no request) */                                /* set by a device during the current access */
    uint32_t insn_pc;                            /* address of the instruction being executed */
    uint32_t mv;                                 /* value returned by the slow load path */
    uint64_t insn_count;
    uint32_t last_fault_pc;

    /* a debugger (debug.h) */
    uint8_t dbg, dbg_why, dbg_kind;              /* DBG_*; why it stops; the watchpoint's kind */
    bool dbg_look;                               /* watchpoints have changed: fetch from memory anew */
    bool dbg_in, dbg_dma;                        /* stopped inside the instruction at insn_pc; DMA hit the watchpoint */
    uint32_t dbg_lo, dbg_hi, dbg_watch;          /* a step goes on in here; the watchpoint's address */
};

static inline uint32_t apsr_get(const core_t *c)
{
    return (uint32_t)c->fn << 31 | (uint32_t)c->fz << 30 | (uint32_t)c->fc << 29 | (uint32_t)c->fv << 28 |
           (uint32_t)c->fq << 27;
}

static inline void apsr_set(core_t *c, uint32_t v)
{
    c->fn = v >> 31 & 1; c->fz = v >> 30 & 1; c->fc = v >> 29 & 1; c->fv = v >> 28 & 1; c->fq = v >> 27 & 1;
}

void cpu_init(core_t *c, emu_t *e, unsigned id, const char *name, bus_map_t *map);
/* Power-on reset: registers, NVIC, SCB; SP/PC from the vector table at `vtor`. */
void cpu_hold(core_t *c);                        /* its reset is asserted: nothing runs or counts */
void cpu_reset(core_t *c, uint32_t vtor);
/* Run until local time reaches `until` (or the core sleeps / stops). */
void cpu_run(core_t *c, emu_time_t until);
/* At least one whole cycle lies between the core's local time and `until` (cpu_run would execute). */
bool cpu_can_run(const core_t *c, emu_time_t until);
/* after the watch addresses are set: find the RAM word behind each in both cores' maps */
void cpu_watch_resolve(core_t *c, bus_map_t *const maps[2]);
/* a store of `size` bytes at offset `off` of `ram` touches watch entry i (by core A's list, the same for both) */
int cpu_watch_hit(const core_t *c, const struct ram *ram, uint32_t off, int size, int from);
/* One step of the run loop: take a preempting exception or execute one
 * instruction. Returns the cycles used. */
unsigned cpu_step(core_t *c);
void cpu_set_hz(core_t *c, uint64_t hz);
void cpu_set_irq(core_t *c, unsigned line, bool level);
void cpu_irq_init(emu_t *e);
void cpu_set_pending(core_t *c, unsigned exc);
void cpu_sev(core_t *c);
/* Re-evaluate whether a sleeping core should wake. */
void cpu_check_wake(core_t *c);

/* System Control Space device (0xE000E000-0xE000EFFF), one per core. */
device_t *scs_device(core_t *c);

/* Data Watchpoint and Trace unit (0xE0001000), one per core. */
device_t *dwt_device(core_t *c);

/* Flash Patch and Breakpoint unit (0xE0002000) and the table of debug units (0xE00FF000), one each per core. */
device_t *fpb_device(core_t *c);
device_t *romtable_device(core_t *c);

/* memory helpers used by devices that act on a core (e.g. loaders, debuggers) */
bool cpu_read32(core_t *c, uint32_t addr, uint32_t *v);
bool cpu_write32(core_t *c, uint32_t addr, uint32_t v);

uint32_t cpu_xpsr(const core_t *c);
const char *cpu_state_name(core_state_t s);
void cpu_dump(core_t *c, int level);

#endif
