/* SPDX-License-Identifier: MIT */
/* Copyright (c) the ap30emu contributors */
/* Test firmware for the data watchpoints and late bus faults (the accesses of MUNIX T32 and some more). RESULT: 0x100, or the
 * line that went wrong; BEHIND: instructions from a buffered store to its watchpoint and to its bus fault, 16 bits each. */
#include <stdint.h>
#define R(a) (*(volatile uint32_t *)(a))
#define RESULT R(0x03080000u)
#define BEHIND R(0x03080004u)
#define MONS   R(0x03080010u)                    /* DebugMonitor exceptions, bus and hard faults, the last one's PC */
#define FAULTS R(0x03080014u)
#define PC     R(0x03080018u)
#define WORDS  0x03080100u
#define VECTORS 0x03080200u
#define CFSR   R(0xE000ED28u)
#define HFSR   R(0xE000ED2Cu)
#define DFSR   R(0xE000ED30u)
#define SHCSR  R(0xE000ED24u)
#define ACTLR  R(0xE000E008u)
#define DEMCR  R(0xE000EDFCu)
#define CTRL   R(0xE0001000u)
#define COMP(n) R(0xE0001020u + 16 * (n))
#define MASK(n) R(0xE0001024u + 16 * (n))
#define FN(n)   R(0xE0001028u + 16 * (n))
#define CHECK(x) do { if (!(x)) { RESULT = __LINE__; for (;;) { } } } while (0)

__attribute__((naked)) static void monitor(void)
{
    __asm__ volatile("ldr r0, =0x03080010\n ldr r1, [r0]\n adds r1, #1\n str r1, [r0]\n ldr r1, [sp, #24]\n str r1, [r0, #8]\n"
                     "bx lr\n .ltorg\n");
}
/* a precise fault goes on behind the instruction (2 bytes here), a late one where it came */
__attribute__((naked)) static void fault(void)
{
    __asm__ volatile("ldr r0, =0x03080010\n ldr r1, [r0, #4]\n adds r1, #1\n str r1, [r0, #4]\n ldr r1, [sp, #24]\n str r1, [r0, #8]\n"
                     "ldr r2, =0xE000ED28\n ldr r2, [r2]\n lsls r2, r2, #22\n it mi\n addmi r1, #2\n str r1, [sp, #24]\n bx lr\n .ltorg\n");
}

#define STORE(kind, tail) ({ uint32_t s_; __asm__ volatile("dsb\n adr.w %0, 1f\n .balign 4\n1: " kind " %2, [%1]\n" tail "dsb\n isb" \
    : "=&r"(s_) : "l"(a), "l"(0) : "r2", "r3", "r12", "cc", "memory"); s_; })
#define ADDS ".rept 16\n adds r2, r2, #1\n .endr\n"
__attribute__((noinline)) static uint32_t st4(uint32_t a) { return STORE("str.n", ADDS); }
__attribute__((noinline)) static uint32_t st2(uint32_t a) { return STORE("strh.n", ADDS); }
__attribute__((noinline)) static uint32_t st1(uint32_t a) { return STORE("strb.n", ADDS); }
__attribute__((noinline)) static uint32_t stdiv(uint32_t a)
{
    uint32_t q, s;
    __asm__ volatile("mvn r2, #0x80000000\n movs r3, #3\n mov %0, #0\n dsb\n adr.w %1, 1f\n .balign 4\n1: str.n %3, [%2]\n"
                     "sdiv %0, r2, r3\n dsb\n isb" : "=&r"(q), "=&r"(s) : "l"(a), "l"(0) : "r2", "r3", "cc", "memory");
    CHECK(q == 0x7FFFFFFFu / 3);                 /* abandoned and done again */
    return s;
}
/* an SVC right behind the store: the watchpoint arrives while it is entered and goes first, the SVC is pended meanwhile */
__attribute__((naked)) static void svc(void)
{
    __asm__ volatile("ldr r0, =0x03080010\n ldr r1, [r0]\n lsls r1, r1, #4\n str r1, [r0]\n bx lr\n .ltorg\n");
}
__attribute__((noinline)) static void stsvc(uint32_t a) { __asm__ volatile("dsb\n str %1, [%0]\n svc #0\n isb" :: "l"(a), "l"(0) : "r0", "r1", "memory"); }
static uint32_t ld4(uint32_t a) { uint32_t v; __asm__ volatile("ldr %0, [%1]\n dsb\n isb" : "=r"(v) : "r"(a) : "memory"); return v; }
static void watch(unsigned n, uint32_t base, unsigned bits, uint32_t fn)
{
    FN(n) = 0;
    COMP(n) = base;
    MASK(n) = bits;
    (void)FN(n);
    FN(n) = fn;
    __asm__ volatile("dsb\n isb");
    MONS = 0;
}
/* aligned: the constant must lie in the 32 bytes watched from the function's start, whatever the compiler puts before it */
__attribute__((noinline, aligned(32))) static uint32_t literal(void) { uint32_t v; __asm__ volatile("ldr.n %0, 1f\n b 2f\n .balign 4\n1: .word 0x1234567\n2:" : "=l"(v)); return v; }
__attribute__((noinline)) static uint32_t fill(uint32_t n)      /* loops the JIT compiles: single, pair and block stores */
{
    uint32_t t = 0;
    for (uint32_t i = 0; i < n; i++) {
        R(WORDS + 0x40 + (i & 7) * 4) = i;
        __asm__ volatile("push {r0-r3}\n pop {r0-r3}" ::: "memory");
        t += R(WORDS + 0x40 + (i & 3) * 4);
    }
    return t;
}

int main(void)
{
    RESULT = BEHIND = MONS = FAULTS = 0;
    for (unsigned i = 0; i < 64; i++) R(VECTORS + 4 * i) = (uint32_t)fault | 1;
    R(VECTORS + 4 * 12) = (uint32_t)monitor | 1;
    R(VECTORS + 4 * 11) = (uint32_t)svc | 1;
    R(0xE000ED08u) = VECTORS;
    R(0xE000ED1Cu) = 0x80u << 24;                /* SVCall below DebugMonitor */
    CHECK(R(0xE000EDF0u) == 0x03010000 && R(0xE000EDF0u) == 0x01010000);   /* DHCSR: a reset, said once */
    CHECK(DEMCR == 0);
    DEMCR = 1u << 24;
    if (!DEMCR) { RESULT = 0x200; for (;;) { } }     /* --dwt off */
    CHECK(CTRL == 0x4F000000);
    CHECK(R(0xE0001FE0u) == 0x02 && R(0xE0001FE4u) == 0xB0 && R(0xE0001FF0u) == 0x0D);
    for (unsigned n = 0; n < 4; n++) { MASK(n) = 0x1F; CHECK(MASK(n) == 15 && FN(n) == 0); }
    FN(1) = 1u << 8;
    CHECK(FN(1) == 0);                           /* no comparing of values */
    __asm__ volatile("cpsie i");

    /* without the monitor nothing happens but MATCHED, which reading clears */
    watch(0, 0, 14, 6);
    st4(0);
    CHECK(!MONS && !DFSR && FN(0) == (1u << 24 | 6) && FN(0) == 6);
    DEMCR = 1u << 24 | 1u << 16;

    for (unsigned k = 0; k < 20; k++) {          /* often enough to be compiled */
        uint32_t s;
        MONS = 0;
        s = st4(0);      CHECK(MONS == 1 && DFSR == 4); DFSR = 4; CHECK(!DFSR);
        BEHIND = (PC - s) / 2 << 16;
        s = st2(0x8C);   CHECK(MONS == 2 && (PC - s) / 2 == BEHIND >> 16);
        s = st1(0x3FFF); CHECK(MONS == 3 && (PC - s) / 2 == BEHIND >> 16);
        (void)ld4(0);    CHECK(MONS == 3);
        ACTLR = 2;       s = st4(0); ACTLR = 0;
        CHECK(MONS == 4 && PC - s == 2);
        __asm__ volatile("msr basepri, %0\n isb" : : "r"(0x40));
        st4(0);          CHECK(MONS == 5);
        __asm__ volatile("msr basepri, %0\n cpsid i\n isb" : : "r"(0));
        (void)FN(0);     st4(0);
        __asm__ volatile("cpsie i\n isb\n nop");
        CHECK(MONS == 5 && FN(0) == (1u << 24 | 6));   /* lost */
        MONS = 0;
        stsvc(0);        CHECK(MONS == 1 << 4);  /* 0 << 4 | 1 the other way round */
        CHECK(!FAULTS);
    }

    /* loads; a word and its neighbours; an access that only touches the range */
    watch(0, WORDS, 2, 5);
    (void)ld4(WORDS); CHECK(MONS == 1);
    st4(WORDS); CHECK(MONS == 1);
    (void)ld4(WORDS + 4); (void)ld4(WORDS - 4); CHECK(MONS == 1);
    watch(0, WORDS + 3, 0, 7);
    st4(WORDS); CHECK(MONS == 1);
    st2(WORDS); CHECK(MONS == 1);
    (void)ld4(WORDS); CHECK(MONS == 2);
    /* a literal, read by code that may be compiled already */
    watch(0, 0, 0, 0);
    for (unsigned k = 0; k < 20; k++) CHECK(literal() == 0x1234567);
    watch(0, (uint32_t)literal & ~31u, 5, 5);
    CHECK(literal() == 0x1234567 && MONS == 1);
    /* an instruction, on the last comparator */
    watch(0, 0, 0, 0);
    watch(3, (uint32_t)literal & ~1u, 0, 4);
    for (unsigned k = 0; k < 5; k++) (void)literal();
    CHECK(MONS == 5 && PC == ((uint32_t)literal & ~1u) + 2);
    watch(3, 0, 0, 0);
    /* a watch on memory in use: the same results, whatever runs fast */
    uint32_t want = fill(200);
    watch(2, WORDS + 0x40 + 5 * 4, 2, 6);
    CHECK(fill(200) == want && MONS == 25);
    watch(2, WORDS + 0x40 + 0x1000, 2, 7);
    CHECK(fill(200) == want && MONS == 0);
    watch(2, 0, 0, 0);

    /* pended by hand, also without MON_EN */
    MONS = 0;
    DEMCR = 1u << 24 | 1u << 17;
    __asm__ volatile("dsb\n isb");
    CHECK(MONS == 1 && DEMCR == 1u << 24);
    DEMCR = 0;

    /* late bus faults: a hard fault, or the bus fault when that is on; BFAR stays */
    uint32_t bfar = R(0xE000ED38u);
    static const uint32_t bad[3] = { 0x4000, 0xFFFC, 0x02000000 };
    for (unsigned k = 0; k < 21; k++) {
        SHCSR = k & 1 ? 1u << 17 : 0;
        FAULTS = 0;
        uint32_t s = st4(bad[k % 3]);
        CHECK(FAULTS == 1);
        if (CFSR == 0x8200) { RESULT = 0x101; for (;;) { } }     /* --late-bus-faults off */
        CHECK(CFSR == 0x400 && HFSR == (k & 1 ? 0 : 1u << 30) && R(0xE000ED38u) == bfar);
        CFSR = 0x400; HFSR = 1u << 30;
        uint32_t n = (PC - s) / 2;
        CHECK(!(BEHIND & 0xFFFF) || (BEHIND & 0xFFFF) == n);
        BEHIND = (BEHIND & 0xFFFF0000u) | n;
        s = stdiv(bad[k % 3]);
        CHECK(FAULTS == 2 && CFSR == 0x400 && (n != 6 || PC - s == 2));
        CFSR = 0x400; HFSR = 1u << 30;
        ACTLR = 2; s = st4(bad[k % 3]); ACTLR = 0;
        CHECK(FAULTS == 3 && CFSR == 0x8200 && PC == s && R(0xE000ED38u) == bad[k % 3]);
        bfar = bad[k % 3];
        CFSR = 0x8200; HFSR = 1u << 30;
    }
    RESULT = 0x100;
    for (;;) { }
}
