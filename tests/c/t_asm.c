/* Inline assembly with operands: "r" (Y0/Y1/X0 for 16-bit values, an
 * accumulator for 32-bit ones; %L0 = A10 form), "a" (address register),
 * immediates, read-write operands, clobbers. The host computes the same
 * results in C (see ASM_OR_C). */
#include "harness.h"

#ifdef __DSC__
#define ON_DSC 1
#else
#define ON_DSC 0
#endif

static int16_t add16(int16_t a, int16_t b)
{
#if ON_DSC
    __asm__("add %1,%0" : "+r"(a) : "r"(b));
    return a;
#else
    return (int16_t)(a + b);
#endif
}

static int32_t add32(int32_t a, int32_t b)
{
#if ON_DSC
    __asm__("add %1,%0" : "+r"(a) : "r"(b));
    return a;
#else
    return a + b;
#endif
}

static int32_t shl32(int32_t a)
{
#if ON_DSC
    __asm__("asl %0" : "+r"(a));
    return a;
#else
    return (int32_t)((uint32_t)a << 1);
#endif
}

static void store32(int32_t *p, int32_t v)
{
#if ON_DSC
    /* C pointers are byte addresses: X:(Rn) wants a word address */
    __asm__ volatile("lsra %0\n\tmove.l %L1,X:(%0)" : "+a"(p) : "r"(v) : "memory");
#else
    *p = v;
#endif
}

static uint16_t sr_mask(void)
{
#if ON_DSC
    uint16_t v;
    __asm__ volatile("move.w SR,%0" : "=r"(v));
    return (uint16_t)(v & 0x0300);      /* crt0 runs with interrupts masked */
#else
    return 0x0300;
#endif
}

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(s16v); i++)
        RS16(add16(s16v[i], s16v[(i + 5) & 15]));
    for (unsigned i = 0; i < N_ELEMS(s32v); i++) {
        R32(add32(s32v[i], s32v[(i + 3) & 15]));
        R32(shl32(s32v[i] >> 4));
    }
    int32_t buf[4] = {0};
    for (int i = 0; i < 4; i++)
        store32(&buf[i], s32v[i * 4]);
    for (int i = 0; i < 4; i++)
        R32(buf[i]);
    R16(sr_mask());
}
