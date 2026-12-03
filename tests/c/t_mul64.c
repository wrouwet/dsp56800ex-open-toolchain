/* 32 x 32 -> 64-bit multiplies: C (int64 products of 32-bit values, as in
 * a biquad with 32-bit state), and the IMPY64 / IMPY64UU instructions
 * through inline assembly (upper half in the destination accumulator, lower
 * half in Y, as measured on the chip), checked against the host's C. The
 * asm operands are pinned to A, B and C with register variables. */
#include "harness.h"

#ifdef __DSC__
#define ON_DSC 1
#else
#define ON_DSC 0
#endif

static void impy64(int32_t a, int32_t b, int32_t *hi, uint32_t *lo)
{
#if ON_DSC
    /* Operands pinned with register variables ("{a}".."{c}" constraints). */
    register int32_t ra __asm__("a") = a;
    register int32_t rb __asm__("b") = b;
    register int32_t rc __asm__("c");
    uint32_t *p = lo;
    __asm__ volatile("impy64 A,B,C:Y\n\ttfr Y,A\n\tlsra %3\n\tmove.l A10,X:(%3)"
                     : "=r"(rc), "+r"(ra), "+r"(rb), "+a"(p) : : "y0", "y1", "memory");
    *hi = rc;
#else
    int64_t r = (int64_t)a * b;
    *hi = (int32_t)(r >> 32);
    *lo = (uint32_t)r;
#endif
}

static void impy64uu(uint32_t a, uint32_t b, uint32_t *hi, uint32_t *lo)
{
#if ON_DSC
    /* Operands pinned with register variables ("{a}".."{c}" constraints). */
    register uint32_t ra __asm__("a") = a;
    register uint32_t rb __asm__("b") = b;
    register uint32_t rc __asm__("c");
    uint32_t *p = lo;
    __asm__ volatile("impy64uu A,B,C:Y\n\ttfr Y,A\n\tlsra %3\n\tmove.l A10,X:(%3)"
                     : "=r"(rc), "+r"(ra), "+r"(rb), "+a"(p) : : "y0", "y1", "memory");
    *hi = rc;
#else
    uint64_t r = (uint64_t)a * b;
    *hi = (uint32_t)(r >> 32);
    *lo = (uint32_t)r;
#endif
}

__attribute__((noinline)) static int64_t smul(int32_t a, int32_t b) { return (int64_t)a * b; }
__attribute__((noinline)) static uint64_t umul(uint32_t a, uint32_t b) { return (uint64_t)a * b; }
__attribute__((noinline)) static int64_t smul16(int32_t a, int16_t b) { return (int64_t)a * b; }
__attribute__((noinline)) static int32_t mulhi(int32_t a, int32_t b)
{
    return (int32_t)(((int64_t)a * b) >> 32);
}
/* Q31 multiply, rounded. */
__attribute__((noinline)) static int32_t mulq31(int32_t a, int32_t b)
{
    return (int32_t)(((int64_t)a * b + ((int64_t)1 << 30)) >> 31);
}

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(s32v); i++)
        for (unsigned j = 0; j < N_ELEMS(s32v); j++) {
            int32_t hi;
            uint32_t lo;
            impy64(s32v[i], s32v[j], &hi, &lo);
            R32(hi);
            R32(lo);
            int64_t p = smul(s32v[i], s32v[j]);
            R32((uint32_t)p);
            R32((uint32_t)(p >> 32));
            R32(mulhi(s32v[i], s32v[j]));
            if (s32v[i] != (int32_t)0x80000000 || s32v[j] != (int32_t)0x80000000)
                R32(mulq31(s32v[i], s32v[j]));
        }
    for (unsigned i = 0; i < N_ELEMS(u32v); i++)
        for (unsigned j = 0; j < N_ELEMS(u32v); j += 2) {
            uint32_t hi, lo;
            impy64uu(u32v[i], u32v[j], &hi, &lo);
            R32(hi);
            R32(lo);
            uint64_t p = umul(u32v[i], u32v[j]);
            R32((uint32_t)p);
            R32((uint32_t)(p >> 32));
        }
    for (unsigned i = 0; i < N_ELEMS(s32v); i++)
        for (unsigned j = 0; j < N_ELEMS(s16v); j += 3) {
            int64_t p = smul16(s32v[i], s16v[j]);
            R32((uint32_t)p);
            R32((uint32_t)(p >> 32));
        }
}
