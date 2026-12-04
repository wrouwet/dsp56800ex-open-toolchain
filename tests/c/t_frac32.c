/* The 32-bit fractional multiplies, measured: MPY32 (Q1.31 x Q1.31 ->
 * rounded high 32 bits of the fractional product 2ab), MAC32 (the same,
 * added to a 36-bit accumulator), MPY64 (high and low 32 bits of 2ab,
 * unrounded), with OMR.R clear (convergent rounding) and set (round half
 * up; crt0 sets R). Inline assembly on the target; the host computes the
 * manual's description with 128-bit arithmetic. */
#include "harness.h"

#ifdef __DSC__
#define ON_DSC 1
#else
#define ON_DSC 0
#endif

#if !ON_DSC
static __int128 fprod(int32_t a, int32_t b)
{
    __int128 p = (__int128)a * b * 2;
    return (__int128)(int64_t)(uint64_t)p;       /* 64-bit wrap */
}
static int32_t hi_round(__int128 p, int conv)
{
    int64_t q = (int64_t)(p >> 32);
    uint32_t r = (uint32_t)p;
    if (r > 0x80000000u || (r == 0x80000000u && (!conv || (q & 1))))
        q++;
    return (int32_t)q;
}
#endif

static void mpy64(int32_t a, int32_t b, int32_t *hi, uint32_t *lo)
{
#if ON_DSC
    register int32_t ra __asm__("a") = a;
    register int32_t rb __asm__("b") = b;
    register int32_t rc __asm__("c");
    uint32_t *p = lo;
    __asm__ volatile("mpy64 A,B,C\n\ttfr Y,A\n\tlsra %3\n\tmove.l A10,X:(%3)"
                     : "=r"(rc), "+r"(ra), "+r"(rb), "+a"(p) : : "y0", "y1", "memory");
    *hi = rc;
#else
    __int128 v = fprod(a, b);
    *hi = (int32_t)(v >> 32);
    *lo = (uint32_t)v;
#endif
}

static int32_t mpy32(int32_t a, int32_t b, int round_up)
{
#if ON_DSC
    register int32_t ra __asm__("a") = a;
    register int32_t rb __asm__("b") = b;
    register int32_t rc __asm__("c");
    if (round_up)                     /* crt0's mode */
        __asm__ volatile("mpy32 A,B,C" : "=r"(rc) : "r"(ra), "r"(rb));
    else
        __asm__ volatile("bfclr #$20,OMR\n\tnop\n\tnop\n\tmpy32 A,B,C\n\tbfset #$20,OMR\n\tnop\n\tnop"
                         : "=r"(rc) : "r"(ra), "r"(rb));
    return rc;
#else
    return hi_round(fprod(a, b), !round_up);
#endif
}

/* acc + MAC32: the low 32 bits and the extension (bits 35..32) after. */
static int32_t mac32(int32_t acc, int32_t a, int32_t b, int16_t *ext)
{
#if ON_DSC
    register int32_t ra __asm__("a") = a;
    register int32_t rb __asm__("b") = b;
    register int32_t rc __asm__("c") = acc;
    int16_t e;
    __asm__ volatile("mac32 A,B,C\n\ttfr C,A\n\tmove.w A2,%0"
                     : "=r"(e), "+r"(rc), "+r"(ra) : "r"(rb));
    *ext = (int16_t)(e & 15);
    return rc;
#else
    int64_t s = (int64_t)acc + hi_round(fprod(a, b), 0);     /* R = 1 */
    *ext = (int16_t)((s >> 32) & 15);
    return (int32_t)s;
#endif
}

static volatile const int32_t fv[] = {
    0, 1, -1, 2, 0x40000000, -0x40000000, 0x7fffffff, (int32_t)0x80000000,
    0x12345678, -0x12345678, 0x00010000, 0x00008000, 0x5a827999, -0x5a827999,
    0x00000003, 0x7ffffffe};

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(fv); i++)
        for (unsigned j = i; j < N_ELEMS(fv); j++) {
            int32_t hi;
            uint32_t lo;
            mpy64(fv[i], fv[j], &hi, &lo);
            R32(hi);
            R32(lo);
            R32(mpy32(fv[i], fv[j], 0));
            R32(mpy32(fv[i], fv[j], 1));
        }
    /* Exact ties: 2ab has low word 0x80000000 (b = 2^-1 scaled odd a). */
    static const int32_t ta[] = {1, 3, 5, -1, -3, 0x00000101};
    for (unsigned i = 0; i < N_ELEMS(ta); i++) {
        R32(mpy32(ta[i], 0x40000000, 0));
        R32(mpy32(ta[i], 0x40000000, 1));
    }
    int16_t ext;
    static const int32_t accs[] = {0, 0x7fffffff, (int32_t)0x80000000, -5};
    for (unsigned k = 0; k < N_ELEMS(accs); k++)
        for (unsigned i = 0; i < N_ELEMS(fv); i += 3) {
            R32(mac32(accs[k], fv[i], fv[(i + 5) & 15], &ext));
            R16(ext);
        }
}
