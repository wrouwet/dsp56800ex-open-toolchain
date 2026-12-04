/* CLB (count leading bits), measured: for a positive source the number of
 * leading zeros minus one, for a negative one the number of leading ones
 * minus one; 32 bits for an accumulator source (the extension is ignored),
 * 16 bits for X0/Y0/Y1 -- except that a 16-bit 0 gives 31, not 15 (the
 * register counts as the top of a 32-bit value with a zero low word). Inline assembly on the target, the manual's
 * description on the host; then the compiler's clz/clrsb built on it. */
#include "harness.h"

#ifdef __DSC__
#define ON_DSC 1
#else
#define ON_DSC 0
#endif

#if !ON_DSC
static int16_t clb_model(uint32_t v, int bits)
{
    uint32_t top = 1ul << (bits - 1), mask = bits == 32 ? 0xffffffffu : (1ul << bits) - 1;
    v &= mask;
    if (bits == 16 && v == 0)
        return 31;
    if (v & top)
        v = ~v & mask;
    int16_t n = 0;
    for (uint32_t b = top; b && !(v & b); b >>= 1)
        n++;
    return (int16_t)(n - 1);
}
#endif

static int16_t clb32(int32_t v)
{
#if ON_DSC
    register int32_t a __asm__("a") = v;
    int16_t r;
    __asm__("clb A,%0" : "=r"(r) : "r"(a));
    return r;
#else
    return clb_model((uint32_t)v, 32);
#endif
}

static int16_t clb16(int16_t v)
{
#if ON_DSC
    register int16_t y __asm__("y0") = v;
    int16_t r;
    __asm__("clb Y0,%0" : "=r"(r) : "r"(y));
    return r;
#else
    return clb_model((uint16_t)v, 16);
#endif
}

/* long is 32 bits and int 16 here, 64 and 32 on the host: count in those
 * widths and drop the host's extra leading bits. */
#define XL ((int16_t)(sizeof(long) * 8 - 32))
#define XI ((int16_t)(sizeof(int) * 8 - 16))
__attribute__((noinline)) static int16_t c_clz32(uint32_t v) { return (int16_t)(__builtin_clzl(v) - XL); }
__attribute__((noinline)) static int16_t c_clz16(uint16_t v) { return (int16_t)(__builtin_clz(v) - XI); }
__attribute__((noinline)) static int16_t c_ctz32(uint32_t v) { return (int16_t)__builtin_ctzl(v); }
__attribute__((noinline)) static int16_t c_clrsb32(int32_t v) { return (int16_t)(__builtin_clrsbl(v) - XL); }
/* Normalise: shift left until the top bit differs from the sign. */
__attribute__((noinline)) static int32_t normalise(int32_t v, int16_t *e)
{
    int16_t n = (int16_t)(__builtin_clrsbl(v) - XL);
    *e = n;
    return (int32_t)((uint32_t)v << n);
}

void run_tests(void)
{
    static const uint32_t v32[] = {0, 1, 2, 3, 0x7fffffff, 0x80000000, 0xffffffff, 0xfffffffe,
                                   0x00010000, 0x0000ffff, 0x12345678, 0xedcba987, 0x40000000,
                                   0xc0000000, 0x00000100, 0xffffff00};
    static const uint16_t v16[] = {0, 1, 2, 0x7fff, 0x8000, 0xffff, 0xfffe, 0x0100,
                                   0x00ff, 0x1234, 0xedcb, 0x4000, 0xc000, 0x0003};
    for (unsigned i = 0; i < N_ELEMS(v32); i++) {
        RS16(clb32((int32_t)v32[i]));
        RS16(c_clrsb32((int32_t)v32[i]));
        if (v32[i]) {
            RS16(c_clz32(v32[i]));
            RS16(c_ctz32(v32[i]));
        }
        int16_t e;
        R32(normalise((int32_t)v32[i], &e));
        RS16(e);
    }
    for (unsigned i = 0; i < N_ELEMS(v16); i++) {
        RS16(clb16((int16_t)v16[i]));
        if (v16[i])
            RS16(c_clz16(v16[i]));
    }
    /* Every single-bit value. */
    for (int16_t b = 0; b < 32; b++)
        RS16(c_clz32(1ul << b));
}
