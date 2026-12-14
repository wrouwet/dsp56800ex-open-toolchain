/* The DSP56800EF floating-point unit from C (clang -mcpu=56800ef): the
 * FPCSR (rounding mode, exception flags) and half-precision conversions.
 *
 * The half-precision conversions also exist for other targets (the EX,
 * the host) as portable C with the EFPU's results: round to nearest even,
 * overflow to +-65504 (0x7bff), results below the smallest normal half
 * (2^-14) flushed to a signed zero, and on the way back a half Inf or NaN
 * gives +-FLT_MAX, a half denormal 0. Only normal inputs are covered
 * (the EFPU's single-precision results always are).
 *
 * The FPCSR functions are for the EF only (layout: tools/isa/efpu.py,
 * DSP56800EF manual 5.10.2). The compiler doesn't keep float arithmetic
 * in order with them by itself (there is no FENV_ACCESS support): put a
 * value computed under a rounding mode, or whose flags you want to read,
 * through EFPU_ORDER(x) before the next efpu_* call:
 *
 *     efpu_set_rounding(EFPU_ROUND_UP);
 *     float r = a / b;
 *     EFPU_ORDER(r);
 *     efpu_set_rounding(EFPU_ROUND_NEAREST); */
#ifndef DSC_EFPU_H
#define DSC_EFPU_H
#include <stdint.h>

#define EFPU_ROUND_NEAREST  0
#define EFPU_ROUND_ZERO     1
#define EFPU_ROUND_UP       2           /* toward +infinity */
#define EFPU_ROUND_DOWN     3           /* toward -infinity */

/* sticky flags, set by the operations and cleared only by software */
#define EFPU_OVERFLOW       (1UL << 17)
#define EFPU_UNDERFLOW      (1UL << 18)
#define EFPU_DIVBYZERO      (1UL << 19)
#define EFPU_INVALID        (1UL << 20)
#define EFPU_INEXACT        (1UL << 21)
#define EFPU_STICKY         (0x1fUL << 17)

#ifdef __DSP56800EF__
/* x is computed here, before the efpu_* calls that follow */
#define EFPU_ORDER(x) __asm__ volatile("" : "+f"(x) : : "fpcsr")

static inline uint32_t efpu_fpcsr(void)
{
    uint32_t v;
    __asm__ volatile("fssst FPCSR,%0" : "=r"(v) : : "fpcsr");   /* after earlier operations */
    return v;
}

static inline void efpu_set_fpcsr(uint32_t v)
{
    __asm__ volatile("fssld %0,FPCSR" : : "r"(v) : "fpcsr", "memory");
}

/* The rounding mode of every EFPU operation from now on. The compiler
 * assumes round to nearest when it folds constants. */
static inline void efpu_set_rounding(int16_t mode)
{
    efpu_set_fpcsr((efpu_fpcsr() & ~3UL) | ((uint32_t)mode & 3));
}

static inline uint32_t efpu_flags(void) { return efpu_fpcsr() & EFPU_STICKY; }
static inline void efpu_clear_flags(void) { efpu_set_fpcsr(efpu_fpcsr() & ~EFPU_STICKY); }

/* float -> half (FSCTH, in the current rounding mode) and back (FSCFH) */
static inline uint16_t efpu_f32_to_f16(float f)
{
    float h;
    __asm__("fscth %1,%0" : "=f"(h) : "f"(f) : "fpcsr");
    union { float f; uint32_t u; } u = {h};
    return (uint16_t)u.u;
}

static inline float efpu_f16_to_f32(uint16_t h)
{
    union { uint32_t u; float f; } u = {h};
    float f;
    __asm__("fscfh %1,%0" : "=f"(f) : "f"(u.f) : "fpcsr");
    return f;
}
#else
static inline uint16_t efpu_f32_to_f16(float f)
{
    union { float f; uint32_t u; } v = {f};
    uint16_t s = (uint16_t)(v.u >> 16 & 0x8000);
    int16_t e = (int16_t)(v.u >> 23 & 0xff);
    uint32_t m = v.u & 0x7fffff;
    if (e == 0)
        return s;                               /* zero (or a denormal) */
    if (e == 0xff)
        return (uint16_t)(s | 0x7bff);          /* Inf, NaN: max */
    int16_t he = (int16_t)(e - 127 + 15);
    /* 11-bit significand, guard and sticky from the 13 bits dropped */
    uint32_t q = (m | 0x800000) >> 13;
    uint32_t rest = m & 0x1fff;
    if (rest > 0x1000 || (rest == 0x1000 && (q & 1)))
        q++;
    if (q == 0x800) {                           /* rounded up to the next binade */
        q = 0x400;
        he++;
    }
    if (he >= 31)
        return (uint16_t)(s | 0x7bff);          /* overflow */
    if (he <= 0)
        return s;                               /* underflow: signed zero */
    return (uint16_t)(s | he << 10 | (q & 0x3ff));
}

static inline float efpu_f16_to_f32(uint16_t h)
{
    union { uint32_t u; float f; } v;
    uint32_t s = (uint32_t)(h & 0x8000) << 16;
    int16_t e = (int16_t)(h >> 10 & 0x1f);
    uint32_t m = h & 0x3ff;
    if (e == 0)
        v.u = s;                                /* zero, denormal: zero */
    else if (e == 31)
        v.u = s | 0x7f7fffffUL;                 /* Inf, NaN: FLT_MAX */
    else
        v.u = s | (uint32_t)(e - 15 + 127) << 23 | m << 13;
    return v.f;
}
#endif

#endif
