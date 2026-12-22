/* Single-precision math functions for the DSP56800E/EX/EF (runtime/libm.c),
 * under their standard C names: the toolchain has no C library headers, so
 * include this instead of <math.h>.
 *
 * Exact operations (fabsf, copysignf, floorf, ceilf, truncf, roundf,
 * fmodf, ldexpf, frexpf, fminf, fmaxf) and sqrtf (correctly rounded; FSSQRT
 * on the EF) give the IEEE results. The others are polynomial
 * approximations (the Cephes single-precision ones) computed in float:
 * within a few ulp of the exact value in their main range (tests/libm),
 * and the same bits on every DSC core and on a host build of libm.c (the
 * same operations in the same order). sinf / cosf / tanf reduce the
 * argument with a three-part pi/4: within 1.5 ulp for |x| <= 100, 3.5
 * for |x| <= 1000, 5 for |x| <= 4096; beyond that the reduction loses
 * accuracy (hundreds of ulp at 8192): keep angles wrapped.
 * Special inputs (NaN, Inf, a zero or negative argument to logf) give the
 * IEEE special results on the EX (soft float); the EF has no infinities
 * or NaNs in its arithmetic, so there they are bit patterns at most.
 * powf has two cores, with the C99 special cases (negative x to an
 * integer power keeps the sign of an odd one; to a non-integer power it
 * is NaN). On the EX (and a host build) it runs in software double:
 * correctly rounded except within about 2^-20 ulp of a halfway point,
 * and slow (bench/float). On the EF it runs in hi + lo float pairs on
 * the EFPU, 25 times faster: within 0.5 + 2^-12 ulp (99.999 % correctly
 * rounded), results below 2^-126 flushed to 0. So powf is the one
 * function whose bits differ between the EX and the EF; both cores are
 * callable by name (__powf_d, __powf_f) and give the same bits on every
 * target.
 *
 * DSC_MATH_NAME lets a host test build the library under other names. */
#ifndef DSC_MATH_H
#define DSC_MATH_H

#ifndef DSC_MATH_NAME
#define DSC_MATH_NAME(f) f
#endif

#ifndef M_E
#define M_E         2.71828182845904523536
#endif
#ifndef M_LOG2E
#define M_LOG2E     1.44269504088896340736
#endif
#ifndef M_LOG10E
#define M_LOG10E    0.434294481903251827651
#endif
#ifndef M_LN2
#define M_LN2       0.693147180559945309417
#endif
#ifndef M_LN10
#define M_LN10      2.30258509299404568402
#endif
#ifndef M_PI
#define M_PI        3.14159265358979323846
#endif
#ifndef M_PI_2
#define M_PI_2      1.57079632679489661923
#endif
#ifndef M_PI_4
#define M_PI_4      0.785398163397448309616
#endif
#ifndef M_1_PI
#define M_1_PI      0.318309886183790671538
#endif
#ifndef M_2_PI
#define M_2_PI      0.636619772367581343076
#endif
#ifndef M_SQRT2
#define M_SQRT2     1.41421356237309504880
#endif
#ifndef M_SQRT1_2
#define M_SQRT1_2   0.707106781186547524401
#endif

#ifndef HUGE_VALF
#define HUGE_VALF   __builtin_huge_valf()
#endif
#ifndef INFINITY
#define INFINITY    __builtin_inff()
#endif
#ifndef NAN
#define NAN         __builtin_nanf("")
#endif
#ifndef isnan
#define isnan(x)    __builtin_isnan(x)
#endif
#ifndef isinf
#define isinf(x)    __builtin_isinf(x)
#endif
#ifndef isfinite
#define isfinite(x) __builtin_isfinite(x)
#endif
#ifndef signbit
#define signbit(x)  __builtin_signbit(x)
#endif

float DSC_MATH_NAME(fabsf)(float x);
float DSC_MATH_NAME(copysignf)(float x, float y);
float DSC_MATH_NAME(floorf)(float x);
float DSC_MATH_NAME(ceilf)(float x);
float DSC_MATH_NAME(truncf)(float x);
float DSC_MATH_NAME(roundf)(float x);
float DSC_MATH_NAME(fmodf)(float x, float y);
float DSC_MATH_NAME(ldexpf)(float x, int n);
float DSC_MATH_NAME(frexpf)(float x, int *e);
float DSC_MATH_NAME(fminf)(float x, float y);
float DSC_MATH_NAME(fmaxf)(float x, float y);
float DSC_MATH_NAME(sqrtf)(float x);
float DSC_MATH_NAME(hypotf)(float x, float y);
float DSC_MATH_NAME(powf)(float x, float y);
float DSC_MATH_NAME(sinf)(float x);
float DSC_MATH_NAME(cosf)(float x);
float DSC_MATH_NAME(tanf)(float x);
float DSC_MATH_NAME(asinf)(float x);
float DSC_MATH_NAME(acosf)(float x);
float DSC_MATH_NAME(atanf)(float x);
float DSC_MATH_NAME(atan2f)(float y, float x);
float DSC_MATH_NAME(expf)(float x);
float DSC_MATH_NAME(exp2f)(float x);
float DSC_MATH_NAME(logf)(float x);
float DSC_MATH_NAME(log2f)(float x);
float DSC_MATH_NAME(log10f)(float x);
float DSC_MATH_NAME(tanhf)(float x);

#endif
