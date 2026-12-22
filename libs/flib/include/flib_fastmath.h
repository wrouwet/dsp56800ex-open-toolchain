/* flib: fast math (included by flib.h), beside the toolchain's libm
 * (dsc_math.h): TI FPUfastRTS, CMSIS-DSP fast math and NXP MLIB's set.
 * For finite, normal arguments in the stated ranges; outside them the
 * results saturate instead of giving Inf or NaN (the EFPU has neither):
 * no errno, no special cases, few branches. Accuracy against double on the
 * host (test/host_test.c): a few ulp, given per function. The same bits on
 * every core and on a host build. */
#ifndef FLIB_FASTMATH_H
#define FLIB_FASTMATH_H
#include <stdint.h>

/* e^x, 2^x: x clamped to -87.3 .. 88.7 (-126 .. 127.99 for 2^x); within
 * 1 ulp (2^x: 1.25). Below the range 0 (no denormals). */
float dsp_exp_f32(float x);
float dsp_exp2_f32(float x);
/* natural, base-2 and base-10 logarithm, x > 0 (x <= 0 gives -FLT_MAX);
 * within 1 ulp (log2: 1.25, log10: 1.5) */
float dsp_log_f32(float x);
float dsp_log2_f32(float x);
float dsp_log10_f32(float x);
/* x^y = 2^(y log2 x), x > 0: relative error about |y log2 x| 2^-24 plus
 * 2 ulp (use libm's powf for large exponents) */
float dsp_pow_f32(float x, float y);
/* tanh x (within 1.5 ulp) and the logistic 1 / (1 + e^-x) (2 ulp) */
float dsp_tanh_f32(float x);
float dsp_sigmoid_f32(float x);
/* 1 / x (FSDIV: correctly rounded) and 1 / sqrt(x), x > 0 (1.5 ulp) */
float dsp_inv_f32(float x);
float dsp_isqrt_f32(float x);
/* tan (|x| < pi/2 - 1e-4, 2.5 ulp), atan (any x, 1 ulp), asin (|x| <= 1,
 * 2.5 ulp) and acos (1.5 ulp); measured worst cases in the test */
float dsp_tan_f32(float x);
float dsp_atan_f32(float x);
float dsp_asin_f32(float x);
float dsp_acos_f32(float x);
/* sqrt(x^2 + y^2) for |x|, |y| below 1e18 (1 ulp) */
float dsp_hypot_f32(float x, float y);

/* vector forms (CMSIS arm_vexp / arm_vlog style): y[i] = f(a[i]) */
void dsp_vexp_f32(const float *a, float *y, int16_t n);
void dsp_vlog_f32(const float *a, float *y, int16_t n);
void dsp_vsin_f32(const float *a, float *y, int16_t n);     /* a in -pi .. pi */
void dsp_vcos_f32(const float *a, float *y, int16_t n);
#endif
