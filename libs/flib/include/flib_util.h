/* flib: interpolation, look-up tables and control building blocks
 * (included by flib.h): CMSIS-DSP's interpolation functions, NXP GFLIB's
 * limits, hysteresis, look-up tables, ramps and integrator. */
#ifndef FLIB_UTIL_H
#define FLIB_UTIL_H
#include <stdint.h>

/* ---- interpolation ---- */
/* uniform table y[0..n-1] at x0, x0 + dx, ...: linear between neighbours,
 * clamped to the ends. inv_dx = 1 / dx. */
typedef struct {
    const float *y;
    int16_t n;
    float x0, inv_dx;
} dsp_lut1_f32_t;
float dsp_lut1_f32(const dsp_lut1_f32_t *t, float x);
/* the same, periodic: period n dx (x wrapped; for angles and waveforms) */
float dsp_lutper_f32(const dsp_lut1_f32_t *t, float x);
/* piecewise linear through (xs[i], ys[i]), xs increasing, n >= 2: binary
 * search, clamped to the ends */
float dsp_pwl_f32(const float *xs, const float *ys, int16_t n, float x);
/* bilinear in a uniform grid z[iy * nx + ix] (nx x ny points from x0, y0
 * in steps 1 / inv_dx, 1 / inv_dy), clamped to the grid */
typedef struct {
    const float *z;
    int16_t nx, ny;
    float x0, inv_dx, y0, inv_dy;
} dsp_lut2_f32_t;
float dsp_lut2_f32(const dsp_lut2_f32_t *t, float x, float y);
/* natural cubic spline through n points (xs increasing): init computes the
 * second derivatives m (n floats, work: n floats); eval at x (clamped to
 * the ends' segments, extrapolating the cubic) */
void dsp_spline_init_f32(const float *xs, const float *ys, int16_t n, float *m, float *work);
float dsp_spline_f32(const float *xs, const float *ys, const float *m, int16_t n, float x);
/* polynomial c[0] + c[1] x + ... + c[deg] x^deg (Horner) */
float dsp_poly_f32(const float *c, int16_t deg, float x);

/* ---- limits and nonlinear blocks ---- */
float dsp_limit_f32(float x, float lo, float hi);
/* scale (x, y) down to length max if longer (vector limitation) */
void dsp_vlimit_f32(float *x, float *y, float max);
/* hysteresis: output hi_out once x >= on, lo_out once x <= off (on > off);
 * *state keeps the output */
float dsp_hyst_f32(float *state, float x, float on, float off, float lo_out, float hi_out);
/* deadband: 0 within +-band, x -+ band outside */
float dsp_deadband_f32(float x, float band);
float dsp_sign_f32(float x);    /* -1, 0, 1 */

/* ---- integrator and ramps ---- */
/* trapezoidal integrator y += k (x + x_prev) / 2, clamped to lo .. hi */
typedef struct {
    float k, lo, hi;
    float y, x1;
} dsp_integ_f32_t;
float dsp_integ_f32(dsp_integ_f32_t *g, float x);
/* dynamic ramp (GFLIB DRamp): toward target at up / down per call, and
 * when sat is set (the output is saturated downstream) the output instead
 * follows the instantaneous value inst (no windup) */
typedef struct {
    float up, down, y;
} dsp_dramp_f32_t;
float dsp_dramp_f32(dsp_dramp_f32_t *r, float target, float inst, int16_t sat);
/* flex ramp: from the present value to target in a given number of calls
 * (a constant step computed at the start); done flag when reached */
typedef struct {
    float y, target, step;
    int16_t left;
} dsp_flexramp_f32_t;
void dsp_flexramp_start_f32(dsp_flexramp_f32_t *r, float target, int16_t calls);
float dsp_flexramp_f32(dsp_flexramp_f32_t *r);
/* S-curve ramp: speed follows target with acceleration limited to amax
 * and jerk to jmax (per call units); y the output, a its rate */
typedef struct {
    float amax, jmax;
    float y, a;
} dsp_sramp_f32_t;
float dsp_sramp_f32(dsp_sramp_f32_t *r, float target);
#endif
