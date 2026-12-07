/* dsp56800ex-mclib: motor-control and power-conversion building blocks
 * in fixed point, as portable C and as 56800EX assembly (the _asm
 * functions), bit-exact with each other.
 *
 * Formats: frac16 is Q15 (-1 .. 1 - 2^-15), frac32 Q31. Products of two
 * Q15 values are exact (Q30) and summed in 32 bits, then shifted and
 * saturated to Q15: the 56800EX's MPY/MAC (36-bit accumulator) followed
 * by a saturating move does exactly that, so the C and the assembly give
 * the same bits. Results are truncated (rounded toward minus infinity),
 * not rounded, unless a function says otherwise. Angles are Q15 with
 * 1.0 = pi (so -32768 .. 32767 covers one turn). */
#ifndef MCLIB_H
#define MCLIB_H
#include <stdint.h>

typedef int16_t frac16;
typedef int32_t frac32;

#define FRAC16(x) ((frac16)((x) >= 1.0 ? 32767 : (x) * 32768.0 + ((x) < 0 ? -0.5 : 0.5)))
#define FRAC32(x) ((frac32)((x) >= 1.0 ? 2147483647 : (x) * 2147483648.0 + ((x) < 0 ? -0.5 : 0.5)))

typedef struct { frac16 a, b, c; } mc_3ph_t;            /* phase quantities */
typedef struct { frac16 alpha, beta; } mc_2ph_t;        /* stationary frame */
typedef struct { frac16 d, q; } mc_dq_t;                /* rotating frame */
typedef struct { frac16 sin, cos; } mc_sincos_t;

/* ---- transforms (GMCLIB / TI Clarke, Park / ST MC SDK) ---- */
/* Clarke, amplitude-invariant: alpha = a, beta = (a + 2b) / sqrt 3. */
void mc_clarke(const mc_3ph_t *in, mc_2ph_t *out);
void mc_clarke_asm(const mc_3ph_t *in, mc_2ph_t *out);
/* Inverse Clarke: a = alpha, b = -alpha/2 + beta sqrt3/2, c = -alpha/2 - beta sqrt3/2. */
void mc_clarke_inv(const mc_2ph_t *in, mc_3ph_t *out);
void mc_clarke_inv_asm(const mc_2ph_t *in, mc_3ph_t *out);
/* Park: d = alpha cos + beta sin, q = -alpha sin + beta cos. */
void mc_park(const mc_2ph_t *in, const mc_sincos_t *sc, mc_dq_t *out);
void mc_park_asm(const mc_2ph_t *in, const mc_sincos_t *sc, mc_dq_t *out);
/* Inverse Park: alpha = d cos - q sin, beta = d sin + q cos. */
void mc_park_inv(const mc_dq_t *in, const mc_sincos_t *sc, mc_2ph_t *out);
void mc_park_inv_asm(const mc_dq_t *in, const mc_sincos_t *sc, mc_2ph_t *out);

/* ---- math (GFLIB / TI IQmath / CMSIS) ---- */
/* sin and cos of a Q15 angle (1.0 = pi): odd/even polynomials on a
 * quarter wave, error at most 3.5 LSB (1.1e-4) over all angles. */
void mc_sincos(frac16 angle, mc_sincos_t *out);
void mc_sincos_asm(frac16 angle, mc_sincos_t *out);

/* ---- space-vector modulation (GMCLIB_SvmStd / TI SVGEN / ST) ---- */
/* alpha, beta: Q15 of Udc/sqrt3 (the inscribed circle has radius 1);
 * duty cycles 0 .. 32767 = 0 .. 100 %, min-max (third harmonic)
 * injection, centred on 50 %. */
void mc_svm(const mc_2ph_t *in, mc_3ph_t *duty);
void mc_svm_asm(const mc_2ph_t *in, mc_3ph_t *duty);

/* ---- controllers (GFLIB_ControllerPIp / TI DCL_PI / ST PI) ---- */
/* Parallel PI with anti-windup: u = kp e 2^sh + I, I += ki e 2^sh,
 * I clamped to [lower, upper], u saturated to the same limits.
 * kp, ki Q15, sh 0..3 (gain = k 2^sh, up to 8: the sums stay within the
 * 56800EX's 36-bit accumulator), integrator kept in Q31. */
typedef struct {
    frac16 kp, ki;
    int16_t sh;
    frac16 upper, lower;
    int16_t pad;
    frac32 integ;
} mc_pi_t;
frac16 mc_pi(mc_pi_t *p, frac16 err);
frac16 mc_pi_asm(mc_pi_t *p, frac16 err);

/* ---- filters (GDFLIB_FilterIIR1 / TI DCL_DF11) ---- */
/* First-order IIR: y = b0 x + b1 x1 + a1 y1, coefficients Q15 / 2
 * (b0, b1, a1 as Q14: |coefficient| < 2), state Q15. */
typedef struct {
    frac16 b0, b1, a1;
    frac16 x1, y1;
} mc_iir1_t;
frac16 mc_iir1(mc_iir1_t *f, frac16 x);
frac16 mc_iir1_asm(mc_iir1_t *f, frac16 x);
/* ---- ramp and averaging (GFLIB_Ramp / TI RMPCNTL, GDFLIB_FilterMA) ---- */
/* Moves state toward target by at most up (rising) or down (falling)
 * per call, never past the target; returns the new state. */
typedef struct {
    frac16 state, up, down;
} mc_ramp_t;
frac16 mc_ramp(mc_ramp_t *r, frac16 target);
frac16 mc_ramp_asm(mc_ramp_t *r, frac16 target);

/* Exponential moving average: acc += (x - acc) / 2^sh in Q31 (sh 0..15,
 * time constant about 2^sh samples); returns acc in Q15 (truncated). */
typedef struct {
    frac32 acc;
    int16_t sh;
} mc_ema_t;
frac16 mc_ema(mc_ema_t *f, frac16 x);
frac16 mc_ema_asm(mc_ema_t *f, frac16 x);
#endif
