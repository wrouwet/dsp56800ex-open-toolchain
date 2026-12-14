/* dsp56800ex core library: the shared building blocks of mclib and pclib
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
#ifndef DSP_H
#define DSP_H
#include <stdint.h>

typedef int16_t frac16;
typedef int32_t frac32;
#define FRAC16(x) ((frac16)((x) >= 32767.0 / 32768.0 ? 32767 : (x) <= -1.0 ? -32768 : (x) * 32768.0 + ((x) < 0 ? -0.5 : 0.5)))
#define FRAC32(x) ((frac32)((x) >= 2147483647.0 / 2147483648.0 ? 2147483647 : (x) <= -1.0 ? (-2147483647 - 1) : (x) * 2147483648.0 + ((x) < 0 ? -0.5 : 0.5)))
typedef struct { frac16 a, b, c; } dsp_3ph_t;            /* phase quantities */
typedef struct { frac16 alpha, beta; } dsp_2ph_t;        /* stationary frame */
typedef struct { frac16 d, q; } dsp_dq_t;                /* rotating frame */
typedef struct { frac16 sin, cos; } dsp_sincos_t;

/* ---- transforms (GMCLIB / TI Clarke, Park / ST MC SDK) ---- */
/* Clarke, amplitude-invariant: alpha = a, beta = (a + 2b) / sqrt 3. */
void dsp_clarke(const dsp_3ph_t *in, dsp_2ph_t *out);
void dsp_clarke_asm(const dsp_3ph_t *in, dsp_2ph_t *out);

/* Inverse Clarke: a = alpha, b = -alpha/2 + beta sqrt3/2, c = -alpha/2 - beta sqrt3/2. */
void dsp_clarke_inv(const dsp_2ph_t *in, dsp_3ph_t *out);
void dsp_clarke_inv_asm(const dsp_2ph_t *in, dsp_3ph_t *out);

/* Park: d = alpha cos + beta sin, q = -alpha sin + beta cos. */
void dsp_park(const dsp_2ph_t *in, const dsp_sincos_t *sc, dsp_dq_t *out);
void dsp_park_asm(const dsp_2ph_t *in, const dsp_sincos_t *sc, dsp_dq_t *out);

/* Inverse Park: alpha = d cos - q sin, beta = d sin + q cos. */
void dsp_park_inv(const dsp_dq_t *in, const dsp_sincos_t *sc, dsp_2ph_t *out);
void dsp_park_inv_asm(const dsp_dq_t *in, const dsp_sincos_t *sc, dsp_2ph_t *out);

/* ---- math (GFLIB / TI IQmath / CMSIS) ---- */
/* sin and cos of a Q15 angle (1.0 = pi): odd/even polynomials on a
 * quarter wave, error at most 3.5 LSB (1.1e-4) over all angles. */
void dsp_sincos(frac16 angle, dsp_sincos_t *out);
void dsp_sincos_asm(frac16 angle, dsp_sincos_t *out);

/* atan2(y, x) as a Q15 angle (1.0 = pi), CORDIC with 16 rotations, error
 * <= 1 LSB for inputs away from 0. atan2(0, 0) returns some angle. */
frac16 dsp_atan2(frac16 y, frac16 x);
frac16 dsp_atan2_asm(frac16 y, frac16 x);

/* Arcsine (GFLIB_Asin, TI IQasin) as a Q15 angle (1.0 = pi), -0.5 .. 0.5:
 *   asin x = dsp_atan2(x, dsp_sqrt(2147483647 - 2 x^2))
 * (the cosine sqrt(1 - x^2) in Q15, 0 for x = -1). Within 1.2 LSB of
 * asin over all inputs. acos x = 16384 - asin x. */
frac16 dsp_asin(frac16 x);
frac16 dsp_asin_asm(frac16 x);

/* Fractional division (GFLIB_Div, TI IQdiv): x / y in Q15, truncated
 * toward zero, saturated: q = sat(trunc(x 2^15 / y)); |x| >= |y| gives
 * 32767 or -32768 by the signs, y = 0 the sign of x, x = 0 gives 0. */
frac16 dsp_div(frac16 x, frac16 y);
frac16 dsp_div_asm(frac16 x, frac16 y);

/* 1-D lookup table with linear interpolation (GFLIB_Lut1D): 2^n + 1
 * entries spaced evenly over x = -1 .. 1 (n 0..15). With u = x + 1 as an
 * unsigned 16-bit value, i = u >> (16 - n) and f = (u << n) mod 2^16:
 *   y = t[i] + floor((t[i+1] - t[i]) f / 2^16). */
frac16 dsp_lut1d(const frac16 *tab, frac16 x, int16_t n);
frac16 dsp_lut1d_asm(const frac16 *tab, frac16 x, int16_t n);

/* 2-D lookup table with bilinear interpolation (GFLIB_Lut2D; flux,
 * inductance and efficiency maps): (2^ny + 1) rows of 2^nx + 1 entries,
 * row by row, x and y each spanning -1 .. 1 (nx, ny 0..15, table under
 * 32K words). i, f for x and y as in dsp_lut1d, with
 * L(t0, t1, f) = t0 + floor((t1 - t0) f / 2^16) and w = 2^nx + 1:
 *   p = tab + iy w + ix
 *   r0 = L(p[0], p[1], fx), r1 = L(p[w], p[w + 1], fx), y = L(r0, r1, fy)
 * Word offsets: 0 tab (long), 2 nx, 3 ny. */
typedef struct {
    const frac16 *tab;
    int16_t nx, ny;
} dsp_lut2d_t;
frac16 dsp_lut2d(const dsp_lut2d_t *l, frac16 x, frac16 y);
frac16 dsp_lut2d_asm(const dsp_lut2d_t *l, frac16 x, frac16 y);

/* Trapezoidal integrator (GFLIB_IntegratorTR): acc += k x + k x1 (Q31,
 * i.e. k (x + x1) / 2 per sample), wrapping, so it also integrates a speed
 * into an angle; returns the upper word of acc. Word offsets: 0 acc
 * (long), 2 x1, 3 k. */
typedef struct {
    frac32 acc;
    frac16 x1, k;
} dsp_integ_t;
frac16 dsp_integ(dsp_integ_t *g, frac16 x);
frac16 dsp_integ_asm(dsp_integ_t *g, frac16 x);

/* ---- space-vector modulation (GMCLIB_SvmStd / TI SVGEN / ST) ---- */
/* alpha, beta: Q15 of Udc/sqrt3 (the inscribed circle has radius 1);
 * duty cycles 0 .. 32767 = 0 .. 100 %, min-max (third harmonic)
 * injection, centred on 50 %. */
void dsp_svm(const dsp_2ph_t *in, dsp_3ph_t *duty);
void dsp_svm_asm(const dsp_2ph_t *in, dsp_3ph_t *duty);

/* The same with another zero-sequence offset (TI SVGEN_DPWM, ST/Infineon
 * DPWM; mode DSP_DPWM_MIN clamps the lowest phase to 0 %, DSP_DPWM_MAX the
 * highest to 100 %, DSP_DPWM_60 clamps the phase of the largest magnitude,
 * so each switch rests for 2 x 60 degrees per period; DSP_SPWM adds no
 * offset (linear up to radius sqrt3 / 2). Discontinuous modes save a third
 * of the switching losses. */
enum { DSP_DPWM_MIN, DSP_DPWM_MAX, DSP_DPWM_60, DSP_SPWM };
void dsp_svm_dpwm(const dsp_2ph_t *in, int16_t mode, dsp_3ph_t *duty);
void dsp_svm_dpwm_asm(const dsp_2ph_t *in, int16_t mode, dsp_3ph_t *duty);

/* Space-vector modulation with overmodulation (minimum phase error, TI /
 * Infineon region I): alpha, beta here are Q15 of Udc (inscribed circle
 * 0.577, hexagon corners 0.667, the scale of dsp_svm cannot reach them).
 * Phase voltages v as in dsp_svm, off = (max + min) >> 1, span = max - min,
 * n = sat(v - off):
 *   span <= 32767 (inside the hexagon):  duty = clip(16384 + n), g = 32767
 *   outside:  g = trunc((2^29 - 1) / (span >> 1)) (Udc / span, Q15),
 *             duty = clip(16384 + ((n g) >> 15))
 * i.e. the vector is shortened to the hexagon boundary, its angle kept.
 * Returns g (the gain applied, for the current controller's anti-windup).
 * |alpha|, |beta| up to about 1 keep the phase voltages unsaturated. */
frac16 dsp_svm_ovm(const dsp_2ph_t *in, dsp_3ph_t *duty);
frac16 dsp_svm_ovm_asm(const dsp_2ph_t *in, dsp_3ph_t *duty);

/* Three-level NPC (and T-type) modulation equivalent to nearest-three-
 * vector SVM, done with phase-disposition carriers (TI's and Infineon's
 * three-level inverter designs): phase references v in units of Vdc / 2,
 * levels -1, 0, +1, one carrier per band. Two zero-sequence offsets:
 *   c1  = -((max v + min v) >> 1),   w = sat16(v + c1)   (as two-level SVM),
 *   x   = w & 0x7fff                  (position inside its band),
 *   c2  = 16384 - ((max x + min x) >> 1)
 * centres the switching inside the bands, so the redundant small vector
 * gets equal time at both ends of the carrier period. dnp moves the zero
 * sequence further, for neutral-point balancing (from the caller's
 * capacitor-voltage loop), as far as the levels allow:
 *   off = c2 + dnp,  32767 - max w if above,  -32768 - min w if below,
 *   u   = w + off.
 * A phase with u >= 0 switches between 0 and +1 with duty u, one with
 * u < 0 between -1 and 0 with duty -u at -1. Returns sat16(off). */
frac16 dsp_svm3l(const dsp_3ph_t *v, frac16 dnp, dsp_3ph_t *u);
frac16 dsp_svm3l_asm(const dsp_3ph_t *v, frac16 dnp, dsp_3ph_t *u);

/* Neutral-point balancing for a three-level NPC inverter (TI / Infineon
 * 3-level notes): a zero-sequence offset v0, added to all three phase
 * references d (-1..1, +1 = upper rail), moves the neutral-point current
 * i_np = sum (1 - |d|) i (i out of the inverter, raising dv = v_upper -
 * v_lower) by -v0 s, where s = sum sgn(d) i (sgn(0) = +1):
 *   p  = clamp(floor(kp dv 2^(sh + 1) / 2^16), -32767, 32767)  (kp >= 0, sh 0..4)
 *   v0 = |s| > smin ? (s > 0 ? p : -p) : 0          (smin >= 0, 32 bits)
 *   v0 = min(v0, dmax - max(d)), then max(v0, -dmax - min(d))
 *   d += v0 for each phase; returns v0.
 * Needs |d| <= dmax (0..32767). */
typedef struct {
    frac16 kp;
    int16_t sh;
    frac16 smin, dmax;
} dsp_npbal_t;
frac16 dsp_npbal(const dsp_npbal_t *c, dsp_3ph_t *d, const dsp_3ph_t *i, frac16 dv);
frac16 dsp_npbal_asm(const dsp_npbal_t *c, dsp_3ph_t *d, const dsp_3ph_t *i, frac16 dv);

/* Minimum pulse elimination (ST / NXP / TI PWM drivers: pulses narrower
 * than the switches can make are dropped or widened) with the volt-second
 * error carried to the next period, so the average duty is kept. Per
 * phase (duty 0..32767, h = dmin >> 1, dmin 0..16383):
 *   x = duty + e,
 *   out = x < h ? 0 : x < dmin ? dmin : x > 32767 - h ? 32767 :
 *         x > 32767 - dmin ? 32767 - dmin : x,
 *   e = x - out, duty = out.
 * Returns how many phases changed (out != x). No clamp: the error is
 * kept exactly, |e| <= dmin - h (from e = 0). Start with e = 0. Word
 * offsets: 0 dmin, 1 e[3]. */
typedef struct {
    frac16 dmin;
    frac16 e[3];
} dsp_minp_t;
int16_t dsp_minpulse(dsp_minp_t *m, dsp_3ph_t *duty);
int16_t dsp_minpulse_asm(dsp_minp_t *m, dsp_3ph_t *duty);

/* PWM frequency dithering (spread-spectrum PWM, as in Microchip's and TI's
 * EMI application notes): each PWM period gets its own length so that the
 * switching harmonics spread over a band instead of forming lines. Called
 * once per period; the period is the nominal one plus a triangular part
 * (tri moves by step per call and reflects at +-32767) and a pseudo-random
 * part (16-bit Galois LFSR, polynomial 0xB400, maximal length 65535):
 *   tri  += step, reflected; lfsr = (lfsr >> 1) ^ (lfsr & 1 ? 0xB400 : 0)
 *   period = sat16(pnom + round((tri tspan + (int16_t)lfsr rspan) / 2^15))
 *   cmp    = floor(duty period / 2^15)   (keeps the duty cycle)
 * tspan and rspan are the peak deviations in timer ticks. Needs
 * |step| <= 32767, |tri| <= 32767 and lfsr != 0. Returns period. Word
 * offsets: 0 pnom, 1 tspan, 2 rspan, 3 step, 4 tri, 5 lfsr, 6 period,
 * 7 cmp. */
typedef struct {
    int16_t pnom, tspan, rspan;
    frac16 step, tri;
    uint16_t lfsr;
    int16_t period, cmp;
} dsp_dither_t;
int16_t dsp_dither(dsp_dither_t *d, frac16 duty);
int16_t dsp_dither_asm(dsp_dither_t *d, frac16 duty);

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
} dsp_pi_t;
frac16 dsp_pi(dsp_pi_t *p, frac16 err);
frac16 dsp_pi_asm(dsp_pi_t *p, frac16 err);

/* Two-degree-of-freedom PI (setpoint weighting, as in ST's and
 * Infineon's speed loops and the ISA PID form): the proportional path
 * sees b r - y, the integral r - y, so a setpoint step overshoots less
 * while load disturbances are rejected as by dsp_pi:
 *   e = sat16(r - y),  ep = sat16(sat16(floor(b r / 2^15)) - y),
 *   I = clamp(I + 2 ki e 2^sh, lower 2^16, upper 2^16),
 *   u = clamp(2 kp ep 2^sh + I, ...),  returns u >> 16.
 * b Q15 (0 .. 32767 = 1). Same layout as dsp_pi with b in its pad word:
 * 0 kp, 1 ki, 2 sh, 3 upper, 4 lower, 5 b, 6 integ (long). */
typedef struct {
    frac16 kp, ki;
    int16_t sh;
    frac16 upper, lower, b;
    frac32 integ;
} dsp_pi2_t;
frac16 dsp_pi2(dsp_pi2_t *p, frac16 r, frac16 y);
frac16 dsp_pi2_asm(dsp_pi2_t *p, frac16 r, frac16 y);

/* PI with back-calculation anti-windup (the tracking anti-windup of
 * Astrom and Hagglund, an option in ST's and Infineon's controllers): the
 * integrator is pulled back by kb times what the output limit cut off,
 * instead of being clamped:
 *   v = 2 kp e 2^sh + integ  (36 bits),
 *   v > upper 2^16: u = upper, x = upper 2^16 - v;
 *   v < lower 2^16: u = lower, x = lower 2^16 - v;  else u = v >> 16, x = 0;
 *   integ = sat32(integ + 2 kb sat16(sat32(x) >> 16) + 2 ki e 2^sh).
 * Returns u. kp, ki, kb Q15, sh 0..3. Word offsets: 0 kp, 1 ki, 2 kb,
 * 3 sh, 4 upper, 5 lower, 6 integ (long). */
typedef struct {
    frac16 kp, ki, kb;
    int16_t sh;
    frac16 upper, lower;
    frac32 integ;
} dsp_pibc_t;
frac16 dsp_pibc(dsp_pibc_t *p, frac16 e);
frac16 dsp_pibc_asm(dsp_pibc_t *p, frac16 e);

/* Proportional-resonant controller (grid inverters: TI DigitalPower /
 * solar SDK, Infineon, NXP; zero steady-state error on a sinusoid of
 * frequency w). R(s) = kr s / (s^2 + w^2) as two integrators,
 * discretised by symplectic Euler (resonance at acos(1 - wt^2 / 2) per
 * sample, i.e. wt to 0.004 % at 50 Hz / 10 kHz); wt = w Ts may change
 * every call (frequency adaptive, e.g. from a PLL). With
 * m(x) = floor(wt x / 2^15) on a Q31 x and L = lim 2^16:
 *   v1 = clamp(v1 + 2 krt e - m(v2), -L, L)
 *   v2 = clamp(v2 + m(v1), -L, L)            (with the new v1)
 *   u  = clamp(2 kp e + v1, -L, L) >> 16
 * krt = kr Ts, wt, kp Q15; v1, v2 Q31; lim 0..32767. Harmonics: one
 * controller per harmonic with wt scaled, outputs summed. Word offsets:
 * 0 v1 (long), 2 v2 (long), 4 kp, 5 krt, 6 wt, 7 lim. */
typedef struct {
    frac32 v1, v2;
    frac16 kp, krt, wt, lim;
} dsp_pr_t;
frac16 dsp_pr(dsp_pr_t *p, frac16 e);
frac16 dsp_pr_asm(dsp_pr_t *p, frac16 e);

/* Plug-in repetitive controller (UPS and grid-inverter harmonic
 * compensation, as in TI's digital-power inverter designs): an internal
 * model of every harmonic of a period of N = len - 1 samples,
 *   w[n] = qg Q(w[n-N]) + kr e[n],   u[n] = w[n - N + m],
 * Q(z) = (z^-1 + 2 + z) / 4 a zero-phase low-pass that keeps the loop
 * robust at high harmonics, m samples of phase lead for the plant's delay.
 * buf (len words, zero at start) holds w[n-N-1] .. w[n-1] circularly,
 * oldest at k. With bj = buf[(k + j) mod len]:
 *   f = floor((b0 + 2 b1 + b2) / 4),
 *   w = sat16((2 qg f + 2 kr e) >> 16),
 *   u = buf[(k + 1 + m) mod len],  buf[k] = w,  k = (k + 1) mod len.
 * len >= 3, 0 <= m <= len - 2. Add u to the output of the main
 * controller (P or PI). Returns u. Word offsets: 0 len, 1 m, 2 qg, 3 kr,
 * 4 k, 5 u. */
typedef struct {
    int16_t len, m;
    frac16 qg, kr;
    int16_t k;
    frac16 u;
} dsp_rc_t;
frac16 dsp_rc(dsp_rc_t *r, frac16 *buf, frac16 e);
frac16 dsp_rc_asm(dsp_rc_t *r, frac16 *buf, frac16 e);

/* ---- filters (GDFLIB_FilterIIR1 / TI DCL_DF11) ---- */
/* First-order IIR: y = b0 x + b1 x1 + a1 y1, coefficients Q15 / 2
 * (b0, b1, a1 as Q14: |coefficient| < 2), state Q15. */
typedef struct {
    frac16 b0, b1, a1;
    frac16 x1, y1;
} dsp_iir1_t;
frac16 dsp_iir1(dsp_iir1_t *f, frac16 x);
frac16 dsp_iir1_asm(dsp_iir1_t *f, frac16 x);

/* ---- ramp and averaging (GFLIB_Ramp / TI RMPCNTL, GDFLIB_FilterMA) ---- */
/* Moves state toward target by at most up (rising) or down (falling)
 * per call, never past the target; returns the new state. */
typedef struct {
    frac16 state, up, down;
} dsp_ramp_t;
frac16 dsp_ramp(dsp_ramp_t *r, frac16 target);
frac16 dsp_ramp_asm(dsp_ramp_t *r, frac16 target);

/* Ramp that reaches each new target in n calls (GFLIB_FlexRamp): when the
 * target changes, the step is computed once from the distance left,
 *   d    = |target 2^16 - state|                     (32 bits, unsigned),
 *   incr = min(ceil(d / n), imax),
 * and every call moves state by incr toward target 2^16, stopping on it:
 *   reached = state == target 2^16,  returns state >> 16.
 * A target change in the middle of a ramp starts a new one from where the
 * state is. n 1..32767, imax >= 0 (the steepest allowed step). Word
 * offsets: 0 tprev, 1 n, 2 reached, 4 imax, 6 incr, 8 state (longs). */
typedef struct {
    frac16 tprev;
    int16_t n, reached, pad;
    frac32 imax, incr, state;
} dsp_framp_t;
frac16 dsp_framp(dsp_framp_t *r, frac16 target);
frac16 dsp_framp_asm(dsp_framp_t *r, frac16 target);

/* Jerk-limited (S-curve) ramp (ST MC SDK's S-curve speed and trajectory
 * profiles): the acceleration a = n j changes by at most one jerk step j
 * per call and is limited to nmax j, and the state v (target 2^16 units,
 * 32 bits) brakes so that it reaches the target without overshoot when it
 * can. In the frame where e = target 2^16 - v >= 0 (all signs flipped
 * when e < 0), with D = j |n| (|n| - 1) / 2 the distance braking from now
 * would still cover:
 *   n < 0                                    n += 1  (D -= |new a|)
 *   n < nmax and e >= D + 2 a + j            n += 1  (D += old a)
 *   e >= D + a                               n stays
 *   otherwise                                n -= 1  (D -= new a)
 * a = n j; then, if n is 0 or 1 and e - a < j, v lands on the target (n,
 * a, D = 0); else v = sat32(v + a). Returns v >> 16. A new target that
 * cannot be met without overshoot is passed and approached from the other
 * side. Start from all zeros (or n, a, D = 0, any v); j >= 1, nmax 1..32767
 * with j nmax (nmax + 1) / 2 < 2^31. Word offsets: 0 nmax, 1 n, 2 j,
 * 4 a, 6 d = D, 8 v (longs). */
typedef struct {
    int16_t nmax, n;
    frac32 j, a, d, v;
} dsp_scurve_t;
frac16 dsp_scurve(dsp_scurve_t *c, frac16 target);
frac16 dsp_scurve_asm(dsp_scurve_t *c, frac16 target);

/* Reference generator (TI DCL's REFGEN): test and commissioning
 * waveforms from a 16-bit phase p (one period per 2^16), with the
 * amplitude ramped toward atgt by arate per call (arate >= 0):
 *   mode 0  static      y1 = sat16(offset + amp)
 *   mode 1  sine        w = dsp_sin_q15(p)        (sin(2 pi p / 2^16))
 *   mode 2  square      w = p < 2^15 ? 32767 : -32767
 *   mode 3  saw         w = p - 2^15
 *   mode 4  triangle    w = (p < 2^15 ? 2 p : 2 (65535 - p)) - 2^15
 *   mode 5  pulse       w = p < 2 duty ? 32767 : 0
 *   mode 6  3-phase     y1, y2, y3 sines at p, p - 2^16 / 3, p + 2^16 / 3
 *   (other modes as 0), y = sat16(floor((offset 2^16 + 2 amp w) / 2^16)),
 * then p += freq (wraps; negative runs backwards). y2 and y3 change only
 * in mode 6. Returns y1. Word offsets: 0 mode, 1 freq, 2 atgt, 3 arate,
 * 4 offset, 5 duty, 6 p, 7 amp, 8 y1, 9 y2, 10 y3. */
typedef struct {
    int16_t mode, freq;
    frac16 atgt, arate, offset, duty;
    uint16_t p;
    frac16 amp, y1, y2, y3;
} dsp_refgen_t;
frac16 dsp_refgen(dsp_refgen_t *g);
frac16 dsp_refgen_asm(dsp_refgen_t *g);

/* Foldback (ST MC SDK, NXP): a limit derated linearly with temperature,
 * speed or bus voltage:
 *   x <= x0:  lim
 *   x >  x0:  max(omin, lim - ((x - x0) g >> sh))
 * g 0 .. 32767 and sh 0 .. 15 give the slope g / 2^sh per LSB of x (to
 * reach omin at x1: g = round((lim - omin) 2^sh / (x1 - x0))). omin <= lim.
 * Word offsets: 0 x0, 1 g, 2 sh, 3 lim, 4 omin. */
typedef struct {
    frac16 x0;
    int16_t g;
    int16_t sh;
    frac16 lim;
    frac16 omin;
} dsp_foldback_t;
frac16 dsp_foldback(const dsp_foldback_t *f, frac16 x);
frac16 dsp_foldback_asm(const dsp_foldback_t *f, frac16 x);

/* Exponential moving average: acc += (x - acc) / 2^sh in Q31 (sh 0..15,
 * time constant about 2^sh samples); returns acc in Q15 (truncated). */
typedef struct {
    frac32 acc;
    int16_t sh;
} dsp_ema_t;
frac16 dsp_ema(dsp_ema_t *f, frac16 x);
frac16 dsp_ema_asm(dsp_ema_t *f, frac16 x);

/* Moving average over the last 2^sh samples (sh 0..15), ring buffer of
 * 2^sh words supplied by the caller (start with buffer and sum zero, idx 0).
 * Returns floor(sum / 2^sh). Word offsets: 0 sum (long), 2 buf (long),
 * 4 sh, 5 idx. */
typedef struct {
    frac32 sum;
    frac16 *buf;
    int16_t sh;
    uint16_t idx;
} dsp_mavg_t;
frac16 dsp_mavg(dsp_mavg_t *f, frac16 x);
frac16 dsp_mavg_asm(dsp_mavg_t *f, frac16 x);

/* ---- compensators (TI DCL_DF22 / DF23, CNTL_2P2Z / 3P3Z, NXP PCLIB) ---- */
/* Direct form I: y = b0 x + b1 x1 + b2 x2 [+ b3 x3] + a1 y1 + a2 y2 [+ a3 y3],
 * coefficients Q14 (|c| < 2; a1..a3 stored with the sign that is added, i.e.
 * the negated denominator), result saturated to Q15, then clamped to
 * [lower, upper]; the clamped value is what goes into y1 (anti-windup). */
typedef struct {
    frac16 b0, b1, b2, a1, a2;
    frac16 upper, lower;
    frac16 x1, x2, y1, y2;
} dsp_df22_t;
frac16 dsp_df22(dsp_df22_t *f, frac16 x);
frac16 dsp_df22_asm(dsp_df22_t *f, frac16 x);

typedef struct {
    frac16 b0, b1, b2, b3, a1, a2, a3;
    frac16 upper, lower;
    frac16 x1, x2, x3, y1, y2, y3;
} dsp_df23_t;
frac16 dsp_df23(dsp_df23_t *f, frac16 x);
frac16 dsp_df23_asm(dsp_df23_t *f, frac16 x);

/* Notch filter coefficients for dsp_df22: zeros on the unit circle at w0,
 * poles at radius r (0 <= r < 1, Q15) on the same angle:
 *   b0 = b2 = 1, b1 = -2 cos w0, a1 = 2 r cos w0, a2 = -r^2   (Q14)
 * w0 is a Q15 angle (1.0 = pi, i.e. half the sample rate). Sets only the
 * five coefficients; the gain away from w0 is about 1 for r near 1. */
void dsp_notch(frac16 w0, frac16 r, dsp_df22_t *f);
void dsp_notch_asm(frac16 w0, frac16 r, dsp_df22_t *f);

/* Adaptive notch filter (servo resonance suppression, frequency
 * tracking; Nehorai's constrained-pole form): H(z) = (1 + a z^-1 + z^-2)
 * / (1 + rho a z^-1 + rho^2 z^-2), a = -2 cos w0 (Q14, in the high word of
 * A), tracking the strongest tone by a gradient step on y^2. In
 * accumulator units (value 2^16):
 *   ra  = floor(2 rho a / 2^16),                          (Q14)
 *   y   = sat16(floor((x 2^16 + x2 2^16 + 4 a x1 - 4 ra y1
 *                      - 2 rho2 y2) / 2^16)),
 *   g   = sat16(floor((x1 2^16 - 2 rho y1) / 2^16)),
 *   d   = sat16(floor(2 y g / 2^16)),
 *   A   = sat32(A - 2 mu d),   a = A >> 16,
 *   x2 = x1, x1 = x, y2 = y1, y1 = y; returns y.
 * rho 0..32767 (pole radius), rho2 = rho^2 (Q15), mu >= 0. Word offsets:
 * 0 rho, 1 rho2, 2 mu, 3 x1, 4 x2, 5 y1, 6 y2, 8 A (long). */
typedef struct {
    frac16 rho, rho2, mu;
    frac16 x1, x2, y1, y2, pad;
    frac32 a;
} dsp_anf_t;
frac16 dsp_anf(dsp_anf_t *f, frac16 x);
frac16 dsp_anf_asm(dsp_anf_t *f, frac16 x);

/* FIR filter (GDFLIB_FilterFIR, TI's FIR16) over the last n samples, with
 * a delay line of 2n words: each sample is written twice, at idx and
 * idx + n, so the n newest samples always lie in one piece and the sum
 * runs without wrapping (one MAC per tap with two parallel reads):
 *   idx = (idx > 0 ? idx : n) - 1,  buf[idx] = buf[idx + n] = x,
 *   y   = sat16((sum_k c[k] buf[idx + k] + 2^14) >> 15)   (rounded).
 * c[0] weighs the newest sample. The sum must stay within +-2^34 (the
 * 36-bit accumulator): sum |c[k]| <= 16 guarantees it. n >= 1; start with
 * the delay line zero and idx 0. Returns y. Word offsets: 0 c (long),
 * 2 buf (long), 4 n, 5 idx. */
typedef struct {
    const frac16 *c;
    frac16 *buf;
    int16_t n, idx;
} dsp_fir_t;
frac16 dsp_fir(dsp_fir_t *f, frac16 x);
frac16 dsp_fir_asm(dsp_fir_t *f, frac16 x);

/* Running median of the last n samples (spike rejection for ADC inputs:
 * one bad conversion, a switching edge or an EMI burst shorter than n / 2
 * samples is removed, where a low-pass would smear it). buf holds the
 * samples in arrival order (circular, idx the oldest), srt the same
 * values sorted; per call the oldest value leaves srt and x is inserted
 * in its place, moving at most the entries between them:
 *   old = buf[idx], buf[idx] = x, idx = (idx + 1) mod n,
 *   srt: one entry equal to old replaced by x, kept ascending,
 *   returns srt[n >> 1].
 * n 1 .. 32767, odd for a true median. Start with buf and srt filled with
 * one value (0, or the first sample). Word offsets: 0 buf (long), 2 srt
 * (long), 4 n, 5 idx. */
typedef struct {
    frac16 *buf, *srt;
    int16_t n, idx;
} dsp_median_t;
frac16 dsp_median(dsp_median_t *m, frac16 x);
frac16 dsp_median_asm(dsp_median_t *m, frac16 x);

/* Goertzel single-bin DFT (harmonic measurement, grid impedance and
 * frequency-response analysis; TI DigitalPower SFRA-style tools). Start
 * with s1 = s2 = 0, call dsp_goertzel per sample, dsp_goertzel_get after N:
 *   m(s) = floor(c s / 2^31)                    (exact 32 x 32, MPY64)
 *   s0 = sat32((x 2^16 >> sh) + 2 m(s1) - s2), s2 = s1, s1 = s0
 *   re = sat((s1 - m(s2)) >> 16), im = floor(sn s2 / 2^31) >> 16
 * c = 2^31 cos w, sn = 2^31 sin w (Q31: a Q15 cos moves the resonance by
 * up to 1.5e-5 / sin w rad per sample, which adds up over N samples).
 * A sine of amplitude a on the bin gives |re + j im| = N a / 2^(sh + 1).
 * The states grow to about N a / (2^sh 2 sin w) (Q15 units: keep it
 * below 1 for full-scale input, sh >= log2(N / (2 sin w))).
 * re + j im = X(w) e^{j w (N - 1)} (the plain Goertzel output). Word
 * offsets: 0 s1, 2 s2, 4 c, 6 sn (longs), 8 sh. */
typedef struct {
    frac32 s1, s2;
    frac32 c, sn;
    int16_t sh;
} dsp_goertzel_t;
void dsp_goertzel(dsp_goertzel_t *g, frac16 x);
void dsp_goertzel_asm(dsp_goertzel_t *g, frac16 x);
void dsp_goertzel_get(const dsp_goertzel_t *g, dsp_2ph_t *out);
void dsp_goertzel_get_asm(const dsp_goertzel_t *g, dsp_2ph_t *out);

/* Sinc3 decimation filter for a sigma-delta modulator's bit stream
 * (isolated current and voltage sensing: TI's SDFM, ST's DFSDM and
 * Infineon's DSADC do this in hardware; this is the software filter for
 * parts without one, fed from SPI or a capture). Each call takes 16
 * bits, oldest in bit 15, and updates three integrators per bit (mod
 * 2^32):
 *   i1 += b, i2 += i1, i3 += i2
 * Every ndec calls (OSR = 16 ndec bits) the three combs run (mod 2^32):
 *   c1 = i3 - d1, d1 = i3, c2 = c1 - d2, d2 = c1, c3 = c2 - d3, d3 = c2
 *   y = sat16((((int32) (c3 - off)) 2^8) >> sh), cnt = 0
 * c3 counts OSR^3 at a stream of ones; off = OSR^3 / 2 = 2048 ndec^3
 * centres it, and sh = log2(off) - 7 gives full scale (ndec 1: sh 4,
 * 2: 7, 4: 10, 8: 13). Returns y, held between decimations (cnt is 0
 * on a call with a new one). The response is sinc^3 with zeros at
 * multiples of fs / OSR and a group delay of 3 (OSR - 1) / 2 bits.
 * ndec 1..8, sh 0..15, start from all zeros (the first two outputs
 * are the transient). Word offsets: 0 ndec, 1 sh, 2 cnt, 3 y, 4 off,
 * 6 i1, 8 i2, 10 i3, 12 d1, 14 d2, 16 d3 (longs). */
typedef struct {
    int16_t ndec, sh, cnt;
    frac16 y;
    uint32_t off, i1, i2, i3, d1, d2, d3;
} dsp_sinc_t;
frac16 dsp_sinc(dsp_sinc_t *f, uint16_t bits);
frac16 dsp_sinc_asm(dsp_sinc_t *f, uint16_t bits);

/* ---- square root and vector limit (GFLIB_Sqrt, GFLIB_VectorLimit) ---- */
/* floor(sqrt(x)) of a non-negative Q31 value, as Q15 (x < 0 gives 0). */
frac16 dsp_sqrt(frac32 x);
frac16 dsp_sqrt_asm(frac32 x);

/* Limit a dq vector to the circle of radius max (Q15, >= 0) with d-axis
 * priority: d is clamped to [-max, max], then q to +/- sqrt(max^2 - d^2). */
void dsp_dqlimit(dsp_dq_t *v, frac16 max);
void dsp_dqlimit_asm(dsp_dq_t *v, frac16 max);

/* Deadbeat (predictive) current control for one axis of an RL load, with
 * the one-sample delay of the PWM update compensated (as in Infineon's and
 * TI's predictive current control): the voltage computed at sample k is
 * applied from k+1, so the current first moves one sample ahead under the
 * previous output up, then the new voltage drives it to iref in one more
 * sample. With a = Ts/L, g 2^sh = L/Ts and every sum floored,
 *   v  = sat(up - e - r i),       ip = sat(i + a v),
 *   d  = sat(iref - ip),
 *   up = sat((g d << sh) + r ip + e),  returned.
 * e is the back EMF plus the cross-coupling term of the axis (for a PMSM
 * -w Lq iq on d and w (Ld id + psi) on q, see mclib's mc_decouple), r the
 * resistance in voltage units per current unit; sh is 0..3. A step of iref
 * is reached exactly two samples later when the model matches; an
 * inductance estimate above the true one overshoots, and the loop is
 * unstable from twice the true value. Word offsets: 0 r, 1 a, 2 g, 3 sh,
 * 4 up (set to 0, or to the voltage already applied, at start). */
typedef struct {
    frac16 r, a, g;
    int16_t sh;
    frac16 up;
} dsp_dbeat_t;
frac16 dsp_dbeat(dsp_dbeat_t *c, frac16 iref, frac16 i, frac16 e);
frac16 dsp_dbeat_asm(dsp_dbeat_t *c, frac16 iref, frac16 i, frac16 e);

/* Finite-set model-predictive current control (FCS-MPC) of a two-level
 * inverter with one sample of delay compensation, the predictive control
 * of Infineon's and TI's application examples: no modulator; the model
 * i' = i - R Ts / L i + Ts / L (v - e) predicts the current at the end of
 * the running period (with the vector already applied), then for each of
 * the 7 vectors at the end of the next one, and the vector whose
 * prediction lands closest to the reference (|.| + |.|) is applied next:
 *   d = floor(vdc 21845 / 2^15) (2/3 vdc), h = d >> 1,
 *   s = floor(d 28378 / 2^15); gd, gh, gs = floor(kv (d, h, s) / 2^15),
 *   vector steps (ca, cb): V0 (0, 0), V1 (gd, 0), V2 (gh, gs),
 *        V3 (-gh, gs), V4 (-gd, 0), V5 (-gh, -gs), V6 (gh, -gs),
 *   f   = floor(kv e / 2^15), q(x) = x - floor(kr x / 2^15) - f  (per axis),
 *   i1  = sat(q(i) + c(v))                  current after the running vector,
 *   x   = sat(iref - q(i1)),
 *   cost(k) = |xa - ca(k)| + |xb - cb(k)|, v = the first k with the least.
 * kv = Ts / L and kr = R Ts / L in Q15 (0..32767), vdc >= 0, e the back
 * EMF (or grid voltage) in alpha-beta. The caller writes vdc, ea, eb,
 * ra, rb (reference); start with v = 0. Returns v (0..6, V1 at 0 degrees);
 * i1, gd .. gs and cost are kept for inspection. Word offsets: 0 kv, 1 kr,
 * 2 vdc, 3 ea, 4 eb, 5 ra, 6 rb, 7 v, 8 i1a, 9 i1b, 10 gd, 11 gh, 12 gs,
 * 14 cost (long). */
typedef struct {
    frac16 kv, kr, vdc, ea, eb, ra, rb;
    int16_t v;
    frac16 i1a, i1b, gd, gh, gs, pad;
    int32_t cost;
} dsp_mpc_t;
int16_t dsp_mpc(dsp_mpc_t *m, frac16 ia, frac16 ib);
int16_t dsp_mpc_asm(dsp_mpc_t *m, frac16 ia, frac16 ib);

/* DC-link capacitor health monitor (capacitance and ESR by LMS, as in the
 * condition monitoring notes of Infineon, TI and Microchip drives and
 * PFC stages): with the capacitor current ic (input minus load current,
 * e.g. PFC output current minus mclib's mc_idc), the bus voltage per sample obeys
 * dv = (Ts / C) (ic + ip) / 2 + ESR (ic - ip). Per sample:
 *   d   = clamp(sat16(v - vp) 2^sh, -32768, 32767)     (amplified dv),
 *   s1  = (ic + ip) >> 1,  s2 = sat16(ic - ip),
 *   p   = sat16(floor((2 ah s1 + 2 bh s2) / 2^16))    (ah, bh: a, b >> 16),
 *   e   = sat16(d - p),
 *   g   = floor((2 mu e + 2^15) / 2^16)               (rounded),
 *   a   = sat32(a + 2 g s1),  b = sat32(b + 2 g s2),
 * returns e. Then Ts / C = ah 2^-(15 + sh) and ESR = bh 2^-(15 + sh) in the
 * units of v / ic (choose sh so ESR 2^sh stays below 1); a falling C or
 * a rising ESR flags an aging capacitor.
 * mu 0 .. 32767, sh 0 .. 15. Word offsets: 0 a, 2 b (long), 4 vp, 5 ip,
 * 6 mu, 7 sh. */
typedef struct {
    frac32 a, b;
    frac16 vp, ip, mu;
    int16_t sh;
} dsp_capmon_t;
frac16 dsp_capmon(dsp_capmon_t *c, frac16 v, frac16 ic);
frac16 dsp_capmon_asm(dsp_capmon_t *c, frac16 v, frac16 ic);

/* ---- DC-bus ripple elimination (GMCLIB_ElimDcBusRip, TI SVGEN ripple
 * compensation) ---- */
/* out = in * mod / udc per component (mod, udc Q15, udc > 0): the voltage
 * command scaled by the measured DC bus so the output voltage doesn't
 * follow its ripple. |in * mod| / udc is truncated toward zero; results at
 * or beyond full scale saturate (to 32767 or -32768), as does any non-zero
 * result for udc < 2. */
void dsp_ripple(const dsp_2ph_t *in, frac16 mod, frac16 udc, dsp_2ph_t *out);
void dsp_ripple_asm(const dsp_2ph_t *in, frac16 mod, frac16 udc, dsp_2ph_t *out);

/* Hysteresis (bang-bang) current control with a band that adapts to a
 * target switching frequency (adaptive-band hysteresis control of VSI
 * and active-filter legs, SRM and stepper chopping). One call per
 * sample per leg, returns the switch state:
 *   e = sat16(iref - i);  s 0 and e > hb: s = 1, cnt = min(cnt + 1,
 *       32767) (turn-ons);  s 1 and e < -hb: s = 0;
 *   n += 1; n >= nwin (end of a window): hb = clamp(floor((hb 2^16
 *       + 2 k sat16(cnt - ntgt)) / 2^16), hmin, hmax)  (hmax first),
 *       cnt = 0, n = 0.
 * ntgt is the wanted number of switching periods per window; the band
 * moves k d / 2^15 LSB per window (k 32767: d LSB). 0 <= n < nwin. Word
 * offsets: 0 hb, 1 hmin, 2 hmax, 3 k, 4 nwin, 5 ntgt, 6 n, 7 cnt, 8 s. */
typedef struct {
    frac16 hb, hmin, hmax, k;
    int16_t nwin, ntgt, n, cnt, s;
} dsp_hcc_t;
int16_t dsp_hcc(dsp_hcc_t *c, frac16 iref, frac16 i);
int16_t dsp_hcc_asm(dsp_hcc_t *c, frac16 iref, frac16 i);

/* ---- PID with filtered derivative (GFLIB_CtrlPIDpAW, TI DCL_PID) ---- */
/* u = kp e 2^sh + I + D with I as in dsp_pi (I += ki e 2^sh, clamped) and
 * D = sat(c D1 + kd (e - e1)) in Q15 (c: derivative filter pole, 0..1);
 * u saturated to [lower, upper]. Word offsets for the assembly: 0 kp, 1 ki,
 * 2 kd, 3 c, 4 sh, 5 upper, 6 lower, 7 e1, 8 d1, 10 integ. */
typedef struct {
    frac16 kp, ki, kd, c;
    int16_t sh;
    frac16 upper, lower;
    frac16 e1, d1;
    int16_t pad;
    frac32 integ;
} dsp_pid_t;
frac16 dsp_pid(dsp_pid_t *p, frac16 err);
frac16 dsp_pid_asm(dsp_pid_t *p, frac16 err);

/* Nonlinear gain of TI's NLPID (DCL_NLPID, after Han's active disturbance
 * rejection control): fal(e) = sign(e) |e|^alpha, linear near zero,
 *   |e| <= delta:  sat(floor(kd e 2^sh / 2^15)),  kd 2^sh = delta^(alpha-1),
 *   otherwise:     sign(e) 2^(alpha log2 |e|),
 * with log2 and 2^x from 65-point tables (linear interpolation, 8- and
 * 9-bit fractions): within 3 LSB of |e|^alpha. alpha 1 .. 32767 (Q15,
 * small alpha boosts small errors: more gain near zero, less far away);
 * sh 0..7 with kd delta 2^sh < 1. Use it on the error of one or each path
 * of dsp_pid (or dsp_pi) to get the NLPID. Word offsets: 0 alpha, 1 delta,
 * 2 kd, 3 sh. */
typedef struct {
    frac16 alpha, delta, kd;
    int16_t sh;
} dsp_fal_t;
frac16 dsp_fal(const dsp_fal_t *c, frac16 e);
frac16 dsp_fal_asm(const dsp_fal_t *c, frac16 e);

/* Linear ADRC for a first-order plant y' = f + b0 u (Gao's bandwidth
 * parameterisation; TI's motor-control ADRC speed loop, LADRC in the
 * literature). A second-order extended state observer estimates y (z1)
 * and the total disturbance f, scaled to a per-sample increment (z2 =
 * f h); the control law cancels it:
 *   e  = sat16(y - z1 >> 16)
 *   z1 = sat32(z1 + z2 + 2 (cb u + c2 e)),  z2 = sat32(z2 + 2 c3 e)
 *   v  = sat32(2 kp sat16(r - z1 >> 16) - floor(2 kz z2 / 2^16)),
 *        then sh times v = sat32(2 v)
 *   u  = clamp(sat16(v >> 16), umin, umax)      (fed back to the observer)
 * with cb = h b0, c2 = 2 wo h, c3 = (wo h)^2, kp = wc h / cb / 2^sh,
 * kz = 1 / cb / 2^sh (h the sample time, wo and wc the observer and
 * controller bandwidths). Because the observer sees the clamped u there
 * is no integrator windup. Needs 0 <= sh <= 15. Returns u. Word offsets:
 * 0 cb, 1 c2, 2 c3, 3 kp, 4 kz, 5 sh, 6 umin, 7 umax, 8 u, 9 e,
 * 10 z1, 12 z2 (longs). */
typedef struct {
    frac16 cb, c2, c3, kp, kz;
    int16_t sh;
    frac16 umin, umax, u, e;
    frac32 z1, z2;
} dsp_adrc_t;
frac16 dsp_adrc(dsp_adrc_t *a, frac16 r, frac16 y);
frac16 dsp_adrc_asm(dsp_adrc_t *a, frac16 r, frac16 y);

/* ---- three-phase grid PLL, synchronous reference frame (TI SPLL_3PH_SRF) ---- */
/* One step: Park of (alpha, beta) with the estimated angle, PI on q,
 * w = sat(wff + PI) (angle step per sample, Q15 of pi), theta += w with
 * wrap-around. Returns theta. Word offsets: 0 pi (dsp_pi_t), 8 theta,
 * 9 wff, 10 w, 11 sin, 12 cos. */
typedef struct {
    dsp_pi_t pi;
    frac16 theta, wff, w;
    dsp_sincos_t sc;
} dsp_spll3_t;
frac16 dsp_spll3(dsp_spll3_t *s, frac16 alpha, frac16 beta);
frac16 dsp_spll3_asm(dsp_spll3_t *s, frac16 alpha, frac16 beta);

/* ---- single-phase grid PLL with a SOGI (TI SPLL_1PH_SOGI, Infineon,
 * ST) ---- */
/* A second-order generalised integrator turns v into alpha (in phase,
 * filtered) and beta (90 degrees behind), tuned to the PLL's own w
 * (frequency adaptive); then as dsp_spll3. theta is the angle with
 * v = V cos(theta). One step, with ah, bh the upper words of the Q31
 * states al, be:
 *   wt  = sat((w 25736) >> 13)                (w pi, radians per sample)
 *   err = sat(((4 k sat(v - ah)) >> 16) - bh)  (k Q14, sqrt 2 = 23170)
 *   al  = sat32(al + 2 wt err),  be' = sat32(be + 2 wt ah)  (new ah)
 *   bh  = (be + be') >> 17,  be = be'   (be half a sample back: then
 *         alpha and beta are both one sample ahead of v, in quadrature)
 *   theta += w (wrapping)
 *   q   = sat(bh cos(theta) - ah sin(theta)),  w = sat(wff + PI(q))
 * so theta locks one sample ahead of the input, as in dsp_spll3. Keep w
 * > 0 and below 10430 (fs / 6.3) with the PI limits, and the PLL's
 * bandwidth below the SOGI's (k wt / 2): e.g. 50 Hz at 10 kHz, v of
 * amplitude 0.8: kp 164, ki 1, limits +-160. Returns theta. Word offsets: 0 pi
 * (dsp_pi_t), 8 theta, 9 wff, 10 w, 11 sin, 12 cos, 13 k, 14 al (long),
 * 16 be (long). */
typedef struct {
    dsp_pi_t pi;
    frac16 theta, wff, w;
    dsp_sincos_t sc;
    frac16 k;
    frac32 al, be;
} dsp_spll1_t;
frac16 dsp_spll1(dsp_spll1_t *s, frac16 v);
frac16 dsp_spll1_asm(dsp_spll1_t *s, frac16 v);

/* Positive / negative sequence calculation with a dual SOGI (DSOGI-PNSC:
 * Rodriguez; TI's grid-tied inverter libraries, Infineon). Each of
 * alpha, beta goes through the SOGI of dsp_spll1 (same equations, k and
 * wt = sat((w 25736) >> 13) from the grid frequency w, e.g. a PLL's), which
 * gives the filtered signal f and its quadrature q (90 degrees behind),
 * then
 *   pos.alpha = (f.alpha - q.beta) >> 1,   pos.beta = (q.alpha + f.beta) >> 1
 *   neg.alpha = (f.alpha + q.beta) >> 1,   neg.beta = (f.beta - q.alpha) >> 1
 * (floor). pos feeds dsp_spll3 for a PLL that ignores unbalance
 * (DSOGI-PLL); neg measures the unbalance. Like dsp_spll1 the outputs are
 * one sample ahead of the input. Word offsets: 0 k, 1 w, 2 al.alpha,
 * 4 be.alpha, 6 al.beta, 8 be.beta (longs), 10 f, 12 q, 14 pos, 16 neg. */
typedef struct {
    frac16 k, w;
    frac32 al_a, be_a, al_b, be_b;
    dsp_2ph_t f, q, pos, neg;
} dsp_dsogi_t;
void dsp_dsogi(dsp_dsogi_t *d, frac16 alpha, frac16 beta);
void dsp_dsogi_asm(dsp_dsogi_t *d, frac16 alpha, frac16 beta);

/* Single-phase frequency-locked loop (SOGI-FLL; TI SPLL_1PH_SOGI_FLL,
 * Rodriguez et al.): the SOGI of dsp_spll1, tuned to w, and a loop that
 * moves w until the SOGI's error is no longer correlated with q. It
 * gives the grid frequency and a clean in-phase / quadrature pair
 * without a PLL (the angle is atan2(-q, f) if needed). One step:
 *   d  = sat(v - ah)                          (SOGI error, before k)
 *   SOGI step as dsp_spll1 with wt = sat((w 25736) >> 13) -> f, q
 *   e  = sat(d q >> 15),  a2 = max(sat((f f + q q) >> 15), amin)
 *   wi = sat32(wi - ((2 g dsp_div(e, a2)) >> sh))   (normalised by the
 *                                                   amplitude squared)
 *   w  = clamp(wff + (wi >> 16), wmin, wmax)
 * w is the angle per sample (1.0 = pi, as in dsp_spll1): 50 Hz at 10 kHz
 * is 328. amin > 0 keeps the gain bounded when v is missing; sh 0..15.
 * g 2^-sh sets the speed: at 10 kHz, k sqrt 2 (23170), g 1024, sh 8
 * lock to a 52 Hz grid from 50 Hz within a cycle; g 8192 is unstable
 * (a2 normalises the amplitude, so this holds from about v 0.1 up).
 * Returns w. Word offsets: 0 k, 1 g, 2 amin,
 * 3 wmin, 4 wmax, 5 wff, 6 w, 7 f, 8 q, 9 sh, 10 al, 12 be, 14 wi
 * (longs). */
typedef struct {
    frac16 k, g, amin, wmin, wmax, wff, w, f, q;
    int16_t sh;
    frac32 al, be, wi;
} dsp_fll_t;
frac16 dsp_fll(dsp_fll_t *s, frac16 v);
frac16 dsp_fll_asm(dsp_fll_t *s, frac16 v);

/* Zero-crossing frequency meter (the frequency part of TI's sine analyzer;
 * grid frequency and its rate of change without a PLL, e.g. for islanding
 * and RoCoF protection). A rising crossing is counted when x reaches 0
 * after having been below -hyst (noise near zero gives one crossing). Its
 * time is interpolated between the two samples to 1/16 sample,
 *   fr = trunc(16 (-xp) / (x - xp))   (numerator and denominator halved
 *                                      when the denominator exceeds 32767),
 * and the period between crossings is kept in 1/16 samples (c counts up
 * by 16 per sample and saturates at 32767: no signal). At each crossing
 *   period = c - 16 + fr,  f = q(period),  rocof = sat(f - f_previous),
 * with q(p) = 32767 for p < 2 or k >= p 2^15, else trunc(k / p): for f in
 * units of F, k = 16 fs 2^15 / F < 2^31. Returns 1 at a crossing. f and
 * rocof are 0 while c is saturated; the first period after that only
 * restarts the count. hyst >= 0; start with c = 32767. Word offsets:
 * 0 k (long), 2 hyst, 3 armed, 4 xp, 5 c, 6 f, 7 rocof, 8 period. */
typedef struct {
    uint32_t k;
    frac16 hyst;
    int16_t armed;
    frac16 xp;
    int16_t c;
    frac16 f, rocof;
    int16_t period;
} dsp_zcd_t;
int16_t dsp_zcd(dsp_zcd_t *z, frac16 x);
int16_t dsp_zcd_asm(dsp_zcd_t *z, frac16 x);

/* Speed from the capture period (TI SPEED_PR; Hall, low-resolution
 * encoders, tachometers). cap: free-running 16-bit timer at each call,
 * edge: nonzero when cap is a captured edge. el = cap - prev (wrapped),
 * q(p) = 32767 for p < 2 or k >= p 2^15, else trunc(k / p):
 *   edge:    prev = cap; after a stall w = 0 and the stall ends, else
 *            w = q(min(el, 32767))
 *   no edge: (not stalled) el > 32767: stall, w = 0; else w = min(w, q(el))
 *            (the speed falls as soon as an edge is late)
 * k = speed (Q15) at a period of one tick, k < 2^31. Returns w. Word
 * offsets: 0 k (long), 2 prev, 3 stall, 4 w. */
typedef struct {
    uint32_t k;
    uint16_t prev;
    int16_t stall;
    frac16 w;
} dsp_speedpr_t;
frac16 dsp_speedpr(dsp_speedpr_t *s, uint16_t cap, int16_t edge);
frac16 dsp_speedpr_asm(dsp_speedpr_t *s, uint16_t cap, int16_t edge);

/* Power-switch junction temperature (Infineon's and ST's thermal model
 * for IGBT and MOSFET drives; Tj-based derating instead of a fixed
 * current limit): losses from the switch current, through a four-stage
 * Foster RC network from the datasheet's Zth curve, above the measured
 * heatsink or case temperature tc. Per call, all products floored:
 *   ia = min(|i|, 32767),  i2 = ia ia >> 15
 *   p  = sat(sat((vce0 ia + r i2) >> 15) + (ksw ia >> 15))
 *        (conduction: threshold voltage and on-resistance; switching:
 *         energy proportional to current, with fsw and the bus voltage
 *         folded into ksw; the duty or the conduction share likewise)
 *   for each stage k: t_k = sat32(t_k + 2 a_k sat(sat(rth_k p >> 15)
 *        - (t_k >> 16)))   (t_k >> 16 settles at rth_k p, time constant
 *         about 32768 / a_k calls: a_k = 32768 Ts / tau_k)
 *   tj = sat(tc + sum_k (t_k >> 16))
 * Scale p, rth and tc so the products stay in range: for example
 * temperature 1.0 = 200 K and power 1.0 = 2 rth_max. Returns tj. Word
 * offsets: 0 vce0, 1 r, 2 ksw, 3 tc, 4..7 rth, 8..11 a, 12 tj, 13 p,
 * 14..21 t (longs). */
typedef struct {
    frac16 vce0, r, ksw, tc;
    frac16 rth[4], a[4];
    frac16 tj, p;
    frac32 t[4];
} dsp_tj_t;
frac16 dsp_tj(dsp_tj_t *s, frac16 i);
frac16 dsp_tj_asm(dsp_tj_t *s, frac16 i);

#endif
