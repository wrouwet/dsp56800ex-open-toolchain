/* flib: single-precision versions of the core, mclib and pclib building
 * blocks, for the DSP56800EF (MC56F80xxx) and its floating-point unit.
 *
 * The C compiles for any core: with -mcpu=56800ef the arithmetic runs on
 * the EFPU, without it (DSP56800EX) in soft float. The _asm functions are
 * hand-written EFPU assembly (56800EF only), bit-exact with the C: they do
 * the same operations in the same order, and the EFPU rounds like IEEE
 * single precision (round to nearest). The C also gives the same bits on a
 * host (gcc, SSE) as long as every value stays a normal number or zero:
 * the EFPU has no Inf, NaN or denormals (overflow gives +-FLT_MAX,
 * underflow 0).
 *
 * Units: angles in radians, -pi .. pi; duty cycles 0 .. 1; everything else
 * in whatever unit the caller uses (volts, amps, per unit). Functions
 * that keep state take a struct the caller owns and initialises. */
#ifndef FLIB_H
#define FLIB_H
#include <stdint.h>

typedef struct { float a, b, c; } f32_3ph_t;            /* phase quantities */
typedef struct { float alpha, beta; } f32_2ph_t;        /* stationary frame */
typedef struct { float d, q; } f32_dq_t;                /* rotating frame */
typedef struct { float sin, cos; } f32_sincos_t;

#define F32_PI 3.14159265f

/* ---- vectors and filters ---- */
/* sum of x[i] * y[i], i = 0 .. n-1, accumulated in order (each product
 * rounded, then added: FSMADD). */
float dsp_dot_f32(const float *x, const float *y, int16_t n);
float dsp_dot_f32_asm(const float *x, const float *y, int16_t n);

/* FIR on a block: out[k] = sum h[j] * x[k - j], j = 0 .. taps-1, with the
 * taps-1 previous inputs kept in z (z[0] the most recent). */
typedef struct {
    const float *h;     /* taps */
    float *z;           /* taps - 1 floats of history, zeroed by the caller */
    int16_t taps;
} dsp_fir_f32_t;
void dsp_fir_f32(dsp_fir_f32_t *f, const float *in, float *out, int16_t n);
void dsp_fir_f32_asm(dsp_fir_f32_t *f, const float *in, float *out, int16_t n);

/* Biquad cascade, transposed direct form II, per section
 *   y = b0 x + z1;  z1 = b1 x - a1 y + z2;  z2 = b2 x - a2 y
 * (a0 = 1). coef holds b0 b1 b2 a1 a2 per section, state z1 z2. */
typedef struct {
    const float *coef;  /* 5 per section */
    float *state;       /* 2 per section, zeroed by the caller */
    int16_t sections;
} dsp_biquad_f32_t;
void dsp_biquad_f32(dsp_biquad_f32_t *s, const float *in, float *out, int16_t n);
void dsp_biquad_f32_asm(dsp_biquad_f32_t *s, const float *in, float *out, int16_t n);

/* First-order low-pass: y += k (x - y). */
float dsp_lpf1_f32(float *y, float k, float x);
float dsp_lpf1_f32_asm(float *y, float k, float x);

/* Goertzel: the power of one frequency in a block of n samples,
 * coef = 2 cos(2 pi k / N):  s = x + coef s1 - s2 for every sample, then
 *   power = s1^2 + s2^2 - coef s1 s2
 * (|X(k)|^2 of the DFT bin). */
float dsp_goertzel_f32(const float *x, int16_t n, float coef);
float dsp_goertzel_f32_asm(const float *x, int16_t n, float coef);

/* LMS adaptive FIR: y = sum w[j] z[j] with z the input history (z[0] = x,
 * the newest), e = d - y, then w[j] += (mu e) z[j]. Returns e. */
typedef struct {
    float *w;           /* taps, adapted */
    float *z;           /* taps floats of history, zeroed by the caller */
    int16_t taps;
    float mu;
} dsp_lms_f32_t;
float dsp_lms_f32(dsp_lms_f32_t *s, float x, float d);
float dsp_lms_f32_asm(dsp_lms_f32_t *s, float x, float d);

/* PID, parallel form, with a filtered derivative and the integrator
 * clamped (anti-windup):
 *   i = clamp(ki e + i, lo, hi)
 *   d = kd (e - e1) + c d          (c = exp(-Ts / Tf), 0 = no filter)
 *   u = clamp(kp e + i + d, lo, hi) */
typedef struct {
    float kp, ki, kd, c;
    float lo, hi;
    float i, d, e1;     /* state, zero to start */
} dsp_pid_f32_t;
float dsp_pid_f32(dsp_pid_f32_t *p, float e);
float dsp_pid_f32_asm(dsp_pid_f32_t *p, float e);

/* ---- math ---- */
/* sin and cos of an angle in radians, -pi .. pi: folded to -pi/2 .. pi/2,
 * then odd / even polynomials (Taylor to x^11 / x^12). Error below 3e-7. */
void dsp_sincos_f32(float theta, f32_sincos_t *out);
void dsp_sincos_f32_asm(float theta, f32_sincos_t *out);

/* atan2(y, x) in radians, -pi .. pi; ratio folded to 0 .. tan(pi/8), then
 * the odd series to x^15. Error below 3e-7. atan2(0, 0) = 0. */
float dsp_atan2_f32(float y, float x);
float dsp_atan2_f32_asm(float y, float x);

/* The same two on the DSP56800EF's CORDIC engine (one 24-iteration run,
 * Q5.27 inside): error below 5e-7 and 2.5e-7 relative (magnitude).
 * The C is the engine's algorithm as the toolchain's simulator models it;
 * the silicon's internal rounding is undocumented, so on hardware the
 * last bits may differ. atan2: |x|, |y| below 2^125; atan2(-0, -x) = +pi;
 * mag (if not null) = sqrt(x^2 + y^2). */
void dsp_sincos_crd_f32(float theta, f32_sincos_t *out);
void dsp_sincos_crd_f32_asm(float theta, f32_sincos_t *out);
float dsp_atan2_crd_f32(float y, float x, float *mag);
float dsp_atan2_crd_f32_asm(float y, float x, float *mag);

/* Square root (FSSQRT on the EF; a correctly rounded integer method in
 * soft float otherwise), 0 for x <= 0. */
float dsp_sqrt_f32(float x);

/* ---- motor control ---- */
/* Clarke (amplitude invariant): alpha = a, beta = (a + 2 b) / sqrt 3. */
void mc_clarke_f32(const f32_3ph_t *in, f32_2ph_t *out);
void mc_clarke_f32_asm(const f32_3ph_t *in, f32_2ph_t *out);

/* Park: d = alpha cos + beta sin, q = beta cos - alpha sin. */
void mc_park_f32(const f32_2ph_t *in, const f32_sincos_t *sc, f32_dq_t *out);
void mc_park_f32_asm(const f32_2ph_t *in, const f32_sincos_t *sc, f32_dq_t *out);

/* Inverse Park: alpha = d cos - q sin, beta = d sin + q cos. */
void mc_park_inv_f32(const f32_dq_t *in, const f32_sincos_t *sc, f32_2ph_t *out);
void mc_park_inv_f32_asm(const f32_dq_t *in, const f32_sincos_t *sc, f32_2ph_t *out);

/* Space-vector modulation by min-max injection: phase voltages from
 * alpha/beta (in units of the DC bus, |v| <= 1/sqrt 3 is linear), duty
 * cycles 0.5 + v - (max + min) / 2, clamped to 0 .. 1. */
void mc_svm_f32(const f32_2ph_t *v, f32_3ph_t *duty);
void mc_svm_f32_asm(const f32_2ph_t *v, f32_3ph_t *duty);

/* PI controller, parallel form, with output limits and anti-windup by
 * clamping the integrator:
 *   i = clamp(i + ki e, lo, hi);  u = clamp(kp e + i, lo, hi). */
typedef struct {
    float kp, ki;       /* ki per call (ki_continuous * Ts) */
    float lo, hi;       /* output limits */
    float i;            /* integrator, zero to start */
} mc_pi_f32_t;
float mc_pi_f32(mc_pi_f32_t *c, float e);
float mc_pi_f32_asm(mc_pi_f32_t *c, float e);

/* Ramp: moves *y toward target by at most up (rising) or down (falling)
 * per call, returns the new value. */
typedef struct { float up, down, y; } mc_ramp_f32_t;
float mc_ramp_f32(mc_ramp_f32_t *r, float target);

/* Angle-tracking PLL on a stationary vector (e.g. back-EMF or grid
 * voltage): error = beta cos - alpha sin of the estimate, PI to speed
 * (rad per call), integrate to the angle, wrapped to -pi .. pi. */
typedef struct {
    mc_pi_f32_t pi;     /* error -> speed */
    float theta;        /* estimated angle, predicted for the next call */
    float w;            /* estimated speed, rad per call */
} mc_pll_f32_t;
void mc_pll_f32(mc_pll_f32_t *p, const f32_2ph_t *v);
void mc_pll_f32_asm(mc_pll_f32_t *p, const f32_2ph_t *v);

/* One FOC current step: Clarke, Park with the given angle, d and q PI
 * against the references, inverse Park, SVM. Output voltages in DC-bus
 * units; the vector is limited to the hexagon's circle (1/sqrt 3) with q
 * priority, as the PI limits are set by the caller per axis. */
typedef struct {
    mc_pi_f32_t d, q;
    float id_ref, iq_ref;
    f32_dq_t i, v;      /* last measured currents and output voltages */
} mc_foc_f32_t;
void mc_foc_f32(mc_foc_f32_t *f, const f32_3ph_t *iabc, float theta, f32_3ph_t *duty);

/* Back-EMF observer in the estimated dq frame (as mclib's mc_bemfdq):
 * a current model runs beside the motor and PI controllers on the
 * current error give the back-EMF:
 *   e.d = PI_d(iest.d - i.d),  e.q = PI_q(iest.q - i.q)
 *   iest.d = ki iest.d + ku (u.d - e.d) + w iest.q
 *   iest.q = ki iest.q + ku (u.q - e.q) - w iest.d
 * with ki = 1 - R Ts / L, ku = Ts / L, w the electrical speed in rad per
 * sample (Ld = Lq). Returns the angle error atan2(-e.d, e.q): how far the
 * estimated frame is ahead of the rotor, negated. Set w, i and u (the
 * voltage applied in this period) before each call. */
typedef struct {
    mc_pi_f32_t pid, piq;
    float ki, ku, w;
    f32_dq_t i, u, iest, e;
} mc_bemf_f32_t;
float mc_bemf_f32(mc_bemf_f32_t *o);
float mc_bemf_f32_asm(mc_bemf_f32_t *o);

/* Sliding-mode observer in the stationary frame (sensorless FOC): a
 * current model driven by the applied voltage and a switching term,
 *   iest += kv (v - z) - kr iest        (kv = Ts / L, kr = R Ts / L)
 *   z = k sat((iest - i) / phi)          (sat: clamp to -1 .. 1)
 *   e += kf (z - e)                      (the back-EMF, low-passed)
 * Returns the rotor angle atan2(-e.alpha, e.beta) (uncompensated for the
 * filter's phase lag). k above the back-EMF peak, phi the boundary layer. */
typedef struct {
    float kv, kr, k, phi, kf;
    f32_2ph_t iest, z, e;       /* state, zero to start */
} mc_smo_f32_t;
float mc_smo_f32(mc_smo_f32_t *o, const f32_2ph_t *v, const f32_2ph_t *i);
float mc_smo_f32_asm(mc_smo_f32_t *o, const f32_2ph_t *v, const f32_2ph_t *i);

/* Friction identification (mclib's mc_fid in float): an LMS fit of the
 * steady-speed torque t = tc sign(w) + kb w (Coulomb plus viscous):
 *   p = kb w + tc (w > wmin), kb w - tc (w < -wmin), kb w (else),
 *   e = t - p (also stored); outside the band: tc = tc + mc e (w > 0)
 *   or tc - mc e (w < 0), kb = (mk e) w + kb. Returns e. Vary the speed
 * over both signs: at one speed only tc + kb |w| is observable. C only
 * (the compiler's EFPU code beats hand-written). */
typedef struct {
    float tc, kb;               /* the estimates */
    float mc, mk, wmin;         /* step sizes, stiction band */
    float e;
} mc_fid_f32_t;
float mc_fid_f32(mc_fid_f32_t *f, float w, float t);

/* Two-node motor thermal model, winding and frame (mclib's mc_therm in
 * float, physical units): with the temperatures tw, tf of the previous
 * call (C, or any scale), per call
 *   isq = iq iq + id id,  g = kcu isq
 *   p   = (kfe w) w + ((g alpha) tw + g)      copper loss g (1 + alpha tw)
 *                                             plus iron loss
 *   kc  = kv |w| + kfa                        cooling, better with the fan
 *   d   = tw - tf
 *   tw  = (kw p + tw) - kwf d,   tf = (kfw d + tf) - kc (tf - ta)
 *   trip: 1 when tw >= tlim, 0 again when tw < thys
 * With a time step dt: kcu = 1.5 Rs(0 C) (amplitude-invariant dq
 * currents), alpha the resistance's temperature coefficient at 0 C,
 * kfe the iron loss per w^2, kw = dt / Cw, kwf = dt / (Rwf Cw),
 * kfw = dt / (Rwf Cf), kfa and kv: dt / (Rfa Cf) = kfa + kv |w|.
 * Returns tw. Start tw = tf = ta. C only (the compiler's EFPU code is
 * the hand-written sequence). */
typedef struct {
    float kcu, alpha, kfe, kw, kwf, kfw, kfa, kv;
    float ta, tlim, thys;
    float tw, tf;
    int16_t trip;
} mc_therm_f32_t;
float mc_therm_f32(mc_therm_f32_t *t, const f32_dq_t *i, float w);

/* MTPA for an interior PMSM: id = k - sqrt(k^2 + iq^2), k = psi / (2 (Lq - Ld)). */
float mc_mtpa_f32(float k, float iq);
float mc_mtpa_f32_asm(float k, float iq);

/* Field weakening by the voltage loop: id_ref = PI(ulim - |u|), with the
 * PI's limits [id_min, 0] (id_ref stays 0 while |u| < ulim). */
typedef struct {
    mc_pi_f32_t pi;
    float ulim;
} mc_fw_f32_t;
float mc_fw_f32(mc_fw_f32_t *f, const f32_dq_t *u);
float mc_fw_f32_asm(mc_fw_f32_t *f, const f32_dq_t *u);

/* ---- power conversion ---- */
/* Two-pole two-zero compensator (digital power), direct form:
 *   u = b0 e + b1 e1 + b2 e2 - a1 u1 - a2 u2, clamped to lo .. hi
 * (the clamped value is what is kept as u1). */
typedef struct {
    float b0, b1, b2, a1, a2;
    float lo, hi;
    float e1, e2, u1, u2;       /* state, zero to start */
} pc_2p2z_f32_t;
float pc_2p2z_f32(pc_2p2z_f32_t *c, float e);
float pc_2p2z_f32_asm(pc_2p2z_f32_t *c, float e);

/* Three-pole three-zero, the same with one more of each. */
typedef struct {
    float b0, b1, b2, b3, a1, a2, a3;
    float lo, hi;
    float e1, e2, e3, u1, u2, u3;
} pc_3p3z_f32_t;
float pc_3p3z_f32(pc_3p3z_f32_t *c, float e);
float pc_3p3z_f32_asm(pc_3p3z_f32_t *c, float e);

/* Running RMS: ms += k (x^2 - ms), returns sqrt(ms). */
float pc_rms_f32(float *ms, float k, float x);
float pc_rms_f32_asm(float *ms, float k, float x);

/* Power factor correction current reference: iref = vpi * vin / vrms^2
 * (vpi the voltage loop's output), 0 when vrms is below vmin. */
float pc_pfc_iref_f32(float vpi, float vin, float vrms, float vmin);

/* MPPT, perturb and observe: p = v i; if the power changed, step vref
 * the same way as the last voltage change when the power rose, the other
 * way when it fell (a voltage that didn't move counts as falling); vref
 * clamped to vmin .. vmax. */
typedef struct {
    float vref, step, vmin, vmax;
    float pprev, vprev;         /* state */
} pc_mppt_f32_t;
float pc_mppt_po_f32(pc_mppt_f32_t *m, float v, float i);
float pc_mppt_po_f32_asm(pc_mppt_f32_t *m, float v, float i);

/* Software frequency response analyzer (pclib's pc_sfra in float): a
 * sine is injected and two loop signals are correlated with it, for one
 * Bode point of x2 / x1. The sine is a rotating phasor (c, s), turned by
 * (dc, ds) = (cos w, sin w) each sample and pulled back to radius 1, so
 * there is no table and no polynomial:
 *   done: return 0,
 *   d = amp s,
 *   cnt >= nskip: s1 = x1 s + s1, c1 = x1 c + c1, s2 = x2 s + s2,
 *                 c2 = x2 c + c2,
 *   cnt += 1;  cnt == nskip + n: done = 1,
 *   cn = c dc - s ds,  sn = s dc + c ds,  r = cn cn + sn sn,
 *   g = 1.5 - 0.5 r,  c = cn g,  s = sn g;   returns d.
 * Each * and + rounds once (in this order). pc_sfra_f32_start sets up a
 * point (w in rad per sample, 0 < w < pi); n should cover whole periods;
 * nskip + n <= 32767. pc_sfra_f32_get gives gain |X2| / |X1| and the
 * phase of x2 against x1 in -pi .. pi (0, 0 if x1 had no response).
 * C only: the compiler's EFPU code is as short as hand-written. */
typedef struct {
    float c, s, dc, ds, amp;
    float s1, c1, s2, c2;
    int16_t nskip, n, cnt, done;
} pc_sfra_f32_t;
typedef struct { float gain, phase; } pc_sfra_f32_res_t;
void pc_sfra_f32_start(pc_sfra_f32_t *f, float w, float amp, int16_t nskip, int16_t n);
float pc_sfra_f32(pc_sfra_f32_t *f, float x1, float x2);
void pc_sfra_f32_get(const pc_sfra_f32_t *f, pc_sfra_f32_res_t *r);

/* Adaptive voltage positioning (pclib's pc_avp in float): the output
 * current low-passed, il = k (io - il) + il; t = clamp(vnom - rll il,
 * vmin, vmax); v = v + clamp(t - v, -slew, slew); returns v. vmin <=
 * vmax, slew > 0. C only (hand-written EFPU code is no shorter). */
typedef struct {
    float vnom, rll, k, vmin, vmax, slew;
    float v, il;                /* state */
} pc_avp_f32_t;
float pc_avp_f32(pc_avp_f32_t *a, float io);

#include "flib_vector.h"
#include "flib_filter.h"
#include "flib_fastmath.h"
#include "flib_transform.h"
#include "flib_matrix.h"
#include "flib_util.h"
#include "flib_ctrl.h"
#include "flib_motor.h"
#include "flib_power.h"
#include "flib_misc.h"
#include "flib_design.h"
#endif
