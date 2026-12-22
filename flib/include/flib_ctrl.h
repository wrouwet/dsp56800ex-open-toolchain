/* flib: controllers (included by flib.h): TI DCL's set (PI forms, PI2,
 * PID, NLPID, DF11, reference generator), NXP GFLIB's Beta-IP and PCLIB's
 * PI with low-pass, and the common lead-lag, PR, ADRC and state-space
 * blocks. Gains per call (the sample time folded in by the caller unless
 * stated); limits lo <= hi. Every operation rounds once, in the order the
 * C writes it. */
#ifndef FLIB_CTRL_H
#define FLIB_CTRL_H
#include <stdint.h>

/* Series PI (DCL PI C1): u = kp (e + i), i += ki e while the output is not
 * saturated in the error's direction (clamping anti-windup). */
typedef struct {
    float kp, ki, lo, hi;
    float i;
} ctl_pis_f32_t;
float ctl_pis_f32(ctl_pis_f32_t *c, float r, float y);

/* Parallel PI with back-calculation anti-windup: v = kp e + i,
 * u = clamp(v), i += ki e + kb (u - v). */
typedef struct {
    float kp, ki, kb, lo, hi;
    float i;
} ctl_pibc_f32_t;
float ctl_pibc_f32(ctl_pibc_f32_t *c, float r, float y);

/* PI2 (DCL): two integrators in series (zero steady-state error to a ramp):
 * i1 += ki e, i2 += ki i1, u = kp e + i2, clamped (both integrators held
 * when the output saturates). */
typedef struct {
    float kp, ki, lo, hi;
    float i1, i2;
} ctl_pi2_f32_t;
float ctl_pi2_f32(ctl_pi2_f32_t *c, float r, float y);

/* 2-DOF PID (DCL PID C4 style, ideal form): u = kp (b r - y) + i + d,
 * i += ki (r - y) (clamped to lo .. hi), d = kd (c r - y) through a
 * first-order filter: df += kf (kd (c (r - r1) - (y - y1)) ... ) see the C.
 * Derivative on the weighted error ed = c r - y: d = a d + (1 - a) kd (ed -
 * ed1), a = the filter pole (0 .. 1). Output clamped. */
typedef struct {
    float kp, ki, kd, b, c, a, lo, hi;
    float i, d, ed1;
} ctl_pid2_f32_t;
float ctl_pid2_f32(ctl_pid2_f32_t *c, float r, float y);

/* NLPID (DCL): each path's error shaped by fal(e) = |e|^alpha sign(e)
 * outside +-delta, e delta^(alpha - 1) inside (linear near zero):
 * u = kp fal(e, ap) + i + kd fal(de, ad) with i += ki fal(e, ai); clamped
 * output and integrator. The powers come from dsp_pow_f32. */
typedef struct {
    float kp, ki, kd, ap, ai, ad, delta, lo, hi;
    float i, e1;
} ctl_nlpid_f32_t;
float ctl_nlpid_f32(ctl_nlpid_f32_t *c, float r, float y);
float ctl_fal_f32(float e, float alpha, float delta);

/* DF11 (DCL): first-order compensator u = b0 e + b1 e1 - a1 u1 */
typedef struct {
    float b0, b1, a1;
    float e1, u1;
} ctl_df11_f32_t;
float ctl_df11_f32(ctl_df11_f32_t *c, float e);
/* lead-lag (1 + s t1) / (1 + s t2) by Tustin at sample time ts: fills a DF11 */
void ctl_leadlag_f32(ctl_df11_f32_t *c, float t1, float t2, float ts);

/* Proportional-resonant: u = kp e + kr R(e), R = 2 wc s / (s^2 + 2 wc s +
 * w0^2) by Tustin with pre-warping at w0 (rad/s), sample time ts. */
typedef struct {
    float kp;
    float b0, b2, a1, a2;      /* resonant part, b1 = 0 */
    float e1, e2, r1, r2;
} ctl_pr_f32_t;
void ctl_pr_init_f32(ctl_pr_f32_t *c, float kp, float kr, float w0, float wc, float ts);
float ctl_pr_f32(ctl_pr_f32_t *c, float e);

/* Beta-IP (GFLIB CtrlBetaIPpAW): u = kp (beta r - y) + i, i += ki (r - y),
 * the integrator clamped (lo .. hi) and the output too. */
typedef struct {
    float kp, ki, beta, lo, hi;
    float i;
} ctl_betaip_f32_t;
float ctl_betaip_f32(ctl_betaip_f32_t *c, float r, float y);

/* PI with a low-pass on its output (PCLIB CtrlPIandLPFilter): u = lp(pi),
 * lp: y += k (x - y). */
typedef struct {
    float kp, ki, lo, hi, k;
    float i, y;
} ctl_pilp_f32_t;
float ctl_pilp_f32(ctl_pilp_f32_t *c, float e);

/* Linear ADRC (second-order plant y'' = f + b0 u): a third-order extended
 * state observer with bandwidth wo (z1 ~ y, z2 ~ y', z3 ~ f) and a PD on
 * the estimates: u = (kp (r - z1) - kd z2 - z3) / b0, clamped. Gains: beta1
 * = 3 wo, beta2 = 3 wo^2, beta3 = wo^3 (per second); ts the sample time. */
typedef struct {
    float b0, kp, kd, lo, hi, ts;
    float l1, l2, l3;
    float z1, z2, z3, u;
} ctl_adrc_f32_t;
void ctl_adrc_init_f32(ctl_adrc_f32_t *c, float b0, float wc, float wo, float ts, float lo, float hi);
float ctl_adrc_f32(ctl_adrc_f32_t *c, float r, float y);

/* Reference generator (DCL REFGEN): waveform of amplitude amp around
 * offset, frequency f in cycles per call (0 < f < 0.5); phase kept. */
enum { REF_SINE, REF_SQUARE, REF_SAW, REF_TRIANGLE, REF_PULSE };
typedef struct {
    int16_t type;
    float amp, offset, f, duty;   /* duty for REF_PULSE, 0 .. 1 */
    float phase;                  /* 0 .. 1 */
} ctl_refgen_f32_t;
float ctl_refgen_f32(ctl_refgen_f32_t *g);

/* Discrete state space x+ = A x + B u, y = C x + D u for n <= 4 states,
 * one input and one output (A n x n, B, C n, D scalar). */
typedef struct {
    int16_t n;
    const float *a, *b, *c;
    float d;
    float x[4];
} ctl_ss_f32_t;
float ctl_ss_f32(ctl_ss_f32_t *s, float u);
#endif
