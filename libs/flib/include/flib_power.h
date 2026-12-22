/* flib: power conversion and grid (included by flib.h): TI DigitalPower /
 * SolarLib's PLLs (SOGI, SRF, notch), power metering, THD, droop, virtual
 * synchronous generator, MPPT incremental conductance and anti-islanding.
 * w in rad/s, ts the sample time, angles -pi .. pi; the grid voltage
 * v = V cos(theta) (theta the PLL's angle). */
#ifndef FLIB_POWER_H
#define FLIB_POWER_H
#include <stdint.h>

/* SOGI (second-order generalized integrator), trapezoidal: for an input
 * V cos(th) at the tuned w, the outputs v = V cos(th) and q = V sin(th)
 * (90 degrees behind). k the damping (sqrt 2 typical). */
typedef struct {
    float b0, a1, a2, qb0;           /* b2 = -b0, qb1 = 2 qb0, qb2 = qb0 */
    float u1, u2, v1, v2, q1, q2;
} pc_sogi_f32_t;
void pc_sogi_init_f32(pc_sogi_f32_t *s, float w, float k, float ts);
void pc_sogi_f32(pc_sogi_f32_t *s, float u, float *v, float *q);

/* Single-phase SOGI-PLL: SOGI (retuned to the estimated frequency every
 * call), Park (vq = q cos th - v sin th = V sin(th_grid - th)), PI on vq
 * to the speed w = w0 + PI, th integrated (wrapped). */
typedef struct {
    pc_sogi_f32_t sogi;
    mc_pi_f32_t pi;
    float w0, ts;
    float th, w, vd, vq;
} pc_spll1_f32_t;
void pc_spll1_init_f32(pc_spll1_f32_t *p, float w0, float ts, float kp, float ki);
float pc_spll1_f32(pc_spll1_f32_t *p, float v);

/* Three-phase SRF-PLL: Clarke, Park with the estimate, PI on vq. The
 * phase voltages v = V (cos th, cos(th - 2pi/3), cos(th + 2pi/3)). */
typedef struct {
    mc_pi_f32_t pi;
    float w0, ts;
    float th, w, vd, vq;
} pc_spll3_f32_t;
float pc_spll3_f32(pc_spll3_f32_t *p, const f32_3ph_t *v);

/* Positive-sequence extraction by two SOGIs (DSOGI): alpha and beta each
 * through a SOGI (q 90 degrees behind); v+ alpha = (va - qb) / 2,
 * v+ beta = (vb + qa) / 2. */
typedef struct {
    pc_sogi_f32_t sa, sb;
} pc_dsogi_f32_t;
void pc_dsogi_init_f32(pc_dsogi_f32_t *d, float w, float k, float ts);
void pc_dsogi_f32(pc_dsogi_f32_t *d, const f32_2ph_t *v, f32_2ph_t *pos);

/* Notch SPLL (TI SPLL_1PH_NOTCH style): phase detector v sin(th) ... see
 * the C: e = -v sin(th) through a notch at 2 w0 (the double-frequency
 * ripple), PI to w, th integrated. */
typedef struct {
    float nb0, nb1, nb2, na1, na2;   /* notch biquad */
    float x1, x2, y1, y2;
    mc_pi_f32_t pi;
    float w0, ts;
    float th, w;
} pc_spllnotch_f32_t;
void pc_spllnotch_init_f32(pc_spllnotch_f32_t *p, float w0, float ts, float kp, float ki);
float pc_spllnotch_f32(pc_spllnotch_f32_t *p, float v);

/* Power metering over a block of n samples of v and i (a whole number of
 * cycles): vrms, irms, P (mean v i), S = vrms irms, Q = sqrt(S^2 - P^2)
 * (total, distortion included), PF = P / S. */
typedef struct { float vrms, irms, p, q, s, pf; } pc_pmeter_f32_res_t;
void pc_pmeter_f32(const float *v, const float *i, int16_t n, pc_pmeter_f32_res_t *r);

/* THD of a block of n samples with the fundamental at bin k (n a whole
 * number of fundamental periods): sqrt(sum of harmonics 2 .. h power) /
 * fundamental, by Goertzel per harmonic (h k < n / 2). */
float pc_thd_f32(const float *x, int16_t n, int16_t k, int16_t h);

/* Droop: P and Q low-passed (k per call), f = f0 - kp (P - p0),
 * v = v0 - kq (Q - q0). */
typedef struct {
    float f0, v0, p0, q0, kp, kq, k;
    float p, q;
} pc_droop_f32_t;
void pc_droop_f32(pc_droop_f32_t *d, float p, float q, float *f, float *v);

/* Virtual synchronous generator (swing equation): j dw/dt = pm - pe -
 * kd (w - w0); theta integrated; Euler at ts. Returns w. */
typedef struct {
    float j, kd, w0, ts;
    float w, th, dw;    /* dw = w - w0, the integrated state */
} pc_vsg_f32_t;
float pc_vsg_f32(pc_vsg_f32_t *g, float pm, float pe);

/* MPPT by incremental conductance: dI/dV = -I/V at the maximum; the
 * reference moves by step toward it, clamped to vmin .. vmax. */
typedef struct {
    float vref, step, vmin, vmax;
    float vprev, iprev;
} pc_mpptic_f32_t;
float pc_mpptic_f32(pc_mpptic_f32_t *m, float v, float i);

/* Sandia frequency shift anti-islanding: the chopping fraction cf = cf0 +
 * k (f - f0) (clamped to +-cfmax); the reference current's frequency is
 * shifted by it (returns cf). */
float pc_sfs_f32(float f, float f0, float cf0, float k, float cfmax);
#endif
