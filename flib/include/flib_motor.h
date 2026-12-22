/* flib: more motor control (included by flib.h): NXP GMCLIB / AMCLIB's
 * transforms, decoupling, DC-bus ripple elimination, SVM variants and
 * observers, ST MC SDK's circle limitation, and the usual ACIM, encoder,
 * V/f and torque blocks. Units as in flib.h (per unit or SI, consistently);
 * w is the electrical speed in rad/s unless stated, ts the sample time. */
#ifndef FLIB_MOTOR_H
#define FLIB_MOTOR_H
#include <stdint.h>

/* inverse Clarke: a = alpha, b = -alpha/2 + sqrt3/2 beta, c = -alpha/2 -
 * sqrt3/2 beta */
void mc_clarke_inv_f32(const f32_2ph_t *in, f32_3ph_t *out);

/* PMSM dq decoupling (GMCLIB DecouplingPMSM): ud' = ud - w lq iq,
 * uq' = uq + w (ld id + psi) */
void mc_decouple_f32(const f32_dq_t *u, const f32_dq_t *i, float w, float ld, float lq, float psi, f32_dq_t *out);

/* DC-bus ripple elimination (GMCLIB ElimDcBusRip): alpha-beta voltages over
 * the measured bus (udc > 0), as modulation indices limited to the circle
 * of radius mmax (1/sqrt3 for SVM) keeping the direction */
void mc_elim_dcbus_f32(const f32_2ph_t *u, float udc, float mmax, f32_2ph_t *out);

/* circle limitation (ST MC SDK): |v| <= vmax; MODE_D keeps vd (up to vmax)
 * and cuts vq, MODE_Q the other way, MODE_PROP scales both. */
enum { CIRC_D, CIRC_Q, CIRC_PROP };
void mc_circlim_f32(f32_dq_t *v, float vmax, int16_t mode);

/* SVM variants: phase duties 0 .. 1 from alpha-beta modulation indices
 * (|v| <= 1/sqrt3 for the linear range). u0n: the bottom switch clamped
 * (the smallest duty 0, GMCLIB SvmU0n); u7n: the top one (the largest 1,
 * SvmU7n); dpwm: 60-degree discontinuous, clamped to the rail of the
 * largest |phase| (DPWMMAX/MIN alternating, fewer switching events). */
void mc_svm_u0n_f32(const f32_2ph_t *v, f32_3ph_t *duty);
void mc_svm_u7n_f32(const f32_2ph_t *v, f32_3ph_t *duty);
void mc_dpwm_f32(const f32_2ph_t *v, f32_3ph_t *duty);
/* the SVM sector (1 .. 6) of an alpha-beta vector */
int16_t mc_svm_sector_f32(const f32_2ph_t *v);

/* dead-time compensation (GMCLIB style): each phase duty moved by dt
 * (the dead time over the PWM period) toward the current's direction,
 * linearly within +-ilin of zero current (no chatter at zero crossings) */
void mc_deadtime_f32(f32_3ph_t *duty, const f32_3ph_t *i, float dt, float ilin);

/* current reconstruction from three shunts: the phase with the largest
 * duty (shortest low-side window) is computed from the other two;
 * two shunts: c = -a - b */
void mc_curr3_f32(const f32_3ph_t *meas, const f32_3ph_t *duty, f32_3ph_t *out);
void mc_curr2_f32(float ia, float ib, f32_3ph_t *out);

/* angle tracking observer (AMCLIB AngleTrackObsrv): from sin and cos of
 * an angle (resolver, sin/cos encoder): e = sin(th) cos(est) - cos(th)
 * sin(est), PI to the speed (rad per call), integrated to the estimate
 * (wrapped to -pi .. pi). */
typedef struct {
    float kp, ki;
    float w, i, th;
} mc_ato_f32_t;
float mc_ato_f32(mc_ato_f32_t *o, float s, float c);

/* PMSM back-EMF observer in alpha-beta (AMCLIB PMSMBemfObsrvAB): a
 * current model i += (u - e - r i) ts / l, e from PI controllers on the
 * current error; the angle is atan2(-e.alpha, e.beta). The PIs track the
 * rotating e with a lag that grows with speed (0.04 / 0.08 / 0.19 rad at
 * 150 / 300 / 600 rad/s with kp 2, ki 0.2, l 1 mH, ts 100 us): correct it
 * by a speed-dependent offset or follow with mc_ato_f32. */
typedef struct {
    float r, l, ts;
    mc_pi_f32_t pia, pib;
    f32_2ph_t iest, e;
} mc_bemfab_f32_t;
float mc_bemfab_f32(mc_bemfab_f32_t *o, const f32_2ph_t *u, const f32_2ph_t *i);

/* voltage-model flux observer: psi = (u - r i) integrated through a
 * low-pass at wc (rad/s) instead of a pure integrator (no drift), its
 * phase and gain error at speed w undone (times 1 - j wc / w) and the
 * stator inductance's share l i taken off; returns the rotor flux angle,
 * Euler's half-sample lag removed (within 2 mrad in the test). */
typedef struct {
    float r, l, wc, ts;
    f32_2ph_t psi;
} mc_fluxobs_f32_t;
float mc_fluxobs_f32(mc_fluxobs_f32_t *o, const f32_2ph_t *u, const f32_2ph_t *i, float w);

/* ACIM rotor flux model in dq (AMCLIB ACIMRotFluxObsrv, current model):
 * psi_r += ts (lm id - psi_r) / tr; slip w_sl = lm iq / (tr psi_r); the
 * returned field speed is w_rotor + w_sl, theta integrated (wrapped). */
typedef struct {
    float lm, tr, ts;
    float psi, th, wsl;
} mc_acim_rfo_f32_t;
float mc_acim_rfo_f32(mc_acim_rfo_f32_t *o, const f32_dq_t *i, float w_rotor);

/* ACIM MRAS speed estimator (AMCLIB ACIMSpeedMRAS): the voltage model's
 * rotor flux (reference, a low-passed integrator at wc) against the current
 * model's (adjustable, driven by the estimated speed); w from a PI on
 * their cross product (gains scale with the flux squared: kp 200, ki 5
 * per call for a 0.25 Wb rotor flux at 10 kHz). The low-pass leaves a
 * small bias (151 for 150 rad/s with wc 5 rad/s in the test). */
typedef struct {
    float rs, ls_sigma, lr, lm, tr, ts, wc;
    mc_pi_f32_t pi;
    f32_2ph_t psi_v, psi_i, psi_s;
    float w;
} mc_acim_mras_f32_t;
float mc_acim_mras_f32(mc_acim_mras_f32_t *o, const f32_2ph_t *u, const f32_2ph_t *i);

/* V/f profile: voltage = boost + (vrated - boost) f / frated, limited to
 * vmax (f in any unit, |f| used) */
float mc_vf_f32(float f, float boost, float vrated, float frated, float vmax);

/* encoder speed by the M/T method: dcount edges in dt seconds (the time
 * between the first and the last edge), ppr pulses per revolution:
 * mechanical rad/s */
float mc_enc_speed_f32(int16_t dcount, float dt, float ppr);

/* Luenberger speed and load torque observer: from the measured position
 * (rad, unwrapped by the caller) and the motor torque te: J dw/dt = te -
 * tl; on the position error e: th' = w + l1 e, w' = (te - tl) / J + l2 e,
 * tl' = -l3 e. Three poles at -p: l1 = 3 p, l2 = 3 p^2, l3 = J p^3. */
typedef struct {
    float j, ts, l1, l2, l3;
    float th, w, tl;
} mc_luen_f32_t;
float mc_luen_f32(mc_luen_f32_t *o, float th_meas, float te);

/* PMSM torque 1.5 p (psi iq + (ld - lq) id iq) and the MTPV id for a
 * voltage limit: the d current that maximises torque per volt at speed w,
 * id = -(psi lq ... ) see the C (IPM: ld < lq; SPM: id = -psi/ld) */
float mc_torque_f32(const f32_dq_t *i, float p, float psi, float ld, float lq);
float mc_mtpv_id_f32(float psi, float ld, float lq, float vmax, float w);
#endif
