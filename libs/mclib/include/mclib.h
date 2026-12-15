/* dsp56800ex motor control library: motor control: current sensing, dead-
 * time compensation, observers, position and speed sensors, start-up,
 * field weakening, parameter identification, protection and drive
 * features, in fixed point, as portable C and as 56800EX assembly (the
 * _asm functions), bit-exact with each other. Formats and conventions: see
 * dsp.h. */
#ifndef MCLIB_H
#define MCLIB_H
#include "dsp.h"

/* Vector space decomposition for an asymmetrical six-phase machine (two
 * three-phase windings 30 degrees apart, as in redundant EPS and
 * multiphase drives): in = {a1, b1, c1, a2, b2, c2}, out = {alpha, beta,
 * x, y, z1, z2}, amplitude invariant (the 1/3 transform). alpha-beta
 * carries the torque (fundamental, 11th, 13th ...), x-y the 5th and 7th
 * harmonics and the unbalance between the windings, z1, z2 each
 * winding's zero sequence:
 *   alpha = (a1 - b1/2 - c1/2 + r a2 - r b2) / 3,     r = sqrt 3 / 2,
 *   beta  = (r b1 - r c1 + a2/2 + b2/2 - c2) / 3,
 *   x     = (a1 - b1/2 - c1/2 - r a2 + r b2) / 3,
 *   y     = (-r b1 + r c1 + a2/2 + b2/2 - c2) / 3,
 *   z1 = (a1 + b1 + c1) / 3,  z2 = (a2 + b2 + c2) / 3,
 * with Q15 coefficients 1/3 = 10923, 1/6 = 5461, sqrt 3 / 6 = 9459: each
 * output is sat16(sat32(2 S) >> 16) of S = sum c x (one MAC chain). The
 * inverse gives the six phases back:
 *   a1 = alpha + x + z1,  c2 = -beta - y + z2,
 *   b1 = -alpha/2 + r beta - x/2 - r y + z1,  c1 = -alpha/2 - r beta
 *   - x/2 + r y + z1,  a2 = r alpha + beta/2 - r x + y/2 + z2,
 *   b2 = -r alpha + beta/2 + r x + y/2 + z2   (r = 28378, halves exact). */
void mc_vsd6(const frac16 *in, frac16 *out);
void mc_vsd6_asm(const frac16 *in, frac16 *out);
void mc_vsd6_inv(const frac16 *in, frac16 *out);
void mc_vsd6_inv_asm(const frac16 *in, frac16 *out);

/* Phase voltages from the duty cycles (TI PHASE_VOLTAGE_CALC, NXP/ST
 * observers' voltage input): duties 0 .. 32767, udc Q15; out alpha-beta
 * in the scale of udc:
 *   u = sat((21845 da - 10923 db - 10923 dc) >> 15)     (2 da - db - dc) / 3
 *   v = sat((18919 db - 18919 dc) >> 15)                 (db - dc) / sqrt3
 *   alpha = (u udc) >> 15, beta = (v udc) >> 15
 * The inverse of dsp_svm_ovm (its alpha-beta are in units of Udc). */
void mc_phvolt(const dsp_3ph_t *duty, frac16 udc, dsp_2ph_t *out);
void mc_phvolt_asm(const dsp_3ph_t *duty, frac16 udc, dsp_2ph_t *out);

/* DC-bus current from the duty cycles and phase currents (TI and ST motor
 * kits' input power estimate without a DC-link shunt; NXP's DC-bus
 * current reconstruction): the switch-cycle average of the inverter's
 * input current is da ia + db ib + dc ic, so
 *   idc = sat16(floor((da ia + db ib + dc ic) / 2^15)),
 * duties 0 .. 32767 (as from dsp_svm), currents Q15. idc udc is the
 * inverter input power; for sinusoidal currents and duties centred on
 * 50 % the common-mode part drops out (ia + ib + ic = 0). */
frac16 mc_idc(const dsp_3ph_t *duty, const dsp_3ph_t *i);
frac16 mc_idc_asm(const dsp_3ph_t *duty, const dsp_3ph_t *i);

/* Direct torque control vector selection (Takahashi DTC; TI and ST DTC
 * application notes, NXP DTC for induction motors): hysteresis on the
 * stator flux and torque errors, the flux sector and the switching table.
 *   sf: 1 when ef > hf, 0 when ef < -hf, else kept       (flux up / down),
 *   st: 1 when et > ht, -1 when et < -ht; inside the band 1 -> 0 when
 *       et < 0 and -1 -> 0 when et > 0, else kept,
 *   sector of psi, 60 degrees centred on 0, 60, .. 300 degrees (0 .. 5):
 *       m = floor(28378 beta / 2^15), h = alpha >> 1, g2 = m - h,
 *       g3 = -m - h; alpha >= 0: g2 > 0 -> 1, g3 > 0 -> 5, else 0;
 *       alpha < 0: g3 > 0 ? (g2 > 0 ? 3 : 4) : 2,
 *   sv: active vector V1 .. V6 at (sv - 1) 60 degrees,
 *       sector + (st > 0 ? 2 - sf : 4 + sf), mod 6, + 1, when st != 0;
 *       st = 0: zero vector with one leg change from the last vector
 *       (V1, V3, V5 -> 0, V2, V4, V6 -> 7; 0 and 7 kept).
 * Returns the leg states of sv (bit 0 a, bit 1 b, bit 2 c; V1 = a high).
 * ef = psi_ref - |psi|, et = T_ref - T from the caller's estimator.
 * hf, ht >= 0. Word offsets: 0 hf, 1 ht, 2 sf, 3 st, 4 sv, 5 sector. */
typedef struct {
    frac16 hf, ht;
    int16_t sf, st, sv, sector;
} mc_dtcv_t;
int16_t mc_dtcv(mc_dtcv_t *c, const dsp_2ph_t *psi, frac16 ef, frac16 et);
int16_t mc_dtcv_asm(mc_dtcv_t *c, const dsp_2ph_t *psi, frac16 ef, frac16 et);

/* Random zero-vector PWM (random zero-vector distribution, RZVD; random
 * PWM in the Infineon / TI / ST drive notes for acoustic noise and EMI):
 * the common offset of the three duties is drawn at random each period,
 * which leaves the line-to-line volt-seconds alone but spreads the
 * common-mode voltage harmonics at 3, 5, 7 fs (with centre-aligned PWM
 * the line at fs itself barely changes). kr sets how much
 * (0: zero vectors split evenly as in centred SVPWM, 32767: anywhere):
 *   x   = (uint16)(25173 x + 13849),  r = x >> 1,
 *   q   = 16384 + floor((r - 16384) kr / 2^15),
 *   m   = 32767 - (max d - min d)                 (zero-vector time),
 *   off = floor(q m / 2^15) - min d,   d += off   (all three phases),
 * returns off. Duties 0 .. 32767 (dsp_svm and friends). Word offsets:
 * 0 x (seed), 1 kr, 2 q. */
typedef struct {
    uint16_t x;
    frac16 kr, q;
} mc_rzpwm_t;
frac16 mc_rzpwm(mc_rzpwm_t *c, dsp_3ph_t *d);
frac16 mc_rzpwm_asm(mc_rzpwm_t *c, dsp_3ph_t *d);

/* ---- three-shunt current reconstruction (ST MC SDK, NXP 3-shunt) ---- */
/* The phase with the highest duty has the shortest low-side on-time, so
 * its shunt sample is the least reliable: rebuild it from the other two
 * (ia + ib + ic = 0). out = meas with out[m] = sat(-(sum of the other
 * two)), m the phase with the highest duty (the first of equal ones, in
 * the order a, b, c). */
void mc_cur3sh(const dsp_3ph_t *meas, const dsp_3ph_t *duty, dsp_3ph_t *out);
void mc_cur3sh_asm(const dsp_3ph_t *meas, const dsp_3ph_t *duty, dsp_3ph_t *out);

/* Current-sensor offset calibration (ST MC SDK's current reading
 * calibration, NXP's and TI's offset routines): with the PWM off, average
 * 2^sh raw readings of each phase, check the offsets, then subtract them
 * from every reading. Per call, while st is 0:
 *   sum_x += raw_x,  cnt += 1; when cnt >= 2^sh:
 *     off_x = (int16) ((sum_x + (2^sh >> 1)) >> sh)   (rounded mean)
 *     st = 1, or 2 if any |off_x| > omax (a sensor or its reference is
 *     broken: keep the PWM off)
 * then out_x = st ? sat(raw_x - off_x) : 0. Start with st, cnt and the
 * sums at 0 (also to recalibrate). sh 0..14, omax 0..32767. Returns st.
 * Word offsets: 0 sh, 1 omax, 2 st, 3 cnt, 4..6 off, 7 pad, 8 sum_a,
 * 10 sum_b, 12 sum_c (longs). */
typedef struct {
    int16_t sh;
    frac16 omax;
    int16_t st, cnt;
    frac16 off[3];
    int16_t pad;
    int32_t sum[3];
} mc_ofs_t;
int16_t mc_ofs(mc_ofs_t *o, const dsp_3ph_t *raw, dsp_3ph_t *out);
int16_t mc_ofs_asm(mc_ofs_t *o, const dsp_3ph_t *raw, dsp_3ph_t *out);

/* ---- single-shunt current sensing (ST MC SDK, NXP, TI single shunt) ---- */
/* Centre-aligned PWM with signed edges as in the eFlexPWM (counter from
 * -32768 to 32767, centre at 0): phase k is high from rise[k] = -d[k] to
 * fall[k] = d[k] (duty 0..32767). In the first half the DC-link shunt
 * carries +i[hi] while only the phase with the highest duty is on, then
 * -i[lo] until the lowest one switches on. hi = first index of the
 * largest duty, lo = last index of the smallest, mid the other one. A
 * window shorter than tmin is widened by shifting a pulse (its width
 * stays): sh = tmin - (d[hi] - d[mid]) > 0: rise[hi] = sat(-d[hi] - sh),
 * fall[hi] = rise[hi] + 2 d[hi]; sl = tmin - (d[mid] - d[lo]) > 0:
 * fall[lo] = sat(d[lo] + sl), rise[lo] = fall[lo] - 2 d[lo]. ADC
 * triggers toff before each window ends: t1 = sat(-d[mid] - toff),
 * t2 = sat(rise[lo] - toff). ok = 1 if both windows, as the edges
 * stand, are at least tmin long:
 *   min(rise[mid], fall[hi]) - rise[hi] >= tmin and
 *   min(rise[lo], fall[mid], fall[hi]) - rise[mid] >= tmin,
 * else 0 (pulses too short or at the period end: keep the previous
 * currents). tmin, toff >= 0. Word offsets: 0 rise[3], 3 fall[3], 6 t1,
 * 7 t2, 8 imax (hi), 9 imin (lo), 10 ok. */
typedef struct {
    frac16 rise[3], fall[3];
    frac16 t1, t2;
    int16_t imax, imin, ok;
} mc_1sh_t;
void mc_1sh_pwm(const dsp_3ph_t *duty, frac16 tmin, frac16 toff, mc_1sh_t *o);
void mc_1sh_pwm_asm(const dsp_3ph_t *duty, frac16 tmin, frac16 toff, mc_1sh_t *o);

/* The phase currents from the samples at t1 (s1 = i[imax]) and t2
 * (s2 = -i[imin]) of the period o was set up for: i[imax] = s1,
 * i[imin] = sat(-s2), the third = sat(s2 - s1). */
void mc_1sh_cur(const mc_1sh_t *o, frac16 s1, frac16 s2, dsp_3ph_t *i);
void mc_1sh_cur_asm(const mc_1sh_t *o, frac16 s1, frac16 s2, dsp_3ph_t *i);

/* ---- dead-time compensation (ST / NXP / Microchip) ---- */
/* Each phase's duty gains the dead-time voltage loss in the direction of
 * its current, with a linear zone around zero current against chatter:
 *   comp = clamp(floor(kz i 2^zsh / 2^15), -vdt, vdt)
 *   duty = clip(duty + comp, 0, 32767)
 * vdt = dead time / PWM period in duty units (0..32767), zsh 0..4. */
typedef struct {
    frac16 vdt, kz;
    int16_t zsh;
} mc_dtc_t;
void mc_deadtime(const mc_dtc_t *c, const dsp_3ph_t *i, dsp_3ph_t *duty);
void mc_deadtime_asm(const mc_dtc_t *c, const dsp_3ph_t *i, dsp_3ph_t *duty);

/* Cogging torque compensation by angle (ST / Infineon / TI servo examples,
 * angle-based repetitive control): a table of 2^n bins over one turn
 * (theta 0..65535) holds the feedforward torque; each call first learns
 * the bin theta falls in from e (the speed controller's output, which
 * carries what the table does not cancel yet), then returns the table
 * interpolated between that bin and the next (wrapping):
 *   i = theta >> (16 - n) (0 for n = 0), i1 = (i + 1) mod 2^n,
 *   f = (theta << n) mod 2^16,
 *   tab[i] = sat16(tab[i] + floor(2 g e / 2^16)),
 *   y = tab[i] + floor((tab[i1] - tab[i]) f / 2^16).
 * g = 0 freezes the table. n 0..15, g 0..32767. Word offsets: 0 n, 1 g,
 * 2 tab (long, a byte address). */
typedef struct {
    int16_t n;
    frac16 g;
    frac16 *tab;
} mc_cog_t;
frac16 mc_cog(const mc_cog_t *c, uint16_t theta, frac16 e);
frac16 mc_cog_asm(const mc_cog_t *c, uint16_t theta, frac16 e);

/* Mechanical feedforward for a speed or position servo (TI
 * InstaSPIN-MOTION inertia and friction feedforward, ST / Infineon servo
 * examples): the torque the reference speed w needs, so the speed
 * controller only corrects the remaining error:
 *   dw = sat16(w - wprev), wprev = w,
 *   tj = floor(kj dw / 2^shj)        inertia, gain kj / 2^shj = J / Ts,
 *   tb = floor(kb w / 2^15)          viscous friction B,
 *   z  = clamp(floor(kz w / 2^shz), -32767, 32767),
 *   tf = floor(tc z / 2^15)          Coulomb friction, linear within
 *                                    |w| < 2^(15+shz) / kz (no chatter),
 * returns sat16(tj + tb + tf). shj, shz 0 .. 15; feed it the reference
 * (e.g. from dsp_scurve), not the measured speed. Word offsets: 0 kj,
 * 1 shj, 2 kb, 3 tc, 4 kz, 5 shz, 6 wprev. */
typedef struct {
    frac16 kj;
    int16_t shj;
    frac16 kb, tc, kz;
    int16_t shz;
    frac16 wprev;
} mc_mff_t;
frac16 mc_mff(mc_mff_t *f, frac16 w);
frac16 mc_mff_asm(mc_mff_t *f, frac16 w);

/* Input shaper (ZV / ZVD command shaping for servo drives, as in TI's and
 * ST's servo references and the drive vendors' vibration suppression):
 * the command is split into impulses half a damped period of the load's
 * resonance apart, which cancel the residual vibration,
 *   x1 = x[n - d], x2 = x[n - 2d]       (buf, 2d words, circular),
 *   y  = sat16(floor((2 a0 x + 2 a1 x1 + 2 a2 x2) / 2^16)),
 * with K = exp(-zeta pi / sqrt(1 - zeta^2)): ZV a0 = 1 / (1 + K),
 * a1 = K / (1 + K), a2 = 0; ZVD a0 = 1 / (1 + K)^2, a1 = 2K / (1 + K)^2,
 * a2 = K^2 / (1 + K)^2 (more robust to frequency error, twice the delay).
 * d = pi / (wd Ts), 1 .. 16383. The caller clears buf and idx. Word
 * offsets: 0 a0, 1 a1, 2 a2, 3 d, 4 idx. */
typedef struct {
    frac16 a0, a1, a2;
    int16_t d, idx;
} mc_zvd_t;
frac16 mc_zvd(mc_zvd_t *c, frac16 *buf, frac16 x);
frac16 mc_zvd_asm(mc_zvd_t *c, frac16 *buf, frac16 x);

/* V/f profile for scalar (volts per hertz) control of an induction motor
 * (TI's VHZ_PROF, Microchip's and NXP's ACIM scalar control): with
 * af = |f| (saturated),
 *   V = vmin                                    for af <= flo (boost),
 *       min(vmax, vmin + floor((af - flo) slope 2^sh / 2^15))  between,
 *       vmax                                    for af >= fhi,
 * returned, and the stator angle advances by floor(kth f / 2^15) (wraps).
 * Needs 0 <= flo < fhi; slope 2^sh = (vmax - vmin) / (fhi - flo) with sh
 * 0..3. Word offsets: 0 flo, 1 fhi, 2 vmin, 3 vmax, 4 slope, 5 sh, 6 kth,
 * 7 theta. */
typedef struct {
    frac16 flo, fhi, vmin, vmax, slope;
    int16_t sh;
    frac16 kth, theta;
} mc_vhz_t;
frac16 mc_vhz(mc_vhz_t *c, frac16 f);
frac16 mc_vhz_asm(mc_vhz_t *c, frac16 f);

/* V/f compensations of scalar drives (slip compensation, IR boost and
 * the current-limit "stall prevention" of VFDs; TI's ACI V/Hz and
 * Microchip's scalar ACIM notes). fref >= 0 is the commanded frequency
 * (the caller swaps phases for reverse), iact the active current (the
 * current along the voltage vector), imag the current magnitude:
 *   ilf  = ilf + ((iact 2^16 - ilf) >> sh),  ia = ilf >> 16  (filtered),
 *   fred = clamp(fred + 2 ki sat16(imag - ilim), 0, 2^31 - 1)
 *          (frequency taken back while the current is over ilim, given
 *          back below it),
 *   f    = max(0, sat16(floor((fref 2^16 + 2 ks ia - fred) / 2^16)))
 *          (the slip ks ia added, the reduction taken off),
 *   dv   = sat16(floor(2 kir ia / 2^16))  (add to the V/f voltage).
 * Returns f (for mc_vhz). Word offsets: 0 ilf (long), 2 fred (long),
 * 4 sh, 5 ks, 6 kir, 7 ilim, 8 ki, 9 dv. */
typedef struct {
    frac32 ilf, fred;
    int16_t sh;
    frac16 ks, kir, ilim, ki, dv;
} mc_vfcomp_t;
frac16 mc_vfcomp(mc_vfcomp_t *c, frac16 fref, frac16 iact, frac16 imag);
frac16 mc_vfcomp_asm(mc_vfcomp_t *c, frac16 fref, frac16 iact, frac16 imag);

/* Kinetic buffering through a mains loss (the KEB / power-loss
 * ride-through of VFDs: the load's kinetic energy holds the DC bus up):
 * when the bus falls below von the speed reference is taken down by a
 * PI on the bus voltage, so the motor regenerates just enough to hold
 * vset; when the bus is back above voff the normal reference returns.
 * wref >= 0 is the normal speed reference:
 *   not active: vdc < von: act = 1, integ = 0, w = wref (go on below);
 *       else w = wref, return w;
 *   active: vdc > voff: act = 0, w = wref, return w;
 *   e = sat16(vset - vdc),
 *   integ = clamp(integ + 2 ki e, 0, 2^31 - 1),
 *   dw = clamp(integ + 2 kp e, 0, 2^31 - 1) >> 16  (the speed step),
 *   w = max(0, w - dw).  Returns w.
 * von < vset < voff. Word offsets: 0 integ (long), 2 von, 3 voff,
 * 4 vset, 5 kp, 6 ki, 7 act, 8 w. */
typedef struct {
    frac32 integ;
    frac16 von, voff, vset, kp, ki;
    int16_t act;
    frac16 w;
} mc_keb_t;
frac16 mc_keb(mc_keb_t *c, frac16 wref, frac16 vdc);
frac16 mc_keb_asm(mc_keb_t *c, frac16 wref, frac16 vdc);

/* Open-loop start-up (ST MC SDK RevUp, NXP open-loop start, TI RMPCNTL +
 * RAMPGEN): the speed ramps toward wtarget by acc per sample, the angle
 * integrates it. Q31 speed and angle (upper words: Q15 angle per sample,
 * Q15 angle), so slow ramps keep their resolution. With W = wtarget 2^16:
 *   w < W: w = min(w + acc, W), else w = max(w - acc, W)
 *   theta += w (wrapping); returns the upper word of theta.
 * acc >= 0. Word offsets: 0 w (long), 2 theta (long), 4 acc (long),
 * 6 wtarget. */
typedef struct {
    frac32 w, theta, acc;
    frac16 wtarget;
} mc_revup_t;
frac16 mc_revup(mc_revup_t *r);
frac16 mc_revup_asm(mc_revup_t *r);

/* Angle merging from open loop to an observer (TI InstaSPIN / ST
 * "transition", NXP blending): out = a + floor(lam d / 2^15), d = b - a
 * wrapped to the shorter way round, lam 0..32767 ramped from 0 (a, the
 * open-loop angle) up (b, the observer; 32767 stays within 1 LSB of b). */
frac16 mc_amerge(frac16 a, frac16 b, frac16 lam);
frac16 mc_amerge_asm(frac16 a, frac16 b, frac16 lam);

/* Speed from an angle (TI SPEED_FR, encoder / observer angle): the wrapped
 * angle difference per call, averaged as in dsp_ema (Q31 accumulator,
 * 2^sh samples), returned scaled by 2^gsh (gsh 0..4) and saturated: with
 * w_max the angle step at full speed, choose gsh so that w_max 2^gsh is
 * near 1.0. Word offsets: 0 acc (long), 2 prev, 3 sh, 4 gsh. */
typedef struct {
    frac32 acc;
    frac16 prev;
    int16_t sh, gsh;
} mc_speed_t;
frac16 mc_speed(mc_speed_t *s, frac16 theta);
frac16 mc_speed_asm(mc_speed_t *s, frac16 theta);

/* PMSM dq decoupling (cross-coupling feed-forward, as in TI's and NXP's
 * FOC): with wL = floor(w L / 2^15),
 *   ud = sat(ud - wLq iq),  uq = sat(uq + wLd id + w psi).
 * u holds the current controllers' outputs and is replaced. Scale ld, lq
 * and psi so that w L i and w psi are in voltage units (Q15). Word offsets:
 * 0 ld, 1 lq, 2 psi, 3 w, 4 id, 5 iq (the caller updates w and i). */
typedef struct {
    frac16 ld, lq, psi, w;
    dsp_dq_t i;
} mc_decoup_t;
void mc_decouple(const mc_decoup_t *k, dsp_dq_t *u);
void mc_decouple_asm(const mc_decoup_t *k, dsp_dq_t *u);

/* Field weakening (AMCLIB_FW, TI / ST flux weakening): a PI controller on
 * the voltage margin gives the d-axis current reference,
 *   |u| = dsp_sqrt(min(2 (ud^2 + uq^2), 2^31 - 1))  (Q15),
 *   id_ref = PI(sat(ulim - |u|)),
 * with the PI's limits set to [id_min, 0]: id_ref stays 0 while |u| is
 * below ulim and goes negative as the voltage reaches it. Word offsets:
 * 0 pi (dsp_pi_t), 8 ulim. */
typedef struct {
    dsp_pi_t pi;
    frac16 ulim;
} mc_fw_t;
frac16 mc_fw(mc_fw_t *f, const dsp_dq_t *u);
frac16 mc_fw_asm(mc_fw_t *f, const dsp_dq_t *u);

/* MTPA for an interior PMSM (maximum torque per ampere; TI / ST / NXP
 * MTPA): with dL = Lq - Ld > 0 the optimum satisfies
 * dL id^2 - psi id - dL iq^2 = 0, i.e. id = k - sqrt(k^2 + iq^2) with
 * k = psi / (2 dL) in the current scale (computed once). Here
 *   id = sat(k - dsp_sqrt(min(2 (k^2 + iq^2), 2^31 - 1))),
 * valid while k^2 + iq^2 < 1. */
frac16 mc_mtpa(frac16 k, frac16 iq);
frac16 mc_mtpa_asm(frac16 k, frac16 iq);

/* Feedforward field weakening (Microchip AN1292, ST MC SDK feed-forward
 * flux weakening): the d current that puts the steady-state voltage of a
 * PMSM on the limit vmax at speed w,
 *   id = (sqrt((vmax / w)^2 - (lq iq)^2) - psi) / ld,
 * clamped to [idmin, 0]. With every step floored:
 *   r  = min(|dsp_div(vmax, w)|, 32767)       flux the voltage allows,
 *   lt = floor(2 lq iq / 2^16),
 *   sq = dsp_sqrt(2 r^2 - 2 lt^2)              (0 when negative),
 *   v  = 2 kd sat16(sq - psi), doubled sh times (saturating),
 *   id = clamp(v >> 16, idmin, 0),
 * kd 2^sh = 2^15 / ld (ld, lq, psi so that w L i and w psi are voltages,
 * as for mc_decouple). Below base speed r > psi and id = 0. Resistance is
 * neglected: leave margin in vmax, or trim id with mc_fw. Returns id.
 * Word offsets: 0 vmax, 1 psi, 2 lq, 3 kd, 4 sh, 5 idmin, 6 r, 7 id. */
typedef struct {
    frac16 vmax, psi, lq, kd;
    int16_t sh;
    frac16 idmin, r, id;
} mc_fwff_t;
frac16 mc_fwff(mc_fwff_t *f, frac16 w, frac16 iq);
frac16 mc_fwff_asm(mc_fwff_t *f, frac16 w, frac16 iq);

/* Maximum torque per volt (MTPV) for an IPM in deep field weakening (the
 * MTPV limit of ST's MC SDK and of Infineon's and TI's flux-weakening
 * designs): at speed w the flux magnitude is limited to f = vmax / w, and
 * the torque on that circle peaks at the d flux
 *   psid = (psi - sqrt(psi^2 + 8 k^2 f^2)) / (4 k)
 *        = -2 k f^2 / (psi + sqrt(psi^2 + 8 k^2 f^2)),   k = 1 - ld / lq
 * (0 for an SPM, k = 0: there id = -psi / ld). The second form, scaled by
 * 1/4, has no division by k and nothing above 1. With every step floored:
 *   f    = min(|dsp_div(vmax, w)|, 32767),
 *   kf   = floor(2 k f / 2^16),
 *   h    = dsp_sqrt(floor(psi^2 / 8) + kf^2),
 *   psid = -dsp_div(floor(kf f / 2^16), (psi >> 2) + h),
 *   psiq = dsp_sqrt(2 (f^2 - psid^2)),
 *   id   = clamp(g(kd, sat16(psid - psi)), idmin, 0),
 *   iqmax = g(kq, psiq),
 * g(a, x) = (2 a x doubled sh times, saturating) >> 16, as in mc_fwff:
 * kd 2^sh = 2^15 / ld, kq 2^sh = 2^15 / lq. Beyond the MTPV speed the
 * reference should follow id with |iq| <= iqmax; more q current only
 * costs torque. psi, k >= 0. Returns id. Word offsets: 0 vmax, 1 psi,
 * 2 k, 3 kd, 4 kq, 5 sh, 6 idmin, 7 f, 8 psid, 9 psiq, 10 iqmax, 11 id. */
typedef struct {
    frac16 vmax, psi, k, kd, kq;
    int16_t sh;
    frac16 idmin, f, psid, psiq, iqmax, id;
} mc_mtpv_t;
frac16 mc_mtpv(mc_mtpv_t *m, frac16 w);
frac16 mc_mtpv_asm(mc_mtpv_t *m, frac16 w);

/* PMSM electromagnetic torque estimate (ST MC SDK, TI FOC torque
 * estimation): Te = 3/2 p (psi + (Ld - Lq) id) iq. With psi and
 * dl = Ld - Lq scaled together (dl < 0 for an interior PMSM),
 *   f  = sat(psi + floor(dl id / 2^15)),
 *   Te = sat(floor(f iq 2^sh / 2^15)),  sh 0..3,
 * so the caller folds 3/2 p and the torque scale into psi, dl and sh.
 * Word offsets: 0 psi, 1 dl, 2 sh. */
typedef struct {
    frac16 psi, dl;
    int16_t sh;
} mc_torque_t;
frac16 mc_torque(const mc_torque_t *k, const dsp_dq_t *i);
frac16 mc_torque_asm(const mc_torque_t *k, const dsp_dq_t *i);

/* Electrical power limit on the torque current (input power limiting of
 * battery-, PFC- or solar-fed drives; regenerative power limiting so the
 * DC link doesn't overcharge): with a = vd id, s = a + vq iq (the dq
 * power, 2/3 of the inverter output power in Q30),
 *   p = sat16(floor(s / 2^15)),
 *   vq = 0 or -pgen 2^15 <= s <= pmot 2^15: iq unchanged,
 *   s > pmot 2^15:  lim = pmot,  bound upper when vq > 0, lower when vq < 0,
 *   s < -pgen 2^15: lim = -pgen, bound lower when vq > 0, upper when vq < 0,
 *   num = sat16(floor((lim 2^15 - a) / 2^15)), q = dsp_div(num, vq),
 *   returns min(iq, q) for an upper bound, max(iq, q) for a lower one.
 * q is the iq at which the power reaches lim with the present voltages,
 * within the 1 LSB truncations of num and q. pmot, pgen >= 0 (pgen = 0
 * forbids regeneration). Word offsets: 0 pmot, 1 pgen, 2 p. */
typedef struct {
    frac16 pmot, pgen;
    frac16 p;
} mc_plim_t;
frac16 mc_plim(mc_plim_t *l, const dsp_dq_t *v, frac16 id, frac16 iq);
frac16 mc_plim_asm(mc_plim_t *l, const dsp_dq_t *v, frac16 id, frac16 iq);

/* Direct torque control, switching table (Takahashi; Infineon's and
 * ABB's DTC): no current loop and no modulator, each sample picks one of
 * the eight inverter states from a two-level flux comparator, a
 * three-level torque comparator and the sector of the stator flux. Per
 * call with the stator flux pa, pb (mc_flux) and the torque error et:
 *   m = pa^2 + pb^2, hi = min(psir + hf, 32767), lo = max(psir - hf, 0),
 *   m > hi^2: cf = 0;  m < lo^2: cf = 1      (else unchanged),
 *   et > ht: ct = 1;  et < -ht: ct = -1;
 *   else ct = 1 and et <= 0, or ct = -1 and et >= 0: ct = 0,
 *   sector s of the flux, s 0..5 centred on 0, 60, .. 300 degrees, with
 *   u = 56756 pb, p = 32768 pa (u vs p is sqrt(3) pb vs pa):
 *     u >= p: pa > 0: 1, u > -p: 2, else 3,
 *     u < p:  pa < 0: 4, u < -p: 5, else 0,
 *   ct != 0: v = (s + o) mod 6 + 1, o = 1 (cf 1, ct 1), 5 (cf 1, ct -1),
 *            2 (cf 0, ct 1), 4 (cf 0, ct -1)   (V1 at 0 degrees, V2 at 60),
 *   ct = 0:  the zero vector one switch away: V0 after V1, V3, V5, V7
 *            after V2, V4, V6, unchanged after V0 or V7,
 *   sw = switch states of v: bit 0 phase a, bit 1 b, bit 2 c.
 * Returns v (0..7). psir, hf, ht >= 0; start with cf = ct = v = 0.
 * Word offsets: 0 psir, 1 hf, 2 ht, 3 cf, 4 ct, 5 v, 6 sw. */
typedef struct {
    frac16 psir, hf, ht;
    int16_t cf, ct, v, sw;
} mc_dtq_t;
int16_t mc_dtq(mc_dtq_t *d, frac16 pa, frac16 pb, frac16 et);
int16_t mc_dtq_asm(mc_dtq_t *d, frac16 pa, frac16 pb, frac16 et);

/* ---- BEMF observer in the estimated dq frame (AMCLIB_PMSMBemfObsrvDQ,
 * TI/ST sensorless FOC) ---- */
/* A current model of the motor runs beside it; PI controllers on the
 * current error (estimate - measured) give the back-EMF estimate e:
 *   e.d = PI_d(iest.d - i.d),  e.q = PI_q(iest.q - i.q)
 *   wk = floor(w kw / 2^15)
 *   iest.d = sat(ki iest.d + ku (u.d - e.d) + wk iest.q)
 *   iest.q = sat(ki iest.q + ku (u.q - e.q) - wk iest.d)
 * with ki = 1 - R Ts / L, ku = Ts / L (in the current and voltage
 * scales), kw w = electrical angle per sample (L = Ld = Lq). Returns the
 * angle error atan2(-e.d, e.q) (Q15, 1.0 = pi): the angle the estimated
 * frame is ahead of the rotor, negated. The caller sets w, i and u (the
 * voltage applied in this period) before each call. Word offsets: 0 pid,
 * 8 piq (dsp_pi_t), 16 ki, 17 ku, 18 kw, 19 w, 20 i, 22 u, 24 iest, 26 e. */
typedef struct {
    dsp_pi_t pid, piq;
    frac16 ki, ku, kw, w;
    dsp_dq_t i, u, iest, e;
} mc_bemfdq_t;
frac16 mc_bemfdq(mc_bemfdq_t *o);
frac16 mc_bemfdq_asm(mc_bemfdq_t *o);

/* ---- sliding-mode observer in alpha-beta (TI SMOPOS) ---- */
/* Per axis, with the same current model as mc_bemfdq:
 *   err  = sat(iest - i)
 *   z    = clamp(floor(kz err 2^zsh / 2^15), -kslide, kslide)
 *          (the sliding control: sign() with a linear zone)
 *   iest = sat(f iest + g (v - e - z))
 *   e    = sat(e + kslf (z - e))            (BEMF = low-passed z)
 * f = 1 - R Ts / L, g = Ts / L, zsh 0..4, kslide 0..32767 above the
 * largest BEMF. Since the model subtracts both e and z, e + z settles on
 * the BEMF with e = low-passed z: e is half the BEMF, lagging by the phase
 * of kslf / (1 + kslf - (1 - kslf) z^-1) at the electrical speed (the
 * caller compensates). Returns atan2(-e.alpha, e.beta), the rotor angle
 * minus that lag. The caller sets i and v. Word
 * offsets: 0 f, 1 g, 2 kz, 3 zsh, 4 kslide, 5 kslf, 6 i, 8 v, 10 iest,
 * 12 z, 14 e (each alpha, beta). */
typedef struct {
    frac16 f, g, kz;
    int16_t zsh;
    frac16 kslide, kslf;
    dsp_2ph_t i, v, iest, z, e;
} mc_smo_t;
frac16 mc_smo(mc_smo_t *o);
frac16 mc_smo_asm(mc_smo_t *o);

/* ---- flux observer, voltage model (AMCLIB / TI flux estimators) ---- */
/* Per axis (alpha, beta): the stator flux integrates v - R i, with a leak
 * of 2^-sh per sample against drift and offsets; the rotor flux is that
 * minus L i:
 *   u   = sat(round(v - r i / 2^15))           (rounded, half up: a
 *         truncation bias would be integrated 2^sh times)
 *   lam = lam - floor(lam / 2^sh) + 2 kt u      (Q31, wraps; kt = Ts)
 *   psi = sat(floor((lam - 2 l i) / 2^16))
 * Returns atan2(psi.beta, psi.alpha), the rotor flux angle. The leak
 * turns the integrator into a low pass at wc = 2^-sh rad per sample: at
 * an electrical speed of w rad per sample the angle leads by atan(wc / w)
 * (choose sh so wc << w). For an induction motor, l = sigma Ls gives
 * (Lm / Lr) times the rotor flux, so the same angle. The caller sets v
 * and i. Word offsets: 0 r, 1 l, 2 kt, 3 sh, 4 v, 6 i, 8 lam.alpha,
 * 10 lam.beta (longs), 12 psi. */
typedef struct {
    frac16 r, l, kt;
    int16_t sh;
    dsp_2ph_t v, i;
    frac32 lam_alpha, lam_beta;
    dsp_2ph_t psi;
} mc_flux_t;
frac16 mc_flux(mc_flux_t *o);
frac16 mc_flux_asm(mc_flux_t *o);

/* MRAS speed estimator for induction motors (NXP AMCLIB_ACIMSpeedMRAS,
 * Schauder): the reference model is the rotor flux psi from a voltage
 * model (mc_flux); the adjustable model is the current model in the
 * stationary frame, turning at the estimated speed w; a PI controller on
 * the cross product of the two fluxes drives w until they align:
 *   pa, pb  = lam >> 16                       (adjustable flux, old)
 *   err = sat16(floor(2 (psi.beta pa - psi.alpha pb) 2^sh / 2^16))
 *   integ = sat32(integ + 2 ki err)
 *   w   = sat16(floor((integ + 2 kp err) / 2^16))
 *   wpa = sat16(floor(2 w pa / 2^16)), wpb likewise
 *   lam.alpha = sat32(lam.alpha + 2 (km i.alpha - kr pa - kw wpb))
 *   lam.beta  = sat32(lam.beta  + 2 (km i.beta  - kr pb + kw wpa))
 *   p = lam >> 16                             (new)
 * with kr = Ts / Tr, km = kr Lm (scaled like psi), kw = Ts wb (w = 1.0 is
 * wb electrical rad/s). Needs 0 <= sh <= 2. Returns w. Word offsets:
 * 0 km, 1 kr, 2 kw, 3 kp, 4 ki, 5 sh, 6 psi, 8 i, 10 lam.alpha,
 * 12 lam.beta, 14 integ (longs), 16 p, 18 err, 19 w. */
typedef struct {
    frac16 km, kr, kw, kp, ki;
    int16_t sh;
    dsp_2ph_t psi, i;
    frac32 lam_alpha, lam_beta, integ;
    dsp_2ph_t p;
    frac16 err, w;
} mc_mras_t;
frac16 mc_mras(mc_mras_t *m);
frac16 mc_mras_asm(mc_mras_t *m);

/* Load torque observer (Luenberger speed and disturbance observer of the
 * speed loop; ST MC SDK, Microchip and TI drive examples): from the
 * measured speed w and the torque current iq, with the mechanical model
 * w' = kt iq - TL, it estimates a filtered speed wh and the load torque.
 * One step, with W and T Q31 states (W >> 16 is wh):
 *   e  = sat(w - (W >> 16))
 *   W  = sat32(W + 2 kt iq - T + 2 l1 e)
 *   T  = sat32(T - 2 l2 e)
 *   wh = W >> 16,  tl = sat(T >> (16 - sh))
 * kt = 2^15 Kt Ts / J in the speed and current scales (the speed change
 * per sample at iq 1.0); T is the load's speed change per sample, so
 * tl = T 2^(sh - 16) and the torque in current units is tl 2^(-sh) /
 * (kt / 2^15) (pick sh so tl stays in range). Both observer poles at
 * p: l1 = 65536 (1 - p), l2 = 32768 (1 - p)^2 (p 0.98: 1311, 13; l2 at
 * least 1 limits how slow; faster poles pass more speed noise into tl).
 * sh 0..15. Returns tl. Word offsets: 0 kt,
 * 1 l1, 2 l2, 3 sh, 4 wh, 5 tl, 6 W, 8 T (longs). */
typedef struct {
    frac16 kt, l1, l2;
    int16_t sh;
    frac16 wh, tl;
    frac32 W, T;
} mc_ltob_t;
frac16 mc_ltob(mc_ltob_t *o, frac16 w, frac16 iq);
frac16 mc_ltob_asm(mc_ltob_t *o, frac16 w, frac16 iq);

/* Online stator resistance estimate for a PMSM (ST MC SDK and Infineon
 * track Rs for winding temperature and for the flux observers): an LMS fit
 * of the steady-state d-axis voltage equation vd = rs id - w lq iq,
 *   wl  = floor(2 lq w / 2^16),  r = rs32 >> 16,
 *   vdh = sat16((2 r id - 2 wl iq) >> 16),  err = sat16(vd - vdh),
 *   g   = floor((2 err id + 2^15) / 2^16)   (rounded: a floor here
 *         would pull rs down by a constant),
 *   rs32 = max(sat32(rs32 + 2 mu g), 0).
 * Needs a d current (inject a small id, e.g. a slow square wave, when the
 * motor runs at id = 0); the error then shrinks by about mu id^2 of
 * itself per call (Q15 values, mu >= 0). vd is the commanded d voltage less the
 * inverter error, filtered like id and iq. The caller writes w each call.
 * Returns r. Word offsets: 0 lq, 1 mu, 2 w, 3 vdh, 4 err, 5 pad, 6 rs32. */
typedef struct {
    frac16 lq, mu, w, vdh, err;
    int16_t pad;
    frac32 rs32;
} mc_rse_t;
frac16 mc_rse(mc_rse_t *e, frac16 vd, frac16 id, frac16 iq);
frac16 mc_rse_asm(mc_rse_t *e, frac16 vd, frac16 id, frac16 iq);

/* Inductance identification (NXP motor parameter identification, ST
 * motor profiler, TI InstaSPIN Ls ID): returns a square-wave voltage +-u
 * (u 0..32767, +u first) of nh calls per half period (nh >= 1), and at
 * the end of each half period takes the current step d = i - iprev since
 * the last one. After nskip half periods (the offset settles) it sums |d|
 * over 2^sh more, then
 *   avg = min(sum >> sh, 32767),   l = dsp_div(cl, avg),   done = 1,
 * and returns 0 from then on. With the ripple a triangle of peak to peak
 * u Ts nh / L (nh Ts << L / R), cl = u Ts nh scaled so that l reads L in
 * the units wanted (l saturates at 32767 for cl >= avg). sh 0..14,
 * nskip + 2^sh <= 32767; start with cnt, k, neg, iprev, done, sum = 0.
 * Word offsets: 0 u, 1 nh, 2 nskip, 3 sh, 4 cl, 5 cnt, 6 k, 7 neg,
 * 8 iprev, 9 l, 10 done, 12 sum (long). */
typedef struct {
    frac16 u;
    int16_t nh, nskip, sh;
    frac16 cl;
    int16_t cnt, k, neg;
    frac16 iprev, l;
    int16_t done, pad;
    int32_t sum;
} mc_lid_t;
frac16 mc_lid(mc_lid_t *m, frac16 i);
frac16 mc_lid_asm(mc_lid_t *m, frac16 i);

/* Stator resistance identification (NXP motor parameter identification,
 * TI InstaSPIN Rs ID): an integral current controller holds the current
 * at i1, then at i2; in each stage it waits nskip calls, then averages
 * the voltage it applies and the current over 2^sh calls, and the
 * difference cancels the inverter's constant voltage drop:
 *   e = sat16(iref - i),  v = clamp(v + 2 ki e, -vmax 2^16, vmax 2^16),
 *   vo = v >> 16 (returned), cnt += 1,
 *   cnt > nskip: sv += vo, si += i,
 *   cnt = nskip + 2^sh: va = sv >> sh, ia = si >> sh; stage 0 keeps them,
 *     stage 1: r = dsp_div(sat16(va - va0), sat16(ia - ia0)); st += 1,
 *     cnt, sv, si = 0,
 * and 0 is returned once st = 2 (from that call on). r is R in units of
 * the voltage over the current scale (|r| < 1). ki >= 0, vmax 0..32767,
 * sh 0..14, nskip + 2^sh <= 32767; start with st, cnt, v, sv, si = 0.
 * Word offsets: 0 i1, 1 i2, 2 ki, 3 vmax, 4 nskip, 5 sh, 6 st, 7 cnt,
 * 8 r, 9 va0, 10 ia0, 12 v, 14 sv, 16 si (longs). */
typedef struct {
    frac16 i1, i2, ki, vmax;
    int16_t nskip, sh, st, cnt;
    frac16 r, va0, ia0, pad;
    frac32 v;
    int32_t sv, si;
} mc_rid_t;
frac16 mc_rid(mc_rid_t *m, frac16 i);
frac16 mc_rid_asm(mc_rid_t *m, frac16 i);

/* Flux (back-EMF constant) identification (NXP motor parameter
 * identification Ke, TI InstaSPIN flux ID): with the motor turning at a
 * steady speed w, the back-EMF vector from the dq voltage equations
 *   tq = floor(2 w lq / 2^16),  td = floor(2 w ld / 2^16),
 *   ed = sat16(floor((vd 2^16 - 2 rs id + 2 tq iq) / 2^16)),
 *   eq = sat16(floor((vq 2^16 - 2 rs iq - 2 td id) / 2^16)),
 * is averaged after nskip calls over 2^sh calls (with w), and then
 *   mag = dsp_sqrt(min(2 (ad^2 + aq^2), 2^31 - 1)),
 *   psi = dsp_div(mag, min(|aw|, 32767)),   done = 1.
 * The magnitude makes psi independent of a constant angle error (open-
 * loop I/f running). Returns psi (0 until done, then held). rs, ld,
 * lq 0..32767 in the voltage over current (and speed) scales; sh 0..14,
 * nskip + 2^sh <= 32767; start with cnt, done, psi, sums = 0. Word
 * offsets: 0 rs, 1 ld, 2 lq, 3 nskip, 4 sh, 5 cnt, 6 done, 7 psi, 8 sd,
 * 10 sq, 12 sw (longs). */
typedef struct {
    frac16 rs, ld, lq;
    int16_t nskip, sh, cnt, done;
    frac16 psi;
    int32_t sd, sq, sw;
} mc_keid_t;
frac16 mc_keid(mc_keid_t *k, const dsp_dq_t *v, const dsp_dq_t *i, frac16 w);
frac16 mc_keid_asm(mc_keid_t *k, const dsp_dq_t *v, const dsp_dq_t *i, frac16 w);

/* Inverter dead-time voltage identification (NXP motor parameter
 * identification's transfer characteristic): an integral current
 * controller steps the DC current through np levels ir = -imax, -imax +
 * step, ..., records the voltage averaged over 2^sh calls after nskip at
 * each level, U(I), in tab[], and from the end points and rs gives the
 * dead-time voltage for mc_deadtime:
 *   e = sat16(ir - i),  v = clamp(v + 2 ki e, -vmax 2^16, vmax 2^16),
 *   vo = v >> 16 (returned), cnt += 1, cnt > nskip: sv += vo,
 *   cnt = nskip + 2^sh: tab[p] = sv >> sh, sv, cnt = 0, p += 1,
 *     ir += step; p = np: vdt = sat16(floor((tab[np-1] - tab[0]) / 2)
 *     - floor(2 rs imax / 2^16)), done = 1, and 0 from then on.
 * imax, rs, ki >= 0, vmax 0..32767, np >= 2, -imax + (np - 1) step must
 * fit 16 bits, sh 0..14, nskip + 2^sh <= 32767; start with ir = -imax,
 * p, cnt, done, v, sv = 0. Word offsets: 0 imax, 1 step, 2 ki, 3 vmax,
 * 4 nskip, 5 sh, 6 np, 7 p, 8 cnt, 9 done, 10 rs, 11 vdt, 12 ir, 14 v,
 * 16 sv, 18 tab (longs, tab a byte address). */
typedef struct {
    frac16 imax, step, ki, vmax;
    int16_t nskip, sh, np, p, cnt, done;
    frac16 rs, vdt, ir, pad;
    frac32 v;
    int32_t sv;
    frac16 *tab;
} mc_dtid_t;
frac16 mc_dtid(mc_dtid_t *m, frac16 i);
frac16 mc_dtid_asm(mc_dtid_t *m, frac16 i);

/* Catch spin (flying start) of a PMSM that is still turning: with the
 * inverter off, the phase voltages are the back-EMF (TI's InstaSPIN and
 * ST's MC SDK on-the-fly start). Per sample of the back-EMF in alpha-beta:
 *   th   = dsp_atan2(vb, va),  dth = th - th_prev (wraps),
 *   big  = va^2 + vb^2 >= emin^2,
 * and while st = 0:
 *   big:    cnt = min(max(cnt, 0) + 1, 32767);
 *           cnt = 2: w32 = dth 2^16;  cnt > 2: w32 += (dth 2^16 - w32) >> sh;
 *           cnt >= ncnt: st = 1 (spinning: start the controller at th + w
 *           with speed w = w32 >> 16, in pi per sample)
 *   else:   cnt = max(min(cnt, 0) - 1, -32767);
 *           cnt <= -ncnt: st = 2 (standstill: normal start)
 * st 1 and 2 hold until the caller clears st and cnt; th and dth follow
 * every call. sh 0..15, ncnt >= 2, emin >= 0. Returns st. Word offsets:
 * 0 emin, 1 sh, 2 ncnt, 3 st, 4 cnt, 5 th, 6 dth, 8 w32. */
typedef struct {
    frac16 emin;
    int16_t sh, ncnt, st, cnt;
    frac16 th, dth, pad;
    frac32 w32;
} mc_catch_t;
int16_t mc_catch(mc_catch_t *c, frac16 va, frac16 vb);
int16_t mc_catch_asm(mc_catch_t *c, frac16 va, frac16 vb);

/* Observer plausibility and stall detection (the reliability check of
 * ST's MC SDK sensorless observers, TI's motor stall detection): a
 * sensorless observer can report a speed while the rotor is locked or the
 * estimate has diverged; the back-EMF it sees then does not match the
 * speed. Per call with the estimated back-EMF ea, eb and speed w:
 *   |w| < wmin: nothing (too slow to judge),
 *   ax   = min(|floor(2 kemf w / 2^16)|, 32767)      expected amplitude,
 *   lo   = floor(2 klo ax / 2^16),
 *   hi   = min(ax + floor(2 khm ax / 2^16), 32767),
 *   bad  = ea^2 + eb^2 < lo^2  or  ea^2 + eb^2 > hi^2,
 *   bad:  cnt = min(cnt + 1, 32767), cnt >= nmax: fault = 1 (latched),
 *   else: cnt = max(cnt - 1, 0).
 * The amplitude must lie in [klo, 1 + khm] times the expected one; the
 * leaky counter tolerates short glitches. klo, khm >= 0. Returns fault.
 * Word offsets: 0 kemf, 1 klo, 2 khm, 3 wmin, 4 nmax, 5 cnt, 6 fault. */
typedef struct {
    frac16 kemf, klo, khm, wmin;
    int16_t nmax, cnt, fault;
} mc_stall_t;
int16_t mc_stall(mc_stall_t *s, frac16 ea, frac16 eb, frac16 w);
int16_t mc_stall_asm(mc_stall_t *s, frac16 ea, frac16 eb, frac16 w);

/* Open-phase detection (motor phase loss: broken wire, connector or a
 * switch that does not conduct; the phase-loss check of ST's and
 * Infineon's drive software): each phase's mean absolute current is
 * compared with the average of the three. Per call:
 *   for each phase x: ax = min(|i_x|, 32767),
 *     M_x += ((ax 2^16) - M_x) >> sh        (Q31 low-pass, floored;
 *                                            m_x = M_x >> 16)
 *   s = (m_a + m_b + m_c) >> 2
 *   s < imin: all counters 0 (too little current to judge)
 *   else thr = kr s >> 15, and for each phase: m_x < thr ->
 *     cnt_x = min(cnt_x + 1, 32767), fault |= 1 << x once cnt_x >= n;
 *     else cnt_x = 0
 * kr = 4 r / 3 for a phase whose mean is below r of the average (r 0.3:
 * 13107). The low-pass should span a few electrical periods
 * (2^sh samples). fault (bit 0 a, 1 b, 2 c) latches until the caller
 * clears it. sh 0..15, M_x in 0 .. 2^31 - 1 (start at 0). Returns
 * fault. Word offsets: 0 sh, 1 kr, 2 imin, 3 n, 4 fault, 5..7 cnt,
 * 8 Ma, 10 Mb, 12 Mc (longs). */
typedef struct {
    int16_t sh;
    frac16 kr, imin;
    int16_t n;
    uint16_t fault;
    int16_t cnt[3];
    frac32 M[3];
} mc_ophase_t;
uint16_t mc_ophase(mc_ophase_t *o, const dsp_3ph_t *i);
uint16_t mc_ophase_asm(mc_ophase_t *o, const dsp_3ph_t *i);

/* Initial rotor position detection by inductive saliency (IPD, the
 * standstill start of Microchip's and Infineon's sensorless PMSM
 * software): six short voltage pulses along 0, 60, .. 300 degrees, ip[k]
 * the peak current of pulse k. The current is largest along the d axis
 * (Ld < Lq: second harmonic over the pulse angle) and a little larger
 * still towards the north pole (saturation: first harmonic):
 *   p03 = ip0 + ip3, p14 = ip1 + ip4, p25 = ip2 + ip5, m.. the differences,
 *   c2 = 2 p03 - p14 - p25,  s2 = floor(28378 (p14 - p25) / 2^14),
 *   c1 = 2 m03 + m14 - m25,  s1 = floor(28378 (m14 + m25) / 2^14),
 *   ang(c, s): 0 if both 0; halve both (floor) while either is outside
 *        +-16383, double both while both are within +-8191; dsp_atan2(s, c),
 *   ta  = ang(c2, s2) >> 1             d axis (modulo pi),
 *   t1  = ang(c1, s1)                  polarity,
 *   d   = ta - t1 (wraps): d > 16384 or d < -16384: ta += pi (wraps).
 * Returns the electrical angle (Q15, 1.0 = pi). Any inputs; the scaling
 * keeps the full atan2 resolution for small saliencies. */
frac16 mc_ipd(const frac16 *ip);
frac16 mc_ipd_asm(const frac16 *ip);

/* Induction motor current model for indirect field orientation (TI
 * CUR_MOD, NXP AMCLIB ACIM rotor flux): magnetising current, slip and
 * the rotor-flux angle. Per call (id, iq: stator currents in the flux
 * frame; wr: rotor electrical speed, Q15 of pi per sample):
 *   imr += 2 kr id - 2 kr (imr >> 16)    Q31, kr = 2^15 Ts / Tr
 *   n = (kt iq) >> sh,  d = imr >> 16
 *   ws = 0 for d < 2, else sat(trunc(n / d)) (|n| >= d 2^15: 32767 or
 *        -32768 by the sign of n)
 *        slip per sample, kt / 2^sh = 2^15 Ts / (pi Tr) (kt 0 .. 32767, sh 0 .. 15)
 *   we = sat(wr + ws), theta += we (wraps)
 * Returns theta (Q15, 1.0 = pi). Word offsets: 0 imr (long), 2 kr, 3 kt,
 * 4 sh, 5 theta, 6 we, 7 ws. */
typedef struct {
    frac32 imr;
    frac16 kr, kt;
    int16_t sh;
    frac16 theta, we, ws;
} mc_curmod_t;
frac16 mc_curmod(mc_curmod_t *c, frac16 id, frac16 iq, frac16 wr);
frac16 mc_curmod_asm(mc_curmod_t *c, frac16 id, frac16 iq, frac16 wr);

/* Square-wave high-frequency injection, demodulation (sensorless PMSM at
 * standstill and low speed, as in NXP's and TI's HFI): a d-axis voltage of
 * +/- vh in the estimated frame, flipped every sample. With i the current
 * measured in the estimated frame and sgn the sign of the injection that
 * acted since the previous sample,
 *   err   = sat(sgn (iq - iq_prev))  ~ vh Ts (1/Ld - 1/Lq) / 2 sin(2 dtheta),
 *   dmag  = sat(sgn (id - id_prev))  ~ vh Ts (cos^2/Ld + sin^2/Lq),
 *   ifund = floor((i + i_prev) / 2)  (the fundamental, without the ripple),
 * then sgn flips and the new injection sgn vh is returned (add it to ud).
 * err drives an angle tracker (mc_ato) to dtheta = 0; dmag, larger when
 * the d axis points at the magnet's north pole (saturation), settles the
 * 180 degree ambiguity. vh >= 0; set sgn to 1 at start. Word offsets: 0 vh,
 * 1 sgn, 2 prev (d, q), 4 ifund (d, q), 6 err, 7 dmag. */
typedef struct {
    frac16 vh;
    int16_t sgn;
    dsp_dq_t prev, ifund;
    frac16 err, dmag;
} mc_hfi_t;
frac16 mc_hfi(mc_hfi_t *h, const dsp_dq_t *i);
frac16 mc_hfi_asm(mc_hfi_t *h, const dsp_dq_t *i);

/* Resolver carrier demodulation (TI's C2000 resolver-to-digital reference
 * design, NXP and Infineon resolver application notes). The sine and cosine
 * windings vs, vc are sampled with the excitation carrier ref (the sampled
 * carrier, or +-32767 for sign demodulation) and each product is low-pass
 * filtered (first order, 2^-sh, 32-bit state):
 *   s += (2 vs ref - s) >> sh,  c += (2 vc ref - c) >> sh   (Q31)
 *   ys = s >> 16, yc = c >> 16
 *   mag = sat16((2 ys ys + 2 yc yc) >> 16)
 * Both channels see the same carrier waveform, so the double-frequency
 * ripple is common to s and c and cancels in dsp_atan2(ys, yc) or in a
 * tracking observer (mc_ato); a sine carrier gives ys, yc = A/2 sin, cos.
 * mag (A^2/4 for a healthy resolver) detects a lost winding or excitation.
 * Needs 1 <= sh <= 15. Returns mag. Word offsets: 0 s, 2 c (longs),
 * 4 sh, 5 ys, 6 yc, 7 mag. */
typedef struct {
    int32_t s, c;
    int16_t sh;
    frac16 ys, yc, mag;
} mc_rsv_t;
frac16 mc_rsv(mc_rsv_t *r, frac16 vs, frac16 vc, frac16 ref);
frac16 mc_rsv_asm(mc_rsv_t *r, frac16 vs, frac16 vc, frac16 ref);

/* PWM speed-command input (fan / ESC / pump controllers): the high time
 * hi and period per of the command signal from an input capture, both in
 * timer counts (0 .. 32767; per 0 when no edge came this call), give a
 * speed command:
 *   per outside [pmin, pmax] or hi < 0:  miss = min(miss + 1, nmiss);
 *       miss >= nmiss: on = 0, return sloss (signal lost: e.g. full speed
 *       as the 4-wire fan spec asks); else keep the last duty d,
 *   else  miss = 0,  d = hi >= per ? 32767 : (hi << 15) / per,
 *   on = d >= (on ? doff : don)   (start / stop hysteresis, 0 <= doff <= don),
 *   on: return sat16(smin + ((k sat16(d - doff)) << sh >> 15)),  else 0.
 * sh is 0 .. 3: the slope k 2^sh maps doff .. 1 onto smin .. smax.
 * Word offsets: 0 pmin, 1 pmax, 2 don, 3 doff, 4 smin, 5 k, 6 sh,
 * 7 nmiss, 8 sloss, 9 miss, 10 on, 11 d. */
typedef struct {
    int16_t pmin, pmax;
    frac16 don, doff, smin, k;
    int16_t sh, nmiss;
    frac16 sloss;
    int16_t miss, on;
    frac16 d;
} mc_pwmin_t;
frac16 mc_pwmin(mc_pwmin_t *c, int16_t hi, int16_t per);
frac16 mc_pwmin_asm(mc_pwmin_t *c, int16_t hi, int16_t per);

/* Servo position loop (the position controller of TI's and ST's servo
 * examples, NXP's position control with trajectory): p[0] the reference
 * and p[1] the measured position, 32 bits (e.g. 2^16 per revolution,
 * multi-turn, wrapping), vff the speed feedforward from the trajectory:
 *   fault set: return 0 (latched until the caller clears it),
 *   e = p[0] - p[1] (wrapping);  |e| > emax: fault = 1, return 0
 *       (following error),
 *   e16 = sat16(e >> esh);  sat16(|e16|) <= db: e16 = 0  (deadband),
 *   v = sat32(2 kp e16) doubled sh times (saturating),
 *   return clamp(vff + v >> 16, +-wmax)   (speed reference).
 * esh 0 .. 16, emax 0 .. 2^31 - 1, wmax >= 0. Word offsets: 0 emax
 * (long), 2 esh, 3 db, 4 kp, 5 sh, 6 wmax, 7 fault. */
typedef struct {
    frac32 emax;
    int16_t esh;
    frac16 db, kp;
    int16_t sh;
    frac16 wmax;
    int16_t fault;
} mc_posctl_t;
frac16 mc_posctl(mc_posctl_t *c, const frac32 *p, frac16 vff);
frac16 mc_posctl_asm(mc_posctl_t *c, const frac32 *p, frac16 vff);

/* Current ripple counting for brushed DC motors (sensorless position of
 * window-lift and seat drives; Infineon, NXP and ST application notes):
 * every commutation leaves a ripple in the current, and the pulses are
 * counted with a plausibility window on the last period:
 *   m = m + ((i 2^16 - m) >> sh)  (DC level),  x = sat16(i - (m >> 16)),
 *   since = min(since + 1, 32767),
 *   st 0 and x > h: st = 1, a pulse if since >= tmin and since >= tlast >> 2
 *       (tlast = since > tmax ? 0 : since, since = 0, nseq = 0);
 *   st 1 and x < -h: st = 0;
 *   no pulse, tlast > 0, nseq < nmax and since > tlast + (tlast >> 1): a
 *       missed pulse (since -= tlast, nseq += 1, nins = min(nins + 1,
 *       32767));
 *   each pulse: pos += dir (16 bits, wraps).  Returns pos.
 * The blanking at a quarter of the last period lets the count recover
 * from a lock on every other pulse (the next true pulse comes at half of
 * tlast); a gap longer than tmax (start-up, standstill) leaves the period
 * unknown, and at most nmax pulses are inserted per gap. dir is +1 / -1
 * from the drive direction. sh 0..15, h >= 0, 0 <= nmax. Word offsets:
 * 0 m (long), 2 sh, 3 h, 4 tmin, 5 tmax, 6 nmax, 7 st, 8 since, 9 tlast,
 * 10 nseq, 11 pos, 12 nins. */
typedef struct {
    frac32 m;
    int16_t sh;
    frac16 h;
    int16_t tmin, tmax, nmax, st, since, tlast, nseq, pos, nins;
} mc_ripcnt_t;
int16_t mc_ripcnt(mc_ripcnt_t *c, frac16 i, int16_t dir);
int16_t mc_ripcnt_asm(mc_ripcnt_t *c, frac16 i, int16_t dir);

/* Electronic gearing (servo drives following a pulse train or a master
 * encoder: the num / den gear ratio of TI's, ST's and Infineon's position
 * controllers), exact over any distance: the division remainder is
 * carried, so the slave position never drifts. m is the master's 16-bit
 * counter (wraps):
 *   dm = (int16)(m - last),  last = m,
 *   t = dm num + rem,  q = floor(t / den),  rem = t - q den  (0..den-1),
 *   pos += q  (32 bits, wraps).  Returns the low word of pos.
 * den 1..32767; start with rem 0. |t| < 2^31, so the 56800EX divides it
 * in two 15-bit DIV stages. Word offsets: 0 num, 1 den, 2 last, 3 rem,
 * 4 pos (long). */
typedef struct {
    int16_t num, den;
    uint16_t last;
    int16_t rem;
    int32_t pos;
} mc_egear_t;
int16_t mc_egear(mc_egear_t *c, uint16_t m);
int16_t mc_egear_asm(mc_egear_t *c, uint16_t m);

/* Backlash compensation for a position loop (gear play between motor and
 * load; the backlash compensation of servo drives): when the commanded
 * speed v changes sign, the position reference is shifted by the play,
 * at a limited rate so the motor crosses the gap quickly but without a
 * step:
 *   v > vdb: dir = 1;  v < -vdb: dir = -1  (else unchanged),
 *   tgt = dir > 0 ? b : dir < 0 ? -b : 0  (b: half the play),
 *   off = sat16(off + clamp(tgt - off, -rate, rate)).
 * Returns off, to add to the motor position reference. vdb >= 0,
 * 0 <= rate; start with dir 0, off 0. Word offsets: 0 b, 1 rate, 2 vdb,
 * 3 dir, 4 off. */
typedef struct {
    frac16 b, rate, vdb;
    int16_t dir;
    frac16 off;
} mc_blash_t;
frac16 mc_blash(mc_blash_t *c, frac16 v);
frac16 mc_blash_asm(mc_blash_t *c, frac16 v);

/* Loss-minimising flux search for an induction motor at light load (the
 * automatic energy optimisation of pump and fan drives; search
 * controllers in TI's and Infineon's ACIM notes): at a steady torque the
 * flux reference is stepped and kept going the way the measured input
 * power falls. p is the input power, tq the torque (or iq) reference:
 *   |tq - tq0| > tqthr (load change): tq0 = tq, flux = fmax, cnt = 0,
 *       pacc = 0, have = 0, dir = -1  (full flux at once, search again);
 *   otherwise cnt >= nskip: pacc += p  (the samples after the settling),
 *       cnt += 1; cnt >= nwin (end of a window):
 *       have and pacc > pprev: dir = -dir  (the power went up),
 *       pprev = pacc, have = 1,
 *       flux = clamp(flux + dir step, fmin, fmax)  (fmax first),
 *       pacc = 0, cnt = 0.
 * Returns flux (the d-current / flux reference). dir is +1 or -1;
 * 0 <= cnt < nwin, nwin (nwin - nskip) 32767 < 2^31. Word offsets:
 * 0 pacc (long), 2 pprev (long), 4 step, 5 fmin, 6 fmax, 7 tqthr, 8 nwin,
 * 9 nskip, 10 cnt, 11 flux, 12 tq0, 13 dir, 14 have. */
typedef struct {
    int32_t pacc, pprev;
    frac16 step, fmin, fmax, tqthr;
    int16_t nwin, nskip, cnt;
    frac16 flux, tq0;
    int16_t dir, have;
} mc_lmc_t;
frac16 mc_lmc(mc_lmc_t *c, frac16 p, frac16 tq);
frac16 mc_lmc_asm(mc_lmc_t *c, frac16 p, frac16 tq);

/* ---- angle tracking observer (AMCLIB_TrackObsrv; resolver / sin-cos
 * encoder) ---- */
/* e = sin_m cos(theta) - cos_m sin(theta) (Q15, saturated), w = PI(e),
 * theta += floor(w kth / 2^15) with wrap-around. w is the speed (angle per
 * sample times 2^15 / kth). Returns theta. Word offsets: 0 pi (dsp_pi_t),
 * 8 theta, 9 w, 10 kth, 11 sin, 12 cos. */
typedef struct {
    dsp_pi_t pi;
    frac16 theta, w, kth;
    dsp_sincos_t sc;
} mc_ato_t;
frac16 mc_ato(mc_ato_t *o, frac16 sin_m, frac16 cos_m);
frac16 mc_ato_asm(mc_ato_t *o, frac16 sin_m, frac16 cos_m);

/* Alpha-beta-gamma tracking filter for an encoder angle (steady-state
 * Kalman filter with constant-acceleration model; TI and Microchip
 * position/speed estimators): position, speed and acceleration with no
 * lag at constant acceleration (mc_ato, a PI tracking loop, lags under
 * acceleration). th in Q31 angle (1.0 = pi, wraps), w and a per sample in
 * the same units; all 32-bit sums wrap:
 *   th += w + (a >> 1),  w += a                        (prediction),
 *   e   = (int16)(m - (th >> 16))                      (wrapped),
 *   th += 2 ka e,  a += (2 kg e) >> sg,  w += (2 kb e) >> sb,
 * returns w >> 16 (speed, Q15 angle per sample). Gains alpha = ka / 2^15,
 * beta = kb / 2^(15 + sb), gamma = kg / 2^(15 + sg); stable for alpha in
 * (0, 2), beta < 4 - 2 alpha, gamma < 4 alpha beta / (2 - alpha).
 * ka, kb, kg 0 .. 32767, sb, sg 0 .. 15. Word offsets: 0 th, 2 w, 4 a
 * (long), 6 ka, 7 kb, 8 kg, 9 sb, 10 sg. */
typedef struct {
    frac32 th, w, a;
    frac16 ka, kb, kg;
    int16_t sb, sg;
} mc_abg_t;
frac16 mc_abg(mc_abg_t *f, frac16 m);
frac16 mc_abg_asm(mc_abg_t *f, frac16 m);

/* Sin/cos encoder and resolver signal calibration (offset and amplitude
 * self-calibration as in TI's position-manager sin/cos interface and
 * Infineon's resolver software): envelopes track each channel's peaks,
 * their middle is the offset and half their span the amplitude, and the
 * angle comes from the corrected pair. Per channel x (s and c), Q31
 * envelopes MX >= MN:
 *   MX = max(sat32(MX - dec), x 2^16),  MN = min(sat32(MN + dec), x 2^16)
 *   o_x = (hi + lo) >> 1,  a_x = (hi - lo) >> 1   (hi, lo = MX, MN >> 16)
 * then ds = sat(s - o_s), dc = sat(c - o_c) and
 *   theta = dsp_atan2((ds a_c) >> 15, (dc a_s) >> 15)
 * (cross-scaled by the other channel's amplitude: atan2 needs only the
 * ratio, so no division). dec >= 0 lets the envelopes shrink toward the
 * signal by dec 2^-16 LSB per call: slow enough to hold through a
 * revolution at the lowest speed, fast enough to follow drift. Start
 * with the envelopes at 0. Noise peaks widen both envelopes alike.
 * Returns theta (with s = sin theta, c = cos theta). Word offsets: 0 dec,
 * 1 os, 2 oc, 3 as, 4 ac, 5 theta, 6 MXs, 8 MNs, 10 MXc, 12 MNc
 * (longs). */
typedef struct {
    frac16 dec, os, oc, as, ac, theta;
    frac32 mxs, mns, mxc, mnc;
} mc_sccal_t;
frac16 mc_sccal(mc_sccal_t *e, frac16 s, frac16 c);
frac16 mc_sccal_asm(mc_sccal_t *e, frac16 s, frac16 c);

/* ---- Hall sensors: angle and speed with interpolation (ST MC SDK,
 * TI / Microchip BLDC and PMSM with Hall sensors) ---- */
/* tab[code] is the angle of the middle of the sector for each Hall code
 * 0..7 (Q15 angle, 10923 = 60 degrees; unused codes: anything). Per call,
 * with code the current Hall state:
 *   cnt = min(cnt + 1, 32767)
 *   code changed: d = tab[code] - tab[prev] (wrapped), base = tab[prev] +
 *     floor(d / 2) (the sector edge), w = 10923 / cnt (truncated), negated
 *     for d < 0; cnt = 0; prev = code
 *   else, cnt > maxcnt: w = 0 (stalled)
 *   theta = base + clamp(w cnt, -10923, 10923)   (wrapped)
 * w is the speed in angle per sample. Returns theta. Word offsets: 0 tab,
 * 8 theta, 9 w, 10 cnt, 11 prev, 12 base, 13 maxcnt. */
typedef struct {
    frac16 tab[8];
    frac16 theta, w;
    int16_t cnt, prev;
    frac16 base;
    int16_t maxcnt;
} mc_hall_t;
frac16 mc_hall(mc_hall_t *h, int16_t code);
frac16 mc_hall_asm(mc_hall_t *h, int16_t code);

/* Switched reluctance motor commutation and current chopping (Microchip,
 * Infineon and TI SRM application notes): each phase k of a 3-phase SRM
 * conducts while its electrical angle theta - k 21845 (120 degrees apart)
 * lies in the window [on, off) (wrapping), and inside it a hysteresis
 * band keeps the current at iref (hard chopping):
 *   d = (uint16)(theta - k 21845 - on),  w = (uint16)(off - on),
 *   d >= w:              gate k off,
 *   i_k < iref - h:      on,   i_k > iref + h:  off,   else kept,
 * returns the gates (bit 0 a, 1 b, 2 c), also kept in g. Angles in Q15
 * (1.0 = pi; theta 0 = the unaligned position of phase a, rising
 * inductance from there to 32767). h >= 0. Word offsets: 0 on, 1 off, 2 h,
 * 3 g. */
typedef struct {
    frac16 on, off, h;
    int16_t g;
} mc_srm_t;
int16_t mc_srm(mc_srm_t *c, const dsp_3ph_t *i, frac16 theta, frac16 iref);
int16_t mc_srm_asm(mc_srm_t *c, const dsp_3ph_t *i, frac16 theta, frac16 iref);

/* Stepper motor microstepping (2-phase bipolar stepper; TI DRV8xxx /
 * ST L6470 / Trinamic style sine-cosine current tables with standstill
 * current reduction): steps are microsteps since the last call (from a
 * step / direction counter), 2^msh per full step (90 electrical degrees),
 *   steps != 0:  pos += steps 2^(14 - msh) (wraps), idle = 0,
 *   steps == 0:  idle = min(idle + 1, 32767),
 *   i  = idle >= nidle ? ihold : irun,
 *   sin, cos of pos + 8192 (dsp_sincos; full steps on the 45-degree
 *   points, both coils at 0.707 i),
 *   ia = floor(i cos / 2^15) (returned), ib = floor(i sin / 2^15).
 * msh 0 .. 14, irun, ihold 0 .. 32767. Word offsets: 0 pos, 1 msh, 2 irun,
 * 3 ihold, 4 idle, 5 nidle, 6 ib, 7 i, 8 sin, 9 cos (written). */
typedef struct {
    uint16_t pos;
    int16_t msh;
    frac16 irun, ihold;
    int16_t idle, nidle;
    frac16 ib, i;
    dsp_sincos_t sc;
} mc_ustep_t;
frac16 mc_ustep(mc_ustep_t *c, int16_t steps);
frac16 mc_ustep_asm(mc_ustep_t *c, int16_t steps);

/* Sensorless six-step (trapezoidal) BLDC commutation from the back EMF
 * zero crossing (NXP, Microchip and TI BLDC application notes). In step s
 * (0..5) the phase mc_bldc_float[s] (0 a, 1 b, 2 c: a c b a c b) floats;
 * its terminal voltage v crosses the neutral vn (half the DC bus, or the
 * mean of the phases) rising in even steps and falling in odd ones, 30
 * electrical degrees into the step. Per PWM sample, with saturating
 * counters cnt (samples since the commutation) and since (samples since
 * the last crossing):
 *   after the first blank samples of a step (diode recovery, ringing),
 *   e = v - vn with the expected sign is the crossing: t60 = since
 *   (the 60 degree time), since = 0;
 *   the commutation follows when since >= t60 >> 1 (30 degrees), or at
 *   cnt = tmax without a crossing (forced, for start-up and loss of
 *   signal); then step advances, cnt = 0.
 * Returns 1 at a commutation (apply the pattern of the new step). Word
 * offsets: 0 step, 1 cnt, 2 since, 3 zc (crossing seen in this step),
 * 4 t60, 5 blank, 6 tmax. */
typedef struct {
    int16_t step, cnt, since, zc, t60, blank, tmax;
} mc_bldc_t;
extern const int16_t mc_bldc_float[6];
int16_t mc_bldc(mc_bldc_t *b, const dsp_3ph_t *v, frac16 vn);
int16_t mc_bldc_asm(mc_bldc_t *b, const dsp_3ph_t *v, frac16 vn);

/* ---- quadrature encoder (ST MC SDK ENC_SPD, NXP ENC, TI QEP) ---- */
/* cnt is the free-running 16-bit position counter (4 counts per line).
 * cpr = counts per mechanical revolution (2 .. 32767, any value), pp the
 * pole pairs, kth = round(pp 2^32 / cpr) (< 2^31). Per call:
 *   d = cnt - prev (wrapped), prev = cnt
 *   pos += d, brought back to 0 .. cpr - 1 (|d| < cpr)
 *   w = (d kth) >> 16, wrapped (electrical angle per sample; exact while
 *       |d| < cpr / (2 pp), i.e. under half an electrical turn)
 *   returns theta = (pos kth) >> 16 mod 2^16 (electrical angle, Q15)
 * Word offsets: 0 kth (long), 2 cpr, 3 prev, 4 pos, 5 w. */
typedef struct {
    uint32_t kth;
    int16_t cpr;
    uint16_t prev;
    int16_t pos;
    frac16 w;
} mc_enc_t;
frac16 mc_enc(mc_enc_t *e, uint16_t cnt);
frac16 mc_enc_asm(mc_enc_t *e, uint16_t cnt);

/* Sin/cos encoder interpolation (analog sin and cos tracks, N periods per
 * revolution, plus a quadrature counter on the comparator outputs giving
 * 4 counts per period, aligned so that cnt & 3 is the quadrant of the
 * signal angle). Per call, with s and c the sampled tracks:
 *   ss = sat((sat(s - sofs) sgain) >> 14), cc likewise (gains Q14)
 *   amp2 = sat((ss^2 + cc^2) >> 15)            (squared amplitude, Q15)
 *   phi = dsp_atan2(ss, cc)                     (angle within the period)
 *   the count is moved by -2 .. 1 so that its quadrant equals phi's
 *   (the counter and the ADC see an edge at slightly different times)
 * Position = (cnt >> 2) periods + phi; 65536 * (cnt >> 2) + (uint16_t)phi
 * is a 32-bit position with 16 bits of interpolation per period.
 * Returns 1 when amp2 < amin2 (signal lost or a track disconnected).
 * The offsets and amplitudes can come from mc_sccal (sofs = os, sgain =
 * 16384 * target / as for a target amplitude). Word offsets: 0 sofs, 1 cofs, 2 sgain, 3 cgain, 4 amin2, 5 cnt, 6 phi,
 * 7 amp2. */
typedef struct {
    frac16 sofs, cofs;          /* offsets, subtracted */
    frac16 sgain, cgain;        /* gains, Q14 (16384 = 1) */
    frac16 amin2;               /* minimum amplitude^2 */
    uint16_t cnt;               /* corrected count (out) */
    frac16 phi;                 /* angle within the period, Q15, 1.0 = pi (out) */
    frac16 amp2;                /* amplitude^2 (out) */
} mc_sinenc_t;
int16_t mc_sinenc(mc_sinenc_t *e, frac16 s, frac16 c, uint16_t cnt);
int16_t mc_sinenc_asm(mc_sinenc_t *e, frac16 s, frac16 c, uint16_t cnt);

/* Motor overload protection (I^2 t thermal image, as in drives' IEC
 * overload classes; ST MC SDK / TI / Infineon motor protection):
 *   i2 = sat(i i >> 15)                  current squared, Q15 (i per unit)
 *   t += 2 k (i2 - (t >> 16))            first-order heating, Q31,
 *                                        time constant about 32768 / k samples
 *   trip = 1 when t >> 16 >= lim, 0 again when t >> 16 < hys (hys <= lim)
 * Returns trip. t >> 16 settles at i^2 (steady-state temperature rise), so
 * lim = (overload current)^2 trips at that current; k 1 .. 32767, t stays in
 * 0 .. 2^31 - 1 without saturation. Word offsets: 0 t (long), 2 k, 3 lim,
 * 4 hys, 5 trip. */
typedef struct {
    frac32 t;
    frac16 k;
    frac16 lim;
    frac16 hys;
    int16_t trip;
} mc_i2t_t;
int16_t mc_i2t(mc_i2t_t *p, frac16 i);
int16_t mc_i2t_asm(mc_i2t_t *p, frac16 i);

/* Brake chopper for DC-bus overvoltage (regenerative braking into a
 * resistor; ST MC SDK's and Microchip's OVP brake): enabled with
 * hysteresis, proportional duty above voff, and a thermal image of the
 * resistor that blocks it while hot. Per call, with hh = heat >> 16 from
 * the previous call:
 *   hot: 1 when hh >= thmax, 0 again when hh < thcool
 *   on:  1 when vdc > von, 0 when vdc < voff
 *   d = (on && !hot) ? clamp(v >> 16, 0, dmax) : 0,
 *       v = 2 kp sat16(vdc - voff) doubled sh times (saturating),
 *   p = sat(d sat(vdc vdc >> 15) >> 15)      resistor power, Q15,
 *   heat += 2 kth (p - hh)                   (as mc_i2t: hh settles at the
 *                                             mean power, time constant
 *                                             about 32768 / kth calls).
 * vdc >= 0. Load d into the brake switch's PWM. Returns d. Word offsets:
 * 0 von, 1 voff, 2 kp, 3 sh, 4 dmax, 5 kth, 6 thmax, 7 thcool, 8 on,
 * 9 hot, 10 d, 11 pad, 12 heat (long). */
typedef struct {
    frac16 von, voff, kp;
    int16_t sh;
    frac16 dmax, kth, thmax, thcool;
    int16_t on, hot;
    frac16 d;
    int16_t pad;
    frac32 heat;
} mc_brake_t;
frac16 mc_brake(mc_brake_t *b, frac16 vdc);
frac16 mc_brake_asm(mc_brake_t *b, frac16 vdc);

/* Inertia identification (as in TI InstaSPIN's and NXP MCAT's mechanical
 * parameter identification): with the speed loop open, the torque
 * reference alternates between tb + tq and tb - tq for n samples each; a
 * least-squares fit of the speed slope over each phase (weights
 * 2k - (n - 1), k = 0 .. n - 1),
 *   s0 or s1 += (2k - n + 1) w        (32 bits, wrapping; n <= 256)
 * gives the accelerations a = 6 s / (n (n^2 - 1)) (w LSB per sample).
 * Load torque and friction (at similar speeds) cancel in a0 - a1 =
 * 2 tq / J. After each pair of phases:
 *   d = sat32(s0 - s1), then sh times d = sat32(2 d)
 *   da = d >> 16,  jest = da > 0 ? dsp_div(tq, da) : 32767
 *   s0 = s1 = 0, cnt++
 * so J = jest n (n^2 - 1) 2^(sh - 31) / 3 in torque LSB per (w LSB per
 * sample); choose sh so that da > tq. Returns te, the torque reference
 * for the next sample. Needs tq >= 0. Word offsets: 0 tb, 1 tq, 2 n,
 * 3 sh, 4 k, 5 ph, 6 s0, 8 s1 (longs), 10 da, 11 jest, 12 te, 13 cnt. */
typedef struct {
    frac16 tb, tq;
    int16_t n, sh, k, ph;
    int32_t s0, s1;
    frac16 da, jest, te;
    int16_t cnt;
} mc_jid_t;
frac16 mc_jid(mc_jid_t *j, frac16 w);
frac16 mc_jid_asm(mc_jid_t *j, frac16 w);

/* Position sensor plausibility (IEC 61800-5-2 / ISO 13849 style
 * cross-check of two angle sources: encoder or resolver against a
 * sensorless observer, the redundant-channel check of safety drives).
 * Per call with the two electrical angles th1, th2 and the speed w:
 *   d = (int16_t)(th1 - th2)              (wrapped difference, an output),
 *   |w| < wmin: cnt = 0 (the observer is not trusted when slow),
 *   else: o += ((d 2^16) - o) >> sh       (Q31 mean offset, floored:
 *                                          sensor misalignment),
 *     |d| > tol: cnt = min(cnt + 1, 32767), else cnt = max(cnt - 1, 0),
 *     cnt >= nmax: fault = 1 (latched).
 * Returns fault. sh 0 .. 15. Word offsets: 0 o (long), 2 tol, 3 wmin,
 * 4 sh, 5 nmax, 6 cnt, 7 fault, 8 d. */
typedef struct {
    frac32 o;
    frac16 tol, wmin;
    int16_t sh, nmax, cnt, fault;
    frac16 d;
} mc_angchk_t;
int16_t mc_angchk(mc_angchk_t *c, uint16_t th1, uint16_t th2, frac16 w);
int16_t mc_angchk_asm(mc_angchk_t *c, uint16_t th1, uint16_t th2, frac16 w);

/* Current-loop PI tuning from identified parameters (the technique-based
 * tuning of NXP's MCAT, ST's motor profiler and TI InstaSPIN: the PI zero
 * cancels the R-L pole, leaving a first-order loop of bandwidth wc):
 *   kp = L wc,  ki = R wc Ts  (per unit: voltage over current scale),
 * here from r = R (Q15), l 2^lsh = L / Ts (Q15 times 2^lsh, lsh 0..15,
 * e.g. mc_lid's result) and wc = wc Ts (Q15, rad per sample). Writes the
 * kp, ki and sh of a dsp_pi_t (dsp_pi's gain k 2^sh, sh 0..3):
 *   kpx = floor(2 l wc / 2^(16 - lsh)),  kix = floor(2 r wc / 2^16),
 *   sh = the least of 0..3 with kpx >> sh <= 32767 (3 if none),
 *   kp = min(kpx >> sh, 32767),  ki = kix >> sh.
 * Returns sh, or -1 if kp saturated (a gain of 8 or more needed: lower wc
 * or scale the loop). r, l, wc 0..32767; the integrator, limits and the
 * rest of the dsp_pi_t are left alone. Word offsets: 0 r, 1 l, 2 lsh,
 * 3 wc. */
typedef struct {
    frac16 r, l;
    int16_t lsh;
    frac16 wc;
} mc_ctune_t;
int16_t mc_ctune(const mc_ctune_t *t, dsp_pi_t *pi);
int16_t mc_ctune_asm(const mc_ctune_t *t, dsp_pi_t *pi);

/* Friction identification (the friction part of TI InstaSPIN-MOTION's and
 * the servo vendors' mechanical identification): an LMS fit of the torque
 * a speed loop needs at steady speed, t = tc sign(w) + kb w / 2^15
 * (Coulomb plus viscous), giving mc_mff's tc and kb. Per call with the
 * speed w and the torque command t (iq), at constant or slowly changing
 * speeds of both signs:
 *   s = 1 if w > wmin, -1 if w < -wmin, else 0,
 *   p = sat16(tc s + floor(kb w / 2^15)),  e = sat16(t - p),
 *   s != 0: tcl = sat32(tcl + s floor(e 2^16 / 2^shc)),
 *           kbl = sat32(kbl + floor(2 e w / 2^shb)),
 * with tc = tcl >> 16, kb = kbl >> 16 (Q15); returns e (also stored).
 * Inside the stiction band |w| <= wmin nothing is learnt. shc, shb
 * 0 .. 15 (larger is slower and less noisy); start with tcl = kbl = 0.
 * Word offsets: 0 tcl, 2 kbl (longs), 4 shc, 5 shb, 6 wmin, 7 e. */
typedef struct {
    int32_t tcl, kbl;
    int16_t shc, shb;
    frac16 wmin, e;
} mc_fid_t;
frac16 mc_fid(mc_fid_t *f, frac16 w, frac16 t);
frac16 mc_fid_asm(mc_fid_t *f, frac16 w, frac16 t);

/* Ground (earth) fault detection from three measured phase currents (the
 * earth-fault protection of industrial drives, IEC 61800-5-1; TI's and
 * ST's three-shunt references): a healthy motor's currents sum to zero,
 * current leaking to the frame or a cable's earth does not come back
 * through the phases. Per call:
 *   i0 = sat16(a + b + c)  (stored),  a0 = min(|i0|, 32767),
 *   m = m + floor((a0 2^16 - m) / 2^sh)   (mean of |i0|, Q31),
 *   chi = a0 > ihi ? min(chi + 1, 32767) : 0,     chi >= nhi: trip |= 1,
 *   clo = (m >> 16) > ilo ? min(clo + 1, 32767) : 0, clo >= nlo: trip |= 2,
 * returns trip (latched: 1 a hard short, 2 a leak; clear it to rearm).
 * Use ilo above the sum's offset and noise (calibrate offsets first,
 * mc_ofs). sh 0..15. Word offsets: 0 m (long), 2 sh, 3 ilo, 4 nlo,
 * 5 ihi, 6 nhi, 7 clo, 8 chi, 9 trip, 10 i0. */
typedef struct {
    int32_t m;
    int16_t sh;
    frac16 ilo;
    int16_t nlo;
    frac16 ihi;
    int16_t nhi, clo, chi, trip;
    frac16 i0;
} mc_gfd_t;
int16_t mc_gfd(mc_gfd_t *g, const dsp_3ph_t *i);
int16_t mc_gfd_asm(mc_gfd_t *g, const dsp_3ph_t *i);

/* Speed limit in torque control, with an overspeed trip (the speed limit
 * of torque-mode drives: winders, test benches, traction; it keeps a
 * motor from running away when the load goes): the torque that would
 * accelerate further is limited by a proportional term on the margin to
 * wlim, which brakes above it. Per call with the torque command tref and
 * the speed w:
 *   e   = sat16(wlim - |w|),
 *   lim = sat16(floor(kp e / 2^(15 - sh)))   (stored; negative: braking),
 *   a   = tref, or -tref for w < 0           (the accelerating part),
 *   out = a > lim ? (w < 0 ? sat16(-lim) : lim) : tref;
 *   cnt = |w| > wtrip ? min(cnt + 1, 32767) : 0;  cnt >= n: trip = 1,
 * returns out (trip is latched; act on it, e.g. safe torque off).
 * kp 0..32767, sh 0..15, wlim, wtrip >= 0. Word offsets: 0 wlim, 1 kp,
 * 2 sh, 3 wtrip, 4 n, 5 cnt, 6 trip, 7 lim. */
typedef struct {
    frac16 wlim, kp;
    int16_t sh;
    frac16 wtrip;
    int16_t n, cnt, trip;
    frac16 lim;
} mc_spdlim_t;
frac16 mc_spdlim(mc_spdlim_t *l, frac16 tref, frac16 w);
frac16 mc_spdlim_asm(mc_spdlim_t *l, frac16 tref, frac16 w);

/* DC injection braking and holding (induction motor drives: stopping a
 * coasting fan or pump without a brake resistor, holding at standstill,
 * motor preheating against condensation): the d-axis current reference
 * for a current loop at a frozen angle, by states. Per call with the
 * command cmd and the speed w:
 *   cmd == 0: st = cnt = i = 0, return 0;
 *   st 0: st = 1, cnt = i = 0 (then st 1 in the same call);
 *   st 1 (demagnetise: the rotor flux decays first): cnt += 1;
 *        cnt >= td: st = 2, cnt = 0;
 *   st 2 (ramp): i = min(i + step, idc); i == idc: st = 3;
 *   st 3 (brake): |w| <= wstop: cnt += 1, cnt >= tb: st = 4, i = ihold;
 *        else cnt = 0;
 *   st 4: done (i = ihold: hold or preheat; 0 to let go);
 * returns i. idc, ihold, wstop 0..32767, step 1..32767, td, tb
 * 0..32767. Word offsets: 0 td, 1 idc, 2 step, 3 wstop, 4 tb, 5 ihold,
 * 6 st, 7 cnt, 8 i. */
typedef struct {
    int16_t td;
    frac16 idc, step, wstop;
    int16_t tb;
    frac16 ihold;
    int16_t st, cnt;
    frac16 i;
} mc_dcbrake_t;
frac16 mc_dcbrake(mc_dcbrake_t *b, int16_t cmd, frac16 w);
frac16 mc_dcbrake_asm(mc_dcbrake_t *b, int16_t cmd, frac16 w);


/* Two-node motor thermal model (winding and frame; the drive's thermal
 * motor protection, as Siemens' and ABB's motor temperature models, more
 * faithful than mc_i2t's single node when the winding heats much faster
 * than the frame): copper loss with the resistance's temperature
 * coefficient, iron loss growing with the square of the speed, and
 * frame-to-ambient cooling that improves with speed (shaft-mounted fan).
 * Temperatures are Q15 on a scale of the caller's choosing (with 1.0 =
 * 200 C, copper's 0.00427 / K at 0 C is alpha = 0.854). Per call, with
 * dw = rw >> 16 and df = rf >> 16 (the rises above ambient) from the
 * previous call and all products 2 a b >> 16 (floor):
 *   tt  = sat16(ta + dw)                      winding temperature
 *   isq = sat16((2 id id + 2 iq iq) >> 16)
 *   g   = sat16(2 kcu isq >> 16),  h = sat16(2 g alpha >> 16)
 *   pcu = sat16((2 h tt + g 2^16) >> 16)      g (1 + alpha tt)
 *   pfe = sat16(2 kfe sat16(2 w w >> 16) >> 16)
 *   p   = sat16(pcu + pfe)
 *   kc  = sat16((2 kv sat16(|w|) + kfa 2^16) >> 16)
 *   d   = sat16(dw - df)
 *   rw  = sat32(rw + 2 kw p - 2 kwf d)
 *   rf  = sat32(rf + 2 kfw d - 2 kc df)
 *   tw  = sat16(ta + (rw >> 16)),  tf = sat16(ta + (rf >> 16))
 *   trip: 1 when tw >= tlim, 0 again when tw < thys
 * In steady state kw p = kwf d and kfw d = kc df; the winding's time
 * constant is about 32768 / kwf calls, the frame's 32768 / kc (call it
 * at a slow rate, e.g. once a second, so that the coefficients of time
 * constants of minutes to hours are not a few LSB). ta is the ambient (or coolant) temperature,
 * updated by the caller. Returns tw. Word offsets: 0 kcu, 1 alpha, 2 kfe,
 * 3 kw, 4 kwf, 5 kfw, 6 kfa, 7 kv, 8 ta, 9 tlim, 10 thys, 11 trip, 12 tw,
 * 13 tf, 14 rw, 16 rf (longs). */
typedef struct {
    frac16 kcu, alpha, kfe, kw, kwf, kfw, kfa, kv, ta, tlim, thys;
    int16_t trip;
    frac16 tw, tf;
    frac32 rw, rf;
} mc_therm_t;
frac16 mc_therm(mc_therm_t *t, frac16 id, frac16 iq, frac16 w);
frac16 mc_therm_asm(mc_therm_t *t, frac16 id, frac16 iq, frac16 w);


/* Holding brake control (hoists, vertical axes, servo drives; the safe
 * brake control sequence of IEC 61800-5-2 SBC): torque is built before
 * the brake lifts, the speed reference is held while it opens and
 * closes, and it closes only at standstill; the brake's feedback contact
 * is supervised. Per call with in = cmd (bit 0) | brake open feedback
 * (bit 1) and the speed w:
 *   supervision: fb != rel (the previous call's output): fcnt += 1 (up to
 *     32767), else fcnt = 0; fcnt >= nfb: fault = 1 (latched)
 *   fault and st 1..4: st = 5, rel = 0, cnt = 0 (and nothing else this
 *     call); otherwise by st:
 *   st 0 (idle, brake closed): rel = 0; cmd and no fault: st = 1, cnt = 0
 *   st 1 (magnetise / prove torque): no cmd: st = 0;
 *        else cnt += 1, cnt >= tmag: rel = 1, st = 2, cnt = 0
 *   st 2 (brake opening): no cmd: rel = 0, st = 5, cnt = 0;
 *        else cnt += 1, cnt >= topen: st = 3
 *   st 3 (run): no cmd: st = 4, cnt = 0
 *   st 4 (stopping): cmd: st = 3; else |w| <= wstop: cnt += 1,
 *        cnt >= nstop: rel = 0, st = 5, cnt = 0; |w| > wstop: cnt = 0
 *   st 5 (brake closing, torque held): cnt += 1, cnt >= tclose: st = 0
 * Returns rel (bit 0: the brake release output) | en (bit 1, st != 0:
 * the inverter enabled) | hold (bit 2, st 1, 2 or 5: speed reference
 * held at 0) | fault (bit 3). nfb must exceed the brake's opening and
 * closing times in calls. Word offsets: 0 tmag, 1 topen, 2 wstop,
 * 3 nstop, 4 tclose, 5 nfb, 6 st, 7 cnt, 8 rel, 9 fcnt, 10 fault. */
typedef struct {
    int16_t tmag, topen;
    frac16 wstop;
    int16_t nstop, tclose, nfb;
    int16_t st, cnt, rel, fcnt, fault;
} mc_hbrake_t;
int16_t mc_hbrake(mc_hbrake_t *b, int16_t in, frac16 w);
int16_t mc_hbrake_asm(mc_hbrake_t *b, int16_t in, frac16 w);

#endif
