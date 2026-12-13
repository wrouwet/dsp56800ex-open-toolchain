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

#define FRAC16(x) ((frac16)((x) >= 32767.0 / 32768.0 ? 32767 : (x) <= -1.0 ? -32768 : (x) * 32768.0 + ((x) < 0 ? -0.5 : 0.5)))
#define FRAC32(x) ((frac32)((x) >= 2147483647.0 / 2147483648.0 ? 2147483647 : (x) <= -1.0 ? (-2147483647 - 1) : (x) * 2147483648.0 + ((x) < 0 ? -0.5 : 0.5)))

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

/* atan2(y, x) as a Q15 angle (1.0 = pi), CORDIC with 16 rotations, error
 * <= 1 LSB for inputs away from 0. atan2(0, 0) returns some angle. */
frac16 mc_atan2(frac16 y, frac16 x);
frac16 mc_atan2_asm(frac16 y, frac16 x);

/* Arcsine (GFLIB_Asin, TI IQasin) as a Q15 angle (1.0 = pi), -0.5 .. 0.5:
 *   asin x = mc_atan2(x, mc_sqrt(2147483647 - 2 x^2))
 * (the cosine sqrt(1 - x^2) in Q15, 0 for x = -1). Within 1.2 LSB of
 * asin over all inputs. acos x = 16384 - asin x. */
frac16 mc_asin(frac16 x);
frac16 mc_asin_asm(frac16 x);

/* Fractional division (GFLIB_Div, TI IQdiv): x / y in Q15, truncated
 * toward zero, saturated: q = sat(trunc(x 2^15 / y)); |x| >= |y| gives
 * 32767 or -32768 by the signs, y = 0 the sign of x, x = 0 gives 0. */
frac16 mc_div(frac16 x, frac16 y);
frac16 mc_div_asm(frac16 x, frac16 y);

/* 1-D lookup table with linear interpolation (GFLIB_Lut1D): 2^n + 1
 * entries spaced evenly over x = -1 .. 1 (n 0..15). With u = x + 1 as an
 * unsigned 16-bit value, i = u >> (16 - n) and f = (u << n) mod 2^16:
 *   y = t[i] + floor((t[i+1] - t[i]) f / 2^16). */
frac16 mc_lut1d(const frac16 *tab, frac16 x, int16_t n);
frac16 mc_lut1d_asm(const frac16 *tab, frac16 x, int16_t n);

/* 2-D lookup table with bilinear interpolation (GFLIB_Lut2D; flux,
 * inductance and efficiency maps): (2^ny + 1) rows of 2^nx + 1 entries,
 * row by row, x and y each spanning -1 .. 1 (nx, ny 0..15, table under
 * 32K words). i, f for x and y as in mc_lut1d, with
 * L(t0, t1, f) = t0 + floor((t1 - t0) f / 2^16) and w = 2^nx + 1:
 *   p = tab + iy w + ix
 *   r0 = L(p[0], p[1], fx), r1 = L(p[w], p[w + 1], fx), y = L(r0, r1, fy)
 * Word offsets: 0 tab (long), 2 nx, 3 ny. */
typedef struct {
    const frac16 *tab;
    int16_t nx, ny;
} mc_lut2d_t;
frac16 mc_lut2d(const mc_lut2d_t *l, frac16 x, frac16 y);
frac16 mc_lut2d_asm(const mc_lut2d_t *l, frac16 x, frac16 y);

/* Trapezoidal integrator (GFLIB_IntegratorTR): acc += k x + k x1 (Q31,
 * i.e. k (x + x1) / 2 per sample), wrapping, so it also integrates a speed
 * into an angle; returns the upper word of acc. Word offsets: 0 acc
 * (long), 2 x1, 3 k. */
typedef struct {
    frac32 acc;
    frac16 x1, k;
} mc_integ_t;
frac16 mc_integ(mc_integ_t *g, frac16 x);
frac16 mc_integ_asm(mc_integ_t *g, frac16 x);

/* ---- space-vector modulation (GMCLIB_SvmStd / TI SVGEN / ST) ---- */
/* alpha, beta: Q15 of Udc/sqrt3 (the inscribed circle has radius 1);
 * duty cycles 0 .. 32767 = 0 .. 100 %, min-max (third harmonic)
 * injection, centred on 50 %. */
void mc_svm(const mc_2ph_t *in, mc_3ph_t *duty);
void mc_svm_asm(const mc_2ph_t *in, mc_3ph_t *duty);

/* The same with another zero-sequence offset (TI SVGEN_DPWM, ST/Infineon
 * DPWM; mode MC_DPWM_MIN clamps the lowest phase to 0 %, MC_DPWM_MAX the
 * highest to 100 %, MC_DPWM_60 clamps the phase of the largest magnitude,
 * so each switch rests for 2 x 60 degrees per period; MC_SPWM adds no
 * offset (linear up to radius sqrt3 / 2). Discontinuous modes save a third
 * of the switching losses. */
enum { MC_DPWM_MIN, MC_DPWM_MAX, MC_DPWM_60, MC_SPWM };
void mc_svm_dpwm(const mc_2ph_t *in, int16_t mode, mc_3ph_t *duty);
void mc_svm_dpwm_asm(const mc_2ph_t *in, int16_t mode, mc_3ph_t *duty);

/* Space-vector modulation with overmodulation (minimum phase error, TI /
 * Infineon region I): alpha, beta here are Q15 of Udc (inscribed circle
 * 0.577, hexagon corners 0.667, the scale of mc_svm cannot reach them).
 * Phase voltages v as in mc_svm, off = (max + min) >> 1, span = max - min,
 * n = sat(v - off):
 *   span <= 32767 (inside the hexagon):  duty = clip(16384 + n), g = 32767
 *   outside:  g = trunc((2^29 - 1) / (span >> 1)) (Udc / span, Q15),
 *             duty = clip(16384 + ((n g) >> 15))
 * i.e. the vector is shortened to the hexagon boundary, its angle kept.
 * Returns g (the gain applied, for the current controller's anti-windup).
 * |alpha|, |beta| up to about 1 keep the phase voltages unsaturated. */
frac16 mc_svm_ovm(const mc_2ph_t *in, mc_3ph_t *duty);
frac16 mc_svm_ovm_asm(const mc_2ph_t *in, mc_3ph_t *duty);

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
frac16 mc_svm3l(const mc_3ph_t *v, frac16 dnp, mc_3ph_t *u);
frac16 mc_svm3l_asm(const mc_3ph_t *v, frac16 dnp, mc_3ph_t *u);

/* Phase voltages from the duty cycles (TI PHASE_VOLTAGE_CALC, NXP/ST
 * observers' voltage input): duties 0 .. 32767, udc Q15; out alpha-beta
 * in the scale of udc:
 *   u = sat((21845 da - 10923 db - 10923 dc) >> 15)     (2 da - db - dc) / 3
 *   v = sat((18919 db - 18919 dc) >> 15)                 (db - dc) / sqrt3
 *   alpha = (u udc) >> 15, beta = (v udc) >> 15
 * The inverse of mc_svm_ovm (its alpha-beta are in units of Udc). */
void mc_phvolt(const mc_3ph_t *duty, frac16 udc, mc_2ph_t *out);
void mc_phvolt_asm(const mc_3ph_t *duty, frac16 udc, mc_2ph_t *out);

/* DC-bus current from the duty cycles and phase currents (TI and ST motor
 * kits' input power estimate without a DC-link shunt; NXP's DC-bus
 * current reconstruction): the switch-cycle average of the inverter's
 * input current is da ia + db ib + dc ic, so
 *   idc = sat16(floor((da ia + db ib + dc ic) / 2^15)),
 * duties 0 .. 32767 (as from mc_svm), currents Q15. idc udc is the
 * inverter input power; for sinusoidal currents and duties centred on
 * 50 % the common-mode part drops out (ia + ib + ic = 0). */
frac16 mc_idc(const mc_3ph_t *duty, const mc_3ph_t *i);
frac16 mc_idc_asm(const mc_3ph_t *duty, const mc_3ph_t *i);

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
int16_t mc_dtcv(mc_dtcv_t *c, const mc_2ph_t *psi, frac16 ef, frac16 et);
int16_t mc_dtcv_asm(mc_dtcv_t *c, const mc_2ph_t *psi, frac16 ef, frac16 et);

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
 * returns off. Duties 0 .. 32767 (mc_svm and friends). Word offsets:
 * 0 x (seed), 1 kr, 2 q. */
typedef struct {
    uint16_t x;
    frac16 kr, q;
} mc_rzpwm_t;
frac16 mc_rzpwm(mc_rzpwm_t *c, mc_3ph_t *d);
frac16 mc_rzpwm_asm(mc_rzpwm_t *c, mc_3ph_t *d);

/* ---- three-shunt current reconstruction (ST MC SDK, NXP 3-shunt) ---- */
/* The phase with the highest duty has the shortest low-side on-time, so
 * its shunt sample is the least reliable: rebuild it from the other two
 * (ia + ib + ic = 0). out = meas with out[m] = sat(-(sum of the other
 * two)), m the phase with the highest duty (the first of equal ones, in
 * the order a, b, c). */
void mc_cur3sh(const mc_3ph_t *meas, const mc_3ph_t *duty, mc_3ph_t *out);
void mc_cur3sh_asm(const mc_3ph_t *meas, const mc_3ph_t *duty, mc_3ph_t *out);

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
int16_t mc_ofs(mc_ofs_t *o, const mc_3ph_t *raw, mc_3ph_t *out);
int16_t mc_ofs_asm(mc_ofs_t *o, const mc_3ph_t *raw, mc_3ph_t *out);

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
void mc_1sh_pwm(const mc_3ph_t *duty, frac16 tmin, frac16 toff, mc_1sh_t *o);
void mc_1sh_pwm_asm(const mc_3ph_t *duty, frac16 tmin, frac16 toff, mc_1sh_t *o);

/* The phase currents from the samples at t1 (s1 = i[imax]) and t2
 * (s2 = -i[imin]) of the period o was set up for: i[imax] = s1,
 * i[imin] = sat(-s2), the third = sat(s2 - s1). */
void mc_1sh_cur(const mc_1sh_t *o, frac16 s1, frac16 s2, mc_3ph_t *i);
void mc_1sh_cur_asm(const mc_1sh_t *o, frac16 s1, frac16 s2, mc_3ph_t *i);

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
void mc_deadtime(const mc_dtc_t *c, const mc_3ph_t *i, mc_3ph_t *duty);
void mc_deadtime_asm(const mc_dtc_t *c, const mc_3ph_t *i, mc_3ph_t *duty);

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
} mc_npbal_t;
frac16 mc_npbal(const mc_npbal_t *c, mc_3ph_t *d, const mc_3ph_t *i, frac16 dv);
frac16 mc_npbal_asm(const mc_npbal_t *c, mc_3ph_t *d, const mc_3ph_t *i, frac16 dv);

/* Vienna rectifier modulation (TI TIDM-1000, Infineon / ST three-level
 * PFC): each phase connects to the DC midpoint while its switch is on and
 * through its diodes to the rail its current's sign selects while off, so
 * the phase-to-midpoint voltage is (1 - d) sgn(i) Udc / 2. With v the
 * phase voltage references in units of Udc / 2 and v0 the neutral-point
 * balancing offset (from a PI on the capacitor voltage difference):
 *   vz  = sat16(v0 - floor((max(v) + min(v)) / 2))   (min-max injection),
 *   u_x = sat16(v_x + vz),
 *   d_x = max(0, 32767 - |u_x|)  when u_x and i_x have the same sign (>= 0
 *         counts as positive), else 32767 (the phase can't make that
 *         voltage; at the midpoint it makes 0),
 *   returns inp = sat16(floor((da ia + db ib + dc ic) / 2^15)),
 * the average current into the midpoint (it charges the lower capacitor;
 * v0 > 0 makes it more negative with currents in phase). */
frac16 mc_vienna(const mc_3ph_t *v, const mc_3ph_t *i, frac16 v0, mc_3ph_t *d);
frac16 mc_vienna_asm(const mc_3ph_t *v, const mc_3ph_t *i, frac16 v0, mc_3ph_t *d);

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
} mc_minp_t;
int16_t mc_minpulse(mc_minp_t *m, mc_3ph_t *duty);
int16_t mc_minpulse_asm(mc_minp_t *m, mc_3ph_t *duty);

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
} mc_dither_t;
int16_t mc_dither(mc_dither_t *d, frac16 duty);
int16_t mc_dither_asm(mc_dither_t *d, frac16 duty);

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

/* Two-degree-of-freedom PI (setpoint weighting, as in ST's and
 * Infineon's speed loops and the ISA PID form): the proportional path
 * sees b r - y, the integral r - y, so a setpoint step overshoots less
 * while load disturbances are rejected as by mc_pi:
 *   e = sat16(r - y),  ep = sat16(sat16(floor(b r / 2^15)) - y),
 *   I = clamp(I + 2 ki e 2^sh, lower 2^16, upper 2^16),
 *   u = clamp(2 kp ep 2^sh + I, ...),  returns u >> 16.
 * b Q15 (0 .. 32767 = 1). Same layout as mc_pi with b in its pad word:
 * 0 kp, 1 ki, 2 sh, 3 upper, 4 lower, 5 b, 6 integ (long). */
typedef struct {
    frac16 kp, ki;
    int16_t sh;
    frac16 upper, lower, b;
    frac32 integ;
} mc_pi2_t;
frac16 mc_pi2(mc_pi2_t *p, frac16 r, frac16 y);
frac16 mc_pi2_asm(mc_pi2_t *p, frac16 r, frac16 y);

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
} mc_pibc_t;
frac16 mc_pibc(mc_pibc_t *p, frac16 e);
frac16 mc_pibc_asm(mc_pibc_t *p, frac16 e);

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
} mc_pr_t;
frac16 mc_pr(mc_pr_t *p, frac16 e);
frac16 mc_pr_asm(mc_pr_t *p, frac16 e);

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
} mc_rc_t;
frac16 mc_rc(mc_rc_t *r, frac16 *buf, frac16 e);
frac16 mc_rc_asm(mc_rc_t *r, frac16 *buf, frac16 e);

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
 * (e.g. from mc_scurve), not the measured speed. Word offsets: 0 kj,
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
} mc_framp_t;
frac16 mc_framp(mc_framp_t *r, frac16 target);
frac16 mc_framp_asm(mc_framp_t *r, frac16 target);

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
} mc_scurve_t;
frac16 mc_scurve(mc_scurve_t *c, frac16 target);
frac16 mc_scurve_asm(mc_scurve_t *c, frac16 target);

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

/* Reference generator (TI DCL's REFGEN): test and commissioning
 * waveforms from a 16-bit phase p (one period per 2^16), with the
 * amplitude ramped toward atgt by arate per call (arate >= 0):
 *   mode 0  static      y1 = sat16(offset + amp)
 *   mode 1  sine        w = mc_sin_q15(p)        (sin(2 pi p / 2^16))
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
} mc_refgen_t;
frac16 mc_refgen(mc_refgen_t *g);
frac16 mc_refgen_asm(mc_refgen_t *g);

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
} mc_foldback_t;
frac16 mc_foldback(const mc_foldback_t *f, frac16 x);
frac16 mc_foldback_asm(const mc_foldback_t *f, frac16 x);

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

/* Exponential moving average: acc += (x - acc) / 2^sh in Q31 (sh 0..15,
 * time constant about 2^sh samples); returns acc in Q15 (truncated). */
typedef struct {
    frac32 acc;
    int16_t sh;
} mc_ema_t;
frac16 mc_ema(mc_ema_t *f, frac16 x);
frac16 mc_ema_asm(mc_ema_t *f, frac16 x);

/* Moving average over the last 2^sh samples (sh 0..15), ring buffer of
 * 2^sh words supplied by the caller (start with buffer and sum zero, idx 0).
 * Returns floor(sum / 2^sh). Word offsets: 0 sum (long), 2 buf (long),
 * 4 sh, 5 idx. */
typedef struct {
    frac32 sum;
    frac16 *buf;
    int16_t sh;
    uint16_t idx;
} mc_mavg_t;
frac16 mc_mavg(mc_mavg_t *f, frac16 x);
frac16 mc_mavg_asm(mc_mavg_t *f, frac16 x);

/* Speed from an angle (TI SPEED_FR, encoder / observer angle): the wrapped
 * angle difference per call, averaged as in mc_ema (Q31 accumulator,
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

/* ---- compensators (TI DCL_DF22 / DF23, CNTL_2P2Z / 3P3Z, NXP PCLIB) ---- */
/* Direct form I: y = b0 x + b1 x1 + b2 x2 [+ b3 x3] + a1 y1 + a2 y2 [+ a3 y3],
 * coefficients Q14 (|c| < 2; a1..a3 stored with the sign that is added, i.e.
 * the negated denominator), result saturated to Q15, then clamped to
 * [lower, upper]; the clamped value is what goes into y1 (anti-windup). */
typedef struct {
    frac16 b0, b1, b2, a1, a2;
    frac16 upper, lower;
    frac16 x1, x2, y1, y2;
} mc_df22_t;
frac16 mc_df22(mc_df22_t *f, frac16 x);
frac16 mc_df22_asm(mc_df22_t *f, frac16 x);
typedef struct {
    frac16 b0, b1, b2, b3, a1, a2, a3;
    frac16 upper, lower;
    frac16 x1, x2, x3, y1, y2, y3;
} mc_df23_t;
frac16 mc_df23(mc_df23_t *f, frac16 x);
frac16 mc_df23_asm(mc_df23_t *f, frac16 x);

/* Notch filter coefficients for mc_df22: zeros on the unit circle at w0,
 * poles at radius r (0 <= r < 1, Q15) on the same angle:
 *   b0 = b2 = 1, b1 = -2 cos w0, a1 = 2 r cos w0, a2 = -r^2   (Q14)
 * w0 is a Q15 angle (1.0 = pi, i.e. half the sample rate). Sets only the
 * five coefficients; the gain away from w0 is about 1 for r near 1. */
void mc_notch(frac16 w0, frac16 r, mc_df22_t *f);
void mc_notch_asm(frac16 w0, frac16 r, mc_df22_t *f);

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
} mc_anf_t;
frac16 mc_anf(mc_anf_t *f, frac16 x);
frac16 mc_anf_asm(mc_anf_t *f, frac16 x);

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
} mc_fir_t;
frac16 mc_fir(mc_fir_t *f, frac16 x);
frac16 mc_fir_asm(mc_fir_t *f, frac16 x);

/* Goertzel single-bin DFT (harmonic measurement, grid impedance and
 * frequency-response analysis; TI DigitalPower SFRA-style tools). Start
 * with s1 = s2 = 0, call mc_goertzel per sample, mc_goertzel_get after N:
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
} mc_goertzel_t;
void mc_goertzel(mc_goertzel_t *g, frac16 x);
void mc_goertzel_asm(mc_goertzel_t *g, frac16 x);
void mc_goertzel_get(const mc_goertzel_t *g, mc_2ph_t *out);
void mc_goertzel_get_asm(const mc_goertzel_t *g, mc_2ph_t *out);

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
} mc_sinc_t;
frac16 mc_sinc(mc_sinc_t *f, uint16_t bits);
frac16 mc_sinc_asm(mc_sinc_t *f, uint16_t bits);

/* ---- square root and vector limit (GFLIB_Sqrt, GFLIB_VectorLimit) ---- */
/* floor(sqrt(x)) of a non-negative Q31 value, as Q15 (x < 0 gives 0). */
frac16 mc_sqrt(frac32 x);
frac16 mc_sqrt_asm(frac32 x);
/* Limit a dq vector to the circle of radius max (Q15, >= 0) with d-axis
 * priority: d is clamped to [-max, max], then q to +/- sqrt(max^2 - d^2). */
void mc_dqlimit(mc_dq_t *v, frac16 max);
void mc_dqlimit_asm(mc_dq_t *v, frac16 max);

/* PMSM dq decoupling (cross-coupling feed-forward, as in TI's and NXP's
 * FOC): with wL = floor(w L / 2^15),
 *   ud = sat(ud - wLq iq),  uq = sat(uq + wLd id + w psi).
 * u holds the current controllers' outputs and is replaced. Scale ld, lq
 * and psi so that w L i and w psi are in voltage units (Q15). Word offsets:
 * 0 ld, 1 lq, 2 psi, 3 w, 4 id, 5 iq (the caller updates w and i). */
typedef struct {
    frac16 ld, lq, psi, w;
    mc_dq_t i;
} mc_decoup_t;
void mc_decouple(const mc_decoup_t *k, mc_dq_t *u);
void mc_decouple_asm(const mc_decoup_t *k, mc_dq_t *u);

/* Current-limiting virtual impedance for a grid-forming inverter (adaptive
 * virtual impedance of grid-forming fault ride-through): the voltage
 * reference drops by (r + jx) i, with r and x growing with the current
 * magnitude above ith, so a grid fault doesn't drive the current past
 * the switches' rating while the inverter stays a voltage source:
 *   mag = mc_sqrt(min(2 (id^2 + iq^2), 2^31 - 1)),
 *   e   = max(0, mag - ith),
 *   r   = sat16(rv + floor(kr e / 2^15)),  x = sat16(xv + floor(kx e / 2^15)),
 *   vd  = sat16(floor((vd 2^15 - r id + x iq) / 2^15)),
 *   vq  = sat16(floor((vq 2^15 - r iq - x id) / 2^15)).
 * v holds the voltage reference and is replaced; returns mag. ith >= 0;
 * kx / kr sets the X/R ratio of the added impedance (high X/R keeps the
 * droop loops working). Word offsets: 0 rv, 1 xv, 2 ith, 3 kr, 4 kx. */
typedef struct {
    frac16 rv, xv, ith, kr, kx;
} mc_vimp_t;
frac16 mc_vimp(const mc_vimp_t *z, const mc_dq_t *i, mc_dq_t *v);
frac16 mc_vimp_asm(const mc_vimp_t *z, const mc_dq_t *i, mc_dq_t *v);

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
 * -w Lq iq on d and w (Ld id + psi) on q, see mc_decouple), r the
 * resistance in voltage units per current unit; sh is 0..3. A step of iref
 * is reached exactly two samples later when the model matches; an
 * inductance estimate above the true one overshoots, and the loop is
 * unstable from twice the true value. Word offsets: 0 r, 1 a, 2 g, 3 sh,
 * 4 up (set to 0, or to the voltage already applied, at start). */
typedef struct {
    frac16 r, a, g;
    int16_t sh;
    frac16 up;
} mc_dbeat_t;
frac16 mc_dbeat(mc_dbeat_t *c, frac16 iref, frac16 i, frac16 e);
frac16 mc_dbeat_asm(mc_dbeat_t *c, frac16 iref, frac16 i, frac16 e);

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
} mc_mpc_t;
int16_t mc_mpc(mc_mpc_t *m, frac16 ia, frac16 ib);
int16_t mc_mpc_asm(mc_mpc_t *m, frac16 ia, frac16 ib);

/* Field weakening (AMCLIB_FW, TI / ST flux weakening): a PI controller on
 * the voltage margin gives the d-axis current reference,
 *   |u| = mc_sqrt(min(2 (ud^2 + uq^2), 2^31 - 1))  (Q15),
 *   id_ref = PI(sat(ulim - |u|)),
 * with the PI's limits set to [id_min, 0]: id_ref stays 0 while |u| is
 * below ulim and goes negative as the voltage reaches it. Word offsets:
 * 0 pi (mc_pi_t), 8 ulim. */
typedef struct {
    mc_pi_t pi;
    frac16 ulim;
} mc_fw_t;
frac16 mc_fw(mc_fw_t *f, const mc_dq_t *u);
frac16 mc_fw_asm(mc_fw_t *f, const mc_dq_t *u);

/* MTPA for an interior PMSM (maximum torque per ampere; TI / ST / NXP
 * MTPA): with dL = Lq - Ld > 0 the optimum satisfies
 * dL id^2 - psi id - dL iq^2 = 0, i.e. id = k - sqrt(k^2 + iq^2) with
 * k = psi / (2 dL) in the current scale (computed once). Here
 *   id = sat(k - mc_sqrt(min(2 (k^2 + iq^2), 2^31 - 1))),
 * valid while k^2 + iq^2 < 1. */
frac16 mc_mtpa(frac16 k, frac16 iq);
frac16 mc_mtpa_asm(frac16 k, frac16 iq);

/* Feedforward field weakening (Microchip AN1292, ST MC SDK feed-forward
 * flux weakening): the d current that puts the steady-state voltage of a
 * PMSM on the limit vmax at speed w,
 *   id = (sqrt((vmax / w)^2 - (lq iq)^2) - psi) / ld,
 * clamped to [idmin, 0]. With every step floored:
 *   r  = min(|mc_div(vmax, w)|, 32767)       flux the voltage allows,
 *   lt = floor(2 lq iq / 2^16),
 *   sq = mc_sqrt(2 r^2 - 2 lt^2)              (0 when negative),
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
 *   f    = min(|mc_div(vmax, w)|, 32767),
 *   kf   = floor(2 k f / 2^16),
 *   h    = mc_sqrt(floor(psi^2 / 8) + kf^2),
 *   psid = -mc_div(floor(kf f / 2^16), (psi >> 2) + h),
 *   psiq = mc_sqrt(2 (f^2 - psid^2)),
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
frac16 mc_torque(const mc_torque_t *k, const mc_dq_t *i);
frac16 mc_torque_asm(const mc_torque_t *k, const mc_dq_t *i);

/* Electrical power limit on the torque current (input power limiting of
 * battery-, PFC- or solar-fed drives; regenerative power limiting so the
 * DC link doesn't overcharge): with a = vd id, s = a + vq iq (the dq
 * power, 2/3 of the inverter output power in Q30),
 *   p = sat16(floor(s / 2^15)),
 *   vq = 0 or -pgen 2^15 <= s <= pmot 2^15: iq unchanged,
 *   s > pmot 2^15:  lim = pmot,  bound upper when vq > 0, lower when vq < 0,
 *   s < -pgen 2^15: lim = -pgen, bound lower when vq > 0, upper when vq < 0,
 *   num = sat16(floor((lim 2^15 - a) / 2^15)), q = mc_div(num, vq),
 *   returns min(iq, q) for an upper bound, max(iq, q) for a lower one.
 * q is the iq at which the power reaches lim with the present voltages,
 * within the 1 LSB truncations of num and q. pmot, pgen >= 0 (pgen = 0
 * forbids regeneration). Word offsets: 0 pmot, 1 pgen, 2 p. */
typedef struct {
    frac16 pmot, pgen;
    frac16 p;
} mc_plim_t;
frac16 mc_plim(mc_plim_t *l, const mc_dq_t *v, frac16 id, frac16 iq);
frac16 mc_plim_asm(mc_plim_t *l, const mc_dq_t *v, frac16 id, frac16 iq);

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
 * 8 piq (mc_pi_t), 16 ki, 17 ku, 18 kw, 19 w, 20 i, 22 u, 24 iest, 26 e. */
typedef struct {
    mc_pi_t pid, piq;
    frac16 ki, ku, kw, w;
    mc_dq_t i, u, iest, e;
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
    mc_2ph_t i, v, iest, z, e;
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
    mc_2ph_t v, i;
    frac32 lam_alpha, lam_beta;
    mc_2ph_t psi;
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
    mc_2ph_t psi, i;
    frac32 lam_alpha, lam_beta, integ;
    mc_2ph_t p;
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

/* DC-link capacitor health monitor (capacitance and ESR by LMS, as in the
 * condition monitoring notes of Infineon, TI and Microchip drives and
 * PFC stages): with the capacitor current ic (input minus load current,
 * e.g. PFC output current minus mc_idc), the bus voltage per sample obeys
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
} mc_capmon_t;
frac16 mc_capmon(mc_capmon_t *c, frac16 v, frac16 ic);
frac16 mc_capmon_asm(mc_capmon_t *c, frac16 v, frac16 ic);

/* Inductance identification (NXP motor parameter identification, ST
 * motor profiler, TI InstaSPIN Ls ID): returns a square-wave voltage +-u
 * (u 0..32767, +u first) of nh calls per half period (nh >= 1), and at
 * the end of each half period takes the current step d = i - iprev since
 * the last one. After nskip half periods (the offset settles) it sums |d|
 * over 2^sh more, then
 *   avg = min(sum >> sh, 32767),   l = mc_div(cl, avg),   done = 1,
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
 *     stage 1: r = mc_div(sat16(va - va0), sat16(ia - ia0)); st += 1,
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
 *   mag = mc_sqrt(min(2 (ad^2 + aq^2), 2^31 - 1)),
 *   psi = mc_div(mag, min(|aw|, 32767)),   done = 1.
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
frac16 mc_keid(mc_keid_t *k, const mc_dq_t *v, const mc_dq_t *i, frac16 w);
frac16 mc_keid_asm(mc_keid_t *k, const mc_dq_t *v, const mc_dq_t *i, frac16 w);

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
 *   th   = mc_atan2(vb, va),  dth = th - th_prev (wraps),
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
uint16_t mc_ophase(mc_ophase_t *o, const mc_3ph_t *i);
uint16_t mc_ophase_asm(mc_ophase_t *o, const mc_3ph_t *i);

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
 *        +-16383, double both while both are within +-8191; mc_atan2(s, c),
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
    mc_dq_t prev, ifund;
    frac16 err, dmag;
} mc_hfi_t;
frac16 mc_hfi(mc_hfi_t *h, const mc_dq_t *i);
frac16 mc_hfi_asm(mc_hfi_t *h, const mc_dq_t *i);

/* Resolver carrier demodulation (TI's C2000 resolver-to-digital reference
 * design, NXP and Infineon resolver application notes). The sine and cosine
 * windings vs, vc are sampled with the excitation carrier ref (the sampled
 * carrier, or +-32767 for sign demodulation) and each product is low-pass
 * filtered (first order, 2^-sh, 32-bit state):
 *   s += (2 vs ref - s) >> sh,  c += (2 vc ref - c) >> sh   (Q31)
 *   ys = s >> 16, yc = c >> 16
 *   mag = sat16((2 ys ys + 2 yc yc) >> 16)
 * Both channels see the same carrier waveform, so the double-frequency
 * ripple is common to s and c and cancels in mc_atan2(ys, yc) or in a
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

/* ---- DC-bus ripple elimination (GMCLIB_ElimDcBusRip, TI SVGEN ripple
 * compensation) ---- */
/* out = in * mod / udc per component (mod, udc Q15, udc > 0): the voltage
 * command scaled by the measured DC bus so the output voltage doesn't
 * follow its ripple. |in * mod| / udc is truncated toward zero; results at
 * or beyond full scale saturate (to 32767 or -32768), as does any non-zero
 * result for udc < 2. */
void mc_ripple(const mc_2ph_t *in, frac16 mod, frac16 udc, mc_2ph_t *out);
void mc_ripple_asm(const mc_2ph_t *in, frac16 mod, frac16 udc, mc_2ph_t *out);

/* ---- power factor correction current reference (TI PFC_ICMD, Microchip
 * / Infineon average-current PFC) ---- */
/* iref = vpi vin / vrms^2: the voltage loop's output shapes the current
 * like the input voltage, and dividing by vrms^2 (the feed-forward) keeps
 * the loop gain independent of the line voltage. With den =
 * floor(vrms^2 / 2^15), |vpi vin| / den is truncated toward zero and
 * saturates as in mc_ripple (den < 2 saturates any non-zero result). */
frac16 mc_pfc_iref(frac16 vpi, frac16 vin, frac16 vrms);
frac16 mc_pfc_iref_asm(frac16 vpi, frac16 vin, frac16 vrms);

/* Boost PFC duty feedforward (TI's digital power PFC, Van de Sype's duty
 * ratio feedforward): in CCM the boost needs d = 1 - (|vac| - vL) / vbus,
 * with vL = L di/dt the voltage the inductor needs to follow the current
 * reference. Feeding this forward leaves the current PI only the error,
 * which removes the zero-crossing distortion of a PI-only loop:
 *   di  = sat(iref - iprev), iprev = iref,
 *   vL  = floor(kl di / 2^15)               kl = L / (Ts Vscale) in Q15,
 *   r   = mc_div(sat(|vac| - vL), vbus),
 *   dff = sat(32767 - r),
 *   d   = clamp(floor(kff dff / 2^15) + dpi, dmin, dmax),
 * dpi the current controller's output (the caller writes it), kff 0..1
 * the feedforward share. Returns d. Word offsets: 0 kff, 1 kl, 2 dmin,
 * 3 dmax, 4 iprev, 5 dpi. */
typedef struct {
    frac16 kff, kl, dmin, dmax, iprev, dpi;
} mc_pffd_t;
frac16 mc_pffd(mc_pffd_t *p, frac16 vac, frac16 vbus, frac16 iref);
frac16 mc_pffd_asm(mc_pffd_t *p, frac16 vac, frac16 vbus, frac16 iref);

/* PFC input capacitor current compensation (TI digital power PFC
 * reference designs, Infineon / ST PFC application notes): the EMI
 * filter's X capacitor ahead of the bridge draws C dvac/dt, which leads
 * the line voltage and lowers the power factor at light load. Taking it
 * out of the inductor current reference makes the line current follow
 * iref:
 *   d  = sat16(vac - vprev), vprev = vac,
 *   ic = floor(kc d / 2^sh)                (gain kc / 2^sh = C / (Ts R)
 *                                           in the current per voltage
 *                                           scaling R),
 *   o  = iref - ic (vac >= 0), iref + ic (vac < 0),
 * returns o clamped to 0 .. 32767 (a boost can't draw negative current).
 * kc 0 .. 32767, sh 0 .. 15. Word offsets: 0 kc, 1 sh, 2 vprev. */
typedef struct {
    frac16 kc;
    int16_t sh;
    frac16 vprev;
} mc_pfccap_t;
frac16 mc_pfccap(mc_pfccap_t *c, frac16 vac, frac16 iref);
frac16 mc_pfccap_asm(mc_pfccap_t *c, frac16 vac, frac16 iref);

/* Boost PFC duty feedforward in mixed conduction mode (TI / Microchip /
 * Infineon digital PFC at light load and near the zero crossings): in DCM
 * the boost needs a shorter duty than 1 - vin / vo for the same average
 * current, d^2 = K i (1 - vin / vo) / vin with K = 2 L fs I / V (the
 * current and voltage scales), and the right duty is the smaller one:
 *   dc = 32767 - mc_div(vin, vo)                       (CCM),
 *   g  = floor(k i / 2^15),  u = mc_div(g, vin)        (K i / vin),
 *   x  = clamp(2 u dc 2^sh, 0, 2^31 - 1)               (d^2, Q31),
 *   dd = mc_sqrt(x)                                    (DCM),
 * returns min(dc, dd) (a saturated u means dd >= dc anyway). k / 2^(15 -
 * sh) = K; vin >= 0, vo > 0, k >= 0, sh 0 .. 15. Word offsets: 0 k,
 * 1 sh. */
typedef struct {
    frac16 k;
    int16_t sh;
} mc_pfcmcm_t;
frac16 mc_pfcmcm(const mc_pfcmcm_t *c, frac16 vin, frac16 vo, frac16 i);
frac16 mc_pfcmcm_asm(const mc_pfcmcm_t *c, frac16 vin, frac16 vo, frac16 i);

/* Critical conduction mode (CrM / TCM) boost PFC timing (TI's CrM
 * totem-pole references, Infineon / ST CrM PFC): with a constant on-time
 * from the voltage loop, the inductor current ramps up for ton and back
 * to zero in ton vin / (vo - vin), so the cycle average is vin ton / 2L,
 * a resistive input. tzvs adds the time the current runs negative to
 * discharge the switch node (zero-voltage switching; 0 for plain CrM).
 * All times in timer ticks (0 .. 32767):
 *   q    = floor(ton vin / (vo - vin)), 32767 when that is >= 32768 or
 *          vo <= vin,
 *   toff = sat16(q + tzvs),
 *   returns the period clamp(ton + toff, tmin, tmax) (tmax: the lowest
 *   switching frequency, DCM below it; tmin: the highest).
 * ton, tzvs >= 0, vin >= 0, tmin <= tmax. Word offsets: 0 ton, 1 tzvs,
 * 2 tmin, 3 tmax, 4 toff (written). */
typedef struct {
    int16_t ton, tzvs, tmin, tmax, toff;
} mc_crm_t;
int16_t mc_crm(mc_crm_t *c, frac16 vin, frac16 vo);
int16_t mc_crm_asm(mc_crm_t *c, frac16 vin, frac16 vo);

/* Four-switch buck-boost duty allocation (TI four-switch buck-boost
 * references, Microchip 4SWBB, ADI LTC378x mode logic): one conversion
 * ratio M = vo / vin = dbuck / (1 - dboost) split over the two legs so
 * that the mode changes without a step. The boost leg keeps at least dmin
 * (bootstrap refresh) and the buck leg at most dmax:
 *   a = floor(vo (32767 - dmin) / 2^15),  b = floor(dmax vin / 2^15),
 *   vin <= 0:  dbuck 0, dboost dmin                       (off),
 *   a <= b:    dbuck max(0, mc_div(a, vin)), dboost dmin  (buck),
 *   a > b:     dbuck dmax, dboost 32767 - mc_div(b, vo)   (boost),
 * returns dbuck, writes dboost. dmax, dmin 0 .. 32767. The inductor
 * current is io / (1 - dboost): about io near M = 1 instead of 2 io for
 * one duty on both legs. Word offsets: 0 dmax, 1 dmin, 2 dboost
 * (written). */
typedef struct {
    frac16 dmax, dmin, dboost;
} mc_fsbb_t;
frac16 mc_fsbb(mc_fsbb_t *c, frac16 vin, frac16 vo);
frac16 mc_fsbb_asm(mc_fsbb_t *c, frac16 vin, frac16 vo);

/* Flying capacitor balancing for a 3-level flying capacitor leg (3-level
 * FC boost of PV / EV chargers, TI and Infineon FCML references): the
 * outer and inner top switches run at da and db on carriers 180 degrees
 * apart; the capacitor current (da - db) ix pulls vfc to vo / 2 when the
 * duty difference follows the error and the current direction:
 *   e  = sat16(vfc - (vo >> 1)),
 *   p  = clamp((kb e) >> sh, -dlim, dlim), negated when i < 0,
 *   da = clamp(d + p, 0, 32767),  db = clamp(d - p, 0, 32767),
 * returns da, writes db. i is the current into the switch node (the boost
 * inductor current; minus the phase current of an inverter leg), only its
 * sign is used. The gain is kb / 2^sh (sh 15: kb in Q15); kb >= 0,
 * sh 0 .. 15, dlim 0 .. 32767. Word offsets: 0 kb, 1 sh, 2 dlim, 3 i,
 * 4 db (written). */
typedef struct {
    frac16 kb;
    int16_t sh;
    frac16 dlim, i, db;
} mc_fcbal_t;
frac16 mc_fcbal(mc_fcbal_t *c, frac16 d, frac16 vfc, frac16 vo);
frac16 mc_fcbal_asm(mc_fcbal_t *c, frac16 d, frac16 vfc, frac16 vo);

/* Bidirectional CLLLC resonant converter, hybrid PFM and phase shift
 * control (TI TIDM-02002 CLLLC, Infineon / ST bidirectional OBC
 * references): at light load frequency alone cannot lower the gain below
 * about Lm / (Lm + Lr), so under ups the period stays at pmin and the
 * active bridge's legs are phase shifted (fundamental cos(pi ps / per)).
 * Each power direction has its own set (dir >= 0 forward: primary bridge
 * active, the secondary rectifies; dir < 0 the other way):
 *   p   = d[dir < 0],  act = dir < 0,  e = u - p.ups (32 bits),
 *   e >= 0:  per = sat16(pmin + floor(sat16(e) kf / 2^15)),  ps = 0,
 *   e < 0:   per = pmin,  ps = min(floor(sat16(-e) kps / 2^15), psmax),
 * returns per (timer ticks). u is the voltage controller's gain request;
 * the gain rises with u through the whole range (phase shift to 0, then
 * the frequency down from 1 / pmin). Word offsets: forward 0 pmin, 1 kf,
 * 2 ups, 3 kps, 4 psmax, reverse 5 .. 9, 10 per, 11 ps, 12 act. */
typedef struct {
    int16_t pmin, kf;
    frac16 ups;
    int16_t kps, psmax;
} mc_clllc_dir_t;
typedef struct {
    mc_clllc_dir_t d[2];
    int16_t per, ps, act;
} mc_clllc_t;
int16_t mc_clllc(mc_clllc_t *c, frac16 u, frac16 dir);
int16_t mc_clllc_asm(mc_clllc_t *c, frac16 u, frac16 dir);

/* Totem-pole bridgeless PFC leg logic (TI TIDM-1007 / Infineon / ST):
 * polarity of vac with a dead band around the zero crossing and hysteresis,
 *   pol 0 -> +1 when vac > vth, -> -1 when vac < -vth
 *   pol +1 -> 0 when vac < vth >> 1, pol -1 -> 0 when vac > -(vth >> 1)
 * (both in one call when vac jumps across), soft start of the fast leg
 * after each change (lim = 0 on a change, then lim = sat(lim + step)
 * every call, d clamped to 0 .. lim), and the swap of the fast leg's roles:
 *   pol +1: the low-side fast switch boosts with duty d, the slow leg's
 *           low-side switch is on; returns the high-side duty 32767 - d
 *   pol -1: the high-side fast switch boosts; returns d
 *   pol  0: all switches off (the caller disables the PWM); returns 0
 * d is the boost duty from the current loop (0 .. 32767), vth 0 .. 32767.
 * pol in the struct drives the slow leg. Word offsets: 0 vth, 1 step,
 * 2 pol, 3 lim. */
typedef struct {
    frac16 vth;
    frac16 step;
    int16_t pol;
    frac16 lim;
} mc_ttpfc_t;
frac16 mc_ttpfc(mc_ttpfc_t *t, frac16 vac, frac16 d);
frac16 mc_ttpfc_asm(mc_ttpfc_t *t, frac16 vac, frac16 d);

/* ---- dual active bridge, single phase shift (TI / Infineon DAB) ---- */
/* The transferred power is P = Pmax 4 phi (1 - phi) with phi the phase
 * shift in units of pi (0 .. 1/2). Returns the phase for a power command
 * p (Q15 of Pmax, the sign giving the direction):
 *   phi = (1 - mc_sqrt(min(2^31 - 1, (1 - |p|) 2^31))) / 2, sign of p,
 * as a Q15 angle (1.0 = pi; 16384 = 90 degrees). */
frac16 mc_dab_phase(frac16 p);
frac16 mc_dab_phase_asm(frac16 p);

/* Dual active bridge, extended phase shift (TI / Infineon DAB at voltage
 * mismatch): the bridge with the higher voltage gets an inner shift D1
 * (its pulses shortened to 1 - D1 of a half period), the other stays a
 * square wave shifted by D2 from the first bridge's leading leg. With
 * D1 = 1 - m (m = the lower voltage over the higher, reflected) the
 * volt-seconds match, which cuts the circulating current at light load.
 * Power in units of the single-phase-shift maximum, D in half periods:
 *   D2 >= D1:  p = 4 (D2 (1 - D2) - D1 (1 + D1 - 2 D2) / 2)
 *   D2 <  D1:  p = 2 (2 D2 - D1 + D1^2 - 2 D1 D2)
 * Integer form (1 = 32768): a = min(|p|, 32767), d1 = 32768 - m;
 *   2 d1^2 + 65536 a > 2^31 (beyond 1 - D1^2): d1 = mc_sqrt((32768 - a) 65536),
 *   q = 32768 - d1, e = floor(d1 q / 2^15),
 *   a >= 2 e: d2 = (32768 + d1 - mc_sqrt(clamp(2^31 - 2 d1^2 - 65536 a))) >> 1
 *   else:     d2 = mc_div((a + 2 e) >> 2, q),
 * (clamp to 0 .. 2^31 - 1), d2 negated for p < 0. Writes d1 (Q15 of a half
 * period), returns d2 (the sign gives the direction). m 1 .. 32767. */
frac16 mc_dabeps(frac16 *d1, frac16 p, frac16 m);
frac16 mc_dabeps_asm(frac16 *d1, frac16 p, frac16 m);

/* LLC resonant converter: switching period from the voltage controller and
 * burst mode at light load (TI DigitalPower LLC, Infineon ICL5102 style).
 * The controller output u asks for gain: more gain is a lower frequency,
 *   period = pmin + floor(max(u, 0) pspan / 2^15)  (timer ticks),
 * from pmin (highest frequency) to pmin + pspan (lowest). Below uoff the
 * converter cannot go lighter by frequency, so the PWM stops (en = 0)
 * until u rises above uon (uoff < uon: hysteresis, the output then charges
 * in bursts). Returns en; the caller gates the PWM with it and loads
 * period. Needs pspan >= 0 and pmin + pspan <= 32767. Word offsets:
 * 0 pmin, 1 pspan, 2 uoff, 3 uon, 4 en, 5 period. */
typedef struct {
    int16_t pmin, pspan;
    frac16 uoff, uon;
    int16_t en, period;
} mc_llc_t;
int16_t mc_llc(mc_llc_t *c, frac16 u);
int16_t mc_llc_asm(mc_llc_t *c, frac16 u);

/* Adaptive synchronous-rectifier timing for an LLC converter (the SR
 * on-time tracking of TI's and Infineon's digital LLC controllers): the SR
 * gate should end just before the secondary current reaches zero. Each
 * half cycle the capture hardware reports the body-diode conduction tbd
 * after the SR turned off (ticks), or tbd < 0 when the current reversed
 * (the SR stayed on too long). Per call with the switching period per
 * (ticks) and the load current i:
 *   i > ion: en = 1;  i < ioff: en = 0  (ioff <= ion, hysteresis),
 *   en = 0: ton = tmin, return 0,
 *   tbd < 0: ton -= kdn,  else tbd > tgt: ton += kup,
 *   ton = max(min(ton, floor(per / 2) - tdead), tmin)  (32-bit sums),
 * returns ton. A small kup creeps up on the conduction end, a large kdn
 * backs off at once from a reversal; tgt leaves a short diode
 * conduction as margin. tdead >= 0, kup, kdn >= 0. Word offsets: 0 tgt, 1 kup, 2 kdn, 3 tmin,
 * 4 tdead, 5 ion, 6 ioff, 7 en, 8 ton. */
typedef struct {
    int16_t tgt, kup, kdn, tmin, tdead;
    frac16 ion, ioff;
    int16_t en, ton;
} mc_srllc_t;
int16_t mc_srllc(mc_srllc_t *s, uint16_t per, int16_t tbd, frac16 i);
int16_t mc_srllc_asm(mc_srllc_t *s, uint16_t per, int16_t tbd, frac16 i);

/* Phase-shifted full bridge (TI PSFB DC-DC reference design, Infineon and
 * Microchip PSFB notes): the phase shift between the leading and the
 * lagging leg from the voltage/current controller, dead times that follow
 * the load (the lagging leg has only the leakage inductance's energy for
 * zero-voltage switching, so it needs a longer dead time at light load)
 * and synchronous-rectifier enable with hysteresis on the load current:
 *   phase = phmin + floor(max(u, 0) phspan / 2^15)
 *   dta   = dal + floor(max(il, 0) das / 2^15)      (leading leg)
 *   dtb   = dbl + floor(max(il, 0) dbs / 2^15)      (lagging leg)
 *   sren: off when il < sroff, on when il > sron (sroff < sron)
 * The spans may be negative (dead time falling with load); every result
 * must fit in int16. Returns phase (timer ticks). Word offsets: 0 phmin,
 * 1 phspan, 2 dal, 3 das, 4 dbl, 5 dbs, 6 sroff, 7 sron, 8 sren, 9 phase,
 * 10 dta, 11 dtb. */
typedef struct {
    int16_t phmin, phspan, dal, das, dbl, dbs;
    frac16 sroff, sron;
    int16_t sren, phase, dta, dtb;
} mc_psfb_t;
int16_t mc_psfb(mc_psfb_t *p, frac16 u, frac16 il);
int16_t mc_psfb_asm(mc_psfb_t *p, frac16 u, frac16 il);

/* Digital peak current mode with slope compensation (TI's PCMC buck and
 * PSFB designs do it with a comparator and a DAC ramp; this predicts the
 * duty instead, from the current i0 sampled at the start of the period).
 * m1 and m2 are the rising and falling inductor-current slopes per full
 * period (for a buck: (vin - vo) T / L and vo T / L, the caller updates
 * them), ka the compensation ramp as a fraction of m2 (0.5 keeps every
 * duty stable). The switch turns off where the current meets the
 * compensated reference, i0 + m1 d = iref - ma d:
 *   ma    = floor(2 ka m2 / 2^16),  den = sat16(m1 + ma),
 *   d     = clamp(mc_div(sat16(iref - i0), den), dmin, dmax),
 *   ipk   = sat16((i0 2^16 + 2 m1 d) >> 16)            predicted peak,
 *   inext = sat16((i0 2^16 + 2 m1 d + 2 m2 d - m2 2^16) >> 16)
 *                                         predicted next valley.
 * m1, m2, ka, dmin >= 0. A current error decays by (ma - m2) / (m1 + ma)
 * per period: with ma = 0 above d = 0.5 it grows (subharmonic
 * oscillation), as in analog peak current mode. Returns d. Word offsets:
 * 0 m1, 1 m2, 2 ka, 3 dmin, 4 dmax, 5 d, 6 ipk, 7 inext. */
typedef struct {
    frac16 m1, m2, ka, dmin, dmax;
    frac16 d, ipk, inext;
} mc_pcmc_t;
frac16 mc_pcmc(mc_pcmc_t *c, frac16 iref, frac16 i0);
frac16 mc_pcmc_asm(mc_pcmc_t *c, frac16 iref, frac16 i0);

/* Light-load burst mode (TI's LLC and PFC burst mode, Infineon's and ST's
 * resonant controllers): when the voltage loop asks for less than the
 * converter can deliver efficiently, the switching stops and restarts in
 * bursts at a fixed floor duty. Per call with the loop output u:
 *   cnt = min(cnt + 1, 32767)
 *   en and u < uoff and cnt >= minon:   en = 0, cnt = 0
 *   !en and u > uon and cnt >= minoff:  en = 1, cnt = 0, nb += 1 (wraps)
 *   d = en ? max(u, umin) : 0
 * uoff < uon, umin around uon (the burst power level). Freeze or clamp the
 * loop's integrator while off (as mc_pi's limits do) so u rises as the
 * output droops. nb counts bursts. Returns d. Word offsets: 0 uoff, 1 uon,
 * 2 umin, 3 minon, 4 minoff, 5 en, 6 cnt, 7 nb, 8 d. */
typedef struct {
    frac16 uoff, uon, umin;
    int16_t minon, minoff, en, cnt, nb;
    frac16 d;
} mc_burst_t;
frac16 mc_burst(mc_burst_t *b, frac16 u);
frac16 mc_burst_asm(mc_burst_t *b, frac16 u);

/* Valley switching for a quasi-resonant flyback with valley lock (the
 * valley selection with hysteresis of Infineon's and ST's QR controllers
 * and TI's valley-switching flyback; it stops valley hopping, audible as
 * noise, when the load sits between two valleys). All times in timer
 * ticks, 0..32767: treq the off time the loop asks for (period minus on
 * time), tdem the demagnetization time, tring the ringing period after
 * it. Valley v (v >= 1) lies at
 *   tv(v) = tdem + floor(tring / 2) + (v - 1) tring          (32 bits),
 *   k     = smallest v in 1..nmax with tv(v) >= treq, else nmax,
 *   n     = clamp(n, 1, nmax),
 *   k > n:                                         n = k,
 *   k < n and treq + h <= tv(n - 1):               n = k,
 *   toff  = min(tv(n), 32767).
 * A later valley is taken at once (the period never ends early), an
 * earlier one only when treq has dropped h ticks below the previous
 * valley. nmax 1..15, h >= 0. Returns toff. Word offsets: 0 nmax, 1 h,
 * 2 n, 3 toff. */
typedef struct {
    int16_t nmax, h, n, toff;
} mc_qrv_t;
int16_t mc_qrv(mc_qrv_t *q, int16_t treq, int16_t tdem, int16_t tring);
int16_t mc_qrv_asm(mc_qrv_t *q, int16_t treq, int16_t tdem, int16_t tring);

/* Primary-side regulation knee sampling for a flyback (TI UCC287xx /
 * Infineon / ON digital PSR): after turn-off the auxiliary winding shows
 * n (vo + vf + isec R), falling as the secondary current decays; when the
 * current reaches zero (the knee) the winding rings down. The sample just
 * before that collapse is the best primary-side measure of vo. Called per
 * ADC sample from turn-off (the caller clears k and done each cycle):
 *   k = min(k + 1, 32767);  done: return 0,
 *   k > blank and vp - v > dth (32 bits):  vknee = vp, done = 1, return 1,
 *   else vp = v, return 0.
 * blank skips the leakage ringing; dth is a drop per sample larger than
 * the plateau slope and the noise. Word offsets: 0 dth, 1 blank, 2 k,
 * 3 vp, 4 vknee, 5 done. */
typedef struct {
    frac16 dth;
    int16_t blank, k;
    frac16 vp, vknee;
    int16_t done;
} mc_psr_t;
int16_t mc_psr(mc_psr_t *c, frac16 v);
int16_t mc_psr_asm(mc_psr_t *c, frac16 v);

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

/* Qi wireless power transmitter control (the WPC power transfer PID):
 * each control error packet ce (-128 .. 127) from the receiver sets the
 * primary coil current target and restarts the integrator,
 *   mc_qi_ce:  id = sat16(ia + floor(ia ce / 128)),  ip = 0,
 *              ep = sat16(id - ia),
 * then each control iteration (tinner) moves the operating point
 * (frequency, duty or rail voltage):
 *   e  = sat16(id - ia),  de = sat16(e - ep),  ep = e,
 *   v  = sat32(2 kp e + 2 kd de) doubled sh times (saturating),
 *   ip = clamp(ip + 2 ki e, +-mi 2^16)   (32 bits),
 *   pid = clamp(v >> 16 + ip >> 16, +-mpid),
 *   op = clamp(op + floor(-sv pid / 2^15), opmin, opmax),  returned.
 * sv > 0 when a lower op gives more current (frequency above resonance),
 * sv < 0 when a higher one does (duty, rail voltage). mi, mpid >= 0.
 * Word offsets: 0 ip (long), 2 kp, 3 ki, 4 kd, 5 sh, 6 mi, 7 mpid, 8 sv,
 * 9 opmin, 10 opmax, 11 id, 12 ep, 13 op. */
typedef struct {
    frac32 ip;
    frac16 kp, ki, kd;
    int16_t sh;
    frac16 mi, mpid, sv, opmin, opmax, id, ep, op;
} mc_qi_t;
void mc_qi_ce(mc_qi_t *c, int16_t ce, frac16 ia);
void mc_qi_ce_asm(mc_qi_t *c, int16_t ce, frac16 ia);
frac16 mc_qi(mc_qi_t *c, frac16 ia);
frac16 mc_qi_asm(mc_qi_t *c, frac16 ia);

/* Hybrid LED dimming: analog (current) dimming at the top, where the
 * colour shift is small, PWM at a fixed current bt below it, and analog
 * again under the minimum pulse dmin. b (< 0 reads as 0) is the
 * brightness command, made perceptual by g != 0 (y = b^2):
 *   y = g ? (b b) >> 15 : b,
 *   y >= bt:  duty = 32767, return y,
 *   d = sat32(2 kd y) doubled sd times (saturating) >> 16,
 *   d >= dmin:  duty = d, return bt,
 *   else  duty = dmin, return sat32(2 ki y) doubled si times >> 16,
 * the returned value being the current reference. kd 2^sd = 1 / bt and
 * ki 2^si = 1 / dmin (sd, si 0 .. 15) keep the light iref duty = y.
 * Word offsets: 0 bt, 1 kd, 2 sd, 3 dmin, 4 ki, 5 si, 6 g. */
typedef struct {
    frac16 bt, kd;
    int16_t sd;
    frac16 dmin, ki;
    int16_t si, g;
} mc_leddim_t;
frac16 mc_leddim(const mc_leddim_t *c, frac16 b, frac16 *duty);
frac16 mc_leddim_asm(const mc_leddim_t *c, frac16 b, frac16 *duty);

/* AC input brown-in / brown-out and dropout detection (PFC front ends),
 * per sample v of the line voltage:
 *   a = sat16(|v|),  cnt = min(cnt + 1, 32767),  pk = max(pk, a),
 *   polarity s = 1 when v > vz, 0 when v < -vz, else unchanged (sgn),
 *   s != sgn (zero crossing):  sgn = s, vpk = pk, pk = 0, cnt = 0, and
 *       the half cycle counts when ok ? vpk < voff : vpk >= von:
 *       counted: ++hc >= nh: ok = !ok, hc = 0;  else hc = 0,
 *   low = a < vlow ? min(low + 1, 32767) : 0,
 *   cnt >= tmax (no crossing: line lost or DC):  ok = 0, hc = 0,
 *   return ok | (low >= tdrop) << 1   (bit 1: dropout, ride on hold-up).
 * von > voff gives the brown-in / brown-out hysteresis on the half-cycle
 * peak. Word offsets: 0 von, 1 voff, 2 nh, 3 vz, 4 vlow, 5 tdrop,
 * 6 tmax, 7 pk, 8 vpk, 9 sgn, 10 cnt, 11 low, 12 hc, 13 ok. */
typedef struct {
    frac16 von, voff;
    int16_t nh;
    frac16 vz, vlow;
    int16_t tdrop, tmax;
    frac16 pk, vpk;
    int16_t sgn, cnt, low, hc, ok;
} mc_brown_t;
int16_t mc_brown(mc_brown_t *c, frac16 v);
int16_t mc_brown_asm(mc_brown_t *c, frac16 v);

/* Synchronizing check and phase matching before an inverter or a genset
 * closes onto a live grid (sync-check relay, ANSI 25; the grid
 * reconnection of grid-forming inverters). m holds the two PLL outputs,
 * 0 ug, 1 fg, 2 thg (grid), 3 ui, 4 fi, 5 thi (own side), angles with
 * 65536 = 2 pi:
 *   eth  = thg - thi (wrapping),
 *   trim = clamp(floor(kth eth / 2^15), +-fmax)   (add to the own
 *          frequency command so the phase closes),
 *   in   = sat16(|ug - ui|) <= dv, sat16(|fg - fi|) <= df,
 *          sat16(|eth|) <= dth,
 *   cnt  = in ? min(cnt + 1, 32767) : 0,  return cnt >= n (close permit).
 * Word offsets: 0 dv, 1 df, 2 dth, 3 n, 4 kth, 5 fmax, 6 cnt, 7 trim. */
typedef struct {
    frac16 dv, df, dth;
    int16_t n;
    frac16 kth, fmax;
    int16_t cnt;
    frac16 trim;
} mc_sync_t;
int16_t mc_sync(mc_sync_t *c, const frac16 *m);
int16_t mc_sync_asm(mc_sync_t *c, const frac16 *m);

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

/* High-resolution duty by sigma-delta error feedback (digital power on
 * PWM timers without HRPWM, or a few counts per period at MHz switching:
 * the dithering of TI's and Microchip's digital power notes). Returns
 * the compare count for duty (Q15, < 0 reads as 0) of a period per:
 *   y = per duty + e1 (+ e1 - e2 when ord: second-order shaping),
 *   n = y >> 15;  n > cmax or n < cmin: clamp, e1 = e2 = 0,
 *   else e2 = e1, e1 = y & 0x7fff;  return n.
 * The fraction rides on the next periods, so the average count is
 * per duty and its error is pushed above the output filter.
 * Word offsets: 0 per, 1 cmin, 2 cmax, 3 ord, 4 e1, 5 e2. */
typedef struct {
    int16_t per, cmin, cmax, ord, e1, e2;
} mc_hrduty_t;
int16_t mc_hrduty(mc_hrduty_t *c, frac16 duty);
int16_t mc_hrduty_asm(mc_hrduty_t *c, frac16 duty);

/* Residual current monitoring for a transformerless PV inverter (the
 * RCMU of IEC 62109-2 / VDE 0126-1-1 in TI's and Infineon's PV inverter
 * designs: trip on a sudden rise of 30, 60 or 150 mA within 0.3, 0.15
 * or 0.04 s, and on 300 mA continuous). Called once per line cycle with
 * the residual current's RMS i; ring holds the last m + 1 values
 * (m = 2^k - 1, at most 15; fill it with the first value at start):
 *   ref  = min(ring),  ring[idx] = i,  idx = (idx + 1) & m,
 *   jump = sat16(i - ref),
 *   level j = 0 .. 2: x = jump,  j = 3: x = i,
 *       cnt[j] = x > thr[j] ? min(cnt[j] + 1, 32767) : 0,
 *       cnt[j] >= nt[j]: trip |= 1 << j   (latched),
 *   return trip.
 * Word offsets: 0 m, 1 idx, 2 trip, 3 thr[4], 7 nt[4], 11 cnt[4],
 * 15 ring[16]. */
typedef struct {
    int16_t m, idx, trip;
    frac16 thr[4];
    int16_t nt[4], cnt[4];
    frac16 ring[16];
} mc_rcmu_t;
int16_t mc_rcmu(mc_rcmu_t *c, frac16 i);
int16_t mc_rcmu_asm(mc_rcmu_t *c, frac16 i);

/* PV array insulation resistance before connection (IEC 62109-2 Riso
 * test; the switched-resistor "unbalanced bridge" of TI's and
 * Infineon's string inverter designs). A known Rs is switched from PV+
 * to ground (state 1) and then from PV- to ground (state 2); v holds the
 * settled magnitudes 0 V+1, 1 V-1, 2 V+2, 3 V-2 (PV+ to ground, ground to
 * PV-; v >= 0 with V+ + V- <= 1). With
 *   det2 = 2 (V-1 V+2 - V+1 V-2),  u1 = sat16(V+1 + V-1),
 *   u2 = sat16(V+2 + V-2),
 *   r[0] = Rp / Rs = q(det2, 2 V-2 u1),  r[1] = Rn / Rs = q(det2, 2 V+1 u2),
 *   q(n, d) = n <= 0 ? 0 : n >= d 2^rsh ? 32767 : floor(n 2^15 / (d 2^rsh)),
 * the results read Rs 2^rsh at full scale (rsh 0 .. 3); returns the
 * smaller one. */
frac16 mc_riso(const frac16 *v, int16_t rsh, frac16 *r);
frac16 mc_riso_asm(const frac16 *v, int16_t rsh, frac16 *r);

/* Hiccup over-current protection with soft-start retry (TI's and
 * Microchip's digital power fault handling): per sample with the
 * current i and the target reference vref, returns the reference to use
 * (0 while off):
 *   st 0 (run):  i > ilim: ++oc >= nocp: trip: st = ++ntry > nretry ?
 *                    2 : 1, cnt = oc = 0, ref = 0, return 0;
 *                else oc = 0;
 *                cnt = min(cnt + 1, 32767);  cnt >= tok: ntry = 0;
 *                ref = min(ref + step, vref)  (soft start; step >= 0),
 *   st 1 (off):  ++cnt >= toff: st = 0, cnt = oc = 0;  ref = 0, return 0,
 *   other (latched): return 0 until the caller resets st.
 * Word offsets: 0 ilim, 1 nocp, 2 toff, 3 step, 4 nretry, 5 tok, 6 st,
 * 7 cnt, 8 oc, 9 ntry, 10 ref. */
typedef struct {
    frac16 ilim;
    int16_t nocp, toff;
    frac16 step;
    int16_t nretry, tok, st, cnt, oc, ntry;
    frac16 ref;
} mc_hiccup_t;
frac16 mc_hiccup(mc_hiccup_t *c, frac16 i, frac16 vref);
frac16 mc_hiccup_asm(mc_hiccup_t *c, frac16 i, frac16 vref);

/* Load sharing between parallel power modules over a share bus (the
 * UCC39002 max-share scheme and average-share buses of TI's and
 * Infineon's parallel PSU designs). Each module drives its own current
 * onto the bus (diode-OR: the bus carries the largest; resistors: the
 * average) and trims its voltage reference with the returned value:
 *   e = sat16(ibus - iown),  a = sat16(|e|),
 *   cnt = a > ef ? min(cnt + 1, 32767) : 0;  cnt >= nf: fault = 1
 *       (latched: the module cannot follow the bus),
 *   a <= db: e = 0  (deadband),
 *   t = clamp(t + 2 ki e, tmin 2^16, tmax 2^16)  (32 bits),  return t >> 16.
 * tmin 0 for max-share (slaves only trim up), -tmax for average share.
 * Word offsets: 0 t (long), 2 ki, 3 db, 4 tmin, 5 tmax, 6 ef, 7 nf,
 * 8 cnt, 9 fault. */
typedef struct {
    frac32 t;
    frac16 ki, db, tmin, tmax, ef;
    int16_t nf, cnt, fault;
} mc_lshare_t;
frac16 mc_lshare(mc_lshare_t *c, frac16 iown, frac16 ibus);
frac16 mc_lshare_asm(mc_lshare_t *c, frac16 iown, frac16 ibus);

/* Low-voltage ride-through reactive current injection (grid codes
 * VDE-AR-N 4110/4120 and ENTSO-E RfG; the fault ride-through of TI's,
 * Infineon's and ST's solar and storage inverter references). u is the
 * positive-sequence voltage magnitude and i holds the current requests
 * (d active, q reactive, q > 0 capacitive); i is replaced by the
 * references:
 *   dv = sat16(u - un),  |dv| > db (fault, returns 1):
 *     e = dv - db (dv > 0) or dv + db,
 *     q = sat32(q 2^16 - sat32(2 k e 2^sh)) >> 16  (k e 2^sh in Q15),
 *     q, d limited to the circle imax with q priority (mc_dqlimit with
 *       d and q swapped),  ilim = |d|;
 *   otherwise (returns 0): ilim = min(ilim + rr, imax), d clamped to
 *     +-ilim, then mc_dqlimit(i, imax) (d priority): the active current
 *     comes back on the ramp rr per call.
 * db, imax >= 0, rr >= 0; start with ilim = imax. Word offsets: 0 un,
 * 1 db, 2 k, 3 sh, 4 imax, 5 rr, 6 ilim, 7 fault. */
typedef struct {
    frac16 un, db, k;
    int16_t sh;
    frac16 imax, rr, ilim;
    int16_t fault;
} mc_lvrt_t;
int16_t mc_lvrt(mc_lvrt_t *c, frac16 u, mc_dq_t *i);
int16_t mc_lvrt_asm(mc_lvrt_t *c, frac16 u, mc_dq_t *i);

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

/* Shunt active power filter current reference by the instantaneous power
 * (p-q) theory (Akagi; the APF references of TI, Infineon and Microchip):
 * x = {va, vb, ia, ib} (alpha-beta grid voltage and load current),
 *   p = sat16(sat32(2 (va ia + vb ib)) >> 16),
 *   q = sat16(sat32(2 (vb ia - va ib)) >> 16),
 *   pbar = pbar + ((p 2^16 - pbar) >> sh)  (the mean power),
 *   pc = sat16(pdc - p + (pbar >> 16)),  qc = sat16(-q),
 *   d = sat16(sat32(2 (va^2 + vb^2)) >> 16),
 *   ic = {va pc + vb qc, vb pc - va qc} / d  (Q30 / Q15 per component as
 *       in mc_ripple: floor of |n| / d with the sign of n, saturated when
 *       d < 2 or |n| >= d 2^15; 0 for n = 0).
 * The filter injects ic, so the grid carries il + ic: the mean power
 * plus pdc (the DC-link controller's demand) at unity power factor, the
 * oscillating power and all of q (harmonics and reactive) come from the
 * filter. p, q and d are outputs for monitoring. Word offsets: 0 pbar
 * (long), 2 sh, 3 pdc, 4 p, 5 q, 6 d. */
typedef struct {
    frac32 pbar;
    int16_t sh;
    frac16 pdc, p, q, d;
} mc_apf_t;
void mc_apf(mc_apf_t *c, const frac16 *x, mc_2ph_t *ic);
void mc_apf_asm(mc_apf_t *c, const frac16 *x, mc_2ph_t *ic);

/* Grid-following current reference from active and reactive power set
 * points (the P/Q control of grid-tie inverter references): with the
 * grid voltage v in the PLL frame and p, q in the same per-unit (the 3/2
 * of the amplitude-invariant transform folded into them),
 *   d = sat16(sat32(2 (vd^2 + vq^2)) >> 16),
 *   id = (vd p + vq q) / d,  iq = (vq p - vd q) / d   (Q30 / Q15 as in
 *       mc_apf: floor of the magnitude with the sign, saturated),
 * then the current is limited to the circle imax: mc_dqlimit (d, active
 * power first) or, with qprio, q first (reactive support in a sag).
 * Word offsets: 0 p, 1 q, 2 imax, 3 qprio. */
typedef struct {
    frac16 p, q, imax;
    int16_t qprio;
} mc_pqref_t;
void mc_pqref(const mc_pqref_t *c, const mc_dq_t *v, mc_dq_t *i);
void mc_pqref_asm(const mc_pqref_t *c, const mc_dq_t *v, mc_dq_t *i);

/* Phase-angle control of a triac or SCR pair (universal motor speed
 * control, induction motor soft starters, dimmers; Microchip's and ST's
 * triac phase control notes). v is the line voltage; one call per sample
 * returns the gate drive:
 *   cnt = min(cnt + 1, 32767),
 *   zero crossing, with hysteresis vh >= 0 (sgn 0: v > vh, sgn 1:
 *   v < -vh): sgn = !sgn, thalf = cnt, cnt = 0,
 *       c = sat16(c + clamp(cref - c, -step, step))  (soft start / stop
 *           of the conduction command, one step per half cycle),
 *       tfire = sat16(sat32(2 thalf (32767 - c)) >> 16)
 *           (the delay, (1 - c) of the half period),
 *   g = cnt >= tfire and cnt < tfire + tg and tfire + tg < thalf
 *       (a gate pulse of tg samples, none that would run into the next
 *       zero crossing).  Returns g.
 * The crossing is seen late by about vh / |dv/dt|; c 32767 fires right
 * there. Word offsets: 0 vh, 1 tg, 2 step, 3 cref, 4 c, 5 sgn, 6 cnt,
 * 7 thalf, 8 tfire, 9 g. */
typedef struct {
    frac16 vh;
    int16_t tg, step;
    frac16 cref, c;
    int16_t sgn, cnt, thalf, tfire, g;
} mc_triac_t;
int16_t mc_triac(mc_triac_t *t, frac16 v);
int16_t mc_triac_asm(mc_triac_t *t, frac16 v);

/* Passive cell balancing for a series battery stack (bleed resistors of
 * TI's BQ769x0 / BQ76952 and NXP's MC33771 battery management
 * references). v holds n cells (1..16):
 *   vmin = min v[k];  vmin < vlow: no cell is wanted (don't drain a low
 *       pack);
 *   cell k is wanted if v[k] - vmin > (mask bit k ? thoff : thon)
 *       (hysteresis on the previous mask: thoff < thon);
 *   mask = 0, nsel = 0; while cells are wanted and nsel < nmax: the
 *       wanted cell with the largest v[k] - vmin (lowest k on ties) gets
 *       its bit, it and its neighbours are no longer wanted (the AFEs
 *       can't bleed two adjacent cells), nsel += 1.
 * Returns mask (bit k: bleed cell k); vmin and nsel are outputs. Word
 * offsets: 0 thon, 1 thoff, 2 vlow, 3 n, 4 nmax, 5 mask, 6 nsel, 7 vmin. */
typedef struct {
    frac16 thon, thoff, vlow;
    int16_t n, nmax;
    uint16_t mask;
    int16_t nsel;
    frac16 vmin;
} mc_cellbal_t;
uint16_t mc_cellbal(mc_cellbal_t *c, const frac16 *v);
uint16_t mc_cellbal_asm(mc_cellbal_t *c, const frac16 *v);

/* Online internal resistance of a battery cell or pack (the DCIR
 * estimate of BMS references: health and power-limit tracking). Call at
 * a fixed rate with the voltage and the current (i > 0 charges); every
 * current step of at least dimin gives a resistance, kept if plausible:
 *   dv = sat16(v - vp),  di = sat16(i - ip),  vp = v,  ip = i,
 *   |di| >= dimin: r1 = mc_div(dv, di)  (Q15 of the v / i scale ratio),
 *       0 <= r1 <= rmax: r += ((r1 2^16 - r) >> sh),  n = min(n + 1, 32767).
 * Returns r >> 16. Sample fast against the cell's RC time constants
 * (the step then shows the ohmic part); seed vp, ip with the first
 * sample. Word offsets: 0 r (long), 2 dimin, 3 rmax, 4 sh, 5 vp, 6 ip,
 * 7 n. */
typedef struct {
    frac32 r;
    frac16 dimin, rmax;
    int16_t sh;
    frac16 vp, ip;
    int16_t n;
} mc_dcir_t;
frac16 mc_dcir(mc_dcir_t *c, frac16 v, frac16 i);
frac16 mc_dcir_asm(mc_dcir_t *c, frac16 v, frac16 i);

/* Supercapacitor state of energy and power capability (the usable-energy
 * gauge of supercap backup and storage converters): the energy is C v^2
 * / 2, usable down to vmin (the converter's lowest input), and the
 * current limit caps the power at v imax:
 *   v2  = sat16(sat32(2 v^2) >> 16),  e = sat16(v2 - vmin2),
 *   soe = clamp(2 k e 2^sh, 0, 2^31 - 1) >> 16  (k 2^sh = 1 / (vmax^2 -
 *         vmin^2) in the Q15 scale: 32767 = full),
 *   plim = sat16(sat32(2 v imax) >> 16).  Returns soe.
 * sh 0..3. Word offsets: 0 vmin2, 1 k, 2 sh, 3 imax, 4 plim. */
typedef struct {
    frac16 vmin2, k;
    int16_t sh;
    frac16 imax, plim;
} mc_scap_t;
frac16 mc_scap(mc_scap_t *c, frac16 v);
frac16 mc_scap_asm(mc_scap_t *c, frac16 v);

/* JEITA charge profile (the temperature zones of TI's and Microchip's Li-ion
 * chargers): cold, cool, normal, warm, hot (z 0 .. 4) split by th[0] <
 * th[1] < th[2] < th[3]; each zone has a charge current limit i[z] and a
 * voltage limit v[z] (0 in cold and hot: no charge). The zone moves only
 * when t is h past a threshold:
 *   while z < 4 and t > th[z] + h: z += 1;
 *   while z > 0 and t < th[z - 1] - h: z -= 1;
 *   vlim = v[z].  Returns i[z].
 * h >= 0 (compared in 17 bits). Word offsets: 0 th[4], 4 h, 5 i[5],
 * 10 v[5], 15 z, 16 vlim. */
typedef struct {
    frac16 th[4], h, i[5], v[5];
    int16_t z;
    frac16 vlim;
} mc_jeita_t;
frac16 mc_jeita(mc_jeita_t *c, frac16 t);
frac16 mc_jeita_asm(mc_jeita_t *c, frac16 t);

/* Charge cycle state machine (the precharge / fast charge / termination /
 * recharge / safety timer sequence of TI's bq and Microchip's MCP Li-ion
 * chargers; the current limit goes to mc_cccv). One call per tick with
 * the cell voltage v and charge current i; st: 0 precharge, 1 fast
 * charge, 2 done, 3 timer fault (latched):
 *   st 2: v < vrch: st = 1, cnt = 0, t = 0 (recharge), else return 0;
 *   st 3: return 0;
 *   t = min(t + 1, 32767);  t > tmax: st = 3, return 0;
 *   st 0: v < vpre: return ipre;  else st = 1, cnt = 0;
 *   st 1: v < vpre: st = 0, return ipre;
 *       i < iterm: cnt += 1, cnt >= nterm: st = 2, return 0;
 *       else cnt = 0;  return ichg.
 * 0 <= cnt < nterm. Word offsets: 0 vpre, 1 ipre, 2 ichg, 3 iterm,
 * 4 vrch, 5 nterm, 6 tmax, 7 st, 8 cnt, 9 t. */
typedef struct {
    frac16 vpre, ipre, ichg, iterm, vrch;
    int16_t nterm, tmax, st, cnt, t;
} mc_chg_t;
frac16 mc_chg(mc_chg_t *c, frac16 v, frac16 i);
frac16 mc_chg_asm(mc_chg_t *c, frac16 v, frac16 i);

/* Energy meter pulse output (the LED / S0 pulses of IEC 62053 meters,
 * as in TI's and NXP's metering references): the active power p
 * (instantaneous v i or a filtered value, once per sample) is summed,
 * and every eq of energy gives a pulse of tw calls, import or export;
 * below the no-load threshold nothing is counted (anti-creep):
 *   |p| > pcreep: acc += p;
 *   acc >= eq: acc -= eq, out = 1, cnt = tw  (import);
 *   acc <= -eq: acc += eq, out = -1, cnt = tw  (export);
 *   otherwise cnt > 0: cnt -= 1, out = 0 when it reaches 0.
 * Returns out. eq 1 .. 2^31 - 32769 (e.g. eq = fs 3.6e6 / (imp/kWh) in
 * the units of p), tw >= 1. Word offsets: 0 eq (long), 2 acc (long),
 * 4 pcreep, 5 tw, 6 cnt, 7 out. */
typedef struct {
    int32_t eq, acc;
    frac16 pcreep;
    int16_t tw, cnt, out;
} mc_epulse_t;
int16_t mc_epulse(mc_epulse_t *c, frac16 p);
int16_t mc_epulse_asm(mc_epulse_t *c, frac16 p);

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
} mc_hcc_t;
int16_t mc_hcc(mc_hcc_t *c, frac16 iref, frac16 i);
int16_t mc_hcc_asm(mc_hcc_t *c, frac16 iref, frac16 i);

/* Vector shift (phase jump) loss-of-mains relay (G99 / VDE-AR-N 4105
 * interface protection, as in grid-tie inverter references): a sudden
 * load change at islanding shifts the voltage phase, so one period is
 * longer or shorter than the recent mean. Call once per cycle with p,
 * the period from mc_zcd (1/16 samples):
 *   p <= 0 or p >= 32767 (no signal): cnt = 0, dth = 0;
 *   cnt 0: pref = p 2^16, cnt = 1, dth = 0 (seed);
 *   otherwise pr = pref >> 16,
 *     dth = (p - pr) 2^16 / pr  (the shift, 32768 = 180 degrees; the
 *         division of mc_apf: floor of the magnitude, the sign of p - pr,
 *         saturated for pr < 2 or a shift of 180 degrees or more),
 *     cnt >= narm and |dth| > thr: trip = 1 (latched),
 *     cnt = min(cnt + 1, 32767),  pref += (p 2^16 - pref) >> sh
 *         (the mean follows slow frequency changes).
 * Returns trip. Word offsets: 0 pref (long), 2 sh, 3 thr, 4 narm, 5 cnt,
 * 6 dth, 7 trip. */
typedef struct {
    frac32 pref;
    int16_t sh;
    frac16 thr;
    int16_t narm, cnt;
    frac16 dth;
    int16_t trip;
} mc_vshift_t;
int16_t mc_vshift(mc_vshift_t *c, int16_t p);
int16_t mc_vshift_asm(mc_vshift_t *c, int16_t p);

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

/* Contactor / relay coil economiser (PWM coil drivers such as TI's DRV110
 * and the contactor drivers of EV battery junction boxes): full pull-in
 * voltage for tpull calls, then the lower hold voltage, the duty
 * compensated for the supply so the coil current doesn't follow it:
 *   cmd 0: st = 0, cnt = 0, returns 0;
 *   vsup < vdip: st = 1, cnt = 0, returns mc_div(vpull, vsup) (after a
 *       dip the armature may have dropped out: the whole pull-in time
 *       runs again once the supply is back);
 *   st 2: returns mc_div(vhold, vsup);
 *   otherwise st = 1, cnt = min(cnt + 1, 32767), cnt >= tpull: st = 2;
 *       returns mc_div(vpull, vsup)  (this call still pulls).
 * Duty 32767 when the supply is too low for the wanted voltage. Word
 * offsets: 0 vpull, 1 vhold, 2 vdip, 3 tpull, 4 st, 5 cnt. */
typedef struct {
    frac16 vpull, vhold, vdip;
    int16_t tpull, st, cnt;
} mc_coil_t;
frac16 mc_coil(mc_coil_t *c, int16_t cmd, frac16 vsup);
frac16 mc_coil_asm(mc_coil_t *c, int16_t cmd, frac16 vsup);

/* Current sharing for an interleaved converter with n = 2^ln phases
 * (ln 0..2; interleaved PFC and buck/boost stages, as in TI's interleaved
 * PFC): each phase's duty is the common duty d trimmed by its current
 * error against the phase average,
 *   avg   = floor((i[0] + .. + i[n-1]) / n),
 *   dk[k] = clamp(d + floor(kb sat(avg - i[k]) 2^sh / 2^15), 0, dmax),
 * sh 0..3. A proportional trim: a phase that carries g times the share it
 * should is pulled back, the imbalance shrinks by 1 / (1 + G kb 2^sh) with
 * G the duty-to-current gain of the phase. The caller writes d and i[]
 * and loads dk[]. Word offsets: 0 ln, 1 kb, 2 sh, 3 dmax, 4 d, 5 i[4],
 * 9 dk[4], 13 avg. */
typedef struct {
    int16_t ln;
    frac16 kb;
    int16_t sh;
    frac16 dmax, d;
    frac16 i[4], dk[4];
    frac16 avg;
} mc_ilbal_t;
void mc_ilbal(mc_ilbal_t *c);
void mc_ilbal_asm(mc_ilbal_t *c);

/* Phase shedding for an interleaved converter (TI's and Microchip's
 * interleaved PFC and multiphase buck): phases are added at once when the
 * load needs them and dropped only after it has stayed low for dwell
 * calls, one phase per call, and the active phases are spread evenly over
 * the period. Per call with the total current i:
 *   i > n ion and n < nmax:                n += 1, cnt = 0,
 *   else i < (n - 1) ion - hyst and n > 1:  cnt = min(cnt + 1, 32767),
 *                                         cnt >= dwell: n -= 1, cnt = 0,
 *   else cnt = 0,
 *   ph[k] = k floor(65536 / n) (wraps; ph[0] = 0) for k < n, 0 up to nmax,
 * the phase offsets as fractions of the period. ion is the current one
 * phase should carry at most, hyst >= 0; nmax 1..8, start with n = 1.
 * Returns n. Word offsets: 0 nmax, 1 ion, 2 hyst, 3 dwell, 4 n, 5 cnt. */
typedef struct {
    int16_t nmax;
    frac16 ion, hyst;
    int16_t dwell, n, cnt;
} mc_shed_t;
int16_t mc_shed(mc_shed_t *s, frac16 i, uint16_t *ph);
int16_t mc_shed_asm(mc_shed_t *s, frac16 i, uint16_t *ph);

/* ---- PID with filtered derivative (GFLIB_CtrlPIDpAW, TI DCL_PID) ---- */
/* u = kp e 2^sh + I + D with I as in mc_pi (I += ki e 2^sh, clamped) and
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
} mc_pid_t;
frac16 mc_pid(mc_pid_t *p, frac16 err);
frac16 mc_pid_asm(mc_pid_t *p, frac16 err);

/* Nonlinear gain of TI's NLPID (DCL_NLPID, after Han's active disturbance
 * rejection control): fal(e) = sign(e) |e|^alpha, linear near zero,
 *   |e| <= delta:  sat(floor(kd e 2^sh / 2^15)),  kd 2^sh = delta^(alpha-1),
 *   otherwise:     sign(e) 2^(alpha log2 |e|),
 * with log2 and 2^x from 65-point tables (linear interpolation, 8- and
 * 9-bit fractions): within 3 LSB of |e|^alpha. alpha 1 .. 32767 (Q15,
 * small alpha boosts small errors: more gain near zero, less far away);
 * sh 0..7 with kd delta 2^sh < 1. Use it on the error of one or each path
 * of mc_pid (or mc_pi) to get the NLPID. Word offsets: 0 alpha, 1 delta,
 * 2 kd, 3 sh. */
typedef struct {
    frac16 alpha, delta, kd;
    int16_t sh;
} mc_fal_t;
frac16 mc_fal(const mc_fal_t *c, frac16 e);
frac16 mc_fal_asm(const mc_fal_t *c, frac16 e);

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
} mc_adrc_t;
frac16 mc_adrc(mc_adrc_t *a, frac16 r, frac16 y);
frac16 mc_adrc_asm(mc_adrc_t *a, frac16 r, frac16 y);

/* ---- power measurement (TI POWER_MEAS_SINE_ANALYZER) ---- */
/* Exponential averages (time constant about 2^sh samples, sh 0..15) of
 * v^2, i^2 and v i in Q30: acc += (x - acc) / 2^sh, rounded toward minus
 * infinity. mc_pmeas_get gives Vrms and Irms (sqrt of the mean square, Q15)
 * and the active power P (mean of v i, Q15). Word offsets: 0 vv, 2 ii,
 * 4 vi, 6 sh. */
typedef struct {
    frac32 vv, ii, vi;
    int16_t sh;
} mc_pmeas_t;
typedef struct {
    frac16 vrms, irms, p;
} mc_power_t;
void mc_pmeas(mc_pmeas_t *m, frac16 v, frac16 i);
void mc_pmeas_asm(mc_pmeas_t *m, frac16 v, frac16 i);
void mc_pmeas_get(const mc_pmeas_t *m, mc_power_t *out);
void mc_pmeas_get_asm(const mc_pmeas_t *m, mc_power_t *out);

/* ---- droop control (grid-forming inverters, parallel converters; TI
 * DigitalPower, microgrid P-f / Q-V droop) ---- */
/* P and Q are low-passed as in mc_ema (Q31, 2^sh samples), then
 *   f = sat(f0 - kp P / 2^15),  v = sat(v0 - kq Q / 2^15)
 * with P, Q the upper words of the filtered values (floor). Word offsets:
 * 0 pf, 2 qf (longs), 4 f0, 5 v0, 6 kp, 7 kq, 8 sh, 9 f, 10 v. */
typedef struct {
    frac32 pf, qf;
    frac16 f0, v0, kp, kq;
    int16_t sh;
    frac16 f, v;
} mc_droop_t;
void mc_droop(mc_droop_t *d, frac16 p, frac16 q);
void mc_droop_asm(mc_droop_t *d, frac16 p, frac16 q);

/* Secondary frequency and voltage restoration for droop-controlled
 * (islanded microgrid) inverters: the droop leaves f and v off nominal
 * by the load; integrators bring them back, and since every unit gets
 * the same offsets (broadcast by a master, or each computes them from
 * the same bus measurement) the power sharing stays:
 *   en: df = clamp(df + 2 kf sat16(fn - f), -lim 2^16, lim 2^16),
 *       dv = clamp(dv + 2 kv sat16(vn - v), ...)  (upper first);
 *   else df = dv = 0 (grid connected: no restoration);
 *   dvo = dv >> 16.  Returns df >> 16 (add to the droop's f0, dvo to v0).
 * lim >= 0. Word offsets: 0 df (long), 2 dv (long), 4 fn, 5 vn, 6 kf,
 * 7 kv, 8 lim, 9 en, 10 dvo. */
typedef struct {
    frac32 df, dv;
    frac16 fn, vn, kf, kv, lim;
    int16_t en;
    frac16 dvo;
} mc_secres_t;
frac16 mc_secres(mc_secres_t *c, frac16 f, frac16 v);
frac16 mc_secres_asm(mc_secres_t *c, frac16 f, frac16 v);

/* Active damping of an LCL grid filter without a capacitor current sensor
 * (virtual resistor across the filter capacitor, as in TI's grid-tied
 * inverter examples, here with the current estimated from the capacitor
 * voltage): the capacitor current C dvc/dt is the backward difference of
 * vc, low-passed, and its multiple is taken off the inverter voltage:
 *   dv  = sat(vc - vprev), vprev = vc,
 *   icr = sat(floor(kc dv / 2^12))           kc = C / Ts in Q12,
 *   icf += floor((icr 2^16 - icf) / 2^sh)    (64-bit difference),
 *   u   = sat(uref - floor(kd floor(icf / 2^16) / 2^12)),
 * kd the virtual resistance in Q12, sh 0..15. Returns u, the voltage to
 * modulate. Works for resonances below about fs / 6 (the usual limit of
 * delayed capacitor-current damping); too large a kd turns unstable
 * through the sample delay (resonance at fs / 10, C / Ts = 5: kd 0.5
 * damps best, 2 oscillates). Word offsets: 0 kc, 1 kd, 2 sh,
 * 3 vprev, 4 icf (long). */
typedef struct {
    int16_t kc, kd, sh;
    frac16 vprev;
    frac32 icf;
} mc_lclad_t;
frac16 mc_lclad(mc_lclad_t *a, frac16 uref, frac16 vc);
frac16 mc_lclad_asm(mc_lclad_t *a, frac16 uref, frac16 vc);

/* ---- CC-CV charger control (Microchip / TI DigitalPower chargers) ---- */
/* A voltage and a current PI both compute the duty; the lower one is
 * applied, and the other loop's integrator is set to the applied value
 * (tracking), so the change from constant current to constant voltage is
 * bumpless:
 *   uv = PI_v(ev), ui = PI_i(ei), u = min(uv, ui),
 *   uv < ui: pii.integ = u << 16, else piv.integ = u << 16.
 * ev = vset - v, ei = iset - i. Returns u. Word offsets: 0 piv, 8 pii. */
typedef struct {
    mc_pi_t piv, pii;
} mc_cccv_t;
frac16 mc_cccv(mc_cccv_t *c, frac16 ev, frac16 ei);
frac16 mc_cccv_asm(mc_cccv_t *c, frac16 ev, frac16 ei);

/* Battery state of charge (the coulomb counter with open-circuit voltage
 * correction of TI's and NXP's battery chargers and BMS examples): the
 * charge is counted every call; once the current has stayed below irest
 * for nrest calls the cell is at rest, its voltage is its open-circuit
 * voltage, and the count is pulled toward the SoC an OCV table gives:
 *   soc = clamp(soc + 2 k i, 0, 2^31 - 1)          (Q31, k = Ts / capacity),
 *   |i| < irest: cnt = min(cnt + 1, 32767), else cnt = 0,
 *   cnt >= nrest: so  = mc_lut1d(tab, v, n)        (OCV -> SoC, Q15),
 *                 soc = clamp(soc + 2 kocv sat(so - floor(soc / 2^16)), ..),
 * i > 0 charges. Returns floor(soc / 2^16), 0 .. 32767 = 0 .. 100 %.
 * Word offsets: 0 k, 1 irest, 2 nrest, 3 cnt, 4 kocv, 5 n, 6 tab (long),
 * 8 soc (long). */
typedef struct {
    frac16 k, irest;
    int16_t nrest, cnt;
    frac16 kocv;
    int16_t n;
    const frac16 *tab;
    frac32 soc;
} mc_soc_t;
frac16 mc_soc(mc_soc_t *s, frac16 i, frac16 v);
frac16 mc_soc_asm(mc_soc_t *s, frac16 i, frac16 v);

/* ---- MPPT, perturb and observe (TI MPPT_PNO) ---- */
/* P = V I (Q15, saturated). If P rose, Vref steps the same way V moved,
 * if it fell, the other way (V not above the previous V counts as moving
 * down); equal P leaves Vref. Vref is clamped to [vmin, vmax]. Returns
 * Vref. Word offsets: 0 vref, 1 step, 2 vmin, 3 vmax, 4 pprev, 5 vprev. */
typedef struct {
    frac16 vref, step, vmin, vmax;
    frac16 pprev, vprev;
} mc_mppt_t;
frac16 mc_mppt_po(mc_mppt_t *m, frac16 v, frac16 i);
frac16 mc_mppt_po_asm(mc_mppt_t *m, frac16 v, frac16 i);

/* MPPT, incremental conductance (TI MPPT_INCC): dP/dV has the sign of
 * S = dI V + I dV = 2 I V - Iprev V - I Vprev, taken with the sign of dV
 * (V > 0). S > 0: Vref += step, S < 0: Vref -= step. With dV = 0 the step
 * follows the sign of dI. Vref clamped to [vmin, vmax]; returns Vref. Same
 * struct as mc_mppt_po, with iprev in the place of pprev. */
frac16 mc_mppt_ic(mc_mppt_t *m, frac16 v, frac16 i);
frac16 mc_mppt_ic_asm(mc_mppt_t *m, frac16 v, frac16 i);

/* Global MPPT scan for partially shaded strings (the periodic I-V sweep
 * of TI's and Infineon's solar inverter references): bypass diodes give
 * the P-V curve several maxima and P&O stays on the nearest one, so
 * every tper calls the voltage is swept from vstart down to vstop and
 * the tracker restarts at the best point. Call once per MPPT period with
 * the measured v, i and the local tracker's vtrk; p = sat32(2 v i):
 *   tracking (st 0): tcnt += 1; tcnt < tper: return vtrk; else st = 1,
 *       tcnt = 0, pbest = p, vbest = vtrk (the point now), vs = vstart,
 *       return vs;
 *   scanning (st 1, p belongs to vs): p > pbest: pbest = p, vbest = vs;
 *       vs - vstep < vstop: st = 0, tcnt = 0, return vbest (set the
 *       tracker's vref to it); else vs -= vstep, return vs.
 * vstep >= 0, 0 <= tcnt < tper. Word offsets: 0 pbest (long), 2 vstart,
 * 3 vstop, 4 vstep, 5 tper, 6 tcnt, 7 st, 8 vs, 9 vbest. */
typedef struct {
    frac32 pbest;
    frac16 vstart, vstop, vstep;
    int16_t tper, tcnt, st;
    frac16 vs, vbest;
} mc_gscan_t;
frac16 mc_gscan(mc_gscan_t *c, frac16 v, frac16 i, frac16 vtrk);
frac16 mc_gscan_asm(mc_gscan_t *c, frac16 v, frac16 i, frac16 vtrk);

/* Wind turbine MPPT by optimal torque (the k w^2 torque law of small-wind
 * and PMSG converter references, TI's and Infineon's wind notes): at the
 * optimal tip speed ratio the aerodynamic torque is kopt w^2, so setting
 * the generator torque to it lets the rotor settle at the best speed for
 * any wind, without an anemometer. Above wmax a steep extra slope kw
 * limits the speed; below wcut the generator idles:
 *   wf = wf + ((w 2^16 - wf) >> shf),  w1 = wf >> 16,
 *   w1 < wcut: return 0;
 *   w2 = sat16(sat32(2 w1^2) >> 16),
 *   S  = 2 kopt w2 (+ 2 kw sat16(w1 - wmax) when w1 > wmax),
 *   T  = max(0, min(S 2^sh, tmax 2^16)) >> 16.  Returns T.
 * sh 0..2. Word offsets: 0 wf (long), 2 shf, 3 wcut, 4 kopt, 5 sh,
 * 6 wmax, 7 kw, 8 tmax. */
typedef struct {
    frac32 wf;
    int16_t shf;
    frac16 wcut, kopt;
    int16_t sh;
    frac16 wmax, kw, tmax;
} mc_wind_t;
frac16 mc_wind(mc_wind_t *c, frac16 w);
frac16 mc_wind_asm(mc_wind_t *c, frac16 w);

/* ---- three-phase grid PLL, synchronous reference frame (TI SPLL_3PH_SRF) ---- */
/* One step: Park of (alpha, beta) with the estimated angle, PI on q,
 * w = sat(wff + PI) (angle step per sample, Q15 of pi), theta += w with
 * wrap-around. Returns theta. Word offsets: 0 pi (mc_pi_t), 8 theta,
 * 9 wff, 10 w, 11 sin, 12 cos. */
typedef struct {
    mc_pi_t pi;
    frac16 theta, wff, w;
    mc_sincos_t sc;
} mc_spll3_t;
frac16 mc_spll3(mc_spll3_t *s, frac16 alpha, frac16 beta);
frac16 mc_spll3_asm(mc_spll3_t *s, frac16 alpha, frac16 beta);

/* ---- single-phase grid PLL with a SOGI (TI SPLL_1PH_SOGI, Infineon,
 * ST) ---- */
/* A second-order generalised integrator turns v into alpha (in phase,
 * filtered) and beta (90 degrees behind), tuned to the PLL's own w
 * (frequency adaptive); then as mc_spll3. theta is the angle with
 * v = V cos(theta). One step, with ah, bh the upper words of the Q31
 * states al, be:
 *   wt  = sat((w 25736) >> 13)                (w pi, radians per sample)
 *   err = sat(((4 k sat(v - ah)) >> 16) - bh)  (k Q14, sqrt 2 = 23170)
 *   al  = sat32(al + 2 wt err),  be' = sat32(be + 2 wt ah)  (new ah)
 *   bh  = (be + be') >> 17,  be = be'   (be half a sample back: then
 *         alpha and beta are both one sample ahead of v, in quadrature)
 *   theta += w (wrapping)
 *   q   = sat(bh cos(theta) - ah sin(theta)),  w = sat(wff + PI(q))
 * so theta locks one sample ahead of the input, as in mc_spll3. Keep w
 * > 0 and below 10430 (fs / 6.3) with the PI limits, and the PLL's
 * bandwidth below the SOGI's (k wt / 2): e.g. 50 Hz at 10 kHz, v of
 * amplitude 0.8: kp 164, ki 1, limits +-160. Returns theta. Word offsets: 0 pi
 * (mc_pi_t), 8 theta, 9 wff, 10 w, 11 sin, 12 cos, 13 k, 14 al (long),
 * 16 be (long). */
typedef struct {
    mc_pi_t pi;
    frac16 theta, wff, w;
    mc_sincos_t sc;
    frac16 k;
    frac32 al, be;
} mc_spll1_t;
frac16 mc_spll1(mc_spll1_t *s, frac16 v);
frac16 mc_spll1_asm(mc_spll1_t *s, frac16 v);

/* Positive / negative sequence calculation with a dual SOGI (DSOGI-PNSC:
 * Rodriguez; TI's grid-tied inverter libraries, Infineon). Each of
 * alpha, beta goes through the SOGI of mc_spll1 (same equations, k and
 * wt = sat((w 25736) >> 13) from the grid frequency w, e.g. a PLL's), which
 * gives the filtered signal f and its quadrature q (90 degrees behind),
 * then
 *   pos.alpha = (f.alpha - q.beta) >> 1,   pos.beta = (q.alpha + f.beta) >> 1
 *   neg.alpha = (f.alpha + q.beta) >> 1,   neg.beta = (f.beta - q.alpha) >> 1
 * (floor). pos feeds mc_spll3 for a PLL that ignores unbalance
 * (DSOGI-PLL); neg measures the unbalance. Like mc_spll1 the outputs are
 * one sample ahead of the input. Word offsets: 0 k, 1 w, 2 al.alpha,
 * 4 be.alpha, 6 al.beta, 8 be.beta (longs), 10 f, 12 q, 14 pos, 16 neg. */
typedef struct {
    frac16 k, w;
    frac32 al_a, be_a, al_b, be_b;
    mc_2ph_t f, q, pos, neg;
} mc_dsogi_t;
void mc_dsogi(mc_dsogi_t *d, frac16 alpha, frac16 beta);
void mc_dsogi_asm(mc_dsogi_t *d, frac16 alpha, frac16 beta);

/* Voltage unbalance factor (IEC 61000-4-30 / EN 50160 negative-sequence
 * unbalance; the unbalance protection of grid-tie inverters and motor
 * drives): from the positive and negative sequence of mc_dsogi,
 *   mp = mc_sqrt(min(2 (pa^2 + pb^2), 2^31 - 1)),  mn likewise,
 *   u = mc_div(mn, mp)  (Q15: 32767 = 100 %),
 *   uf += ((u 2^16 - uf) >> sh),  (uf >> 16) > thr: cnt = min(cnt + 1,
 *   32767), cnt >= n: trip = 1 (latched); else cnt = 0.
 * Returns uf >> 16. Word offsets: 0 uf (long), 2 sh, 3 thr, 4 n, 5 cnt,
 * 6 trip. */
typedef struct {
    frac32 uf;
    int16_t sh;
    frac16 thr;
    int16_t n, cnt, trip;
} mc_vuf_t;
frac16 mc_vuf(mc_vuf_t *c, const mc_2ph_t *pos, const mc_2ph_t *neg);
frac16 mc_vuf_asm(mc_vuf_t *c, const mc_2ph_t *pos, const mc_2ph_t *neg);

/* Single-phase frequency-locked loop (SOGI-FLL; TI SPLL_1PH_SOGI_FLL,
 * Rodriguez et al.): the SOGI of mc_spll1, tuned to w, and a loop that
 * moves w until the SOGI's error is no longer correlated with q. It
 * gives the grid frequency and a clean in-phase / quadrature pair
 * without a PLL (the angle is atan2(-q, f) if needed). One step:
 *   d  = sat(v - ah)                          (SOGI error, before k)
 *   SOGI step as mc_spll1 with wt = sat((w 25736) >> 13) -> f, q
 *   e  = sat(d q >> 15),  a2 = max(sat((f f + q q) >> 15), amin)
 *   wi = sat32(wi - ((2 g mc_div(e, a2)) >> sh))   (normalised by the
 *                                                   amplitude squared)
 *   w  = clamp(wff + (wi >> 16), wmin, wmax)
 * w is the angle per sample (1.0 = pi, as in mc_spll1): 50 Hz at 10 kHz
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
} mc_fll_t;
frac16 mc_fll(mc_fll_t *s, frac16 v);
frac16 mc_fll_asm(mc_fll_t *s, frac16 v);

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
} mc_zcd_t;
int16_t mc_zcd(mc_zcd_t *z, frac16 x);
int16_t mc_zcd_asm(mc_zcd_t *z, frac16 x);

/* Grid protection: voltage and frequency trip windows with clearing times
 * (IEEE 1547 / VDE-AR-N 4105 style OV2, OV1, UV1, UV2, OF2, OF1, UF1, UF2;
 * TI's and Infineon's solar inverter firmware). Eight limits, each with a
 * threshold, a time in calls and a counter: limits 0, 1 (v) and 4, 5 (f)
 * trip on x > thr, limits 2, 3 (v) and 6, 7 (f) on x < thr. Per call:
 *   outside: cnt = min(cnt + 1, 32767); cnt >= time sets trip bit k
 *   inside:  cnt = 0
 * trip is latched (the caller clears it, e.g. after the reconnect delay).
 * Feed v with an RMS value (mc_pmeas) and f with a measured frequency
 * (mc_zcd, a PLL's w). Returns trip. Word offsets: 3k thr, 3k + 1 time,
 * 3k + 2 cnt (k = 0 .. 7), 24 trip. */
typedef struct {
    frac16 thr;
    int16_t time, cnt;
} mc_glim_t;
typedef struct {
    mc_glim_t l[8];
    int16_t trip;
} mc_gprot_t;
int16_t mc_gprot(mc_gprot_t *p, frac16 v, frac16 f);
int16_t mc_gprot_asm(mc_gprot_t *p, frac16 v, frac16 f);

/* Grid-code response curve (IEEE 1547 / SunSpec volt-var, volt-watt and
 * frequency-watt functions of TI's and Infineon's solar inverters): four
 * breakpoints x0 <= x1 <= x2 <= x3 with outputs y0 .. y3, constant
 * outside, linear between, then the first-order "open loop response
 * time" filter:
 *   x <= x0: q = y0;  x >= x3: q = y3;
 *   else k = 0 (x < x1), 1 (x < x2), 2:
 *     f = mc_div(sat16(x - xk), sat16(xk+1 - xk)),
 *     q = sat16(yk + floor(sat16(yk+1 - yk) f / 2^15)),
 *   acc = acc + floor((q 2^16 - acc) / 2^sh)      (sh 0 .. 15),
 * returns acc >> 16. Neighbouring breakpoints and outputs must differ
 * by less than 1.0 (32768) for an unsaturated slope. 90 % of a step after
 * about 2.3 2^sh samples. Word offsets: 0 x0 .. 3 x3, 4 y0 .. 7 y3,
 * 8 sh, 10 acc (long). */
typedef struct {
    frac16 x[4], y[4];
    int16_t sh, pad;
    frac32 acc;
} mc_gcurve_t;
frac16 mc_gcurve(mc_gcurve_t *g, frac16 x);
frac16 mc_gcurve_asm(mc_gcurve_t *g, frac16 x);

/* Virtual synchronous generator for a grid-forming inverter (VSG /
 * synchronverter; TI's and Infineon's grid-forming references): a swing
 * equation with virtual inertia and damping sets the frequency and angle,
 * a Q-V droop sets the voltage amplitude. Per call, with the measured
 * (filtered) active and reactive power p, q:
 *   a     = sat16(pref - p),  dwh = dw32 >> 16,
 *   t     = sat32(a 2^16 - 2 kd dwh) >> 16,
 *   dw32  = sat32(dw32 + 2 kj t)        frequency deviation,
 *   th32  = th32 + wg 2^16 + (dw32 >> sh)   (wraps; Q31 angle, 1.0 = pi),
 *   e     = sat16((e0 2^16 + 2 kq sat16(qref - q)) >> 16).
 * The angle step is wg + dwh / 2^sh (Q15 angle units per call): sh 0..15
 * trades the frequency range (+-2^(15 - sh) units per call) for the
 * resolution of the damping input. With the grid at wg + d the steady state
 * is p = pref - kd d 2^sh / 2^15 (frequency droop); near the operating
 * angle (p = K delta) the swing is s^2 + (kj kd / 2^30) s + kj K / 2^(15 +
 * sh) per call. The caller drives the voltage reference e cos(theta),
 * theta = th32 >> 16. Returns theta. Word offsets: 0 pref, 1 qref, 2 kj,
 * 3 kd, 4 kq, 5 e0, 6 wg, 7 sh, 8 e, 9 pad, 10 dw32, 12 th32. */
typedef struct {
    frac16 pref, qref, kj, kd, kq, e0, wg;
    int16_t sh;
    frac16 e;
    int16_t pad;
    frac32 dw32, th32;
} mc_vsg_t;
frac16 mc_vsg(mc_vsg_t *g, frac16 p, frac16 q);
frac16 mc_vsg_asm(mc_vsg_t *g, frac16 p, frac16 q);

/* Slip-mode frequency shift anti-islanding (SMS, Lopes and Sun; used in
 * TI's and Microchip's solar inverter references next to the trip windows
 * of mc_gprot). The inverter current is given a phase offset that grows
 * with the frequency deviation,
 *   e   = sat16(f - fg),  v = sat32(2 kf e) doubled sh times (saturating),
 *   x   = clamp(v >> 16, -16384, 16384),
 *   dth = floor(2 thm sin(pi x) / 2^16)   (sin as mc_sincos),
 *   th  = theta + dth (wraps)   angle for the current reference.
 * Choose kf 2^sh = 2^15 / (2 (fm - fg)) (frequencies in the units of f):
 * dth reaches thm at fm. On the grid the offset is ~0; in an island the
 * load's phase follows the offset, the frequency walks away from fg and the
 * frequency windows trip, as long as thm pi / (2 (fm - fg)) (rad per unit
 * of f) is steeper than the load's phase slope 2 Qf / f0. theta and thm
 * in Q15 angle units (1.0 = pi). Returns th. Word offsets: 0 fg, 1 kf,
 * 2 sh, 3 thm, 4 x, 5 dth. */
typedef struct {
    frac16 fg, kf;
    int16_t sh;
    frac16 thm, x, dth;
} mc_sms_t;
frac16 mc_sms(mc_sms_t *s, frac16 theta, frac16 f);
frac16 mc_sms_asm(mc_sms_t *s, frac16 theta, frac16 f);

/* ---- angle tracking observer (AMCLIB_TrackObsrv; resolver / sin-cos
 * encoder) ---- */
/* e = sin_m cos(theta) - cos_m sin(theta) (Q15, saturated), w = PI(e),
 * theta += floor(w kth / 2^15) with wrap-around. w is the speed (angle per
 * sample times 2^15 / kth). Returns theta. Word offsets: 0 pi (mc_pi_t),
 * 8 theta, 9 w, 10 kth, 11 sin, 12 cos. */
typedef struct {
    mc_pi_t pi;
    frac16 theta, w, kth;
    mc_sincos_t sc;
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
 *   theta = mc_atan2((ds a_c) >> 15, (dc a_s) >> 15)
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
int16_t mc_srm(mc_srm_t *c, const mc_3ph_t *i, frac16 theta, frac16 iref);
int16_t mc_srm_asm(mc_srm_t *c, const mc_3ph_t *i, frac16 theta, frac16 iref);

/* Stepper motor microstepping (2-phase bipolar stepper; TI DRV8xxx /
 * ST L6470 / Trinamic style sine-cosine current tables with standstill
 * current reduction): steps are microsteps since the last call (from a
 * step / direction counter), 2^msh per full step (90 electrical degrees),
 *   steps != 0:  pos += steps 2^(14 - msh) (wraps), idle = 0,
 *   steps == 0:  idle = min(idle + 1, 32767),
 *   i  = idle >= nidle ? ihold : irun,
 *   sin, cos of pos + 8192 (mc_sincos; full steps on the 45-degree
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
    mc_sincos_t sc;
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
int16_t mc_bldc(mc_bldc_t *b, const mc_3ph_t *v, frac16 vn);
int16_t mc_bldc_asm(mc_bldc_t *b, const mc_3ph_t *v, frac16 vn);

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
} mc_speedpr_t;
frac16 mc_speedpr(mc_speedpr_t *s, uint16_t cap, int16_t edge);
frac16 mc_speedpr_asm(mc_speedpr_t *s, uint16_t cap, int16_t edge);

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
} mc_tj_t;
frac16 mc_tj(mc_tj_t *s, frac16 i);
frac16 mc_tj_asm(mc_tj_t *s, frac16 i);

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

/* DC-bus precharge (soft charge through a resistor, then the bypass relay;
 * the precharge sequence of TI's and NXP's motor-drive and on-board
 * charger reference designs). Called at a slow rate (for example 1 kHz)
 * with the bus voltage vdc:
 *   dv = sat16(vdc - vlast), vlast = vdc, cnt = min(cnt + 1, 32767)
 *   st 0 charging:  vdc >= vok and dv < dvmin    -> st 1, cnt 0
 *                   else cnt >= tmax              -> st 3
 *   st 1 closing:   cnt >= tset                   -> st 2
 *   st 2 running:   vdc < vmin                    -> st 0, cnt 0
 *   st 3 fault:     latched (the caller clears st to retry)
 * The bus counts as charged when it is above vok and has stopped rising
 * (dv below dvmin per call), so a weak supply or a heavy load on the bus
 * ends in the fault state after tmax calls instead of closing the relay
 * on a large voltage step. tset covers the relay's closing time: the
 * inverter must stay off until st is 2. A bus that sags below vmin opens
 * the relay and charges again. Returns the relay command (st 1 or 2).
 * Word offsets: 0 vok, 1 dvmin, 2 vmin, 3 tmax, 4 tset, 5 st, 6 cnt,
 * 7 vlast. */
typedef struct {
    frac16 vok, dvmin, vmin;
    int16_t tmax, tset, st, cnt;
    frac16 vlast;
} mc_prechg_t;
int16_t mc_prechg(mc_prechg_t *p, frac16 vdc);
int16_t mc_prechg_asm(mc_prechg_t *p, frac16 vdc);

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
 *   da = d >> 16,  jest = da > 0 ? mc_div(tq, da) : 32767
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
#endif
