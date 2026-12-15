/* dsp56800ex power control library: power conversion: PFC, DC-DC (LLC,
 * DAB, PSFB, flyback, buck-boost), grid-tie and grid-forming inverters,
 * grid codes and protection, MPPT, battery management and charging,
 * metering, LED and wireless power, in fixed point, as portable C and as
 * 56800EX assembly (the _asm functions), bit-exact with each other.
 * Formats and conventions: see dsp.h. */
#ifndef PCLIB_H
#define PCLIB_H
#include "dsp.h"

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
frac16 pc_vienna(const dsp_3ph_t *v, const dsp_3ph_t *i, frac16 v0, dsp_3ph_t *d);
frac16 pc_vienna_asm(const dsp_3ph_t *v, const dsp_3ph_t *i, frac16 v0, dsp_3ph_t *d);

/* Current-limiting virtual impedance for a grid-forming inverter (adaptive
 * virtual impedance of grid-forming fault ride-through): the voltage
 * reference drops by (r + jx) i, with r and x growing with the current
 * magnitude above ith, so a grid fault doesn't drive the current past
 * the switches' rating while the inverter stays a voltage source:
 *   mag = dsp_sqrt(min(2 (id^2 + iq^2), 2^31 - 1)),
 *   e   = max(0, mag - ith),
 *   r   = sat16(rv + floor(kr e / 2^15)),  x = sat16(xv + floor(kx e / 2^15)),
 *   vd  = sat16(floor((vd 2^15 - r id + x iq) / 2^15)),
 *   vq  = sat16(floor((vq 2^15 - r iq - x id) / 2^15)).
 * v holds the voltage reference and is replaced; returns mag. ith >= 0;
 * kx / kr sets the X/R ratio of the added impedance (high X/R keeps the
 * droop loops working). Word offsets: 0 rv, 1 xv, 2 ith, 3 kr, 4 kx. */
typedef struct {
    frac16 rv, xv, ith, kr, kx;
} pc_vimp_t;
frac16 pc_vimp(const pc_vimp_t *z, const dsp_dq_t *i, dsp_dq_t *v);
frac16 pc_vimp_asm(const pc_vimp_t *z, const dsp_dq_t *i, dsp_dq_t *v);

/* ---- power factor correction current reference (TI PFC_ICMD, Microchip
 * / Infineon average-current PFC) ---- */
/* iref = vpi vin / vrms^2: the voltage loop's output shapes the current
 * like the input voltage, and dividing by vrms^2 (the feed-forward) keeps
 * the loop gain independent of the line voltage. With den =
 * floor(vrms^2 / 2^15), |vpi vin| / den is truncated toward zero and
 * saturates as in dsp_ripple (den < 2 saturates any non-zero result). */
frac16 pc_pfc_iref(frac16 vpi, frac16 vin, frac16 vrms);
frac16 pc_pfc_iref_asm(frac16 vpi, frac16 vin, frac16 vrms);

/* Boost PFC duty feedforward (TI's digital power PFC, Van de Sype's duty
 * ratio feedforward): in CCM the boost needs d = 1 - (|vac| - vL) / vbus,
 * with vL = L di/dt the voltage the inductor needs to follow the current
 * reference. Feeding this forward leaves the current PI only the error,
 * which removes the zero-crossing distortion of a PI-only loop:
 *   di  = sat(iref - iprev), iprev = iref,
 *   vL  = floor(kl di / 2^15)               kl = L / (Ts Vscale) in Q15,
 *   r   = dsp_div(sat(|vac| - vL), vbus),
 *   dff = sat(32767 - r),
 *   d   = clamp(floor(kff dff / 2^15) + dpi, dmin, dmax),
 * dpi the current controller's output (the caller writes it), kff 0..1
 * the feedforward share. Returns d. Word offsets: 0 kff, 1 kl, 2 dmin,
 * 3 dmax, 4 iprev, 5 dpi. */
typedef struct {
    frac16 kff, kl, dmin, dmax, iprev, dpi;
} pc_pffd_t;
frac16 pc_pffd(pc_pffd_t *p, frac16 vac, frac16 vbus, frac16 iref);
frac16 pc_pffd_asm(pc_pffd_t *p, frac16 vac, frac16 vbus, frac16 iref);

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
} pc_pfccap_t;
frac16 pc_pfccap(pc_pfccap_t *c, frac16 vac, frac16 iref);
frac16 pc_pfccap_asm(pc_pfccap_t *c, frac16 vac, frac16 iref);

/* Boost PFC duty feedforward in mixed conduction mode (TI / Microchip /
 * Infineon digital PFC at light load and near the zero crossings): in DCM
 * the boost needs a shorter duty than 1 - vin / vo for the same average
 * current, d^2 = K i (1 - vin / vo) / vin with K = 2 L fs I / V (the
 * current and voltage scales), and the right duty is the smaller one:
 *   dc = 32767 - dsp_div(vin, vo)                       (CCM),
 *   g  = floor(k i / 2^15),  u = dsp_div(g, vin)        (K i / vin),
 *   x  = clamp(2 u dc 2^sh, 0, 2^31 - 1)               (d^2, Q31),
 *   dd = dsp_sqrt(x)                                    (DCM),
 * returns min(dc, dd) (a saturated u means dd >= dc anyway). k / 2^(15 -
 * sh) = K; vin >= 0, vo > 0, k >= 0, sh 0 .. 15. Word offsets: 0 k,
 * 1 sh. */
typedef struct {
    frac16 k;
    int16_t sh;
} pc_pfcmcm_t;
frac16 pc_pfcmcm(const pc_pfcmcm_t *c, frac16 vin, frac16 vo, frac16 i);
frac16 pc_pfcmcm_asm(const pc_pfcmcm_t *c, frac16 vin, frac16 vo, frac16 i);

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
} pc_crm_t;
int16_t pc_crm(pc_crm_t *c, frac16 vin, frac16 vo);
int16_t pc_crm_asm(pc_crm_t *c, frac16 vin, frac16 vo);

/* Four-switch buck-boost duty allocation (TI four-switch buck-boost
 * references, Microchip 4SWBB, ADI LTC378x mode logic): one conversion
 * ratio M = vo / vin = dbuck / (1 - dboost) split over the two legs so
 * that the mode changes without a step. The boost leg keeps at least dmin
 * (bootstrap refresh) and the buck leg at most dmax:
 *   a = floor(vo (32767 - dmin) / 2^15),  b = floor(dmax vin / 2^15),
 *   vin <= 0:  dbuck 0, dboost dmin                       (off),
 *   a <= b:    dbuck max(0, dsp_div(a, vin)), dboost dmin  (buck),
 *   a > b:     dbuck dmax, dboost 32767 - dsp_div(b, vo)   (boost),
 * returns dbuck, writes dboost. dmax, dmin 0 .. 32767. The inductor
 * current is io / (1 - dboost): about io near M = 1 instead of 2 io for
 * one duty on both legs. Word offsets: 0 dmax, 1 dmin, 2 dboost
 * (written). */
typedef struct {
    frac16 dmax, dmin, dboost;
} pc_fsbb_t;
frac16 pc_fsbb(pc_fsbb_t *c, frac16 vin, frac16 vo);
frac16 pc_fsbb_asm(pc_fsbb_t *c, frac16 vin, frac16 vo);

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
} pc_fcbal_t;
frac16 pc_fcbal(pc_fcbal_t *c, frac16 d, frac16 vfc, frac16 vo);
frac16 pc_fcbal_asm(pc_fcbal_t *c, frac16 d, frac16 vfc, frac16 vo);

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
} pc_clllc_dir_t;
typedef struct {
    pc_clllc_dir_t d[2];
    int16_t per, ps, act;
} pc_clllc_t;
int16_t pc_clllc(pc_clllc_t *c, frac16 u, frac16 dir);
int16_t pc_clllc_asm(pc_clllc_t *c, frac16 u, frac16 dir);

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
} pc_ttpfc_t;
frac16 pc_ttpfc(pc_ttpfc_t *t, frac16 vac, frac16 d);
frac16 pc_ttpfc_asm(pc_ttpfc_t *t, frac16 vac, frac16 d);

/* ---- dual active bridge, single phase shift (TI / Infineon DAB) ---- */
/* The transferred power is P = Pmax 4 phi (1 - phi) with phi the phase
 * shift in units of pi (0 .. 1/2). Returns the phase for a power command
 * p (Q15 of Pmax, the sign giving the direction):
 *   phi = (1 - dsp_sqrt(min(2^31 - 1, (1 - |p|) 2^31))) / 2, sign of p,
 * as a Q15 angle (1.0 = pi; 16384 = 90 degrees). */
frac16 pc_dab_phase(frac16 p);
frac16 pc_dab_phase_asm(frac16 p);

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
 *   2 d1^2 + 65536 a > 2^31 (beyond 1 - D1^2): d1 = dsp_sqrt((32768 - a) 65536),
 *   q = 32768 - d1, e = floor(d1 q / 2^15),
 *   a >= 2 e: d2 = (32768 + d1 - dsp_sqrt(clamp(2^31 - 2 d1^2 - 65536 a))) >> 1
 *   else:     d2 = dsp_div((a + 2 e) >> 2, q),
 * (clamp to 0 .. 2^31 - 1), d2 negated for p < 0. Writes d1 (Q15 of a half
 * period), returns d2 (the sign gives the direction). m 1 .. 32767. */
frac16 pc_dabeps(frac16 *d1, frac16 p, frac16 m);
frac16 pc_dabeps_asm(frac16 *d1, frac16 p, frac16 m);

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
} pc_llc_t;
int16_t pc_llc(pc_llc_t *c, frac16 u);
int16_t pc_llc_asm(pc_llc_t *c, frac16 u);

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
} pc_srllc_t;
int16_t pc_srllc(pc_srllc_t *s, uint16_t per, int16_t tbd, frac16 i);
int16_t pc_srllc_asm(pc_srllc_t *s, uint16_t per, int16_t tbd, frac16 i);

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
} pc_psfb_t;
int16_t pc_psfb(pc_psfb_t *p, frac16 u, frac16 il);
int16_t pc_psfb_asm(pc_psfb_t *p, frac16 u, frac16 il);

/* Digital peak current mode with slope compensation (TI's PCMC buck and
 * PSFB designs do it with a comparator and a DAC ramp; this predicts the
 * duty instead, from the current i0 sampled at the start of the period).
 * m1 and m2 are the rising and falling inductor-current slopes per full
 * period (for a buck: (vin - vo) T / L and vo T / L, the caller updates
 * them), ka the compensation ramp as a fraction of m2 (0.5 keeps every
 * duty stable). The switch turns off where the current meets the
 * compensated reference, i0 + m1 d = iref - ma d:
 *   ma    = floor(2 ka m2 / 2^16),  den = sat16(m1 + ma),
 *   d     = clamp(dsp_div(sat16(iref - i0), den), dmin, dmax),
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
} pc_pcmc_t;
frac16 pc_pcmc(pc_pcmc_t *c, frac16 iref, frac16 i0);
frac16 pc_pcmc_asm(pc_pcmc_t *c, frac16 iref, frac16 i0);

/* Light-load burst mode (TI's LLC and PFC burst mode, Infineon's and ST's
 * resonant controllers): when the voltage loop asks for less than the
 * converter can deliver efficiently, the switching stops and restarts in
 * bursts at a fixed floor duty. Per call with the loop output u:
 *   cnt = min(cnt + 1, 32767)
 *   en and u < uoff and cnt >= minon:   en = 0, cnt = 0
 *   !en and u > uon and cnt >= minoff:  en = 1, cnt = 0, nb += 1 (wraps)
 *   d = en ? max(u, umin) : 0
 * uoff < uon, umin around uon (the burst power level). Freeze or clamp the
 * loop's integrator while off (as dsp_pi's limits do) so u rises as the
 * output droops. nb counts bursts. Returns d. Word offsets: 0 uoff, 1 uon,
 * 2 umin, 3 minon, 4 minoff, 5 en, 6 cnt, 7 nb, 8 d. */
typedef struct {
    frac16 uoff, uon, umin;
    int16_t minon, minoff, en, cnt, nb;
    frac16 d;
} pc_burst_t;
frac16 pc_burst(pc_burst_t *b, frac16 u);
frac16 pc_burst_asm(pc_burst_t *b, frac16 u);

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
} pc_qrv_t;
int16_t pc_qrv(pc_qrv_t *q, int16_t treq, int16_t tdem, int16_t tring);
int16_t pc_qrv_asm(pc_qrv_t *q, int16_t treq, int16_t tdem, int16_t tring);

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
} pc_psr_t;
int16_t pc_psr(pc_psr_t *c, frac16 v);
int16_t pc_psr_asm(pc_psr_t *c, frac16 v);

/* Qi wireless power transmitter control (the WPC power transfer PID):
 * each control error packet ce (-128 .. 127) from the receiver sets the
 * primary coil current target and restarts the integrator,
 *   pc_qi_ce:  id = sat16(ia + floor(ia ce / 128)),  ip = 0,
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
} pc_qi_t;
void pc_qi_ce(pc_qi_t *c, int16_t ce, frac16 ia);
void pc_qi_ce_asm(pc_qi_t *c, int16_t ce, frac16 ia);
frac16 pc_qi(pc_qi_t *c, frac16 ia);
frac16 pc_qi_asm(pc_qi_t *c, frac16 ia);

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
} pc_leddim_t;
frac16 pc_leddim(const pc_leddim_t *c, frac16 b, frac16 *duty);
frac16 pc_leddim_asm(const pc_leddim_t *c, frac16 b, frac16 *duty);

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
} pc_brown_t;
int16_t pc_brown(pc_brown_t *c, frac16 v);
int16_t pc_brown_asm(pc_brown_t *c, frac16 v);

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
} pc_sync_t;
int16_t pc_sync(pc_sync_t *c, const frac16 *m);
int16_t pc_sync_asm(pc_sync_t *c, const frac16 *m);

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
} pc_hrduty_t;
int16_t pc_hrduty(pc_hrduty_t *c, frac16 duty);
int16_t pc_hrduty_asm(pc_hrduty_t *c, frac16 duty);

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
} pc_rcmu_t;
int16_t pc_rcmu(pc_rcmu_t *c, frac16 i);
int16_t pc_rcmu_asm(pc_rcmu_t *c, frac16 i);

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
frac16 pc_riso(const frac16 *v, int16_t rsh, frac16 *r);
frac16 pc_riso_asm(const frac16 *v, int16_t rsh, frac16 *r);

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
} pc_hiccup_t;
frac16 pc_hiccup(pc_hiccup_t *c, frac16 i, frac16 vref);
frac16 pc_hiccup_asm(pc_hiccup_t *c, frac16 i, frac16 vref);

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
} pc_lshare_t;
frac16 pc_lshare(pc_lshare_t *c, frac16 iown, frac16 ibus);
frac16 pc_lshare_asm(pc_lshare_t *c, frac16 iown, frac16 ibus);

/* Low-voltage ride-through reactive current injection (grid codes
 * VDE-AR-N 4110/4120 and ENTSO-E RfG; the fault ride-through of TI's,
 * Infineon's and ST's solar and storage inverter references). u is the
 * positive-sequence voltage magnitude and i holds the current requests
 * (d active, q reactive, q > 0 capacitive); i is replaced by the
 * references:
 *   dv = sat16(u - un),  |dv| > db (fault, returns 1):
 *     e = dv - db (dv > 0) or dv + db,
 *     q = sat32(q 2^16 - sat32(2 k e 2^sh)) >> 16  (k e 2^sh in Q15),
 *     q, d limited to the circle imax with q priority (dsp_dqlimit with
 *       d and q swapped),  ilim = |d|;
 *   otherwise (returns 0): ilim = min(ilim + rr, imax), d clamped to
 *     +-ilim, then dsp_dqlimit(i, imax) (d priority): the active current
 *     comes back on the ramp rr per call.
 * db, imax >= 0, rr >= 0; start with ilim = imax. Word offsets: 0 un,
 * 1 db, 2 k, 3 sh, 4 imax, 5 rr, 6 ilim, 7 fault. */
typedef struct {
    frac16 un, db, k;
    int16_t sh;
    frac16 imax, rr, ilim;
    int16_t fault;
} pc_lvrt_t;
int16_t pc_lvrt(pc_lvrt_t *c, frac16 u, dsp_dq_t *i);
int16_t pc_lvrt_asm(pc_lvrt_t *c, frac16 u, dsp_dq_t *i);

/* Shunt active power filter current reference by the instantaneous power
 * (p-q) theory (Akagi; the APF references of TI, Infineon and Microchip):
 * x = {va, vb, ia, ib} (alpha-beta grid voltage and load current),
 *   p = sat16(sat32(2 (va ia + vb ib)) >> 16),
 *   q = sat16(sat32(2 (vb ia - va ib)) >> 16),
 *   pbar = pbar + ((p 2^16 - pbar) >> sh)  (the mean power),
 *   pc = sat16(pdc - p + (pbar >> 16)),  qc = sat16(-q),
 *   d = sat16(sat32(2 (va^2 + vb^2)) >> 16),
 *   ic = {va pc + vb qc, vb pc - va qc} / d  (Q30 / Q15 per component as
 *       in dsp_ripple: floor of |n| / d with the sign of n, saturated when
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
} pc_apf_t;
void pc_apf(pc_apf_t *c, const frac16 *x, dsp_2ph_t *ic);
void pc_apf_asm(pc_apf_t *c, const frac16 *x, dsp_2ph_t *ic);

/* Grid-following current reference from active and reactive power set
 * points (the P/Q control of grid-tie inverter references): with the
 * grid voltage v in the PLL frame and p, q in the same per-unit (the 3/2
 * of the amplitude-invariant transform folded into them),
 *   d = sat16(sat32(2 (vd^2 + vq^2)) >> 16),
 *   id = (vd p + vq q) / d,  iq = (vq p - vd q) / d   (Q30 / Q15 as in
 *       pc_apf: floor of the magnitude with the sign, saturated),
 * then the current is limited to the circle imax: dsp_dqlimit (d, active
 * power first) or, with qprio, q first (reactive support in a sag).
 * Word offsets: 0 p, 1 q, 2 imax, 3 qprio. */
typedef struct {
    frac16 p, q, imax;
    int16_t qprio;
} pc_pqref_t;
void pc_pqref(const pc_pqref_t *c, const dsp_dq_t *v, dsp_dq_t *i);
void pc_pqref_asm(const pc_pqref_t *c, const dsp_dq_t *v, dsp_dq_t *i);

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
} pc_triac_t;
int16_t pc_triac(pc_triac_t *t, frac16 v);
int16_t pc_triac_asm(pc_triac_t *t, frac16 v);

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
} pc_cellbal_t;
uint16_t pc_cellbal(pc_cellbal_t *c, const frac16 *v);
uint16_t pc_cellbal_asm(pc_cellbal_t *c, const frac16 *v);

/* Online internal resistance of a battery cell or pack (the DCIR
 * estimate of BMS references: health and power-limit tracking). Call at
 * a fixed rate with the voltage and the current (i > 0 charges); every
 * current step of at least dimin gives a resistance, kept if plausible:
 *   dv = sat16(v - vp),  di = sat16(i - ip),  vp = v,  ip = i,
 *   |di| >= dimin: r1 = dsp_div(dv, di)  (Q15 of the v / i scale ratio),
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
} pc_dcir_t;
frac16 pc_dcir(pc_dcir_t *c, frac16 v, frac16 i);
frac16 pc_dcir_asm(pc_dcir_t *c, frac16 v, frac16 i);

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
} pc_scap_t;
frac16 pc_scap(pc_scap_t *c, frac16 v);
frac16 pc_scap_asm(pc_scap_t *c, frac16 v);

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
} pc_jeita_t;
frac16 pc_jeita(pc_jeita_t *c, frac16 t);
frac16 pc_jeita_asm(pc_jeita_t *c, frac16 t);

/* Charge cycle state machine (the precharge / fast charge / termination /
 * recharge / safety timer sequence of TI's bq and Microchip's MCP Li-ion
 * chargers; the current limit goes to pc_cccv). One call per tick with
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
} pc_chg_t;
frac16 pc_chg(pc_chg_t *c, frac16 v, frac16 i);
frac16 pc_chg_asm(pc_chg_t *c, frac16 v, frac16 i);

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
} pc_epulse_t;
int16_t pc_epulse(pc_epulse_t *c, frac16 p);
int16_t pc_epulse_asm(pc_epulse_t *c, frac16 p);

/* Vector shift (phase jump) loss-of-mains relay (G99 / VDE-AR-N 4105
 * interface protection, as in grid-tie inverter references): a sudden
 * load change at islanding shifts the voltage phase, so one period is
 * longer or shorter than the recent mean. Call once per cycle with p,
 * the period from dsp_zcd (1/16 samples):
 *   p <= 0 or p >= 32767 (no signal): cnt = 0, dth = 0;
 *   cnt 0: pref = p 2^16, cnt = 1, dth = 0 (seed);
 *   otherwise pr = pref >> 16,
 *     dth = (p - pr) 2^16 / pr  (the shift, 32768 = 180 degrees; the
 *         division of pc_apf: floor of the magnitude, the sign of p - pr,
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
} pc_vshift_t;
int16_t pc_vshift(pc_vshift_t *c, int16_t p);
int16_t pc_vshift_asm(pc_vshift_t *c, int16_t p);

/* Contactor / relay coil economiser (PWM coil drivers such as TI's DRV110
 * and the contactor drivers of EV battery junction boxes): full pull-in
 * voltage for tpull calls, then the lower hold voltage, the duty
 * compensated for the supply so the coil current doesn't follow it:
 *   cmd 0: st = 0, cnt = 0, returns 0;
 *   vsup < vdip: st = 1, cnt = 0, returns dsp_div(vpull, vsup) (after a
 *       dip the armature may have dropped out: the whole pull-in time
 *       runs again once the supply is back);
 *   st 2: returns dsp_div(vhold, vsup);
 *   otherwise st = 1, cnt = min(cnt + 1, 32767), cnt >= tpull: st = 2;
 *       returns dsp_div(vpull, vsup)  (this call still pulls).
 * Duty 32767 when the supply is too low for the wanted voltage. Word
 * offsets: 0 vpull, 1 vhold, 2 vdip, 3 tpull, 4 st, 5 cnt. */
typedef struct {
    frac16 vpull, vhold, vdip;
    int16_t tpull, st, cnt;
} pc_coil_t;
frac16 pc_coil(pc_coil_t *c, int16_t cmd, frac16 vsup);
frac16 pc_coil_asm(pc_coil_t *c, int16_t cmd, frac16 vsup);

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
} pc_ilbal_t;
void pc_ilbal(pc_ilbal_t *c);
void pc_ilbal_asm(pc_ilbal_t *c);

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
} pc_shed_t;
int16_t pc_shed(pc_shed_t *s, frac16 i, uint16_t *ph);
int16_t pc_shed_asm(pc_shed_t *s, frac16 i, uint16_t *ph);

/* ---- power measurement (TI POWER_MEAS_SINE_ANALYZER) ---- */
/* Exponential averages (time constant about 2^sh samples, sh 0..15) of
 * v^2, i^2 and v i in Q30: acc += (x - acc) / 2^sh, rounded toward minus
 * infinity. pc_pmeas_get gives Vrms and Irms (sqrt of the mean square, Q15)
 * and the active power P (mean of v i, Q15). Word offsets: 0 vv, 2 ii,
 * 4 vi, 6 sh. */
typedef struct {
    frac32 vv, ii, vi;
    int16_t sh;
} pc_pmeas_t;
typedef struct {
    frac16 vrms, irms, p;
} pc_power_t;
void pc_pmeas(pc_pmeas_t *m, frac16 v, frac16 i);
void pc_pmeas_asm(pc_pmeas_t *m, frac16 v, frac16 i);
void pc_pmeas_get(const pc_pmeas_t *m, pc_power_t *out);
void pc_pmeas_get_asm(const pc_pmeas_t *m, pc_power_t *out);

/* Total harmonic distortion over one fundamental period (power quality
 * meters, IEC 61000-4-7 style grid-synchronised sampling): n = 2^m
 * samples per period (m 2 .. 12, sampling locked to the grid by a PLL),
 * sc the fundamental's sin and cos at each sample (e.g. from the PLL's
 * angle). Per sample, rounded toward minus infinity:
 *   sa += (x sin) >> m,  sb += (x cos) >> m,  sq += (x x) >> m   (Q30)
 * and after n samples (returning 1; 0 otherwise), with
 * rq(u) = (u u + 2^30) >> 31 (a rounded Q31 square) and
 * r(v) = dsp_sqrt(sat32(2 v)):
 *   f2 = 4 (rq(sa) + rq(sb))  mean square of the fundamental (Q30)
 *   frms = r(f2), rms = r(sq), thd = dsp_div(r(max(sq - f2, 0)), frms)
 * (thd Q15: 1.0 = 100 %, saturated at 32767), then the sums restart.
 * Word offsets: 0 m, 1 k, 2 sa, 4 sb, 6 sq (longs), 8 frms, 9 rms, 10 thd. */
typedef struct {
    int16_t m;                  /* log2 of samples per period */
    int16_t k;                  /* sample index, 0 to start */
    frac32 sa, sb, sq;          /* sums, 0 to start */
    frac16 frms, rms, thd;      /* results */
} pc_thd_t;
int16_t pc_thd(pc_thd_t *t, frac16 x, const dsp_sincos_t *sc);
int16_t pc_thd_asm(pc_thd_t *t, frac16 x, const dsp_sincos_t *sc);

/* ---- droop control (grid-forming inverters, parallel converters; TI
 * DigitalPower, microgrid P-f / Q-V droop) ---- */
/* P and Q are low-passed as in dsp_ema (Q31, 2^sh samples), then
 *   f = sat(f0 - kp P / 2^15),  v = sat(v0 - kq Q / 2^15)
 * with P, Q the upper words of the filtered values (floor). Word offsets:
 * 0 pf, 2 qf (longs), 4 f0, 5 v0, 6 kp, 7 kq, 8 sh, 9 f, 10 v. */
typedef struct {
    frac32 pf, qf;
    frac16 f0, v0, kp, kq;
    int16_t sh;
    frac16 f, v;
} pc_droop_t;
void pc_droop(pc_droop_t *d, frac16 p, frac16 q);
void pc_droop_asm(pc_droop_t *d, frac16 p, frac16 q);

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
} pc_secres_t;
frac16 pc_secres(pc_secres_t *c, frac16 f, frac16 v);
frac16 pc_secres_asm(pc_secres_t *c, frac16 f, frac16 v);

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
} pc_lclad_t;
frac16 pc_lclad(pc_lclad_t *a, frac16 uref, frac16 vc);
frac16 pc_lclad_asm(pc_lclad_t *a, frac16 uref, frac16 vc);

/* ---- CC-CV charger control (Microchip / TI DigitalPower chargers) ---- */
/* A voltage and a current PI both compute the duty; the lower one is
 * applied, and the other loop's integrator is set to the applied value
 * (tracking), so the change from constant current to constant voltage is
 * bumpless:
 *   uv = PI_v(ev), ui = PI_i(ei), u = min(uv, ui),
 *   uv < ui: pii.integ = u << 16, else piv.integ = u << 16.
 * ev = vset - v, ei = iset - i. Returns u. Word offsets: 0 piv, 8 pii. */
typedef struct {
    dsp_pi_t piv, pii;
} pc_cccv_t;
frac16 pc_cccv(pc_cccv_t *c, frac16 ev, frac16 ei);
frac16 pc_cccv_asm(pc_cccv_t *c, frac16 ev, frac16 ei);

/* Battery state of charge (the coulomb counter with open-circuit voltage
 * correction of TI's and NXP's battery chargers and BMS examples): the
 * charge is counted every call; once the current has stayed below irest
 * for nrest calls the cell is at rest, its voltage is its open-circuit
 * voltage, and the count is pulled toward the SoC an OCV table gives:
 *   soc = clamp(soc + 2 k i, 0, 2^31 - 1)          (Q31, k = Ts / capacity),
 *   |i| < irest: cnt = min(cnt + 1, 32767), else cnt = 0,
 *   cnt >= nrest: so  = dsp_lut1d(tab, v, n)        (OCV -> SoC, Q15),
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
} pc_soc_t;
frac16 pc_soc(pc_soc_t *s, frac16 i, frac16 v);
frac16 pc_soc_asm(pc_soc_t *s, frac16 i, frac16 v);

/* ---- MPPT, perturb and observe (TI MPPT_PNO) ---- */
/* P = V I (Q15, saturated). If P rose, Vref steps the same way V moved,
 * if it fell, the other way (V not above the previous V counts as moving
 * down); equal P leaves Vref. Vref is clamped to [vmin, vmax]. Returns
 * Vref. Word offsets: 0 vref, 1 step, 2 vmin, 3 vmax, 4 pprev, 5 vprev. */
typedef struct {
    frac16 vref, step, vmin, vmax;
    frac16 pprev, vprev;
} pc_mppt_t;
frac16 pc_mppt_po(pc_mppt_t *m, frac16 v, frac16 i);
frac16 pc_mppt_po_asm(pc_mppt_t *m, frac16 v, frac16 i);

/* MPPT, incremental conductance (TI MPPT_INCC): dP/dV has the sign of
 * S = dI V + I dV = 2 I V - Iprev V - I Vprev, taken with the sign of dV
 * (V > 0). S > 0: Vref += step, S < 0: Vref -= step. With dV = 0 the step
 * follows the sign of dI. Vref clamped to [vmin, vmax]; returns Vref. Same
 * struct as pc_mppt_po, with iprev in the place of pprev. */
frac16 pc_mppt_ic(pc_mppt_t *m, frac16 v, frac16 i);
frac16 pc_mppt_ic_asm(pc_mppt_t *m, frac16 v, frac16 i);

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
} pc_gscan_t;
frac16 pc_gscan(pc_gscan_t *c, frac16 v, frac16 i, frac16 vtrk);
frac16 pc_gscan_asm(pc_gscan_t *c, frac16 v, frac16 i, frac16 vtrk);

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
} pc_wind_t;
frac16 pc_wind(pc_wind_t *c, frac16 w);
frac16 pc_wind_asm(pc_wind_t *c, frac16 w);

/* Voltage unbalance factor (IEC 61000-4-30 / EN 50160 negative-sequence
 * unbalance; the unbalance protection of grid-tie inverters and motor
 * drives): from the positive and negative sequence of dsp_dsogi,
 *   mp = dsp_sqrt(min(2 (pa^2 + pb^2), 2^31 - 1)),  mn likewise,
 *   u = dsp_div(mn, mp)  (Q15: 32767 = 100 %),
 *   uf += ((u 2^16 - uf) >> sh),  (uf >> 16) > thr: cnt = min(cnt + 1,
 *   32767), cnt >= n: trip = 1 (latched); else cnt = 0.
 * Returns uf >> 16. Word offsets: 0 uf (long), 2 sh, 3 thr, 4 n, 5 cnt,
 * 6 trip. */
typedef struct {
    frac32 uf;
    int16_t sh;
    frac16 thr;
    int16_t n, cnt, trip;
} pc_vuf_t;
frac16 pc_vuf(pc_vuf_t *c, const dsp_2ph_t *pos, const dsp_2ph_t *neg);
frac16 pc_vuf_asm(pc_vuf_t *c, const dsp_2ph_t *pos, const dsp_2ph_t *neg);

/* Grid protection: voltage and frequency trip windows with clearing times
 * (IEEE 1547 / VDE-AR-N 4105 style OV2, OV1, UV1, UV2, OF2, OF1, UF1, UF2;
 * TI's and Infineon's solar inverter firmware). Eight limits, each with a
 * threshold, a time in calls and a counter: limits 0, 1 (v) and 4, 5 (f)
 * trip on x > thr, limits 2, 3 (v) and 6, 7 (f) on x < thr. Per call:
 *   outside: cnt = min(cnt + 1, 32767); cnt >= time sets trip bit k
 *   inside:  cnt = 0
 * trip is latched (the caller clears it, e.g. after the reconnect delay).
 * Feed v with an RMS value (pc_pmeas) and f with a measured frequency
 * (dsp_zcd, a PLL's w). Returns trip. Word offsets: 3k thr, 3k + 1 time,
 * 3k + 2 cnt (k = 0 .. 7), 24 trip. */
typedef struct {
    frac16 thr;
    int16_t time, cnt;
} pc_glim_t;
typedef struct {
    pc_glim_t l[8];
    int16_t trip;
} pc_gprot_t;
int16_t pc_gprot(pc_gprot_t *p, frac16 v, frac16 f);
int16_t pc_gprot_asm(pc_gprot_t *p, frac16 v, frac16 f);

/* Grid-code response curve (IEEE 1547 / SunSpec volt-var, volt-watt and
 * frequency-watt functions of TI's and Infineon's solar inverters): four
 * breakpoints x0 <= x1 <= x2 <= x3 with outputs y0 .. y3, constant
 * outside, linear between, then the first-order "open loop response
 * time" filter:
 *   x <= x0: q = y0;  x >= x3: q = y3;
 *   else k = 0 (x < x1), 1 (x < x2), 2:
 *     f = dsp_div(sat16(x - xk), sat16(xk+1 - xk)),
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
} pc_gcurve_t;
frac16 pc_gcurve(pc_gcurve_t *g, frac16 x);
frac16 pc_gcurve_asm(pc_gcurve_t *g, frac16 x);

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
} pc_vsg_t;
frac16 pc_vsg(pc_vsg_t *g, frac16 p, frac16 q);
frac16 pc_vsg_asm(pc_vsg_t *g, frac16 p, frac16 q);

/* Slip-mode frequency shift anti-islanding (SMS, Lopes and Sun; used in
 * TI's and Microchip's solar inverter references next to the trip windows
 * of pc_gprot). The inverter current is given a phase offset that grows
 * with the frequency deviation,
 *   e   = sat16(f - fg),  v = sat32(2 kf e) doubled sh times (saturating),
 *   x   = clamp(v >> 16, -16384, 16384),
 *   dth = floor(2 thm sin(pi x) / 2^16)   (sin as dsp_sincos),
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
} pc_sms_t;
frac16 pc_sms(pc_sms_t *s, frac16 theta, frac16 f);
frac16 pc_sms_asm(pc_sms_t *s, frac16 theta, frac16 f);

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
} pc_prechg_t;
int16_t pc_prechg(pc_prechg_t *p, frac16 vdc);
int16_t pc_prechg_asm(pc_prechg_t *p, frac16 vdc);

/* DC arc-fault detection for PV strings (UL 1699B arc-fault circuit
 * interrupters; TI's and Infineon's arc-detection references). x is the
 * string current after a band-pass in the arc's noise band (dsp_df22);
 * each frame of nf samples gives a level, compared with an adaptive
 * baseline of the quiet frames:
 *   acc += sat16(|x|);  n += 1;  n < nf: return trip;
 *   frame end: n = 0,  e = sat16(acc >> sh),  acc = 0,
 *     thr = sat16(sat32(floor 2^16 + (2 k (base >> 16)) 2^ks) >> 16)
 *           (k Q15, ks 0..3: the baseline times k 2^ks / 2^15, plus floor),
 *     e > thr: cnt = min(cnt + 1, 32767)  (arcing frame, baseline frozen);
 *     else: cnt > 0: cnt -= 1;  base += ((e 2^16 - base) >> shb);
 *     cnt >= ntrip: trip = 1 (latched).  Returns trip.
 * Slowly rising inverter noise moves the baseline, single spikes are
 * outvoted; e is an output (the last frame's level). 0 <= n < nf, acc
 * 32 bits (wraps). Word offsets: 0 acc (long), 2 base (long), 4 nf, 5 n,
 * 6 sh, 7 k, 8 ks, 9 floor, 10 shb, 11 ntrip, 12 cnt, 13 trip, 14 e. */
typedef struct {
    int32_t acc;
    frac32 base;
    int16_t nf, n, sh;
    frac16 k;
    int16_t ks;
    frac16 floor;
    int16_t shb, ntrip, cnt, trip;
    frac16 e;
} pc_arcdet_t;
int16_t pc_arcdet(pc_arcdet_t *c, frac16 x);
int16_t pc_arcdet_asm(pc_arcdet_t *c, frac16 x);

/* DC injection control for grid-tied inverters (IEEE 1547 / VDE-AR-N 4105
 * / G99 limits of about 0.5 % DC in the output current; sensor offsets and
 * unequal switch drops cause it). x is the output current, sampled 2^m
 * times per grid period (m 0 .. 14, sampling locked to the grid by a PLL).
 * Per call:
 *   acc += x;  k += 1;  k < 2^m: return u >> 16;
 *   period end: k = 0,  dc = acc >> m (the period's mean, floor),  acc = 0,
 *     u = clamp(u - 2 ki dc, -umax 2^16, umax 2^16)   (exact, no sat32),
 *     |dc| > dclim: cnt = min(cnt + 1, 32767), else cnt = 0,
 *     cnt >= ntrip: trip = 1 (latched: disconnect).
 * Returns u >> 16, the voltage offset to add to the modulator reference.
 * ki >= 0 (Q15, per period), 0 <= umax. Start with acc = k = u = cnt =
 * trip = 0. Word offsets: 0 acc (long), 2 u (long), 4 m, 5 k, 6 ki,
 * 7 umax, 8 dclim, 9 ntrip, 10 cnt, 11 trip, 12 dc. */
typedef struct {
    int32_t acc;
    frac32 u;
    int16_t m, k;
    frac16 ki, umax, dclim;
    int16_t ntrip, cnt, trip;
    frac16 dc;
} pc_dcinj_t;
frac16 pc_dcinj(pc_dcinj_t *d, frac16 x);
frac16 pc_dcinj_asm(pc_dcinj_t *d, frac16 x);

/* Battery state of health by capacity (the capacity-fade estimate of BMS
 * references: charge counted between two rest points whose SoC comes from
 * the OCV, e.g. pc_soc's table). Per call with the current i (> 0
 * charges), rest = 1 when the cell is at rest and s is its OCV SoC
 * (Q15, 0 .. 32767):
 *   q += i  (32 bits, wraps);  rest == 0: return soh,
 *   first rest point (valid == 0): s0 = s, valid = 1, q = 0, return soh,
 *   ds = s - s0;  |ds| < dsmin: return soh (keep counting),
 *   s0 = s,  qh = sat16(q >> sh),  est = dsp_div(qh, ds)  (an output),
 *   est > 0: soh += (est - soh) >> kf,  n = min(n + 1, 32767),
 *   q = 0;  returns soh.
 * est is the measured capacity over the nominal 2^sh 2^15 counts of i
 * (saturated at 1.0); a window whose charge disagrees with the SoC change
 * (est <= 0) is dropped. dsmin >= 1, sh and kf 0 .. 15; start with soh
 * 32767 and q = valid = n = 0. Word offsets: 0 q (long), 2 sh, 3 dsmin,
 * 4 kf, 5 s0, 6 valid, 7 soh, 8 n, 9 est. */
typedef struct {
    int32_t q;
    int16_t sh;
    frac16 dsmin;
    int16_t kf;
    frac16 s0;
    int16_t valid;
    frac16 soh;
    int16_t n;
    frac16 est;
} pc_soh_t;
frac16 pc_soh(pc_soh_t *h, frac16 i, int16_t rest, frac16 s);
frac16 pc_soh_asm(pc_soh_t *h, frac16 i, int16_t rest, frac16 s);

/* Software frequency response analyzer (TI's SFRA for digital power,
 * the loop-gain measurement of power-supply bench analysers done by the
 * controller itself): a sine is injected at one point of the loop and
 * two signals are correlated with it, giving one Bode point of x2 / x1
 * (plant: x1 the control output after the injection, x2 the feedback;
 * loop gain: x1 after, x2 before the injection, negated). Per sample,
 * with the two signals measured in that sample:
 *   done: return 0,
 *   dsp_sincos(th) -> sc;  d = floor(amp sc.sin / 2^15),
 *   cnt >= nskip: s1 = sat32(s1 + floor(2 x1 sc.sin / 2^sh)), c1 the same
 *     with sc.cos, s2 and c2 with x2,
 *   cnt += 1;  cnt == nskip + n: done = 1;
 *   th += dth (wraps);  returns d (add it at the injection point).
 * th, dth are Q15 angles (1.0 = pi: dth = 2 f / fs); nskip samples let
 * the loop settle, n should be a whole number of periods (65536 / dth),
 * sh >= log2(n) keeps the sums from saturating. To measure a point: set
 * dth (and amp), th = cnt = done = 0 and the four sums 0.
 * Word offsets: 0 th, 1 dth, 2 amp, 3 sh, 4 nskip, 5 n, 6 cnt, 7 done,
 * 8 sc (sin, cos), 10 s1, 12 c1, 14 s2, 16 c2 (longs). */
typedef struct {
    frac16 th, dth, amp;
    int16_t sh, nskip, n, cnt, done;
    dsp_sincos_t sc;
    frac32 s1, c1, s2, c2;
} pc_sfra_t;
frac16 pc_sfra(pc_sfra_t *s, frac16 x1, frac16 x2);
frac16 pc_sfra_asm(pc_sfra_t *s, frac16 x1, frac16 x2);

/* The result: x_k = a_k sin(wt + phi_k) gives (s_k, c_k) proportional to
 * a_k (cos phi_k, sin phi_k). The four sums are scaled together by 2^k
 * (k from -2 up, the largest |sum| brought into 2^29 .. 2^30; all zero:
 * k = 0 and everything 0) and their upper words taken, h(v) = floor(v
 * 2^k / 2^16); then
 *   m_i = dsp_sqrt(2 (h(s_i)^2 + h(c_i)^2))   (|(s_i, c_i)| 2^k / 2^16),
 *   ph  = dsp_atan2(h(c2), h(s2)) - dsp_atan2(h(c1), h(s1))   (wraps),
 * so the gain is m2 / m1 and the phase of x2 against x1 ph (Q15, 1.0 =
 * pi). m1, m2 < 2^14. Word offsets: 0 m1, 1 m2, 2 ph, 3 k. */
typedef struct {
    frac16 m1, m2, ph;
    int16_t k;
} pc_sfra_res_t;
void pc_sfra_get(const pc_sfra_t *s, pc_sfra_res_t *r);
void pc_sfra_get_asm(const pc_sfra_t *s, pc_sfra_res_t *r);

/* Adaptive voltage positioning (the load line of Intel VR / AMD SVI
 * processor regulators and of server and telecom supplies; TI's and
 * Infineon's digital multiphase controllers): the reference drops by
 * rll per unit of output current, so after a load step the output sits
 * where the transient leaves it instead of overshooting back. Per call
 * with the output current io:
 *   il = il + floor((io 2^16 - il) / 2^sh)      (Q31, matched to the
 *                                                output capacitor's ESR
 *                                                time constant)
 *   t = clamp(vnom - floor(rll (il >> 16) / 2^15), vmin, vmax),
 *   v = v + clamp(t - v, -slew, slew);  returns v.
 * rll 0..32767 (output voltage units per current unit, Q15), sh 0..15,
 * vmin <= vmax, slew 0..32767. Word offsets: 0 vnom, 1 rll, 2 sh,
 * 3 vmin, 4 vmax, 5 slew, 6 v, 8 il (long). */
typedef struct {
    frac16 vnom, rll;
    int16_t sh;
    frac16 vmin, vmax, slew, v, pad;
    frac32 il;
} pc_avp_t;
frac16 pc_avp(pc_avp_t *a, frac16 io);
frac16 pc_avp_asm(pc_avp_t *a, frac16 io);

/* Synchronous rectifier diode emulation for a synchronous buck or boost at
 * light load (the DCM / pulse-skipping SR control of TI's, Infineon's and
 * Microchip's digital DC-DC references): the SR switch must open when the
 * inductor current reaches zero, or the current reverses and the
 * converter pumps energy back. By volt-second balance the current falls
 * to zero ton vup / vdn after the main switch opens. Per period, with the
 * main switch's on-time ton (timer counts) and the two voltages:
 *   buck (mode 0): vup = sat16(vin - vout), vdn = vout;
 *   boost (mode 1): vup = vin, vdn = sat16(vout - vin);
 *   tmax = max(0, period - ton - tdt)   (what is left of the period),
 *   vdn < 2: t = tmax (the current doesn't fall: CCM);
 *   else vup <= 0 or ton <= 0: t = 0;
 *   else q = floor(ton vup / vdn) (32767 if that is 2^15 or more),
 *        t = floor(k q / 2^15)          (k < 1: open the SR a margin early);
 *   dcm = t < tmax,  tsr = min(t, tmax);  returns tsr (the SR on-time).
 * dcm = 0 means continuous conduction: run the SR complementary.
 * period 0..32767, ton, tdt >= 0, k 0..32767. Word offsets: 0 mode,
 * 1 period, 2 k, 3 tdt, 4 tsr, 5 dcm. */
typedef struct {
    int16_t mode, period;
    frac16 k;
    int16_t tdt, tsr, dcm;
} pc_sremu_t;
int16_t pc_sremu(pc_sremu_t *s, int16_t ton, frac16 vin, frac16 vout);
int16_t pc_sremu_asm(pc_sremu_t *s, int16_t ton, frac16 vin, frac16 vout);

/* Rate of change of frequency (ROCOF) relay, the loss-of-mains protection
 * of grid codes (G99 / G98: 1 Hz/s over 500 ms; IEEE 1547 RoCoF ride-
 * through; VDE-AR-N 4105) next to pc_gprot's frequency windows. A
 * filtered differentiator: the frequency minus its own low-pass,
 *   fl = fl + floor((f 2^16 - fl) / 2^sh)                 (Q31),
 *   d  = sat16(floor((f 2^16 - fl) / 2^16))  (stored, returned),
 * which for f ramping by s per call settles at s (2^sh - 1); then a
 * definite-time trip,
 *   |d| > thr: cnt = min(cnt + 1, 32767), else cnt = 0;  cnt >= n: trip = 1
 * (latched; the caller clears it). Feed f from a PLL or dsp_zcd once per
 * calculation period. Start with fl = f 2^16 (no start-up step) and
 * cnt = trip = 0; sh 0..15, thr >= 0. Word offsets: 0 fl (long), 2 sh,
 * 3 thr, 4 n, 5 cnt, 6 trip, 7 d. */
typedef struct {
    frac32 fl;
    int16_t sh;
    frac16 thr;
    int16_t n, cnt, trip;
    frac16 d;
} pc_rocof_t;
frac16 pc_rocof(pc_rocof_t *r, frac16 f);
frac16 pc_rocof_asm(pc_rocof_t *r, frac16 f);

/* Battery state of power (the current and power limits a BMS reports to
 * the inverter or vehicle; the internal-resistance model of TI's, NXP's
 * and Infineon's BMS references): with the open-circuit voltage ocv (e.g.
 * from pc_soc's table) and the internal resistance r (pc_dcir), how much
 * current the pack can deliver or take before its terminal voltage
 * reaches vmin or vmax:
 *   q(dv) = 0 for dv <= 0, 32767 for r < 2 or dv >= r,
 *           else floor(dv 2^15 / r)          (DIV; dv / r in Q15),
 *   idis = min(q(sat16(ocv - vmin)), idmax),
 *   ichg = min(q(sat16(vmax - ocv)), icmax),
 *   pdis = floor(idis sat16(ocv - floor(idis r / 2^15)) / 2^15),
 *   pchg = floor(ichg sat16(ocv + floor(ichg r / 2^15)) / 2^15),
 * returns idis. Voltages and r in per unit (r = R Ibase / Vbase), r,
 * idmax, icmax 0..32767. Word offsets: 0 vmin, 1 vmax, 2 idmax, 3 icmax,
 * 4 idis, 5 ichg, 6 pdis, 7 pchg. */
typedef struct {
    frac16 vmin, vmax, idmax, icmax;
    frac16 idis, ichg, pdis, pchg;
} pc_sop_t;
frac16 pc_sop(pc_sop_t *s, frac16 ocv, frac16 r);
frac16 pc_sop_asm(pc_sop_t *s, frac16 ocv, frac16 r);

/* Mains sag and swell detection for a UPS / static transfer switch (the
 * transfer decision of line-interactive and offline UPS references): a
 * fast detector on the instantaneous deviation from the expected
 * waveform (vexp, e.g. the PLL's ideal sine), which sees a sag or an
 * outage within a fraction of a cycle, and a slower one on the mean square
 * against the window [lo, hi]. Per sample:
 *   cf = |v - vexp| > dmax ? min(cf + 1, 32767) : 0;  cf >= nf: trip |= 1,
 *   ms = ms + floor((sat32(2 v^2) - ms) / 2^sh)     (Q31, mean square),
 *   m = ms >> 16,  out = m < (2 lo^2 >> 16) ? 2 : m > (2 hi^2 >> 16) ? 4 : 0,
 *   cs = out ? min(cs + 1, 32767) : 0;  cs >= ns: trip |= out,
 * returns trip (latched: 1 fast deviation, 2 sag, 4 swell; transfer on
 * any, clear it when the mains has been good long enough). lo, hi, dmax
 * 0..32767 (lo, hi as RMS levels), sh 0..15 (2^sh samples should span
 * several mains cycles, or the 2f ripple of v^2 crosses the window).
 * Word offsets: 0 ms (long),
 * 2 dmax, 3 nf, 4 cf, 5 sh, 6 lo, 7 hi, 8 ns, 9 cs, 10 trip. */
typedef struct {
    int32_t ms;
    frac16 dmax;
    int16_t nf, cf, sh;
    frac16 lo, hi;
    int16_t ns, cs, trip;
} pc_sagdet_t;
int16_t pc_sagdet(pc_sagdet_t *d, frac16 v, frac16 vexp);
int16_t pc_sagdet_asm(pc_sagdet_t *d, frac16 v, frac16 vexp);


/* Cooling-fan control for a power supply or inverter heatsink (server
 * PSU and drive fan curves): on / off hysteresis, a linear temperature
 * curve above a minimum duty, a kick start, a slew-limited ramp and a
 * latched stall detection from the tachometer. Per call with the
 * temperature t and the measured fan speed spd:
 *   off and t >= ton: on = 1, kc = nkick;  on and t < toff: on = 0, kc = 0
 *   off: cnt = 0, d = 0, return 0
 *   x = sat16(t - tlo),  v = sat16(kp x 2^sh >> 15)       (floor)
 *   tgt = max(sat16(dmin + v), dmin)
 *   kc > 0 (kick start): kc -= 1, cnt = 0, d = dkick, return d
 *   d = sat16(d + clamp(tgt - d, -step, step))
 *   spd < smin: cnt += 1 (up to 32767), else cnt = 0;
 *   cnt >= nst: fault = 1 (latched; clear it to retry)
 * returns d, the fan PWM duty. sh 0..15, step 0..32767, nkick 0..32767.
 * Word offsets: 0 ton, 1 toff, 2 tlo, 3 kp, 4 sh, 5 dmin, 6 dkick,
 * 7 nkick, 8 step, 9 smin, 10 nst, 11 on, 12 kc, 13 cnt, 14 fault,
 * 15 d. */
typedef struct {
    frac16 ton, toff, tlo, kp;
    int16_t sh;
    frac16 dmin, dkick;
    int16_t nkick;
    frac16 step, smin;
    int16_t nst, on, kc, cnt, fault;
    frac16 d;
} pc_fan_t;
frac16 pc_fan(pc_fan_t *f, frac16 t, frac16 spd);
frac16 pc_fan_asm(pc_fan_t *f, frac16 t, frac16 spd);


/* DC-DC soft start into a pre-biased output, with power good and
 * latched output over / under-voltage protection (point-of-load
 * converters: TI's and Infineon's digital POL controllers, PMBus
 * POWER_GOOD and VOUT_OV / UV faults). The reference ramp starts at the
 * measured output, and the synchronous rectifier stays off (diode
 * emulation) while the reference is below the output, so a pre-charged
 * output is never pulled down. Per call with the enable en and the
 * output voltage vo:
 *   en == 0: st = ref = cnt = pg = sr = fault = 0, return 0
 *   vo > vov and st != 3: st = 3, fault = 1 (over-voltage)
 *   st 0: ref = clamp(vo, 0, vref), st = 1, cnt = ucnt = 0
 *   st 1 (ramp): ref = min(ref + step, vref); ref == vref: st = 2, cnt = 0
 *   st 2 (regulating): |vo - vref| <= win: cnt += 1 (up to npg), else
 *        cnt = 0; vo < vuv: ucnt += 1 (up to 32767), ucnt >= nuv: st = 3,
 *        fault = 2 (under-voltage), else ucnt = 0
 *   st 3 (latched off until en drops): ref = cnt = 0
 *   pg = st == 2 and cnt >= npg;  sr = st == 2 or (st == 1 and ref > vo)
 * returns ref. vref, step 0..32767, npg >= 1. Word offsets: 0 vref,
 * 1 step, 2 win, 3 npg, 4 vov, 5 vuv, 6 nuv, 7 st, 8 ref, 9 cnt,
 * 10 ucnt, 11 pg, 12 sr, 13 fault. */
typedef struct {
    frac16 vref, step, win;
    int16_t npg;
    frac16 vov, vuv;
    int16_t nuv, st;
    frac16 ref;
    int16_t cnt, ucnt, pg, sr, fault;
} pc_sstart_t;
frac16 pc_sstart(pc_sstart_t *s, int16_t en, frac16 vo);
frac16 pc_sstart_asm(pc_sstart_t *s, int16_t en, frac16 vo);

#endif
