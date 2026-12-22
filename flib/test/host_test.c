/* flib against double precision on the host. */
#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "flib.h"

static int fails;
static void check(const char *what, double got, double want, double tol)
{
    double err = fabs(got - want);
    if (!(err <= tol)) {
        if (fails < 20)
            printf("FAIL %s: got %.9g want %.9g (err %.3g > %.3g)\n", what, got, want, err, tol);
        fails++;
    }
}

static double urand(double lo, double hi)
{
    return lo + (hi - lo) * (rand() / (double)RAND_MAX);
}

static volatile float dsp_dummy_;

int main(void)
{
    srand(1);
    double worst_sin = 0, worst_atan = 0;
    for (int k = 0; k < 200000; k++) {
        float th = (float)urand(-M_PI, M_PI);
        f32_sincos_t sc;
        dsp_sincos_f32(th, &sc);
        double es = fabs(sc.sin - sin(th)), ec = fabs(sc.cos - cos(th));
        if (es > worst_sin) worst_sin = es;
        if (ec > worst_sin) worst_sin = ec;
        check("sin", sc.sin, sin(th), 3e-7);
        check("cos", sc.cos, cos(th), 3e-7);
        float y = (float)urand(-10, 10), x = (float)urand(-10, 10);
        double ea = fabs(dsp_atan2_f32(y, x) - atan2(y, x));
        if (ea > worst_atan) worst_atan = ea;
        check("atan2", dsp_atan2_f32(y, x), atan2(y, x), 3e-7 + fabs(atan2(y, x)) * 1.2e-7);
        float s = (float)urand(0, 1000);
        check("sqrt", dsp_sqrt_f32(s), sqrtf(s), 0);
    }
    {
        /* the CORDIC kernels */
        double ws = 0, wa = 0, wm = 0;
        for (int k = 0; k < 200000; k++) {
            float th = (float)urand(-M_PI, M_PI);
            f32_sincos_t sc;
            dsp_sincos_crd_f32(th, &sc);
            ws = fmax(ws, fmax(fabs(sc.sin - sin(th)), fabs(sc.cos - cos(th))));
            check("sin crd", sc.sin, sin(th), 5e-7);
            check("cos crd", sc.cos, cos(th), 5e-7);
            double sc_ = ldexp(1, (int)urand(-40, 40));
            float y = (float)(urand(-10, 10) * sc_), x = (float)(urand(-10, 10) * sc_), m;
            float a = dsp_atan2_crd_f32(y, x, &m);
            wa = fmax(wa, fabs(a - atan2(y, x)));
            wm = fmax(wm, fabs(m / hypot(x, y) - 1));
            check("atan2 crd", a, atan2(y, x), 5e-7);
            check("mag crd", m / hypot(x, y), 1, 2.5e-7);
        }
        float m;
        check("atan2 crd(0,0)", dsp_atan2_crd_f32(0, 0, &m), 0, 0);
        check("mag crd(0,0)", m, 0, 0);
        check("atan2 crd(0,-1)", dsp_atan2_crd_f32(0, -1, NULL), M_PI, 5e-7);
        check("atan2 crd(-1,0)", dsp_atan2_crd_f32(-1, 0, NULL), -M_PI / 2, 5e-7);
        check("atan2 crd(1e30,-3e30)", dsp_atan2_crd_f32(1e30f, -3e30f, &m), atan2(1e30, -3e30), 5e-7);
        check("mag crd(1e30,-3e30)", m / hypot(1e30, 3e30), 1, 2.5e-7);
        printf("CORDIC: sincos worst %.3g, atan2 worst %.3g, magnitude worst %.3g relative\n", ws, wa, wm);
    }
    check("atan2(0,0)", dsp_atan2_f32(0, 0), 0, 0);
    check("atan2(0,-1)", dsp_atan2_f32(0, -1), M_PI, 3e-7);
    check("atan2(1,0)", dsp_atan2_f32(1, 0), M_PI / 2, 3e-7);

    {
        /* sfra: a first-order low-pass y = 0.9 y + 0.1 u, u = injection +
         * 0.05 noise, y read with 0.02 noise, at 6 frequencies (fs/512 ..
         * fs/16), 4 periods of settling and 8192 samples: gain within
         * 0.3 %, phase within 0.2 degree; the phasor's radius stays within
         * 1e-6 of 1 over 100k samples */
        double wg = 0, wp = 0, rad = 0;
        for (int fi = 0; fi < 6; fi++) {
            double w = 2 * M_PI / (512 >> fi);
            pc_sfra_f32_t f;
            pc_sfra_f32_start(&f, (float)w, 0.2f, (int16_t)(4 * (512 >> fi)), 8192);
            double yv = 0;
            float d = 0;
            while (!f.done) {
                double u = d + 0.05 * (urand(0, 1) - 0.5);
                yv = 0.9 * yv + 0.1 * u;
                double yn = yv + 0.02 * (urand(0, 1) - 0.5);
                d = pc_sfra_f32(&f, (float)u, (float)yn);
            }
            pc_sfra_f32_res_t res;
            pc_sfra_f32_get(&f, &res);
            double complex z = cexp(I * w), H = 0.1 * z / (z - 0.9);
            wg = fmax(wg, fabs(res.gain / cabs(H) - 1));
            wp = fmax(wp, fabs(res.phase - carg(H)) * 180 / M_PI);
        }
        pc_sfra_f32_t f;
        pc_sfra_f32_start(&f, 0.0123f, 1.0f, 0, 32767);
        for (int k = 0; k < 100000; k++) {
            if (f.done)
                f.cnt = f.done = 0;
            pc_sfra_f32(&f, 0, 0);
            rad = fmax(rad, fabs(hypot(f.c, f.s) - 1));
        }
        check("sfra gain", wg, 0, 0.003);
        check("sfra phase (deg)", wp, 0, 0.2);
        check("sfra radius", rad, 0, 1e-6);
        printf("sfra gain within %.3f %%, phase within %.3f deg; phasor radius within %.2g\n", wg * 100, wp, rad);
    }

    {
        /* fid: t = 0.1 sign(w) + 0.3 w with 0.02 noise, speeds +-0.2 ..
         * +-0.8 held 500 samples, 32 sweeps: tc within 2 %, kb within 1 %; the
         * stiction band learns nothing */
        mc_fid_f32_t f = {0, 0, 2.5e-4f, 1e-3f, 0.05f, 0};
        static const float sp[8] = {0.2f, -0.6f, 0.8f, -0.4f, 0.4f, -0.8f, 0.6f, -0.2f};
        for (int sw = 0; sw < 32; sw++)
            for (int k = 0; k < 8; k++) {
                float w = sp[(k + sw) & 7];
                for (int n = 0; n < 500; n++)
                    mc_fid_f32(&f, w, (float)(0.1 * (w > 0 ? 1 : -1) + 0.3 * w + 0.02 * (urand(0, 1) - 0.5)));
            }
        mc_fid_f32_t g = f;
        for (int n = 0; n < 1000; n++)
            mc_fid_f32(&g, (float)urand(-0.05, 0.05), (float)urand(-1, 1));
        check("fid tc", f.tc, 0.1, 0.002);
        check("fid kb", f.kb, 0.3, 0.003);
        check("fid band", g.tc - f.tc + g.kb - f.kb, 0, 0);
        printf("fid tc %.4f kb %.4f\n", f.tc, f.kb);
        /* avp: vnom 1.0, rll 0.002 (V per A), k 0.1, window 0.9 .. 1.05,
         * slew 1 mV per call: a load step to 40 A settles at 0.92, never
         * moving more than the slew; -100 A stops at vmax */
        pc_avp_f32_t a = {1.0f, 0.002f, 0.1f, 0.9f, 1.05f, 0.001f, 1.0f, 0.0f};
        float prev = a.v, maxstep = 0;
        for (int n = 0; n < 2000; n++) {
            float v = pc_avp_f32(&a, 40.0f);
            maxstep = fabsf(v - prev) > maxstep ? fabsf(v - prev) : maxstep;
            prev = v;
        }
        check("avp settled", a.v, 0.92, 1e-6);
        check("avp slew", maxstep, 0.001, 1e-6);
        for (int n = 0; n < 2000; n++)
            pc_avp_f32(&a, -100.0f);
        check("avp vmax", a.v, 1.05, 1e-6);
    }

    {
        /* therm: Rs(0 C) 0.5 ohm, Cw 2000 J/K, Cf 20000 J/K, Rwf 0.1 K/W,
         * Rfa 0.5 K/W at standstill and 0.2 at 300 rad/s, one call a
         * second, ambient 25 C. 12 A at 300 rad/s for 24 h settles within
         * 0.05 K of the closed-form steady state; then 24 A at standstill
         * trips at 155 C within 1 % of the same model in double, and with
         * no current the trip clears below 140 C, again within 1 %. */
        mc_therm_f32_t t = {0.75f, 0.00427f, 5e-4f, 5e-4f, 0.005f, 5e-4f, 1e-4f, 5e-7f, 25.0f, 155.0f, 140.0f,
                            25.0f, 25.0f, 0};
        f32_dq_t i = {0.0f, 12.0f};
        for (int n = 0; n < 24 * 3600; n++)
            mc_therm_f32(&t, &i, 300.0f);
        double g = 0.75 * 144, pfe = 5e-4 * 300 * 300, kc = 1e-4 + 5e-7 * 300;
        double K = 5e-4 / 0.005 * (1 + 5e-4 / kc);
        double tss = (25 + K * (g + pfe)) / (1 - K * g * 0.00427);
        double ss = t.tw;
        check("therm steady", ss, tss, 0.05);
        double xw = t.tw, xf = t.tf;
        int trip_f = -1, trip_d = -1, clr_f = -1, clr_d = -1, dtrip = 0;
        for (int n = 0; n < 3 * 3600; n++) {
            double ii = n < 1800 ? 24 : 0;
            f32_dq_t c = {0.0f, (float)ii};
            mc_therm_f32(&t, &c, 0.0f);
            double p = 0.75 * ii * ii * (1 + 0.00427 * xw), d = xw - xf;
            double nw = xw + 5e-4 * p - 0.005 * d;
            xf = xf + 5e-4 * d - 1e-4 * (xf - 25);
            xw = nw;
            if (trip_f < 0 && t.trip)
                trip_f = n;
            if (!dtrip && trip_d < 0 && xw >= 155)
                dtrip = 1, trip_d = n;
            if (trip_f >= 0 && clr_f < 0 && !t.trip)
                clr_f = n;
            if (dtrip && xw < 140)
                dtrip = 0, clr_d = n;
        }
        check("therm trip", trip_f, trip_d, 0.01 * trip_d + 0.5);
        check("therm clear", clr_f, clr_d, 0.01 * clr_d + 0.5);
        printf("therm steady %.3f C (closed form %.3f); 2x overload trips after %d s (double %d), clears %d s "
               "later (double %d)\n", ss, tss, trip_f, trip_d, clr_f, clr_d);
    }

    /* filters against double */
    float x[64], y[64], h[7] = {0.05f, -0.1f, 0.3f, 0.5f, 0.3f, -0.1f, 0.05f}, z[6] = {0};
    for (int i = 0; i < 64; i++)
        x[i] = (float)urand(-1, 1);
    dsp_fir_f32_t fir = {h, z, 7};
    dsp_fir_f32(&fir, x, y, 40);
    dsp_fir_f32(&fir, x + 40, y + 40, 24);              /* history across blocks */
    for (int k = 0; k < 64; k++) {
        double s = 0;
        for (int j = 0; j < 7; j++)
            s += k - j >= 0 ? (double)h[j] * x[k - j] : 0;
        check("fir", y[k], s, 1e-6);
    }
    check("dot", dsp_dot_f32(x, h, 7),
          x[0] * (double)h[0] + x[1] * (double)h[1] + x[2] * (double)h[2] + x[3] * (double)h[3] +
          x[4] * (double)h[4] + x[5] * (double)h[5] + x[6] * (double)h[6], 1e-6);

    /* biquad: two low-pass sections, step response settles at 1 */
    float coef[10] = {0.0675f, 0.135f, 0.0675f, -1.143f, 0.413f,
                      0.0675f, 0.135f, 0.0675f, -1.143f, 0.413f};
    float st[4] = {0};
    dsp_biquad_f32_t bq = {coef, st, 2};
    float one[200], out[200];
    for (int i = 0; i < 200; i++)
        one[i] = 1.0f;
    dsp_biquad_f32(&bq, one, out, 200);
    double dc = 0.27 / (1 - 1.143 + 0.413);
    check("biquad dc", out[199], dc * dc, 1e-5);

    /* transforms: balanced three-phase -> constant dq */
    for (int k = 0; k < 1000; k++) {
        float th = (float)urand(-M_PI, M_PI), amp = (float)urand(0.1, 2);
        f32_3ph_t i3 = {amp * cosf(th), amp * cosf(th - 2.0943951f), amp * cosf(th + 2.0943951f)};
        f32_2ph_t ab;
        f32_dq_t dq;
        f32_sincos_t sc;
        mc_clarke_f32(&i3, &ab);
        check("clarke a", ab.alpha, amp * cos(th), 2e-6 * amp);
        check("clarke b", ab.beta, amp * sin(th), 2e-6 * amp);
        dsp_sincos_f32(th, &sc);
        mc_park_f32(&ab, &sc, &dq);
        check("park d", dq.d, amp, 4e-6 * amp);
        check("park q", dq.q, 0, 4e-6 * amp);
        f32_2ph_t back;
        mc_park_inv_f32(&dq, &sc, &back);
        check("ipark a", back.alpha, ab.alpha, 4e-6 * amp);
        /* svm: line-to-line duty differences reproduce the voltages */
        f32_2ph_t v = {0.5f * cosf(th), 0.5f * sinf(th)};
        f32_3ph_t d;
        mc_svm_f32(&v, &d);
        check("svm ab", d.a - d.b, 1.5 * 0.5 * cos(th) - 0.8660254 * 0.5 * sin(th), 2e-6);
        check("svm range", d.a >= 0 && d.a <= 1 && d.b >= 0 && d.c <= 1, 1, 0);
    }

    /* PI: integrator clamps, output saturates */
    mc_pi_f32_t pi = {2.0f, 0.1f, -1.0f, 1.0f, 0.0f};
    for (int k = 0; k < 100; k++)
        mc_pi_f32(&pi, 1.0f);
    check("pi windup", pi.i, 1.0, 0);
    check("pi out", mc_pi_f32(&pi, -0.5f), -0.05 + 1.0 - 1.0, 1e-6);  /* i = 0.95, u = -1 + 0.95 */

    /* PLL locks to a rotating vector */
    mc_pll_f32_t pll = {{0.2f, 0.01f, -0.5f, 0.5f, 0.0f}, 0.0f, 0.0f};
    float w = 0.05f, ang = 1.0f;
    for (int k = 0; k < 3000; k++) {
        ang += w;
        if (ang > M_PI) ang -= 2 * M_PI;
        f32_2ph_t v = {cosf(ang), sinf(ang)};
        mc_pll_f32(&pll, &v);
    }
    check("pll w", pll.w, w, 1e-4);
    check("pll theta", remainder(pll.theta - (ang + w), 2 * M_PI), 0, 1e-3);  /* predicts the next */

    /* 2p2z = a PI written as a compensator: u = u1 + kp(e - e1) + ki e */
    pc_2p2z_f32_t c2 = {0.6f, -0.5f, 0, -1.0f, 0, -10, 10, 0, 0, 0, 0};
    double uref = 0, e1 = 0;
    for (int k = 0; k < 50; k++) {
        float e = (float)urand(-1, 1);
        uref = uref + 0.5 * (e - e1) + 0.1 * e;
        e1 = e;
        check("2p2z", pc_2p2z_f32(&c2, e), uref, 1e-5);
    }
    float ms = 0;
    for (int k = 0; k < 4000; k++)
        pc_rms_f32(&ms, 0.01f, 2.0f * sinf(k * 0.1f));
    check("rms", pc_rms_f32(&ms, 0.01f, 0), sqrt(2.0), 0.05);
    check("pfc", pc_pfc_iref_f32(0.5f, 100, 230, 50), 0.5 * 100 / (230.0 * 230.0), 1e-9);

    /* PID against the same equations in double (no clamping reached) */
    {
        dsp_pid_f32_t p = {0.8f, 0.05f, 0.3f, 0.6f, -100, 100, 0, 0, 0};
        double i = 0, d = 0, e1 = 0;
        for (int k = 0; k < 500; k++) {
            float e = (float)urand(-1, 1);
            double ii = 0.05 * (double)e + i, dd = 0.3 * ((double)e - e1) + 0.6 * d;
            i = ii, d = dd, e1 = e;
            check("pid", dsp_pid_f32(&p, e), 0.8 * e + ii + dd, 1e-5);
        }
        dsp_pid_f32_t q = {10, 1, 0, 0, -1, 1, 0, 0, 0};
        for (int k = 0; k < 10; k++)
            dsp_pid_f32(&q, 5);
        check("pid windup", q.i, 1, 0);
        check("pid clamp", dsp_pid_f32(&q, 5), 1, 0);
    }

    /* BEMF observer: a motor with the same discrete current model and a
     * back-EMF of magnitude 0.3 at 0.25 rad from the estimated q axis
     * (rotor behind the estimate): the returned angle settles at -0.25. */
    {
        mc_bemf_f32_t o = {{0.5f, 0.05f, -2, 2, 0}, {0.5f, 0.05f, -2, 2, 0}, 0.98f, 0.05f, 0.02f,
                           {0, 0}, {0, 0}, {0, 0}, {0, 0}};
        double id = 0, iq = 0, delta = 0.25, E = 0.3, ang = 0;
        for (int k = 0; k < 4000; k++) {
            double ed = E * sin(delta), eq = E * cos(delta);
            double ud = 0.1, uq = 0.4;
            o.i.d = (float)id, o.i.q = (float)iq, o.u.d = (float)ud, o.u.q = (float)uq;
            ang = mc_bemf_f32(&o);
            double nd = 0.98 * id + 0.05 * (ud - ed) + 0.02 * iq;
            double nq = 0.98 * iq + 0.05 * (uq - eq) - 0.02 * id;
            id = nd, iq = nq;
        }
        check("bemf angle", ang, -delta, 1e-4);
        check("bemf |e|", sqrt(o.e.d * (double)o.e.d + o.e.q * (double)o.e.q), E, 1e-4);
    }

    for (int k = 0; k < 1000; k++) {
        float kk = (float)urand(0.1, 2), iq = (float)urand(-2, 2);
        check("mtpa", mc_mtpa_f32(kk, iq), kk - sqrt((double)kk * kk + (double)iq * iq), 3e-7 * 4);
    }

    /* field weakening: |u| above ulim drives id_ref down to id_min, below
     * it back up to 0 */
    {
        mc_fw_f32_t f = {{0.0f, 0.01f, -0.6f, 0.0f, 0.0f}, 0.55f};
        f32_dq_t hi = {0.3f, 0.5f}, lo = {0.1f, 0.2f};
        float id = 0;
        for (int k = 0; k < 2000; k++)
            id = mc_fw_f32(&f, &hi);
        check("fw down", id, -0.6f, 0);
        for (int k = 0; k < 2000; k++)
            id = mc_fw_f32(&f, &lo);
        check("fw up", id, 0, 0);
    }

    /* P&O on a single-diode PV curve: after settling, vref stays within
     * two steps of the maximum power point */
    {
        pc_mppt_f32_t m = {20.0f, 0.1f, 5.0f, 40.0f, 0, 0};
        double vmp = 0, pmax = 0;
        for (double v = 0; v < 40; v += 0.001) {
            double i = 8 - 1e-9 * (exp(v / 1.6) - 1);
            if (v * i > pmax) pmax = v * i, vmp = v;
        }
        float v = 20;
        double worst = 0;
        for (int k = 0; k < 600; k++) {
            double i = 8 - 1e-9 * (exp(v / 1.6) - 1);
            v = pc_mppt_po_f32(&m, v, (float)i);
            if (k > 300) worst = fmax(worst, fabs(v - vmp));
        }
        check("mppt", worst, 0, 0.25);
    }

    /* Goertzel: a sine in bin 5 of 64 (amplitude 0.7, plus a sine in bin
     * 12): power (A N / 2)^2; bin 9 (empty) next to nothing */
    {
        float x[64];
        for (int k = 0; k < 64; k++)
            x[k] = (float)(0.7 * sin(2 * M_PI * 5 * k / 64.0 + 0.3) + 0.2 * sin(2 * M_PI * 12 * k / 64.0));
        double want = pow(0.7 * 64 / 2, 2);
        check("goertzel", dsp_goertzel_f32(x, 64, (float)(2 * cos(2 * M_PI * 5 / 64.0))), want, want * 1e-4);
        check("goertzel empty", dsp_goertzel_f32(x, 64, (float)(2 * cos(2 * M_PI * 9 / 64.0))), 0, want * 1e-5);
    }

    /* LMS identifies an unknown 4-tap FIR from white input */
    {
        static const double h[4] = {0.5, -0.3, 0.2, 0.1};
        float w[4] = {0}, z[4] = {0};
        double hist[4] = {0};
        dsp_lms_f32_t l = {w, z, 4, 0.05f};
        for (int k = 0; k < 4000; k++) {
            double xv = urand(-1, 1);
            for (int j = 3; j > 0; j--) hist[j] = hist[j - 1];
            hist[0] = (float)xv;
            double d = h[0] * hist[0] + h[1] * hist[1] + h[2] * hist[2] + h[3] * hist[3];
            dsp_lms_f32(&l, (float)xv, (float)d);
        }
        for (int j = 0; j < 4; j++)
            check("lms w", w[j], h[j], 1e-4);
    }

    /* Sliding-mode observer on a simulated PMSM (same discrete current
     * model, back-EMF 0.25 rotating at 0.01 rad per sample): the angle
     * follows the rotor with the filter's lag, the EMF amplitude holds. */
    {
        mc_smo_f32_t o = {0.05f, 0.002f, 0.5f, 0.05f, 0.1f, {0, 0}, {0, 0}, {0, 0}};
        double ia = 0, ib = 0, th = 0, w = 0.01, E = 0.25, lagmax = 0, lagmin = 10, amp = 0;
        for (int k = 0; k < 6000; k++) {
            th += w;
            double ea = -E * sin(th), eb = E * cos(th);
            double va = 0.3 * cos(th + 0.5), vb = 0.3 * sin(th + 0.5);
            f32_2ph_t v = {(float)va, (float)vb}, i = {(float)ia, (float)ib};
            double a = mc_smo_f32(&o, &v, &i);
            ia += 0.05 * (va - ea) - 0.002 * ia;
            ib += 0.05 * (vb - eb) - 0.002 * ib;
            if (k > 3000) {
                double lag = remainder(th - a, 2 * M_PI);
                lagmax = fmax(lagmax, lag), lagmin = fmin(lagmin, lag);
                amp = hypot(o.e.alpha, o.e.beta);
            }
        }
        /* first-order filter lag at w: atan(w (1 - kf) / kf) ~ 0.09 rad */
        check("smo lag", (lagmax + lagmin) / 2, atan(0.01 * 0.9 / 0.1), 0.03);
        check("smo lag ripple", lagmax - lagmin, 0, 0.05);
        check("smo emf", amp, E, 0.03);
    }

    {
        /* vectors: element-wise results are the exact result rounded once
         * (double has room for one product or sum of floats); reductions
         * within n rounding steps */
        enum { NV = 50 };
        float a[NV], b[NV], y[NV], z[2 * NV], w[2 * NV], yc[2 * NV];
        for (int r = 0; r < 200; r++) {
            for (int i = 0; i < NV; i++) {
                a[i] = (float)urand(-3, 3);
                b[i] = (float)urand(-3, 3);
            }
            for (int i = 0; i < 2 * NV; i++) {
                z[i] = (float)urand(-3, 3);
                w[i] = (float)urand(-3, 3);
            }
            int n = 1 + r % NV;
            dsp_vadd_f32(a, b, y, n);
            for (int i = 0; i < n; i++) check("vadd", y[i], (float)((double)a[i] + b[i]), 0);
            dsp_vsub_f32(a, b, y, n);
            for (int i = 0; i < n; i++) check("vsub", y[i], (float)((double)a[i] - b[i]), 0);
            dsp_vmul_f32(a, b, y, n);
            for (int i = 0; i < n; i++) check("vmul", y[i], (float)((double)a[i] * b[i]), 0);
            dsp_vscale_f32(a, 1.3f, y, n);
            for (int i = 0; i < n; i++) check("vscale", y[i], (float)((double)a[i] * 1.3f), 0);
            dsp_voffset_f32(a, 0.25f, y, n);
            for (int i = 0; i < n; i++) check("voffset", y[i], (float)((double)a[i] + 0.25), 0);
            for (int i = 0; i < n; i++) y[i] = b[i];
            dsp_vaxpy_f32(0.6f, a, y, n);
            for (int i = 0; i < n; i++) check("vaxpy", y[i], (float)((double)(float)(0.6f * a[i]) + b[i]), 0);
            dsp_vabs_f32(a, y, n);
            for (int i = 0; i < n; i++) check("vabs", y[i], fabs(a[i]), 0);
            dsp_vneg_f32(a, y, n);
            for (int i = 0; i < n; i++) check("vneg", y[i], -a[i], 0);
            dsp_vclip_f32(a, -1.0f, 2.0f, y, n);
            for (int i = 0; i < n; i++) check("vclip", y[i], fmin(fmax(a[i], -1.0), 2.0), 0);
            dsp_vfill_f32(0.75f, y, n);
            for (int i = 0; i < n; i++) check("vfill", y[i], 0.75, 0);
            dsp_vcopy_f32(a, y, n);
            for (int i = 0; i < n; i++) check("vcopy", y[i], a[i], 0);
            double s = 0, p = 0, m = 0, v = 0, mx = -1e9, mn = 1e9, am = -1;
            int imx = 0, imn = 0, iam = 0;
            for (int i = 0; i < n; i++) {
                s += a[i];
                p += (double)a[i] * a[i];
                if (a[i] > mx) mx = a[i], imx = i;
                if (a[i] < mn) mn = a[i], imn = i;
                if (fabs(a[i]) > am) am = fabs(a[i]), iam = i;
            }
            m = s / n;
            for (int i = 0; i < n; i++)
                v += (a[i] - m) * (a[i] - m);
            v = n > 1 ? v / (n - 1) : 0;
            double tol = n * 3.0 * 6e-8;
            check("vsum", dsp_vsum_f32(a, n), s, tol * 3);
            check("vmean", dsp_vmean_f32(a, n), m, tol * 3);
            check("vpower", dsp_vpower_f32(a, n), p, tol * p);
            check("vrms", dsp_vrms_f32(a, n), sqrt(p / n), tol * sqrt(p / n) + 1e-7);
            check("vvar", dsp_vvar_f32(a, n), v, tol * 9 + 1e-7);
            check("vstd", dsp_vstd_f32(a, n), sqrt(v), tol * 9 + 1e-6);
            int16_t k;
            check("vmax", dsp_vmax_f32(a, n, &k), mx, 0);
            check("vmax idx", k, imx, 0);
            check("vmin", dsp_vmin_f32(a, n, &k), mn, 0);
            check("vmin idx", k, imn, 0);
            check("vabsmax", dsp_vabsmax_f32(a, n, &k), am, 0);
            check("vabsmax idx", k, iam, 0);
            int nc = n;
            dsp_cmagsq_f32(z, y, nc);
            for (int i = 0; i < nc; i++)
                check("cmagsq", y[i], (double)z[2 * i] * z[2 * i] + (double)z[2 * i + 1] * z[2 * i + 1],
                      3e-7 * y[i]);
            dsp_cmag_f32(z, y, nc);
            for (int i = 0; i < nc; i++)
                check("cmag", y[i], hypot(z[2 * i], z[2 * i + 1]), 2.5e-7 * y[i] + 1e-12);
            dsp_cmul_f32(z, w, yc, nc);
            for (int i = 0; i < nc; i++) {
                double complex p_ = (z[2 * i] + I * z[2 * i + 1]) * (w[2 * i] + I * w[2 * i + 1]);
                check("cmul re", yc[2 * i], creal(p_), 1e-6 * (1 + cabs(p_)));
                check("cmul im", yc[2 * i + 1], cimag(p_), 1e-6 * (1 + cabs(p_)));
            }
            dsp_cmulconj_f32(z, w, yc, nc);
            for (int i = 0; i < nc; i++) {
                double complex p_ = (z[2 * i] + I * z[2 * i + 1]) * (w[2 * i] - I * w[2 * i + 1]);
                check("cmulconj re", yc[2 * i], creal(p_), 1e-6 * (1 + cabs(p_)));
                check("cmulconj im", yc[2 * i + 1], cimag(p_), 1e-6 * (1 + cabs(p_)));
            }
            dsp_cmulreal_f32(z, a, yc, nc);
            for (int i = 0; i < nc; i++) {
                check("cmulreal re", yc[2 * i], (float)((double)z[2 * i] * a[i]), 0);
                check("cmulreal im", yc[2 * i + 1], (float)((double)z[2 * i + 1] * a[i]), 0);
            }
            dsp_cconj_f32(z, yc, nc);
            for (int i = 0; i < nc; i++) {
                check("cconj re", yc[2 * i], z[2 * i], 0);
                check("cconj im", yc[2 * i + 1], -z[2 * i + 1], 0);
            }
            double complex d_ = 0;
            for (int i = 0; i < nc; i++)
                d_ += (z[2 * i] + I * z[2 * i + 1]) * (w[2 * i] + I * w[2 * i + 1]);
            float dc[2];
            dsp_cdot_f32(z, w, nc, dc);
            check("cdot re", dc[0], creal(d_), nc * 4e-6);
            check("cdot im", dc[1], cimag(d_), nc * 4e-6);
        }
        int16_t k = 7;
        check("vmax n=0", dsp_vmax_f32(a, 0, &k), 0, 0);
        check("vmax n=0 idx", k, 0, 0);
        check("vmean n=0", dsp_vmean_f32(a, 0), 0, 0);
        check("vvar n=1", dsp_vvar_f32(a, 1), 0, 0);
    }

    {
        /* fast math: worst error in ulp over the documented ranges */
        struct { const char *name; float (*f)(float); double (*d)(double); double lo, hi, ulps; } fm[] = {
            {"exp", dsp_exp_f32, exp, -87, 88.7, 1.0},
            {"exp2", dsp_exp2_f32, exp2, -125, 127.9, 1.25},
            {"log", dsp_log_f32, log, 1e-37, 1e37, 1.0},
            {"log2", dsp_log2_f32, log2, 1e-37, 1e37, 1.25},
            {"log10", dsp_log10_f32, log10, 1e-37, 1e37, 1.5},
            {"tanh", dsp_tanh_f32, tanh, -12, 12, 1.5},
            {"tan", dsp_tan_f32, tan, -1.5706, 1.5706, 2.5},
            {"atan", dsp_atan_f32, atan, -1e6, 1e6, 1.0},
            {"asin", dsp_asin_f32, asin, -1, 1, 2.5},
            {"acos", dsp_acos_f32, acos, -1, 1, 1.5},
            {"isqrt", dsp_isqrt_f32, NULL, 1e-30, 1e30, 1.5},
        };
        for (unsigned k = 0; k < sizeof fm / sizeof fm[0]; k++) {
            double worst = 0;
            for (int r = 0; r < 300000; r++) {
                double u = urand(0, 1);
                float x = fm[k].lo > 0 ? (float)(fm[k].lo * pow(fm[k].hi / fm[k].lo, u))
                                       : (float)(fm[k].lo + (fm[k].hi - fm[k].lo) * u);
                double want = fm[k].d ? fm[k].d(x) : 1.0 / sqrt((double)x);
                double got = fm[k].f(x);
                int e;
                frexp(fabs(want) < 1.1754943508222875e-38 ? 1.1754943508222875e-38 : fabs(want), &e);
                double ulps = fabs(got - want) / ldexp(1, e - 24);
                if (ulps > worst) worst = ulps;
                if (ulps > fm[k].ulps && fails < 20)
                    printf("FAIL %s(%.9g) = %.9g, want %.9g (%.2f ulp)\n", fm[k].name, x, got, want, ulps);
                if (ulps > fm[k].ulps) fails++;
            }
            printf("fast %-6s worst %.2f ulp\n", fm[k].name, worst);
        }
        double wp = 0;
        for (int r = 0; r < 300000; r++) {
            float x = (float)urand(0.01, 100), y = (float)urand(-4, 4);
            double want = pow(x, y), got = dsp_pow_f32(x, y);
            double rel = fabs(got / want - 1);
            if (rel > wp) wp = rel;
            check("pow", rel, 0, 6e-7 + fabs(y * log2(x)) * 1.2e-7);
        }
        printf("fast pow worst relative %.3g\n", wp);
        for (int r = 0; r < 100000; r++) {
            float x = (float)urand(-30, 30);
            check("sigmoid", dsp_sigmoid_f32(x), 1 / (1 + exp(-(double)x)), 2.5e-7 / (1 + exp(-(double)x)) + 1e-30);
            float a = (float)urand(-1e6, 1e6), b = (float)urand(-1e6, 1e6);
            check("hypot", dsp_hypot_f32(a, b), hypot(a, b), 1.5e-7 * hypot(a, b));
        }
        check("exp clamp", dsp_exp_f32(200), 3.40282347e38f, 0);
        check("exp low", dsp_exp_f32(-200), 0, 0);
        check("log 0", dsp_log_f32(0), -3.40282347e38f, 0);
    }
    {
        /* batch 2 filters against double references */
        enum { NF = 96 };
        float x[NF], y[NF], z[64];
        for (int i = 0; i < NF; i++) x[i] = (float)urand(-1, 1);
        static const float h[12] = {0.01f, -0.03f, 0.07f, 0.12f, 0.2f, 0.26f, 0.2f, 0.12f, 0.07f, -0.03f, 0.01f, 0.005f};
        /* decimator by 3, 12 taps: out[k] = sum h[j] x[3k+2-j] */
        for (int i = 0; i < 64; i++) z[i] = 0;
        dsp_firdec_f32_t fd = {h, z, 12, 3};
        dsp_firdec_f32(&fd, x, y, NF);
        for (int k = 0; k < NF / 3; k++) {
            double s = 0;
            for (int j = 0; j < 12; j++) {
                int i = 3 * k + 2 - j;
                if (i >= 0) s += (double)h[j] * x[i];
            }
            check("firdec", y[k], s, 1e-6);
        }
        /* the same stream in calls of 7, 5, 1 and the rest inputs: the
         * phase carries over, the outputs are the same bits */
        {
            float z2[64] = {0}, y2[NF];
            dsp_firdec_f32_t f2 = {h, z2, 12, 3, 0};
            static const int parts[4] = {7, 5, 1, NF - 13};
            int at = 0, no = 0;
            for (int q = 0; q < 4; q++) {
                int16_t p0 = f2.p;                      /* outputs this call: (p0 + n) / 3 */
                dsp_firdec_f32(&f2, x + at, y2 + no, (int16_t)parts[q]);
                no += (p0 + parts[q]) / 3;
                at += parts[q];
            }
            check("firdec split count", no, NF / 3, 0);
            for (int k = 0; k < NF / 3; k++)
                check("firdec split", y2[k], y[k], 0);
        }
        /* interpolator by 3, 12 taps (4 per phase) */
        for (int i = 0; i < 64; i++) z[i] = 0;
        dsp_firint_f32_t fi = {h, z, 12, 3};
        float yi[3 * NF];
        dsp_firint_f32(&fi, x, yi, NF);
        for (int k = 0; k < NF; k++)
            for (int p = 0; p < 3; p++) {
                double s = 0;
                for (int j = 0; j < 4; j++)
                    if (k - j >= 0) s += (double)h[p + 3 * j] * x[k - j];
                check("firint", yi[3 * k + p], s, 1e-6);
            }
        /* DF1 biquad vs DF2T in double */
        float co[10], st[8] = {0};
        dsp_biquad_design_f32(BQ_LPF, 0.05f, 0.707f, 0, co);
        dsp_biquad_design_f32(BQ_PEAK, 0.12f, 2.0f, 6.0f, co + 5);
        dsp_biquad1_f32_t b1 = {co, st, 2};
        dsp_biquad1_f32(&b1, x, y, NF);
        double w[2][2] = {{0}};
        for (int i = 0; i < NF; i++) {
            double v = x[i];
            for (int s = 0; s < 2; s++) {
                const float *c = co + 5 * s;
                double o = c[0] * v + w[s][0];
                w[s][0] = c[1] * v - c[3] * o + w[s][1];
                w[s][1] = c[2] * v - c[4] * o;
                v = o;
            }
            check("biquad1", y[i], v, 2e-6);
        }
        /* the designs against the cookbook in double: DC / Nyquist / peak gains */
        {
            float c[5];
            dsp_biquad_design_f32(BQ_LPF, 0.1f, 0.707f, 0, c);
            check("lpf dc gain", (c[0] + c[1] + c[2]) / (1 + c[3] + c[4]), 1, 1e-5);
            dsp_biquad_design_f32(BQ_HPF, 0.1f, 0.707f, 0, c);
            check("hpf ny gain", (c[0] - c[1] + c[2]) / (1 - c[3] + c[4]), 1, 1e-5);
            dsp_biquad_design_f32(BQ_PEAK, 0.1f, 1.0f, 12.0f, c);
            double complex zz = cexp(I * 2 * M_PI * 0.1);
            double complex hz = (c[0] + c[1] / zz + c[2] / (zz * zz)) / (1 + c[3] / zz + c[4] / (zz * zz));
            check("peak gain", 20 * log10(cabs(hz)), 12, 1e-3);
            dsp_biquad_design_f32(BQ_NOTCH, 0.1f, 2.0f, 0, c);
            hz = (c[0] + c[1] / zz + c[2] / (zz * zz)) / (1 + c[3] / zz + c[4] / (zz * zz));
            check("notch depth", cabs(hz), 0, 1e-5);
            dsp_biquad_design_f32(BQ_LSHELF, 0.05f, 0.707f, 6.0f, c);
            check("lshelf dc", 20 * log10((c[0] + c[1] + c[2]) / (1 + c[3] + c[4])), 6, 1e-3);
            dsp_biquad_design_f32(BQ_HSHELF, 0.05f, 0.707f, -6.0f, c);
            check("hshelf ny", 20 * log10(fabs((c[0] - c[1] + c[2]) / (1 - c[3] + c[4]))), -6, 1e-3);
            dsp_biquad_design_f32(BQ_APF, 0.1f, 0.7f, 0, c);
            hz = (c[0] + c[1] / zz + c[2] / (zz * zz)) / (1 + c[3] / zz + c[4] / (zz * zz));
            check("apf gain", cabs(hz), 1, 1e-5);
        }
        /* convolution and correlation */
        float cv[NF + 12], cr[NF + 12];
        dsp_conv_f32(x, 40, h, 12, cv);
        dsp_corr_f32(x, 40, h, 12, cr);
        for (int k = 0; k < 51; k++) {
            double s = 0, r = 0;
            for (int i = 0; i < 40; i++)
                if (k - i >= 0 && k - i < 12) s += (double)x[i] * h[k - i];
            int kk = k - 11;
            for (int i = 0; i < 12; i++)
                if (i + kk >= 0 && i + kk < 40) r += (double)x[i + kk] * h[i];
            check("conv", cv[k], s, 1e-6);
            check("corr", cr[k], r, 1e-6);
        }
        /* NLMS identifies a 6-tap system */
        float wn[6] = {0}, zn[6] = {0};
        static const float sys[6] = {0.3f, -0.2f, 0.5f, 0.1f, -0.05f, 0.02f};
        dsp_nlms_f32_t nl = {wn, zn, 6, 0.5f, 1e-6f};
        double hx[6] = {0};
        for (int i = 0; i < 4000; i++) {
            double u = urand(-1, 1);
            for (int j = 5; j > 0; j--) hx[j] = hx[j - 1];
            hx[0] = u;
            double d = 0;
            for (int j = 0; j < 6; j++) d += sys[j] * hx[j];
            dsp_nlms_f32(&nl, (float)u, (float)d);
        }
        for (int j = 0; j < 6; j++) check("nlms", wn[j], sys[j], 1e-4);
        /* moving average, median, IIR1, DC block */
        float mb[10];
        dsp_mavg_f32_t ma;
        dsp_mavg_f32_init(&ma, mb, 10);
        for (int i = 0; i < NF; i++) {
            float m = dsp_mavg_f32(&ma, x[i]);
            double s = 0;
            for (int j = 0; j < 10; j++) if (i - j >= 0) s += x[i - j];
            check("mavg", m, s / 10, 1e-6);
        }
        float z3[2] = {0}, z5[4] = {0};
        double hist[5] = {0};
        for (int i = 0; i < NF; i++) {
            for (int j = 4; j > 0; j--) hist[j] = hist[j - 1];
            hist[0] = x[i];
            double s3[3] = {hist[0], hist[1], hist[2]}, s5[5];
            for (int j = 0; j < 5; j++) s5[j] = hist[j];
            for (int a_ = 0; a_ < 3; a_++) for (int b_ = a_ + 1; b_ < 3; b_++) if (s3[b_] < s3[a_]) { double t_ = s3[a_]; s3[a_] = s3[b_]; s3[b_] = t_; }
            for (int a_ = 0; a_ < 5; a_++) for (int b_ = a_ + 1; b_ < 5; b_++) if (s5[b_] < s5[a_]) { double t_ = s5[a_]; s5[a_] = s5[b_]; s5[b_] = t_; }
            check("median3", dsp_median3_f32(z3, x[i]), s3[1], 0);
            check("median5", dsp_median5_f32(z5, x[i]), s5[2], 0);
        }
        float c1[3] = {0.2f, 0.1f, -0.7f}, z1[2] = {0}, zd[2] = {0};
        double yy = 0, xp = 0, dy = 0, dx = 0;
        for (int i = 0; i < NF; i++) {
            double v = 0.2 * x[i] + 0.1 * xp + 0.7 * yy;
            check("iir1", dsp_iir1_f32(c1, z1, x[i]), v, 1e-6);
            yy = v;
            xp = x[i];
            double dv = x[i] - dx + 0.995 * dy;
            check("dcblock", dsp_dcblock_f32(0.995f, zd, x[i]), dv, 1e-5);
            dy = dv;
            dx = x[i];
        }
        /* sliding DFT against a direct DFT of the window */
        float sb[32];
        dsp_sdft_f32_t sd;
        dsp_sdft_f32_init(&sd, sb, 32, 3);
        for (int i = 0; i < NF; i++) {
            dsp_sdft_f32(&sd, x[i]);
            if (i >= 31) {
                double complex X = 0;
                for (int m = 0; m < 32; m++)        /* oldest m = 0 */
                    X += x[i - 31 + m] * cexp(I * 2 * M_PI * 3 * (32 - m) / 32.0);
                check("sdft re", sd.re, creal(X), 2e-5);
                check("sdft im", sd.im, cimag(X), 2e-5);
            }
        }
        dsp_sdft_f32_reset(&sd);
        {
            double complex X = 0;
            for (int m = 0; m < 32; m++)
                X += x[NF - 32 + m] * cexp(I * 2 * M_PI * 3 * (32 - m) / 32.0);
            check("sdft reset", sd.re, creal(X), 2e-5);
        }
    }

    {
        /* FFTs against a double DFT; round trips */
        static float x[2 * 4096], x0[2 * 4096], tw[DSP_CFFT_TW_LEN(4096)];
        static const int ns[] = {2, 4, 8, 32, 64, 1024, 4096};
        for (unsigned t = 0; t < sizeof ns / sizeof ns[0]; t++) {
            int n = ns[t];
            for (int i = 0; i < 2 * n; i++) x[i] = x0[i] = (float)urand(-1, 1);
            dsp_cfft_f32_t f;
            dsp_cfft_init_f32(&f, tw, (int16_t)n);
            dsp_cfft_f32(&f, x, 0);
            double worst = 0;
            for (int k = 0; k < n; k += (n > 1024 ? 61 : n > 64 ? 7 : 1)) {
                double complex X = 0;
                for (int m = 0; m < n; m++)
                    X += (x0[2 * m] + I * x0[2 * m + 1]) * cexp(-I * 2 * M_PI * (double)k * m / n);
                double e = cabs((x[2 * k] + I * x[2 * k + 1]) - X);
                if (e > worst) worst = e;
            }
            check("cfft", worst, 0, 3e-7 * sqrt(n) * log2(n) + 1e-6);
            dsp_cfft_f32(&f, x, 1);
            double rt = 0;
            for (int i = 0; i < 2 * n; i++) rt = fmax(rt, fabs(x[i] - x0[i]));
            check("cfft round trip", rt, 0, 4e-7 * log2(n) + 1e-6);
            printf("cfft %4d: worst |error| %.3g (DFT), round trip %.3g\n", n, worst, rt);
        }
        static const int rn[] = {4, 8, 16, 256, 1024, 4096};
        for (unsigned t = 0; t < sizeof rn / sizeof rn[0]; t++) {
            int n = rn[t];
            for (int i = 0; i < n; i++) x[i] = x0[i] = (float)urand(-1, 1);
            dsp_rfft_f32_t f;
            dsp_rfft_init_f32(&f, tw, (int16_t)n);
            dsp_rfft_f32(&f, x, 0);
            double worst = 0;
            for (int k = 0; k <= n / 2; k += (n > 64 ? 5 : 1)) {
                double complex X = 0;
                for (int m = 0; m < n; m++)
                    X += x0[m] * cexp(-I * 2 * M_PI * (double)k * m / n);
                double complex got = k == 0 ? x[0] : k == n / 2 ? x[1] : x[2 * k] + I * x[2 * k + 1];
                double e = cabs(got - X);
                if (e > worst) worst = e;
            }
            check("rfft", worst, 0, 3e-7 * sqrt(n) * log2(n) + 1e-6);
            float pw[2049];
            dsp_rfft_power_f32(x, pw, (int16_t)n);
            check("rfft power dc", pw[0], (double)x[0] * x[0], 1e-6 * pw[0] + 1e-12);
            dsp_rfft_f32(&f, x, 1);
            double rt = 0;
            for (int i = 0; i < n; i++) rt = fmax(rt, fabs(x[i] - x0[i]));
            check("rfft round trip", rt, 0, 6e-7 * log2(n) + 1e-6);
            printf("rfft %4d: worst |error| %.3g (DFT), round trip %.3g\n", n, worst, rt);
        }
        /* windows against their formulas */
        static const double wc[6][5] = {{0.5, 0.5}, {0.54, 0.46}, {0.42, 0.5, 0.08},
                                        {0.35875, 0.48829, 0.14128, 0.01168},
                                        {0.355768, 0.487396, 0.144232, 0.012604},
                                        {0.21557895, 0.41663158, 0.277263158, 0.083578947, 0.006947368}};
        float w[101];
        for (int ty = 0; ty <= WIN_BARTLETT; ty++) {
            dsp_window_f32((int16_t)ty, w, 101);
            for (int i = 0; i < 101; i++) {
                double th = 2 * M_PI * i / 100.0, want = 0;
                if (ty == WIN_BARTLETT)
                    want = 1 - fabs(2.0 * i / 100 - 1);
                else
                    for (int k = 0; k < 5; k++) want += (k & 1 ? -1 : 1) * wc[ty][k] * cos(k * th);
                check("window", w[i], want, 1.5e-6);
            }
        }
    }

    {
        /* matrices against double */
        enum { MN = 6 };
        float a[MN * MN], b[MN * MN], y[MN * MN], w[MN * MN], l[MN * MN];
        for (int r = 0; r < 50; r++) {
            int n = 1 + r % MN, c = 1 + (r * 7) % MN, k = 1 + (r * 5) % MN;
            for (int i = 0; i < MN * MN; i++) a[i] = (float)urand(-2, 2), b[i] = (float)urand(-2, 2);
            dsp_mat_mult_f32(a, b, y, (int16_t)n, (int16_t)k, (int16_t)c);
            for (int i = 0; i < n; i++)
                for (int j = 0; j < c; j++) {
                    double s = 0;
                    for (int q = 0; q < k; q++) s += (double)a[i * k + q] * b[q * c + j];
                    check("mat mult", y[i * c + j], s, 1e-6 * k * 4);
                }
            dsp_mat_trans_f32(a, y, (int16_t)n, (int16_t)c);
            for (int i = 0; i < n; i++) for (int j = 0; j < c; j++) check("mat trans", y[j * n + i], a[i * c + j], 0);
            dsp_mat_vec_f32(a, b, y, (int16_t)n, (int16_t)c);
            for (int i = 0; i < n; i++) {
                double s = 0;
                for (int q = 0; q < c; q++) s += (double)a[i * c + q] * b[q];
                check("mat vec", y[i], s, 1e-6 * c * 4);
            }
            dsp_mat_add_f32(a, b, y, (int16_t)n, (int16_t)c);
            for (int i = 0; i < n * c; i++) check("mat add", y[i], (float)((double)a[i] + b[i]), 0);
            dsp_mat_sub_f32(a, b, y, (int16_t)n, (int16_t)c);
            for (int i = 0; i < n * c; i++) check("mat sub", y[i], (float)((double)a[i] - b[i]), 0);
            dsp_mat_scale_f32(a, 0.3f, y, (int16_t)n, (int16_t)c);
            for (int i = 0; i < n * c; i++) check("mat scale", y[i], (float)((double)a[i] * 0.3f), 0);
            /* inverse: a a^-1 = I (well conditioned: diagonally dominant) */
            for (int i = 0; i < n; i++) a[i * n + i] += 3.0f * (float)n;
            for (int i = 0; i < n * n; i++) w[i] = a[i];
            int16_t e = dsp_mat_inv_f32(w, y, (int16_t)n, 1e-6f);
            check("mat inv ok", e, 0, 0);
            for (int i = 0; i < n; i++)
                for (int j = 0; j < n; j++) {
                    double s = 0;
                    for (int q = 0; q < n; q++) s += (double)a[i * n + q] * y[q * n + j];
                    check("mat inv", s, i == j, 2e-6 * n);
                }
            /* SPD: a a^T + n I; Cholesky, LDL^T, solve */
            for (int i = 0; i < n; i++)
                for (int j = 0; j < n; j++) {
                    double s = i == j ? n : 0;
                    for (int q = 0; q < n; q++) s += (double)b[i * n + q] * b[j * n + q];
                    w[i * n + j] = (float)s;
                }
            check("chol ok", dsp_mat_chol_f32(w, l, (int16_t)n), 0, 0);
            for (int i = 0; i < n; i++)
                for (int j = 0; j < n; j++) {
                    double s = 0;
                    for (int q = 0; q < n; q++) s += (double)l[i * n + q] * l[j * n + q];
                    check("chol", s, w[i * n + j], 3e-6 * (1 + fabs(w[i * n + j])));
                }
            check("ldlt ok", dsp_mat_ldlt_f32(w, y, (int16_t)n), 0, 0);
            for (int i = 0; i < n; i++)
                for (int j = 0; j < n; j++) {
                    double s = 0;
                    for (int q = 0; q < n; q++) {
                        double li = q == i ? 1 : q < i ? y[i * n + q] : 0;
                        double lj = q == j ? 1 : q < j ? y[j * n + q] : 0;
                        s += li * y[q * n + q] * lj;
                    }
                    check("ldlt", s, w[i * n + j], 3e-6 * (1 + fabs(w[i * n + j])));
                }
            float rhs[MN], xs[MN], work[MN * MN];
            for (int i = 0; i < n; i++) rhs[i] = (float)urand(-1, 1);
            check("solve spd ok", dsp_mat_solve_spd_f32(w, rhs, xs, work, (int16_t)n), 0, 0);
            for (int i = 0; i < n; i++) {
                double s = 0;
                for (int q = 0; q < n; q++) s += (double)w[i * n + q] * xs[q];
                check("solve spd", s, rhs[i], 2e-5);
            }
        }
        float s2[4] = {1, 2, 2, 4}, y2[4];
        check("inv2 singular", dsp_mat_inv2_f32(s2, y2), 0, 0);
        float m3[9] = {2, -1, 0, -1, 2, -1, 0, -1, 2}, i3[9];
        check("det3", dsp_mat_det3_f32(m3), 4, 1e-6);
        dsp_mat_inv3_f32(m3, i3);
        static const double want3[9] = {0.75, 0.5, 0.25, 0.5, 1, 0.5, 0.25, 0.5, 0.75};
        for (int i = 0; i < 9; i++) check("inv3", i3[i], want3[i], 1e-6);
        float m2[4] = {4, 7, 2, 6};
        dsp_mat_inv2_f32(m2, y2);
        check("inv2", y2[0], 0.6, 1e-6);
        check("inv2", y2[1], -0.7, 1e-6);
        float sing[9] = {1, 2, 3, 2, 4, 6, 1, 1, 1}, sy[9];
        check("inv singular", dsp_mat_inv_f32(sing, sy, 3, 1e-6f), -1, 0);
        /* quaternions: rotations against the matrix; round trips */
        for (int r = 0; r < 200; r++) {
            f32_quat_t q = {(float)urand(-1, 1), (float)urand(-1, 1), (float)urand(-1, 1), (float)urand(-1, 1)}, u, qi, p;
            dsp_quat_normalize_f32(&q, &u);
            check("quat norm", dsp_quat_norm_f32(&u), 1, 3e-7);
            float m[9], v[3] = {(float)urand(-1, 1), (float)urand(-1, 1), (float)urand(-1, 1)}, rv[3];
            dsp_quat_to_rot_f32(&u, m);
            dsp_quat_rotate_f32(&u, v, rv);
            /* against q v q* in double */
            double qw = u.w, qx = u.x, qy = u.y, qz = u.z;
            double tx = 2 * (qy * v[2] - qz * v[1]), ty = 2 * (qz * v[0] - qx * v[2]), tz = 2 * (qx * v[1] - qy * v[0]);
            check("quat rot x", rv[0], v[0] + qw * tx + (qy * tz - qz * ty), 1e-6);
            check("quat rot y", rv[1], v[1] + qw * ty + (qz * tx - qx * tz), 1e-6);
            check("quat rot z", rv[2], v[2] + qw * tz + (qx * ty - qy * tx), 1e-6);
            f32_quat_t back;
            dsp_rot_to_quat_f32(m, &back);
            double sgn = back.w * u.w + back.x * u.x + back.y * u.y + back.z * u.z < 0 ? -1 : 1;
            check("rot2quat w", back.w * sgn, u.w, 2e-6);
            check("rot2quat x", back.x * sgn, u.x, 2e-6);
            dsp_quat_inv_f32(&q, &qi);
            dsp_quat_mul_f32(&q, &qi, &p);
            check("quat inv", p.w, 1, 1e-6);
            check("quat inv x", p.x, 0, 1e-6);
            f32_quat_t cj;
            dsp_quat_conj_f32(&u, &cj);
            check("quat conj", cj.x, -u.x, 0);
        }
    }

    {
        /* interpolation and look-up tables */
        float ty[11];
        for (int i = 0; i < 11; i++) ty[i] = 3.0f * i - 2.0f;       /* linear: exact interpolation */
        dsp_lut1_f32_t lt = {ty, 11, -1.0f, 2.0f};                   /* x = -1 + i / 2 */
        for (int r = 0; r < 2000; r++) {
            float x = (float)urand(-3, 6);
            double p = ((double)x + 1) * 2, want = p <= 0 ? ty[0] : p >= 10 ? ty[10] : 3 * p - 2;
            check("lut1", dsp_lut1_f32(&lt, x), want, 2e-6 * (1 + fabs(want)));
        }
        float sy[64];
        for (int i = 0; i < 64; i++) sy[i] = (float)sin(2 * M_PI * i / 64);
        dsp_lut1_f32_t ps = {sy, 64, 0.0f, (float)(64 / (2 * M_PI))};
        for (int r = 0; r < 2000; r++) {
            float x = (float)urand(-20, 20);
            check("lutper", dsp_lutper_f32(&ps, x), sin(x), 5e-3);
        }
        float px[5] = {0, 1, 3, 4, 10}, py[5] = {1, 3, -1, 0, 6};
        for (int r = 0; r < 2000; r++) {
            float x = (float)urand(-2, 12);
            double want;
            if (x <= 0) want = 1;
            else if (x >= 10) want = 6;
            else {
                int i = 0;
                while (!(x >= px[i] && x < px[i + 1])) i++;
                want = py[i] + (py[i + 1] - py[i]) * (x - px[i]) / (px[i + 1] - px[i]);
            }
            check("pwl", dsp_pwl_f32(px, py, 5, x), want, 2e-6 * (1 + fabs(want)));
        }
        float zg[5 * 4];
        for (int iy = 0; iy < 4; iy++) for (int ix = 0; ix < 5; ix++) zg[iy * 5 + ix] = 2.0f * ix - 3.0f * iy + 1.0f;
        dsp_lut2_f32_t l2 = {zg, 5, 4, 0.0f, 1.0f, 0.0f, 2.0f};      /* y step 0.5 */
        for (int r = 0; r < 2000; r++) {
            float x = (float)urand(0, 4), y = (float)urand(0, 1.5);
            check("lut2", dsp_lut2_f32(&l2, x, y), 2.0 * x - 3.0 * (y * 2) + 1, 4e-6);
        }
        /* spline through sin samples */
        float xs[12], ys[12], mm[12], wk[12];
        for (int i = 0; i < 12; i++) xs[i] = (float)(i * 0.3 + (i == 5 ? 0.1 : 0)), ys[i] = (float)sin(xs[i]);
        dsp_spline_init_f32(xs, ys, 12, mm, wk);
        for (int i = 0; i < 12; i++) check("spline knots", dsp_spline_f32(xs, ys, mm, 12, xs[i]), ys[i], 1e-6);
        for (int r = 0; r < 2000; r++) {
            float x = (float)urand(0.3, 3.0);
            check("spline", dsp_spline_f32(xs, ys, mm, 12, x), sin(x), 2e-3);
        }
        float pc[4] = {1.5f, -2.0f, 0.25f, 0.125f};
        for (int r = 0; r < 1000; r++) {
            float x = (float)urand(-3, 3);
            check("poly", dsp_poly_f32(pc, 3, x), 1.5 - 2.0 * x + 0.25 * x * x + 0.125 * x * x * x, 2e-6 * 10);
        }
        /* limits and blocks */
        float vx = 3, vy = 4;
        dsp_vlimit_f32(&vx, &vy, 2.5f);
        check("vlimit x", vx, 1.5, 1e-6);
        check("vlimit y", vy, 2.0, 1e-6);
        float hs = 0;
        check("hyst 1", dsp_hyst_f32(&hs, 0.5f, 1.0f, -1.0f, -5, 5), 0, 0);
        check("hyst 2", dsp_hyst_f32(&hs, 1.0f, 1.0f, -1.0f, -5, 5), 5, 0);
        check("hyst 3", dsp_hyst_f32(&hs, 0.0f, 1.0f, -1.0f, -5, 5), 5, 0);
        check("hyst 4", dsp_hyst_f32(&hs, -1.5f, 1.0f, -1.0f, -5, 5), -5, 0);
        check("deadband", dsp_deadband_f32(0.3f, 0.5f), 0, 0);
        check("deadband 2", dsp_deadband_f32(-0.75f, 0.5f), -0.25, 0);
        check("sign", dsp_sign_f32(-0.0f), 0, 0);
        check("limit", dsp_limit_f32(3, -1, 2), 2, 0);
        dsp_integ_f32_t ig = {0.1f, -5, 5, 0, 0};
        double yi = 0, x1 = 0;
        for (int i = 0; i < 300; i++) {
            float x = (float)sin(i * 0.05);
            yi = fmin(fmax(yi + 0.1 * (x + x1) / 2, -5), 5);
            x1 = x;
            check("integ", dsp_integ_f32(&ig, x), yi, 1e-5);
        }
        dsp_dramp_f32_t dr = {0.1f, 0.2f, 0};
        for (int i = 0; i < 20; i++) dsp_dramp_f32(&dr, 1.0f, 0, 0);
        check("dramp up", dr.y, 1.0, 0);
        check("dramp sat", dsp_dramp_f32(&dr, 1.0f, 0.4f, 1), 0.4f, 0);
        dsp_dramp_f32(&dr, -1.0f, 0, 0);
        check("dramp down", dr.y, 0.2, 1e-6);
        dsp_flexramp_f32_t fr = {0.5f, 0, 0, 0};
        dsp_flexramp_start_f32(&fr, 2.0f, 7);
        for (int i = 0; i < 6; i++) dsp_flexramp_f32(&fr);
        check("flexramp mid", fr.y, 0.5 + 6 * 1.5 / 7, 1e-6);
        check("flexramp end", dsp_flexramp_f32(&fr), 2.0, 0);
        dsp_sramp_f32_t sr = {0.02f, 0.001f, 0, 0};
        float pa = 0, worst_a = 0, worst_j = 0;
        int steps = 0;
        while (steps < 5000 && !(sr.y == 3.0f && sr.a == 0)) {
            dsp_sramp_f32(&sr, 3.0f);
            worst_a = fmaxf(worst_a, fabsf(sr.a));
            worst_j = fmaxf(worst_j, fabsf(sr.a - pa));
            pa = sr.a;
            steps++;
        }
        check("sramp reaches", sr.y, 3, 0);
        check("sramp amax", worst_a, 0.02, 1e-7);
        check("sramp jmax", worst_j <= 0.0010001f ? 0 : worst_j, 0, 0);
        printf("sramp: 0 -> 3 in %d calls (amax 0.02, jmax 0.001)\n", steps);
    }

    {
        /* controllers: closed loops on a first-order plant y += 0.05 (u - y) */
        ctl_pis_f32_t ps = {0.8f, 0.05f, -2.0f, 2.0f, 0};
        ctl_pibc_f32_t pb = {0.8f, 0.04f, 0.5f, -2.0f, 2.0f, 0};
        ctl_pi2_f32_t p2 = {0.6f, 0.002f, -5.0f, 5.0f, 0, 0};
        ctl_pid2_f32_t pd = {0.8f, 0.04f, 0.5f, 0.8f, 0.0f, 0.7f, -2.0f, 2.0f, 0, 0, 0};
        ctl_betaip_f32_t bi = {0.8f, 0.04f, 0.5f, -2.0f, 2.0f, 0};
        ctl_pilp_f32_t pl = {0.8f, 0.04f, -2.0f, 2.0f, 0.5f, 0, 0};
        ctl_nlpid_f32_t nl = {0.8f, 0.04f, 0.0f, 0.8f, 0.8f, 1.0f, 0.05f, -2.0f, 2.0f, 0, 0};
        float y[7] = {0};
        for (int k = 0; k < 3000; k++) {
            y[0] += 0.05f * (ctl_pis_f32(&ps, 1.0f, y[0]) - y[0]);
            y[1] += 0.05f * (ctl_pibc_f32(&pb, 1.0f, y[1]) - y[1]);
            y[2] += 0.05f * (ctl_pi2_f32(&p2, 1.0f, y[2]) - y[2]);
            y[3] += 0.05f * (ctl_pid2_f32(&pd, 1.0f, y[3]) - y[3]);
            y[4] += 0.05f * (ctl_betaip_f32(&bi, 1.0f, y[4]) - y[4]);
            y[5] += 0.05f * (ctl_pilp_f32(&pl, 1.0f - y[5]) - y[5]);
            y[6] += 0.05f * (ctl_nlpid_f32(&nl, 1.0f, y[6]) - y[6]);
        }
        static const char *nm[7] = {"pis", "pibc", "pi2", "pid2", "betaip", "pilp", "nlpid"};
        for (int k = 0; k < 7; k++)
            if (k != 2) check(nm[k], y[k], 1.0, 1e-3);
        /* PI2 (for ramps): against the same equations in double */
        {
            ctl_pi2_f32_t q2 = {0.6f, 0.01f, -1.0f, 1.0f, 0, 0};
            double i1 = 0, i2 = 0;
            for (int k = 0; k < 500; k++) {
                float r = (float)(0.002 * k), yy = (float)(0.0019 * k + 0.01 * sin(k * 0.3));
                double e = (double)r - yy, a1 = 0.01 * e + i1, a2 = 0.01 * a1 + i2, v = 0.6 * e + a2;
                double u = fmin(fmax(v, -1), 1);
                if (u == v) i1 = a1, i2 = a2;
                check("pi2", ctl_pi2_f32(&q2, r, yy), u, 2e-5);
            }
        }
        /* windup: setpoint out of reach for a while, then back */
        ctl_pis_f32_t ws = {0.5f, 0.05f, -1.0f, 1.0f, 0};
        float yw = 0;
        for (int k = 0; k < 2000; k++) yw += 0.05f * (ctl_pis_f32(&ws, 5.0f, yw) - yw);
        check("pis windup held", ws.i < 3.0f ? 0 : ws.i, 0, 0);
        /* fal: continuous at +-delta, odd */
        check("fal cont", ctl_fal_f32(0.05f, 0.5f, 0.05f), ctl_fal_f32(0.0500001f, 0.5f, 0.05f), 1e-5);
        check("fal odd", ctl_fal_f32(-0.3f, 0.5f, 0.05f), -sqrt(0.3), 2e-6);
        /* lead-lag against Tustin in double */
        ctl_df11_f32_t ll;
        ctl_leadlag_f32(&ll, 0.02f, 0.005f, 1e-3f);
        double k_ = 2e3, b0 = (k_ * 0.02 + 1) / (k_ * 0.005 + 1), b1 = (1 - k_ * 0.02) / (k_ * 0.005 + 1),
               a1 = (1 - k_ * 0.005) / (k_ * 0.005 + 1), e1 = 0, u1 = 0;
        for (int k = 0; k < 200; k++) {
            double e = sin(k * 0.1), u = b0 * e + b1 * e1 - a1 * u1;
            check("leadlag", ctl_df11_f32(&ll, (float)e), u, 2e-5 * (1 + fabs(u)));
            e1 = e, u1 = u;
        }
        /* PR: steady-state gain kr at w0 (50 Hz, 10 kHz) */
        ctl_pr_f32_t pr;
        ctl_pr_init_f32(&pr, 0.0f, 2.0f, (float)(2 * M_PI * 50), 5.0f, 1e-4f);
        double amp = 0;
        for (int k = 0; k < 40000; k++) {
            double r = ctl_pr_f32(&pr, (float)sin(2 * M_PI * 50 * k * 1e-4));
            if (k > 38000) amp = fmax(amp, fabs(r));
        }
        check("pr gain at w0", amp, 2.0, 2e-3);
        /* ADRC on a double integrator with a constant disturbance */
        ctl_adrc_f32_t ad;
        ctl_adrc_init_f32(&ad, 10.0f, 20.0f, 80.0f, 1e-3f, -50.0f, 50.0f);
        double py = 0, pv = 0;
        for (int k = 0; k < 4000; k++) {
            float u = ctl_adrc_f32(&ad, 1.0f, (float)py);
            pv += 1e-3 * (10.0 * u - 3.0);
            py += 1e-3 * pv;
        }
        check("adrc tracks", py, 1.0, 2e-3);
        check("adrc disturbance", ad.z3, -3.0, 0.05);
        /* reference generator */
        ctl_refgen_f32_t g = {REF_SINE, 2.0f, 1.0f, 0.01f, 0.5f, 0};
        for (int k = 0; k < 100; k++) check("refgen sine", ctl_refgen_f32(&g), 1 + 2 * sin(2 * M_PI * 0.01 * k), 3e-5);
        ctl_refgen_f32_t sq = {REF_TRIANGLE, 1.0f, 0.0f, 0.125f, 0.5f, 0};
        static const double tri[8] = {-1, -0.5, 0, 0.5, 1, 0.5, 0, -0.5};
        for (int k = 0; k < 8; k++) check("refgen tri", ctl_refgen_f32(&sq), tri[k], 1e-6);
        /* state space against double */
        static const float A[4] = {0.9f, 0.1f, -0.2f, 0.95f}, B[2] = {0.5f, 0.1f}, C[2] = {1.0f, -0.5f};
        ctl_ss_f32_t ss = {2, A, B, C, 0.1f, {0, 0, 0, 0}};
        double x0 = 0, x1 = 0;
        for (int k = 0; k < 300; k++) {
            double u = cos(k * 0.07), yy = C[0] * x0 + C[1] * x1 + 0.1 * u;
            check("ss", ctl_ss_f32(&ss, (float)u), yy, 1e-5);
            double n0 = A[0] * x0 + A[1] * x1 + B[0] * u, n1 = A[2] * x0 + A[3] * x1 + B[1] * u;
            x0 = n0, x1 = n1;
        }
    }

    {
        /* motor control, batch 7 */
        for (int r = 0; r < 500; r++) {
            f32_2ph_t v = {(float)urand(-0.55, 0.55), (float)urand(-0.55, 0.55)}, back;
            f32_3ph_t p, d0, d7, dd;
            mc_clarke_inv_f32(&v, &p);
            mc_clarke_f32(&p, &back);
            check("clarke inv", back.alpha, v.alpha, 2e-7);
            check("clarke inv b", back.beta, v.beta, 3e-7);
            mc_svm_u0n_f32(&v, &d0);
            mc_svm_u7n_f32(&v, &d7);
            mc_dpwm_f32(&v, &dd);
            /* line-to-line differences are the reference's */
            check("u0n ab", d0.a - d0.b, p.a - p.b, 3e-7);
            check("u7n bc", d7.b - d7.c, p.b - p.c, 3e-7);
            check("dpwm ca", dd.c - dd.a, p.c - p.a, 3e-7);
            check("u0n min", fmin(fmin(d0.a, d0.b), d0.c), 0, 0);
            check("u7n max", fmax(fmax(d7.a, d7.b), d7.c), 1, 0);
            double mx = fmax(fmax(dd.a, dd.b), dd.c), mn = fmin(fmin(dd.a, dd.b), dd.c);
            check("dpwm clamped", fmin(fabs(mx - 1), fabs(mn)), 0, 1e-7);
            double ang = atan2(v.beta, v.alpha);
            if (ang < 0) ang += 2 * M_PI;
            int want = (int)(ang / (M_PI / 3)) + 1;
            if (fabs(fmod(ang, M_PI / 3)) > 1e-4 && fabs(fmod(ang, M_PI / 3) - M_PI / 3) > 1e-4)
                check("sector", mc_svm_sector_f32(&v), want, 0);
        }
        f32_dq_t u = {0.3f, 0.5f}, i = {-0.2f, 1.1f}, o;
        mc_decouple_f32(&u, &i, 300.0f, 0.001f, 0.0015f, 0.05f, &o);
        check("decouple d", o.d, 0.3 - 300 * 0.0015 * 1.1, 1e-6);
        check("decouple q", o.q, 0.5 + 300 * (0.001 * -0.2 + 0.05), 1e-6);
        f32_2ph_t ub = {20.0f, 15.0f}, mo;
        mc_elim_dcbus_f32(&ub, 24.0f, 0.57735f, &mo);
        check("elim dcbus", hypot(mo.alpha, mo.beta), 0.57735, 2e-6);
        check("elim dcbus dir", atan2(mo.beta, mo.alpha), atan2(15, 20), 2e-6);
        f32_dq_t cv = {0.8f, 0.9f};
        mc_circlim_f32(&cv, 1.0f, CIRC_D);
        check("circlim d", cv.d, 0.8f, 0);
        check("circlim d q", cv.q, 0.6, 1e-6);
        cv.d = 0.8f, cv.q = -0.9f;
        mc_circlim_f32(&cv, 1.0f, CIRC_PROP);
        check("circlim prop", hypot(cv.d, cv.q), 1, 2e-7);
        f32_3ph_t dt = {0.5f, 0.5f, 0.5f}, ic = {2.0f, -0.05f, -1.95f};
        mc_deadtime_f32(&dt, &ic, 0.02f, 0.1f);
        check("deadtime a", dt.a, 0.52, 1e-7);
        check("deadtime b", dt.b, 0.49, 1e-7);
        check("deadtime c", dt.c, 0.48, 1e-7);
        f32_3ph_t me = {1.0f, -0.3f, 99.0f}, du = {0.2f, 0.4f, 0.9f}, rc;
        mc_curr3_f32(&me, &du, &rc);
        check("curr3", rc.c, -0.7, 1e-7);
        /* angle tracking observer on a rotating angle */
        mc_ato_f32_t at = {0.2f, 0.01f, 0, 0, 0};
        double th = 0;
        for (int k = 0; k < 3000; k++) {
            th += 0.01;
            if (th > M_PI) th -= 2 * M_PI;
            mc_ato_f32(&at, (float)sin(th), (float)cos(th));
        }
        check("ato angle", remainder(at.th - (th + 0.01), 2 * M_PI), 0, 1e-3);   /* predicted: one step on */
        check("ato speed", at.w, 0.01, 1e-4);
        /* PMSM in alpha-beta: u = r i + l di/dt + e, e = w psi (-sin, cos) */
        {
            double R = 0.5, L = 1e-3, PSI = 0.05, W = 300, TS = 1e-4, ia = 0, ib = 0, th2 = 0;
            mc_bemfab_f32_t ob = {(float)R, (float)L, (float)TS, {2.0f, 0.2f, -100, 100, 0}, {2.0f, 0.2f, -100, 100, 0},
                                  {0, 0}, {0, 0}};
            mc_fluxobs_f32_t fo = {(float)R, (float)L, 10.0f, (float)TS, {0, 0}};
            double eb = 0, ef = 0;
            for (int k = 0; k < 20000; k++) {
                th2 += W * TS;
                if (th2 > M_PI) th2 -= 2 * M_PI;
                /* current control in the rotor frame: id = 0, iq = 2 A */
                double iar = -2 * sin(th2), ibr = 2 * cos(th2);
                double ea = -W * PSI * sin(th2), ebb = W * PSI * cos(th2);
                double va = R * iar + L * (iar - ia) / TS + ea, vb = R * ibr + L * (ibr - ib) / TS + ebb;
                ia = iar, ib = ibr;
                f32_2ph_t vv = {(float)va, (float)vb}, ii = {(float)ia, (float)ib};
                float a1 = mc_bemfab_f32(&ob, &vv, &ii);
                float a2 = mc_fluxobs_f32(&fo, &vv, &ii, (float)W);
                if (k > 15000) {
                    eb = fmax(eb, fabs(remainder(a1 - th2, 2 * M_PI)));
                    ef = fmax(ef, fabs(remainder(a2 - th2, 2 * M_PI)));
                }
            }
            check("bemfab angle", eb, 0.082, 0.01);       /* its tracking lag at 300 rad/s */
            check("fluxobs angle", ef, 0, 2e-3);
            printf("bemf ab observer angle error %.3g rad, flux observer %.3g rad\n", eb, ef);
        }
        /* ACIM rotor flux model: steady state */
        mc_acim_rfo_f32_t rf = {0.1f, 0.2f, 1e-4f, 0, 0, 0};
        f32_dq_t ia2 = {5.0f, 8.0f};
        for (int k = 0; k < 40000; k++) mc_acim_rfo_f32(&rf, &ia2, 100.0f);
        check("rfo psi", rf.psi, 0.5, 1e-4);
        check("rfo slip", rf.wsl, 0.1 * 8 / (0.2 * 0.5), 1e-2);
        /* ACIM MRAS: current-fed machine at a constant rotor speed */
        {
            double RS = 1.0, LS = 0.105, LR = 0.105, LM = 0.1, RR = 0.5, TR = LR / RR, SIG = LS - LM * LM / LR;
            double WR = 150, WE = 160, TS = 1e-4, pa = 0, pb = 0, iao = 0, ibo = 0, t2 = 0;
            mc_acim_mras_f32_t mr = {(float)RS, (float)SIG, (float)LR, (float)LM, (float)TR, (float)TS, 5.0f,
                                     {200.0f, 5.0f, -1000, 1000, 0}, {0, 0}, {0, 0}, {0, 0}, 0};
            for (int k = 0; k < 60000; k++) {
                t2 += WE * TS;
                double ia = 6 * cos(t2), ib = 6 * sin(t2);
                /* rotor flux: psi' = (lm i - psi) / tr + j wr psi */
                double dpa = (LM * ia - pa) / TR - WR * pb, dpb = (LM * ib - pb) / TR + WR * pa;
                double va = RS * ia + SIG * (ia - iao) / TS + LM / LR * dpa;
                double vb = RS * ib + SIG * (ib - ibo) / TS + LM / LR * dpb;
                pa += TS * dpa, pb += TS * dpb;
                iao = ia, ibo = ib;
                f32_2ph_t vv = {(float)va, (float)vb}, ii = {(float)ia, (float)ib};
                mc_acim_mras_f32(&mr, &vv, &ii);
            }
            check("mras speed", mr.w, WR, 3.0);
            printf("mras speed %.2f (rotor %.0f)\n", mr.w, WR);
        }
        check("vf", mc_vf_f32(25, 2, 230, 50, 400), 2 + 228 * 0.5, 1e-4);
        check("enc speed", mc_enc_speed_f32(100, 0.01f, 1000.0f), 100 / 1000.0 * 2 * M_PI / 0.01, 1e-3);
        /* Luenberger: inertia 1e-3, torque 0.5, load 0.2 from t = 0.2 s */
        {
            mc_luen_f32_t lu = {1e-3f, 1e-4f, 300.0f, 3e4f, 1e3f, 0, 0, 0};    /* poles at -100: 3p, 3p^2, J p^3 */
            double w = 0, thm = 0;
            for (int k = 0; k < 6000; k++) {
                double tl = k > 2000 ? 0.2 : 0.0;
                w += 1e-4 * (0.5 - tl) / 1e-3;
                thm += 1e-4 * w;
                mc_luen_f32(&lu, (float)thm, 0.5f);
            }
            check("luen speed", lu.w, w, 0.5);
            check("luen load", lu.tl, 0.2, 0.02);
        }
        f32_dq_t it = {-1.0f, 4.0f};
        check("torque", mc_torque_f32(&it, 4, 0.05f, 0.0004f, 0.0009f), 1.5 * 4 * (0.05 * 4 + (0.0004 - 0.0009) * -1 * 4), 1e-6);
        float id_m = mc_mtpv_id_f32(0.1f, 0.0004f, 0.0009f, 12.0f, 150.0f);
        check("mtpv", id_m, (-0.0272822 - 0.1) / 0.0004, 0.05);
    }

    {
        /* grid: 50 Hz at 10 kHz; PLLs lock, then follow a step to 51 Hz */
        double TS = 1e-4, W0 = 2 * M_PI * 50;
        pc_spll1_f32_t p1;
        pc_spll1_init_f32(&p1, (float)W0, (float)TS, 50.0f, 0.5f);
        pc_spll3_f32_t p3 = {{50.0f, 0.5f, -150, 150, 0}, (float)W0, (float)TS, 0, (float)W0, 0, 0};
        pc_spllnotch_f32_t pn;
        pc_spllnotch_init_f32(&pn, (float)W0, (float)TS, 50.0f, 0.5f);
        double th = 0.4, w = W0, e1 = 0, e3 = 0, en = 0, w1 = 0, w3 = 0, wn = 0;
        for (int k = 0; k < 40000; k++) {
            if (k == 20000) w = 2 * M_PI * 51;
            th = remainder(th + w * TS, 2 * M_PI);
            double v = cos(th);
            f32_3ph_t v3 = {(float)cos(th), (float)cos(th - 2 * M_PI / 3), (float)cos(th + 2 * M_PI / 3)};
            pc_spll1_f32(&p1, (float)v);
            pc_spll3_f32(&p3, &v3);
            pc_spllnotch_f32(&pn, (float)v);
            if (k > 35000) {
                /* the estimate is the next sample's angle */
                double tn = th + w * TS;
                e1 = fmax(e1, fabs(remainder(p1.th - tn, 2 * M_PI)));
                e3 = fmax(e3, fabs(remainder(p3.th - tn, 2 * M_PI)));
                en = fmax(en, fabs(remainder(pn.th - tn, 2 * M_PI)));
                w1 = fmax(w1, fabs(p1.w - w)), w3 = fmax(w3, fabs(p3.w - w)), wn = fmax(wn, fabs(pn.w - w));
            }
        }
        printf("PLLs at 51 Hz: angle error sogi %.2g, srf %.2g, notch %.2g rad; speed %.2g %.2g %.2g rad/s\n",
               e1, e3, en, w1, w3, wn);
        check("spll1 angle", e1, 0, 0.01);
        check("spll3 angle", e3, 0, 0.002);
        check("spllnotch angle", en, 0, 0.05);
        /* DSOGI: a positive sequence passes, a negative one is removed */
        pc_dsogi_f32_t ds;
        pc_dsogi_init_f32(&ds, (float)W0, 1.41421356f, (float)TS);
        double maxp = 0, maxn = 0;
        for (int k = 0; k < 20000; k++) {
            double a = k * W0 * TS;
            /* positive (amplitude 1) plus negative (amplitude 0.3) sequence */
            f32_2ph_t v = {(float)(cos(a) + 0.3 * cos(-a)), (float)(sin(a) + 0.3 * sin(-a))}, pos;
            pc_dsogi_f32(&ds, &v, &pos);
            if (k > 15000) {
                maxp = fmax(maxp, fabs(pos.alpha - cos(a)));
                maxn = fmax(maxn, fabs(pos.beta - sin(a)));
            }
        }
        check("dsogi alpha", maxp, 0, 0.01);
        check("dsogi beta", maxn, 0, 0.01);
        /* metering: v = 230 sqrt2 cos, i = 10 sqrt2 cos(-30 deg) + a 3rd harmonic */
        enum { NM = 400 };
        static float vm[NM], im[NM];
        for (int k = 0; k < NM; k++) {
            double a = 2 * M_PI * 2 * k / NM;
            vm[k] = (float)(325.269 * cos(a));
            im[k] = (float)(14.1421 * cos(a - M_PI / 6) + 2.0 * cos(3 * a));
        }
        pc_pmeter_f32_res_t pm;
        pc_pmeter_f32(vm, im, NM, &pm);
        check("pmeter vrms", pm.vrms, 230, 0.01);
        check("pmeter irms", pm.irms, sqrt(100 + 2.0), 0.01);
        check("pmeter p", pm.p, 230 * 10 * cos(M_PI / 6), 0.5);
        check("pmeter pf", pm.pf, 2300 * cos(M_PI / 6) / (230 * sqrt(102.0)), 1e-3);
        check("thd", pc_thd_f32(im, NM, 2, 9), 2.0 / 14.1421, 1e-4);
        /* droop and VSG steady states */
        pc_droop_f32_t dr = {50.0f, 230.0f, 1000.0f, 0.0f, 0.001f, 0.01f, 0.05f, 0, 0};
        float f, v;
        for (int k = 0; k < 1000; k++) pc_droop_f32(&dr, 1500.0f, 200.0f, &f, &v);
        check("droop f", f, 50 - 0.001 * 500, 1e-4);
        check("droop v", v, 230 - 0.01 * 200, 1e-3);
        pc_vsg_f32_t vg = {0.5f, 20.0f, (float)W0, (float)TS, (float)W0, 0, 0};
        for (int k = 0; k < 100000; k++) pc_vsg_f32(&vg, 100.0f, 80.0f);
        check("vsg", vg.w, W0 + 20.0 / 20.0, 1e-3);
        /* MPPT IC on a PV curve i = 8 - 0.05 e^{(v - 30)/1.5}: the maximum near 26.7 V */
        pc_mpptic_f32_t mp = {20.0f, 0.05f, 0.0f, 40.0f, 0, 0};
        double vmpp = 0, pmax = 0;
        for (double vv = 0; vv < 34; vv += 1e-4) {
            double ii = 8 - 0.05 * exp((vv - 30) / 1.5), pp = vv * ii;
            if (pp > pmax) pmax = pp, vmpp = vv;
        }
        double vop = 20;
        for (int k = 0; k < 2000; k++) {
            double ii = 8 - 0.05 * exp((vop - 30) / 1.5);
            vop = pc_mpptic_f32(&mp, (float)vop, (float)ii);
        }
        check("mppt ic", vop, vmpp, 0.15);
        check("sfs", pc_sfs_f32(50.5f, 50.0f, 0.02f, 0.05f, 0.1f), 0.045, 1e-6);
    }

    {
        /* batch 10: statistics, sorting, distances, prediction, lattices, Kalman, conversions */
        float a[100], b[100], w[100];
        for (int i = 0; i < 100; i++) a[i] = (float)urand(-2, 2), b[i] = (float)urand(-2, 2), w[i] = (float)urand(0, 1);
        double se = 0, sw = 0, swa = 0;
        for (int i = 0; i < 40; i++) se += ((double)a[i] - b[i]) * (a[i] - b[i]), sw += w[i], swa += (double)w[i] * a[i];
        check("mse", dsp_mse_f32(a, b, 40), se / 40, 1e-5);
        check("wavg", dsp_wavg_f32(a, w, 40), swa / sw, 1e-5);
        double pr[5] = {0.1, 0.2, 0.3, 0.25, 0.15}, qr[5] = {0.2, 0.2, 0.2, 0.2, 0.2}, H = 0, KL = 0;
        float pf[5], qf[5];
        for (int i = 0; i < 5; i++) pf[i] = (float)pr[i], qf[i] = (float)qr[i], H -= pr[i] * log(pr[i]), KL += pr[i] * log(pr[i] / qr[i]);
        check("entropy", dsp_entropy_f32(pf, 5), H, 1e-6);
        check("kl", dsp_kl_f32(pf, qf, 5), KL, 1e-6);
        float big[3] = {100, 101, 99};
        check("logsumexp", dsp_logsumexp_f32(big, 3), 101 + log(1 + exp(-1) + exp(-2)), 2e-5);
        /* sorting both ways, small and large */
        static const int ns[4] = {1, 7, 16, 100};
        for (int t = 0; t < 4; t++)
            for (int d = 0; d < 2; d++) {
                float c[100];
                for (int i = 0; i < ns[t]; i++) c[i] = a[i];
                dsp_sort_f32(c, (int16_t)ns[t], (int16_t)d);
                for (int i = 1; i < ns[t]; i++) check("sort order", d ? c[i] > c[i - 1] : c[i] < c[i - 1], 0, 0);
                double s1 = 0, s2 = 0;
                for (int i = 0; i < ns[t]; i++) s1 += c[i], s2 += a[i];
                check("sort content", s1, s2, 1e-4);
            }
        float wk[100];
        float mo[5] = {3, 1, 4, 1, 5};
        check("median odd", dsp_vmedian_f32(mo, wk, 5), 3, 0);
        check("median even", dsp_vmedian_f32(mo, wk, 4), 2, 0);
        /* distances */
        double de = 0, dc = 0, dm = 0, dab = 0, daa = 0, dbb = 0, dmk = 0, bn = 0, bd = 0, cb = 0;
        for (int i = 0; i < 30; i++) {
            double d = (double)a[i] - b[i];
            de += d * d, dc += fabs(d), dm = fmax(dm, fabs(d)), dab += (double)a[i] * b[i];
            daa += (double)a[i] * a[i], dbb += (double)b[i] * b[i], dmk += pow(fabs(d), 3);
            bn += fabs(d), bd += fabs((double)a[i] + b[i]), cb += fabs(d) / (fabs(a[i]) + fabs(b[i]));
        }
        check("dist euclid", dsp_dist_euclid_f32(a, b, 30), sqrt(de), 1e-5);
        check("dist cityblock", dsp_dist_cityblock_f32(a, b, 30), dc, 1e-5);
        check("dist chebyshev", dsp_dist_chebyshev_f32(a, b, 30), dm, 1e-6);
        check("dist cosine", dsp_dist_cosine_f32(a, b, 30), 1 - dab / sqrt(daa * dbb), 1e-5);
        check("dist minkowski", dsp_dist_minkowski_f32(a, b, 30, 3.0f), pow(dmk, 1 / 3.0), 1e-4);
        check("dist braycurtis", dsp_dist_braycurtis_f32(a, b, 30), bn / bd, 1e-5);
        check("dist canberra", dsp_dist_canberra_f32(a, b, 30), cb, 1e-4);
        /* Levinson on an AR(2) process x = 1.2 x1 - 0.5 x2 + noise */
        static float xs[4000];
        double x1 = 0, x2 = 0;
        for (int i = 0; i < 4000; i++) {
            double x = 1.2 * x1 - 0.5 * x2 + urand(-1, 1);
            xs[i] = (float)x;
            x2 = x1, x1 = x;
        }
        float r[3], ar[3], kr[2];
        dsp_autocorr_f32(xs, 4000, r, 2);
        float err = dsp_levinson_f32(r, ar, kr, 2);
        check("levinson a1", ar[1], -1.2, 0.05);
        check("levinson a2", ar[2], 0.5, 0.05);
        check("levinson err", err > 0 ? 0 : 1, 0, 0);
        /* FIR lattice with k = the direct prediction-error filter with a; the
         * IIR lattice undoes it */
        float g1[2] = {0}, g2[2] = {0};
        double h1 = 0, h2 = 0;
        for (int i = 0; i < 200; i++) {
            float f = dsp_firlat_f32(kr, g1, 2, xs[i]);
            double want = xs[i] + ar[1] * h1 + ar[2] * h2;
            h2 = h1, h1 = xs[i];
            check("firlat", f, want, 2e-4 * (1 + fabs(want)));
            check("iirlat", dsp_iirlat_f32(kr, NULL, g2, 2, f), xs[i], 2e-4 * (1 + fabs(xs[i])));
        }
        /* sparse FIR: taps at 0, 3, 7 */
        static const float hs[3] = {0.5f, -0.25f, 0.125f};
        static const int16_t ds[3] = {0, 3, 7};
        float sb[8] = {0};
        dsp_firsparse_f32_t sp = {hs, ds, 3, sb, 8, 0};
        for (int i = 0; i < 50; i++) {
            double want = 0.5 * a[i] - 0.25 * (i >= 3 ? a[i - 3] : 0) + 0.125 * (i >= 7 ? a[i - 7] : 0);
            check("firsparse", dsp_firsparse_f32(&sp, a[i]), want, 1e-6);
        }
        /* Kalman */
        /* (it tracks the mean of the noisy input, not 2.5) */
        dsp_kf1_f32_t k1 = {1e-6f, 0.01f, 0, 1};
        double am = 0;
        for (int i = 0; i < 100; i++) am += a[i] / 100.0;
        for (int i = 0; i < 2000; i++) dsp_kf1_f32(&k1, 2.5f + 0.1f * a[i % 100]);
        check("kf1", k1.x, 2.5 + 0.1 * am, 0.01);
        dsp_kfcv_f32_t kc = {0.01f, 1.0f, 1e-4f, 0, 0, 1, 0, 1};
        for (int i = 0; i < 3000; i++) dsp_kfcv_f32(&kc, 0.5f * 0.01f * i + 0.01f * a[i % 100]);
        check("kfcv v", kc.v, 0.5, 0.02);
        check("kfcv x", kc.x, 0.5 * 0.01 * 2999, 0.02);
        /* conversions */
        float cv[6] = {-1.5f, -1.0f, -0.00001526f, 0.49999f, 0.99999f, 2.0f};
        int16_t q15[6];
        int32_t q31[6];
        float back[6];
        dsp_f32_to_q15(cv, q15, 6);
        check("q15 sat lo", q15[0], -32768, 0);
        check("q15 -1", q15[1], -32768, 0);
        check("q15 round", q15[2], -1, 0);
        check("q15 mid", q15[3], (int)lround(0.49999 * 32768), 0);
        check("q15 sat hi", q15[5], 32767, 0);
        dsp_q15_to_f32(q15, back, 6);
        check("q15 back", back[3], q15[3] / 32768.0, 0);
        dsp_f32_to_q31(cv, q31, 6);
        check("q31 sat lo", q31[0], -2147483648.0, 0);
        check("q31 sat hi", q31[5], 2147483520.0, 0);
        dsp_q31_to_f32(q31, back, 6);
        check("q31 back", back[3], cv[3], 1e-7);
    }

    {
        /* batch 11: windows, FIR design, DCT, least squares, Smith predictor, frequency meter */
        float w[64], h[64];
        dsp_kaiser_f32(w, 33, 6.0f);
        double i0b = 0, t = 1;
        for (int k = 0; k < 60; k++) { if (k) t *= (3.0 * 3.0) / ((double)k * k); i0b += t; }
        for (int i = 0; i < 33; i++) {
            double u = 2.0 * i / 32 - 1, x = 6.0 * sqrt(1 - u * u), s = 0, tt = 1;
            for (int k = 0; k < 60; k++) { if (k) tt *= (x / 2) * (x / 2) / ((double)k * k); s += tt; }
            check("kaiser", w[i], s / i0b, 2e-6);
        }
        dsp_tukey_f32(w, 41, 0.5f);
        for (int i = 0; i < 41; i++) {
            double x = i / 40.0, e = 1;
            if (x < 0.25) e = 0.5 * (1 + cos(2 * M_PI / 0.5 * (x - 0.25)));
            else if (x > 0.75) e = 0.5 * (1 + cos(2 * M_PI / 0.5 * (x - 0.75)));
            check("tukey", w[i], e, 2e-6);
        }
        dsp_gauss_f32(w, 31, 0.4f);
        for (int i = 0; i < 31; i++) { double tt2 = (i - 15.0) / (0.4 * 15.0); check("gauss", w[i], exp(-0.5 * tt2 * tt2), 2e-6); }
        check("kaiser beta", dsp_kaiser_beta_f32(60.0f), 0.1102 * 51.3, 1e-4);
        check("kaiser beta 30", dsp_kaiser_beta_f32(30.0f), 0.5842 * pow(9, 0.4) + 0.07886 * 9, 1e-5);
        check("kaiser len", dsp_kaiser_len_f32(60.0f, 0.05f), 74, 0);
        /* FIR designs: gains in the pass and stop bands */
#define GAIN(f) ({ double re = 0, im = 0; for (int i = 0; i < 51; i++) re += h[i] * cos(2 * M_PI * (f) * i), im += h[i] * sin(2 * M_PI * (f) * i); sqrt(re * re + im * im); })
        check("fir lp ok", dsp_fir_design_f32(h, 51, FIR_LP, 0.1f, 0, NULL), 0, 0);
        check("fir lp dc", GAIN(0.0), 1, 1e-5);
        check("fir lp stop", GAIN(0.2) < 0.005, 1, 0);
        check("fir lp sym", h[3], h[47], 0);
        check("fir hp even", dsp_fir_design_f32(h, 50, FIR_HP, 0.3f, 0, NULL), -1, 0);
        dsp_fir_design_f32(h, 51, FIR_HP, 0.3f, 0, NULL);
        check("fir hp nyq", GAIN(0.5), 1, 1e-5);
        check("fir hp stop", GAIN(0.1) < 0.005, 1, 0);
        dsp_fir_design_f32(h, 51, FIR_BP, 0.15f, 0.25f, NULL);
        check("fir bp centre", GAIN(0.2), 1, 1e-5);
        check("fir bp stop lo", GAIN(0.03) < 0.005, 1, 0);
        check("fir bp stop hi", GAIN(0.4) < 0.005, 1, 0);
        dsp_kaiser_f32(w, 51, dsp_kaiser_beta_f32(60.0f));
        dsp_fir_design_f32(h, 51, FIR_BS, 0.15f, 0.25f, w);
        check("fir bs dc", GAIN(0.0), 1, 1e-5);
        check("fir bs notch", GAIN(0.2) < 0.01, 1, 0);
        check("fir bs nyq", GAIN(0.5), 1, 2e-3);
#undef GAIN
        /* DCT-II and inverse */
        float tab[129], x[64], y[64], z[64];
        for (int i = 0; i < 64; i++) x[i] = (float)urand(-1, 1);
        dsp_dct_init_f32(tab, 64);
        dsp_dct2_f32(tab, x, y, 64);
        for (int k = 0; k < 64; k++) {
            double s = 0;
            for (int i = 0; i < 64; i++) s += x[i] * cos(M_PI * k * (2 * i + 1) / 128.0);
            check("dct2", y[k], s, 2e-5);
        }
        dsp_idct2_f32(tab, y, z, 64);
        for (int i = 0; i < 64; i++) check("idct2", z[i], x[i], 2e-6);
        dsp_dct_init_f32(tab, 5);
        dsp_dct2_f32(tab, x, y, 5);
        for (int k = 0; k < 5; k++) {
            double s = 0;
            for (int i = 0; i < 5; i++) s += x[i] * cos(M_PI * k * (2 * i + 1) / 10.0);
            check("dct2 n5", y[k], s, 2e-6);
        }
        /* least squares: a cubic through noisy points */
        float A[40 * 4], bb[40], xs[4], wk[2 * 16 + 4];
        double ata[4][4] = {{0}}, atb[4] = {0};
        for (int r = 0; r < 40; r++) {
            double u = r / 20.0 - 1;
            double row[4] = {1, u, u * u, u * u * u};
            bb[r] = (float)(0.5 - 1.5 * u + 0.25 * u * u + 2 * u * u * u + urand(-0.01, 0.01));
            for (int c = 0; c < 4; c++) A[r * 4 + c] = (float)row[c];
            for (int i = 0; i < 4; i++) { atb[i] += A[r * 4 + i] * (double)bb[r]; for (int j = 0; j < 4; j++) ata[i][j] += (double)A[r * 4 + i] * A[r * 4 + j]; }
        }
        /* the double solution by Gaussian elimination */
        double ref[4];
        for (int i = 0; i < 4; i++) for (int k = i + 1; k < 4; k++) { double f = ata[k][i] / ata[i][i]; for (int j = 0; j < 4; j++) ata[k][j] -= f * ata[i][j]; atb[k] -= f * atb[i]; }
        for (int i = 3; i >= 0; i--) { double s = atb[i]; for (int j = i + 1; j < 4; j++) s -= ata[i][j] * ref[j]; ref[i] = s / ata[i][i]; }
        check("lsq ok", dsp_lsq_f32(A, bb, xs, wk, 40, 4), 0, 0);
        for (int i = 0; i < 4; i++) check("lsq", xs[i], ref[i], 1e-4);
        check("lsq fit", xs[3], 2, 0.05);
        /* Smith predictor: first-order plant with a 10-sample delay */
        float buf[10] = {0}, pb[10] = {0};
        ctl_smith_f32_t sm = {{0.5f, 0.025f, -10, 10, 0}, 2.0f, 0.95f, 0, buf, 10, 0};
        double yp = 0, ymax = 0; int pp = 0;
        for (int k = 0; k < 600; k++) {
            float u = ctl_smith_f32(&sm, 1.0f, (float)yp);
            /* the plant: the same model, its input delayed 10 samples */
            float ud = pb[pp]; pb[pp] = u; pp = (pp + 1) % 10;
            yp = 0.95 * yp + 0.05 * 2.0 * ud;
            if (yp > ymax) ymax = yp;
        }
        check("smith settle", yp, 1, 1e-3);
        check("smith overshoot", ymax < 1.001, 1, 0);  /* the PI zero on the plant pole */
        /* frequency meter */
        pc_freqmeter_f32_t fm = {1e-4f, 0, 0, 0, 0};
        for (int k = 0; k < 2000; k++) dsp_dummy_ = pc_freqmeter_f32(&fm, (float)sin(2 * M_PI * 50.0 * k * 1e-4 + 0.3));
        check("freqmeter 50", fm.f, 50, 0.02);
        pc_freqmeter_f32_t fm2 = {1e-4f, 0, 0, 0, 0};
        for (int k = 0; k < 2000; k++) dsp_dummy_ = pc_freqmeter_f32(&fm2, (float)sin(2 * M_PI * 61.3 * k * 1e-4));
        check("freqmeter 61.3", fm2.f, 61.3, 0.03);
    }

    printf("sincos worst %.3g, atan2 worst %.3g\n", worst_sin, worst_atan);
    printf("%s (%d failures)\n", fails ? "FAIL" : "all ok", fails);
    return fails != 0;
}
