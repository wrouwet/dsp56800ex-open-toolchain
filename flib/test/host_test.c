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

    printf("sincos worst %.3g, atan2 worst %.3g\n", worst_sin, worst_atan);
    printf("%s (%d failures)\n", fails ? "FAIL" : "all ok", fails);
    return fails != 0;
}
