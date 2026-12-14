/* Host test: every function against a double-precision reference on
 * random and edge-case inputs; prints the worst error in LSB (Q15) and
 * fails if a function exceeds its bound. Build: make host-test */
#define _DEFAULT_SOURCE
#include <complex.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "dsp.h"

static int cmp_i16(const void *a, const void *b)
{
    return *(const int16_t *)a - *(const int16_t *)b;
}

static __attribute__((unused)) double q(int v) { return v / 32768.0; }
static __attribute__((unused)) int fail;

static __attribute__((unused)) void report(const char *name, double worst, double bound)
{
    printf("%-14s worst error %6.2f LSB (bound %.1f)  %s\n", name, worst, bound,
           worst <= bound ? "ok" : "FAIL");
    if (worst > bound)
        fail = 1;
}

static __attribute__((unused)) double sat(double v)
{
    return v > 32767.0 / 32768 ? 32767.0 / 32768 : v < -1 ? -1 : v;
}

static __attribute__((unused)) double err(int got, double want)
{
    return fabs(q(got) - sat(want)) * 32768;
}

static __attribute__((unused)) frac16 rnd16(void)
{
    static const frac16 edge[] = {0, 1, -1, 32767, -32768, 16384, -16384, 23170, -23170};
    int r = rand();
    if (r % 16 == 0)
        return edge[(r >> 4) % 9];
    return (frac16)((rand() & 0xffff) - 32768);
}

int main(void)
{
    srand(1);
    const int N = 200000;
    double w;
    (void)N;
    (void)w;

    w = 0;
    for (int i = 0; i < N; i++) {
        dsp_3ph_t x = {rnd16(), rnd16(), 0};
        dsp_2ph_t y;
        dsp_clarke(&x, &y);
        w = fmax(w, err(y.alpha, q(x.a)));
        w = fmax(w, err(y.beta, (q(x.a) + 2 * q(x.b)) / sqrt(3)));
    }
    report("clarke", w, 2.0);              /* truncation + 1/sqrt3 rounding times up to 3 */

    w = 0;
    for (int i = 0; i < N; i++) {
        dsp_2ph_t x = {rnd16(), rnd16()};
        dsp_3ph_t y;
        dsp_clarke_inv(&x, &y);
        w = fmax(w, err(y.a, q(x.alpha)));
        w = fmax(w, err(y.b, -q(x.alpha) / 2 + q(x.beta) * sqrt(3) / 2));
        w = fmax(w, err(y.c, -q(x.alpha) / 2 - q(x.beta) * sqrt(3) / 2));
    }
    report("clarke_inv", w, 1.5);

    double wp = 0, wi = 0;
    for (int i = 0; i < N; i++) {
        double th = (rand() / (double)RAND_MAX) * 2 * M_PI;
        dsp_sincos_t sc = {FRAC16(sin(th)), FRAC16(cos(th))};
        dsp_2ph_t x = {rnd16(), rnd16()};
        dsp_dq_t y;
        dsp_park(&x, &sc, &y);
        wp = fmax(wp, err(y.d, q(x.alpha) * q(sc.cos) + q(x.beta) * q(sc.sin)));
        wp = fmax(wp, err(y.q, -q(x.alpha) * q(sc.sin) + q(x.beta) * q(sc.cos)));
        dsp_dq_t d = {x.alpha, x.beta};
        dsp_2ph_t z;
        dsp_park_inv(&d, &sc, &z);
        wi = fmax(wi, err(z.alpha, q(d.d) * q(sc.cos) - q(d.q) * q(sc.sin)));
        wi = fmax(wi, err(z.beta, q(d.d) * q(sc.sin) + q(d.q) * q(sc.cos)));
    }
    report("park", wp, 1.0);
    report("park_inv", wi, 1.0);

    w = 0;
    for (int a = -32768; a < 32768; a++) {
        dsp_sincos_t sc;
        dsp_sincos((frac16)a, &sc);
        w = fmax(w, err(sc.sin, sin(M_PI * q(a))));
        w = fmax(w, err(sc.cos, cos(M_PI * q(a))));
    }
    report("sincos (all)", w, 3.5);

    w = 0;
    for (int i = 0; i < N; i++) {
        /* inside the hexagon's inscribed circle (radius 1) */
        double r = sqrt(rand() / (double)RAND_MAX) * 0.999, th = rand() / (double)RAND_MAX * 2 * M_PI;
        dsp_2ph_t x = {FRAC16(r * cos(th)), FRAC16(r * sin(th))};
        dsp_3ph_t d;
        dsp_svm(&x, &d);
        double va = q(x.alpha), vb = -q(x.alpha) / 2 + q(x.beta) * sqrt(3) / 2,
               vc = -q(x.alpha) / 2 - q(x.beta) * sqrt(3) / 2;
        double off = (fmax(va, fmax(vb, vc)) + fmin(va, fmin(vb, vc))) / 2;
        w = fmax(w, err(d.a, 0.5 + (va - off) / sqrt(3)));
        w = fmax(w, err(d.b, 0.5 + (vb - off) / sqrt(3)));
        w = fmax(w, err(d.c, 0.5 + (vc - off) / sqrt(3)));
        /* line-to-line voltages must be reproduced: (da - db) sqrt3 = va - vb */
    }
    report("svm", w, 2.0);

    /* DPWM and sine PWM: against the same offsets in double; the clamped
     * phase must sit at exactly 0 or 32767 */
    {
        const char *names[] = {"dpwm_min", "dpwm_max", "dpwm_60", "spwm"};
        for (int16_t m = 0; m < 4; m++) {
            double wd = 0;
            int clampbad = 0;
            for (int i = 0; i < N; i++) {
                double r = sqrt(rand() / (double)RAND_MAX) * (m == DSP_SPWM ? 0.865 : 0.999);
                double th = rand() / (double)RAND_MAX * 2 * M_PI;
                dsp_2ph_t x = {FRAC16(r * cos(th)), FRAC16(r * sin(th))};
                dsp_3ph_t d;
                dsp_svm_dpwm(&x, m, &d);
                double va = q(x.alpha), vb = -q(x.alpha) / 2 + q(x.beta) * sqrt(3) / 2,
                       vc = -q(x.alpha) / 2 - q(x.beta) * sqrt(3) / 2;
                double mx = fmax(va, fmax(vb, vc)), mn = fmin(va, fmin(vb, vc));
                int top = m == DSP_DPWM_MAX || (m == DSP_DPWM_60 && mx + mn >= 0);
                if (m == DSP_DPWM_60 && fabs(mx + mn) < 4 / 32768.0)
                    top = d.a == 32767 || d.b == 32767 || d.c == 32767;   /* tie: either clamp */
                double off = m == DSP_SPWM ? 0 : top ? mx - sqrt(3) / 2 : mn + sqrt(3) / 2;
                wd = fmax(wd, err(d.a, fmin(fmax(0.5 + (va - off) / sqrt(3), 0), 32767 / 32768.0)));
                wd = fmax(wd, err(d.b, fmin(fmax(0.5 + (vb - off) / sqrt(3), 0), 32767 / 32768.0)));
                wd = fmax(wd, err(d.c, fmin(fmax(0.5 + (vc - off) / sqrt(3), 0), 32767 / 32768.0)));
                frac16 dm = d.a, dn = d.a;
                if (d.b > dm) dm = d.b;
                if (d.c > dm) dm = d.c;
                if (d.b < dn) dn = d.b;
                if (d.c < dn) dn = d.c;
                if (m != DSP_SPWM && !(top ? dm == 32767 : dn == 0))
                    clampbad++;
            }
            report(names[m], wd, 2.0);
            if (clampbad) {
                printf("%s: %d vectors without the clamped phase\n", names[m], clampbad);
                fail = 1;
            }
        }
    }

    /* SVM with overmodulation: against the definition in double (exact
     * phase voltages, scaling by 1 / span); outside the hexagon the duties
     * must span the full bus and keep the angle of the line voltages. */
    {
        uint32_t g = 777;
        double wl = 0, ws = 0, wang = 0;
        int spanbad = 0;
#define URND() (g = g * 1664525u + 1013904223u, (g >> 8) / 16777216.0)
        for (int i = 0; i < 200000; i++) {
            double r = URND() * 0.99, th = URND() * 2 * M_PI;
            dsp_2ph_t x = {FRAC16(r * cos(th)), FRAC16(r * sin(th))};
            dsp_3ph_t d;
            frac16 gn = dsp_svm_ovm(&x, &d);
            double va = q(x.alpha), vb = -q(x.alpha) / 2 + q(x.beta) * sqrt(3) / 2,
                   vc = -q(x.alpha) / 2 - q(x.beta) * sqrt(3) / 2;
            double mx = fmax(va, fmax(vb, vc)), mn = fmin(va, fmin(vb, vc));
            double off = (mx + mn) / 2, sp = mx - mn, k = sp > 1 ? 1 / sp : 1;
            double e = fmax(err(d.a, fmin(0.5 + (va - off) * k, 32767 / 32768.0)),
                            fmax(err(d.b, fmin(0.5 + (vb - off) * k, 32767 / 32768.0)),
                                 err(d.c, fmin(0.5 + (vc - off) * k, 32767 / 32768.0))));
            if (gn == 32767)
                wl = fmax(wl, e);
            else {
                ws = fmax(ws, e);
                int dm = d.a > d.b ? d.a : d.b, dn = d.a < d.b ? d.a : d.b;
                dm = d.c > dm ? d.c : dm;
                dn = d.c < dn ? d.c : dn;
                if (dm - dn < 32765)
                    spanbad++;
                /* angle of the produced vector (Clarke of the duties) */
                double pa = (2 * d.a - d.b - d.c) / 3.0, pb = (d.b - d.c) / sqrt(3);
                double da = remainder(atan2(pb, pa) - atan2(q(x.beta), q(x.alpha)), 2 * M_PI);
                if (r > 0.05)
                    wang = fmax(wang, fabs(da) * 180 / M_PI);
            }
        }
#undef URND
        printf("%-14s linear within %.2f LSB, overmodulated within %.2f LSB of the definition; "
               "full bus span, angle kept within %.4f deg\n", "svm_ovm", wl, ws, wang);
        if (wl > 2.0 || ws > 3.0 || spanbad || wang > 0.01)
            fail = 1;
    }

    /* PI: closed loop on a first-order plant must settle on the setpoint,
     * and the output and integrator must stay within the limits. */
    {
        dsp_pi_t p = {FRAC16(0.5), FRAC16(0.05), 1, FRAC16(0.8), FRAC16(-0.8), 0, 0};
        double y = 0, ok = 1, maxu = 0;
        for (int k = 0; k < 2000; k++) {
            frac16 e = FRAC16(0.3 - y);
            frac16 u = dsp_pi(&p, e);
            if (u > p.upper || u < p.lower)
                ok = 0;
            maxu = fmax(maxu, fabs(q(u)));
            y += 0.02 * (q(u) - y);             /* plant: y' = (u - y) / 50 */
        }
        printf("%-14s settles at %.4f (setpoint 0.3000), |u| max %.3f, limits %s\n", "pi", y, maxu,
               ok ? "kept" : "VIOLATED");
        if (fabs(y - 0.3) > 0.001 || !ok)
            fail = 1;
        /* saturation and anti-windup: a large error drives u to the limit */
        dsp_pi_t s = {FRAC16(0.9), FRAC16(0.9), 4, FRAC16(0.5), FRAC16(-0.5), 0, 0};
        frac16 u = 0;
        for (int k = 0; k < 100; k++)
            u = dsp_pi(&s, 32767);
        printf("%-14s saturates at %d (upper %d), integrator %ld (upper << 16 = %ld)\n", "pi limit",
               u, s.upper, (long)s.integ, (long)s.upper << 16);
        if (u != s.upper || s.integ != (frac32)s.upper << 16)
            fail = 1;
    }

    /* PR: the resonant part rings at acos(1 - wt^2 / 2) per sample
     * without growing or decaying much; in closed loop with a first-order
     * plant it tracks a sinusoid with no steady-state error, also after
     * the frequency (wt) changes from 50 to 60 Hz. */
    {
        dsp_pr_t r = {0, 0, 0, 32767, 1029, 32767};      /* 50 Hz at 10 kHz */
        double wt = 1029 / 32768.0, th = acos(1 - wt * wt / 2);
        dsp_pr(&r, 1000);
        int first = -1, last = -1, ncross = 0;
        double a0 = 0, a1 = 0;
        int32_t prev = r.v1;
        for (int k = 1; k < 4100; k++) {
            dsp_pr(&r, 0);
            if ((prev < 0) != (r.v1 < 0)) {
                if (first < 0)
                    first = k;
                last = k;
                ncross++;
            }
            prev = r.v1;
            if (k < 200)
                a0 = fmax(a0, fabs((double)r.v1));
            if (k >= 3900)
                a1 = fmax(a1, fabs((double)r.v1));
        }
        double per = 2.0 * (last - first) / (ncross - 1), want = 2 * M_PI / th;
        printf("%-14s period %.2f samples (acos model %.2f, 2 pi / wt %.2f), amplitude after 20 periods x %.4f\n",
               "pr resonance", per, want, 2 * M_PI / wt, a1 / a0);
        if (fabs(per - want) > 0.3 || fabs(a1 / a0 - 1) > 0.01)
            fail = 1;

        double worst[2], plain[2];
        for (int withr = 0; withr < 2; withr++) {
            dsp_pr_t c = {0, 0, FRAC16(0.5), withr ? FRAC16(0.02) : 0, 1029, 32767};
            double y = 0, ph = 0;
            for (int part = 0; part < 2; part++) {
                double f = part ? 60 : 50;
                c.wt = (frac16)lrint(2 * M_PI * f / 10000 * 32768);
                double we = 0;
                for (int k = 0; k < 30000; k++) {
                    ph += 2 * M_PI * f / 10000;
                    double ref = 0.5 * sin(ph);
                    frac16 u = dsp_pr(&c, FRAC16(ref - y));
                    if (k >= 30000 - 400)
                        we = fmax(we, fabs(ref - y));
                    y += 0.2 * (q(u) - y);
                }
                (withr ? worst : plain)[part] = we;
            }
        }
        printf("%-14s steady error %.5f at 50 Hz, %.5f at 60 Hz (P only: %.4f, %.4f)\n", "pr loop",
               worst[0], worst[1], plain[0], plain[1]);
        if (worst[0] > 0.001 || worst[1] > 0.001)
            fail = 1;
        /* the states and the output stay within lim */
        dsp_pr_t s = {0, 0, 32767, 32767, 3000, 10000};
        int ok = 1;
        for (int k = 0; k < 5000; k++) {
            frac16 u = dsp_pr(&s, k & 64 ? 32767 : -32768);
            if (u > 10000 || u < -10000 || s.v1 > 10000L << 16 || s.v1 < -(10000L << 16) ||
                s.v2 > 10000L << 16 || s.v2 < -(10000L << 16))
                ok = 0;
        }
        printf("%-14s output and states within lim: %s\n", "pr limit", ok ? "yes" : "NO");
        if (!ok)
            fail = 1;
    }

    /* division: exact against the definition for every x with 600 y
     * (all small |y|, the edges, random), and 10^7 random pairs */
    {
        long bad = 0;
        double near = 0;
        uint32_t g = 1;                         /* own generator: rnd16's sequence stays */
#define RND16() (g = g * 1664525u + 1013904223u, (int)(int16_t)(g >> 16))
        for (int n = 0; n < 600 + 10000000; n++) {
            int y = n < 128 ? n - 64 : n < 132 ? (int[]){32767, -32768, 32766, -32767}[n - 128]
                                    : RND16();
            for (int x = n < 600 ? -32768 : RND16(); x < 32768; x++) {
                long long qq = y == 0 ? (x > 0 ? 32768 : x < 0 ? -32768 : 0)
                               : (long long)x * 32768 / y;        /* C: toward zero */
                frac16 want = qq > 32767 ? 32767 : qq < -32768 ? -32768 : (frac16)qq;
                frac16 got = dsp_div((frac16)x, (frac16)y);
                if (got != want)
                    bad++;
                if (y != 0 && fabs((double)x / y) < 0.999)
                    near = fmax(near, fabs(got / 32768.0 - (double)x / y) * 32768);
                if (n >= 600)
                    break;
            }
        }
        printf("%-14s %ld mismatches against trunc(x 2^15 / y) (29.7M pairs); within %.2f LSB of x / y\n",
               "div", bad, near);
#undef RND16
        if (bad || near >= 1)
            fail = 1;
    }

    /* Speed from the period: a pulse train decelerating to a stop, then
     * restarting (calls every 37 ticks, edges captured between calls).
     * At each edge w = trunc(k / period); between edges w never exceeds
     * k / (time since the edge); the stall is flagged once an edge is
     * 32768 ticks late (each of the slowest periods) and the first edge
     * after it gives 0. */
    {
        dsp_speedpr_t s = {32767UL * 400, 0, 0, 0};     /* w = 1.0 at 400 ticks */
        uint32_t t = 0, last = 0, next = 400;
        double per = 400;
        int bad = 0, stalls = 0, restart = 0, phase = 0, expect = 0, late = 0;
        for (long k = 0; k < 120000; k++) {
            t += 37;
            int edge = 0;
            uint16_t cap = (uint16_t)t;
            if (t >= next) {
                edge = 1;
                cap = (uint16_t)next;
                last = next;
                if (phase == 0 && per > 40000) {
                    phase = 1;                      /* stopped: restart */
                    per = 2000;
                }
                per = phase == 0 ? per * 1.02 : per > 500 ? per * 0.97 : per;
                next += (uint32_t)per;
            }
            int16_t st0 = s.stall;
            frac16 w = dsp_speedpr(&s, cap, (int16_t)edge);
            uint32_t el = t - last;
            if (!s.stall && !edge && el > 1 && w > (frac16)fmin(32767, 32767.0 * 400 / el))
                bad++;
            if (s.stall && !st0)
                stalls++;
            if (edge && st0 && w == 0)
                restart++;
            if (edge)
                late = 0;
            else if (el > 32767 && !late) {
                late = 1;                           /* an edge 32768 ticks late */
                expect++;
            }
        }
        /* exactness at edges: a constant train */
        dsp_speedpr_t c = {32767UL * 400, 0, 0, 0};
        int exact = 1;
        for (uint16_t p = 300; p < 30000; p += 997) {
            dsp_speedpr(&c, (uint16_t)(c.prev + p), 1);
            if (c.w != (frac16)(p < 400 ? 32767 : 32767UL * 400 / p))
                exact = 0;
        }
        printf("%-14s exact at edges; between edges never above k / elapsed (%d violations); "
               "%d stalls (%d periods over 32767 ticks), %d restarts from 0\n", "speedpr", bad, stalls,
               expect, restart);
        if (bad || stalls != expect || restart != expect || expect == 0 || !exact)
            fail = 1;
    }

    /* IIR1 as a low-pass: step response reaches the DC gain. */
    {
        double a = 0.9;                         /* y = (1-a)/2 (x + x1) + a y1, DC gain 1 */
        dsp_iir1_t f = {(frac16)((1 - a) / 2 * 16384), (frac16)((1 - a) / 2 * 16384),
                       (frac16)(a * 16384), 0, 0};
        frac16 y = 0;
        double yd = 0, x1 = 0, we = 0;
        for (int k = 0; k < 400; k++) {
            y = dsp_iir1(&f, FRAC16(0.5));
            yd = q(f.b0) * 2 * 0.5 + q(f.b1) * 2 * x1 + q(f.a1) * 2 * yd;
            x1 = 0.5;
            we = fmax(we, fabs(q(y) - yd) * 32768);
        }
        printf("%-14s step 0.5 -> %.4f, worst deviation from double %.1f LSB\n", "iir1", q(y), we);
        if (fabs(q(y) - 0.5) > 0.002)
            fail = 1;
    }

    /* Ramp: reaches the target in the expected number of steps, never
     * overshoots, both directions. */
    {
        dsp_ramp_t r = {0, 1000, 250};
        int steps = 0;
        while (r.state != 30000 && steps < 1000) {
            frac16 prev = r.state;
            dsp_ramp(&r, 30000);
            if (r.state > 30000 || r.state - prev > 1000)
                fail = 1;
            steps++;
        }
        int down = 0;
        while (r.state != -32768 && down < 1000) {
            dsp_ramp(&r, -32768);
            down++;
        }
        printf("%-14s 0 -> 30000 in %d steps (30 expected), 30000 -> -32768 in %d (252 expected)\n",
               "ramp", steps, down);
        if (steps != 30 || down != 252)
            fail = 1;
    }

    /* Foldback: every x against the definition in double, several slopes;
     * a 32767 -> 0 derating over 20000 .. 26000. */
    {
        static const dsp_foldback_t fs[4] = {
            {20000, 22369, 12, 32767, 0}, {-32768, 32767, 0, 32767, -32768},
            {0, 1, 15, 16000, -16000}, {-1000, 32767, 15, -5000, -20000}};
        long bad = 0;
        for (int n = 0; n < 4; n++)
            for (int x = -32768; x < 32768; x++) {
                const dsp_foldback_t *f = &fs[n];
                double w = x <= f->x0 ? f->lim : f->lim - floor((double)(x - f->x0) * f->g / ldexp(1, f->sh));
                if (w < f->omin)
                    w = f->omin;
                bad += dsp_foldback(f, (frac16)x) != w;
            }
        frac16 at1 = dsp_foldback(&fs[0], 26000), before = dsp_foldback(&fs[0], 25999);
        printf("%-14s %ld mismatches against the definition (all x, 4 slopes); 32767 at 20000 "
               "derated to %d at 25999, %d at 26000\n", "foldback", bad, before, at1);
        if (bad || at1 != 0 || before > 6)
            fail = 1;
    }

    /* EMA: against the same recursion in double, and its step response. */
    {
        dsp_ema_t f = {0, 4};
        double a = 0, we = 0;
        for (int k = 0; k < 2000; k++) {
            frac16 x = (frac16)((k / 300) % 2 ? 20000 : -12000) + (frac16)(rand() % 2001 - 1000);
            frac16 y = dsp_ema(&f, x);
            a += (q(x) - a) / 16;
            we = fmax(we, fabs(q(y) - a) * 32768);
        }
        printf("%-14s sh 4: worst deviation from double %.2f LSB\n", "ema", we);
        if (we > 2.0)
            fail = 1;
    }

    /* DF22 / DF23: against the same difference equation in double (with
     * the output clamp), on a noisy square wave. Coefficients: a 2P2Z and
     * a 3P3Z compensator with poles inside the unit circle. */
    {
        dsp_df22_t f = {FRAC16(0.30 / 2), FRAC16(-0.25 / 2), FRAC16(0.05 / 2), FRAC16(1.2 / 2),
                       FRAC16(-0.36 / 2), FRAC16(0.9), FRAC16(-0.9), 0, 0, 0, 0};
        double x1 = 0, x2 = 0, y1 = 0, y2 = 0, w = 0;
        for (int k = 0; k < 4000; k++) {
            frac16 x = (frac16)((k / 400) % 2 ? 9000 : -7000) + (frac16)(rand() % 3001 - 1500);
            frac16 y = dsp_df22(&f, x);
            double c[5] = {f.b0 / 16384.0, f.b1 / 16384.0, f.b2 / 16384.0, f.a1 / 16384.0, f.a2 / 16384.0};
            double yd = c[0] * q(x) + c[1] * x1 + c[2] * x2 + c[3] * y1 + c[4] * y2;
            yd = fmin(fmax(yd, q(f.lower)), q(f.upper));
            w = fmax(w, fabs(q(y) - yd) * 32768);
            x2 = x1; x1 = q(x); y2 = y1; y1 = q(y);     /* same state as the fixed point */
        }
        report("df22", w, 1.0);
        dsp_df23_t g = {FRAC16(0.20 / 2), FRAC16(-0.10 / 2), FRAC16(0.04 / 2), FRAC16(-0.01 / 2),
                       FRAC16(1.5 / 2), FRAC16(-0.74 / 2), FRAC16(0.12 / 2), FRAC16(0.9), FRAC16(-0.9),
                       0, 0, 0, 0, 0, 0};
        double u1 = 0, u2 = 0, u3 = 0, v1 = 0, v2 = 0, v3 = 0;
        w = 0;
        for (int k = 0; k < 4000; k++) {
            frac16 x = (frac16)((k / 400) % 2 ? 9000 : -7000) + (frac16)(rand() % 3001 - 1500);
            frac16 y = dsp_df23(&g, x);
            double yd = g.b0 / 16384.0 * q(x) + g.b1 / 16384.0 * u1 + g.b2 / 16384.0 * u2 +
                        g.b3 / 16384.0 * u3 + g.a1 / 16384.0 * v1 + g.a2 / 16384.0 * v2 +
                        g.a3 / 16384.0 * v3;
            yd = fmin(fmax(yd, q(g.lower)), q(g.upper));
            w = fmax(w, fabs(q(y) - yd) * 32768);
            u3 = u2; u2 = u1; u1 = q(x); v3 = v2; v2 = v1; v1 = q(y);
        }
        report("df23", w, 1.0);
    }

    /* sqrt: exactly floor(sqrt(x / 2)) on edge cases and random inputs. */
    {
        int bad = 0;
        frac32 edge[] = {0, 1, 2, 3, 4, 2147483647, 2147483646, 1073741824, 536870912, -5};
        for (int k = 0; k < 200010; k++) {
            frac32 x = k < 10 ? edge[k] : (frac32)(((uint32_t)rand() << 16 ^ (uint32_t)rand()) & 0x7FFFFFFF);
            int want = x <= 0 ? 0 : (int)floor(sqrt(x / 2.0));
            while ((long long)want * want > (x > 0 ? x / 2 : 0)) want--;   /* guard rounding */
            while ((long long)(want + 1) * (want + 1) <= (x > 0 ? x / 2 : 0)) want++;
            if (dsp_sqrt(x) != want)
                bad++;
        }
        printf("%-14s %d mismatches against floor(sqrt(x / 2))  %s\n", "sqrt", bad, bad ? "FAIL" : "ok");
        if (bad)
            fail = 1;
    }

    /* dq limit: the result lies in the circle (within 1 LSB of rounding),
     * d is kept when |d| <= max, and vectors inside are untouched. */
    {
        double wo = 0;
        int bad = 0;
        for (int k = 0; k < 100000; k++) {
            dsp_dq_t v = {(frac16)(rand() - RAND_MAX / 2), (frac16)(rand() - RAND_MAX / 2)}, o = v;
            frac16 max = (frac16)(rand() % 32768);
            dsp_dqlimit(&v, max);
            double r = hypot(q(v.d), q(v.q)) * 32768;
            wo = fmax(wo, r - max);
            if (abs(o.d) <= max && v.d != o.d)
                bad++;
            if (hypot(o.d, o.q) <= max - 1 && (v.d != o.d || v.q != o.q))
                bad++;
        }
        printf("%-14s worst excess over max %.2f LSB, %d priority/inside violations\n", "dqlimit", wo, bad);
        if (wo > 1.0 || bad)
            fail = 1;
    }

    /* ripple: exactly trunc(|in * mod| / udc) with its sign, saturated. */
    {
        int bad = 0;
        for (int k = 0; k < 300000; k++) {
            dsp_2ph_t in = {(frac16)(rand() - RAND_MAX / 2), (frac16)(rand() - RAND_MAX / 2)}, out;
            frac16 mod = (frac16)(rand() - RAND_MAX / 2);
            frac16 udc = (frac16)(k < 1000 ? k % 4 : rand() % 32768);
            dsp_ripple(&in, mod, udc, &out);
            frac16 got[2] = {out.alpha, out.beta}, x[2] = {in.alpha, in.beta};
            for (int c = 0; c < 2; c++) {
                long long p = (long long)x[c] * mod;
                long long q = p == 0 ? 0 : udc < 2 ? (p > 0 ? 32768 : -32768) : p / udc;
                long long want = q > 32767 ? 32767 : q < -32768 ? -32768 : q;
                if (got[c] != want)
                    bad++;
            }
        }
        printf("%-14s %d mismatches against trunc(in * mod / udc), saturated  %s\n", "ripple", bad,
               bad ? "FAIL" : "ok");
        if (bad)
            fail = 1;
    }

    /* PID: closed loop settles; pure D term (kp = ki = c = 0) is exactly
     * sat(kd (e - e1)); the filtered D follows its recursion in double. */
    {
        dsp_pid_t p = {FRAC16(0.5), FRAC16(0.05), FRAC16(0.2), FRAC16(0.5), 1, FRAC16(0.8), FRAC16(-0.8),
                      0, 0, 0, 0};
        double y = 0;
        for (int k = 0; k < 3000; k++) {
            frac16 u = dsp_pid(&p, FRAC16(0.3 - y));
            y += 0.02 * (q(u) - y);
        }
        int bad = fabs(y - 0.3) > 0.001;
        dsp_pid_t d = {0, 0, FRAC16(0.7), 0, 0, 32767, -32768, 0, 0, 0, 0};
        frac16 e1 = 0;
        for (int k = 0; k < 20000; k++) {
            frac16 e = (frac16)(rand() - RAND_MAX / 2);
            long long want = ((long long)d.kd * e - (long long)d.kd * e1) >> 15;
            want = want > 32767 ? 32767 : want < -32768 ? -32768 : want;
            if (dsp_pid(&d, e) != want)
                bad++;
            e1 = e;
        }
        dsp_pid_t f = {0, 0, FRAC16(0.3), FRAC16(0.6), 0, 32767, -32768, 0, 0, 0, 0};
        double df = 0, ep = 0, w = 0;
        for (int k = 0; k < 4000; k++) {
            frac16 e = (frac16)((k / 200) % 2 ? 8000 : -8000) + (frac16)(rand() % 801 - 400);
            frac16 u = dsp_pid(&f, e);
            df = q(f.c) * df + q(f.kd) * (q(e) - ep);
            ep = q(e);
            w = fmax(w, fabs(q(u) - df) * 32768);
            df = q(f.d1);                                 /* same state as the fixed point */
        }
        printf("%-14s settles at %.4f, %d D-term mismatches, filtered D worst %.2f LSB\n", "pid", y, bad, w);
        if (bad || w > 1.0)
            fail = 1;
    }

    /* SRF-PLL: (alpha, beta) of a 0.8 amplitude grid at 1.04 times the
     * feed-forward frequency (200 samples per period nominal), with a
     * 60 degree phase jump halfway: after settling, phase error and
     * frequency against the truth. */
    {
        dsp_spll3_t p = {{FRAC16(0.5), FRAC16(0.02), 0, 4000, -4000, 0, 0}, 0, 328, 0, {0, 0}};
        double step = 2.0 / 200 * 1.04, ang = 0.3, werr = 0, perr = 0;
        for (int k = 0; k < 20000; k++) {
            if (k == 10000) ang += 1.0 / 3;                      /* +60 degrees (1.0 = pi) */
            dsp_spll3(&p, FRAC16(0.8 * cos(M_PI * ang)), FRAC16(0.8 * sin(M_PI * ang)));
            ang += step;
            if (ang >= 1) ang -= 2;
            if ((k > 6000 && k < 10000) || k > 16000) {
                double e = ang - q(p.theta);                    /* theta is already one step on */
                e -= 2 * floor((e + 1) / 2);
                perr = fmax(perr, fabs(e) * 180);
                werr = fmax(werr, fabs(p.w - step * 32768));
            }
        }
        printf("%-14s locked: phase error %.3f deg, w within %.1f LSB of the true step\n", "spll3", perr, werr);
        if (perr > 0.5 || werr > 3)
            fail = 1;
    }

    /* single-phase PLL: locks to a 52 Hz cos with wff at 50 Hz, also after
     * a 60 degree phase jump; with 5 % third harmonic the phase ripple
     * stays small (the SOGI filters it) */
    for (int h = 0; h < 2; h++) {
        dsp_spll1_t p = {{164, 1, 0, 160, -160, 0, 0}, 0, 328, 328, {0, 0},
                        23170, 0, 0};
        double step = 2.0 / 200 * 1.04, ang = 0.3, werr = 0, perr = 0;
        for (int k = 0; k < 20000; k++) {
            if (k == 10000) ang += 1.0 / 3;                      /* +60 degrees (1.0 = pi) */
            double v = 0.8 * cos(M_PI * ang) + (h ? 0.04 * cos(3 * M_PI * ang) : 0);
            dsp_spll1(&p, FRAC16(v));
            ang += step;
            if (ang >= 1) ang -= 2;
            if ((k > 6000 && k < 10000) || k > 16000) {
                double e = ang - q(p.theta);
                e -= 2 * floor((e + 1) / 2);
                perr = fmax(perr, fabs(e) * 180);
                werr = fmax(werr, fabs(p.w - step * 32768));
            }
        }
        printf("%-14s locked: phase error %.3f deg, w within %.1f LSB of the true step%s\n", "spll1", perr,
               werr, h ? " (5 % 3rd harmonic)" : "");
        if (perr > (h ? 0.3 : 0.25) || werr > (h ? 4 : 1.5))
            fail = 1;
    }

    /* deadbeat: an RL load whose voltage takes effect one sample late, a
     * constant back EMF and steps of the reference. With the true model the
     * current must sit on the reference from two samples after each step;
     * with 1.3 L it must settle (overshooting), with 2.2 L it must not. */
    {
        double w = 0, rr = 0.1, ev = 0.1;
        const double lest[] = {1.0, 1.3, 2.2};
        for (int n = 0; n < 3; n++) {
            double gl = 5 * lest[n];                   /* L/Ts of the model */
            dsp_dbeat_t c = {FRAC16(0.1), (frac16)lrint(32768 / gl), (frac16)lrint(gl * 4096), 3, 0};
            double i = 0, ua = 0, late = 0, over = 0;
            int settle = 0;
            for (int k = 0; k < 240; k++) {
                double ir = (k / 60) & 1 ? 0.15 : 0.25;  /* steps within the voltage */
                int kk = k % 60;
                frac16 is = (frac16)lrint(i * 32768);
                frac16 u = dsp_dbeat(&c, (frac16)lrint(ir * 32768), is, FRAC16(0.1));
                i += 0.2 * (ua - rr * i - ev);         /* true Ts/L = 0.2 */
                ua = q(u);
                double err = fabs(i - ir) * 32768;     /* i at sample k + 1 */
                if (k >= 60 && kk >= 1 && n == 0)
                    w = fmax(w, err);
                if (k >= 60 && err > 4)                /* on it from sample kk + 2 */
                    settle = kk + 2 > settle ? kk + 2 : settle;
                if (k >= 60)
                    over = fmax(over, ((k / 60) & 1 ? ir - i : i - ir) * 32768);
                if (kk >= 40)
                    late = fmax(late, err);
            }
            printf("dbeat L x%.1f: on the reference %d samples after a step, overshoot %.0f LSB, late error %.1f LSB\n",
                   lest[n], settle, over, late);
            if ((n == 0 && settle > 2) || (n == 1 && (settle > 20 || over < 100)) ||
                (n == 2 && late < 1000))
                fail = 1;
        }
        report("dbeat", w, 4);
    }

    /* ADRC: a first-order plant y += g u + d per sample with g 20 % above
     * the model's cb (0.05), wc h 0.02, wo h 0.08, u within +-0.15. The
     * reference steps 0 -> 0.5; at sample 1500 a load disturbance d =
     * -0.004 per sample appears; at 3000 the reference steps to 0.95,
     * more than the clamped u can reach quickly (no windup: the overshoot
     * after the saturated stretch must stay small). Overshoot, final error,
     * disturbance dip and its recovery; plus random states against the
     * definition. */
    {
        double cb = 0.05, g = 0.06, wc = 0.02, wo = 0.08;
        int sh = 5;
        dsp_adrc_t a = {FRAC16(cb), FRAC16(2 * wo), FRAC16(wo * wo), FRAC16(wc / cb / 32), FRAC16(1 / cb / 32),
                       (int16_t)sh, FRAC16(-0.15), FRAC16(0.15), 0, 0, 0, 0};
        double y = 0, d = 0, over = 0, dip = 0, over2 = 0, fin1 = 0, fin2 = 0, fin3 = 0;
        int rec = -1;
        for (int k = 0; k < 4500; k++) {
            double r = k < 3000 ? 0.5 : 0.95;
            if (k == 1500)
                d = -0.004;
            frac16 u = dsp_adrc(&a, FRAC16(r), (frac16)lrint(y * 32768));
            y += g * u / 32768.0 + d;
            if (k < 1500)
                over = fmax(over, y - 0.5);
            else if (k < 3000) {
                dip = fmax(dip, 0.5 - y);
                if (fabs(y - 0.5) > 0.002)
                    rec = -1;
                else if (rec < 0)
                    rec = k - 1500;
            } else
                over2 = fmax(over2, y - 0.95);
            if (k == 1499)
                fin1 = fabs(y - 0.5);
            if (k == 2999)
                fin2 = fabs(y - 0.5);
            if (k == 4499)
                fin3 = fabs(y - 0.95);
        }
        uint32_t s = 8080;
        long bad = 0;
#define ALCG() (s = s * 1103515245u + 12345u, (int16_t)(s >> 16))
        for (long k = 0; k < 100000; k++) {
            dsp_adrc_t b = {ALCG(), ALCG(), ALCG(), ALCG(), ALCG(), (int16_t)(ALCG() & 15), ALCG(), ALCG(), ALCG(), 0,
                           (int32_t)((uint32_t)ALCG() << 16 | (uint16_t)ALCG()),
                           (int32_t)((uint32_t)ALCG() << 16 | (uint16_t)ALCG())};
            if (b.sh > 15)
                b.sh = 15;
            frac16 r = ALCG(), yy = ALCG();
            if ((k & 63) == 3)
                b.cb = b.c2 = b.c3 = b.kp = b.kz = b.u = r = yy = -32768, b.z1 = b.z2 = INT32_MAX;
            double z1h = floor(b.z1 / 65536.0);
            double e = fmax(-32768, fmin(32767, yy - z1h));
            double z1 = b.z1 + (double)b.z2 + 2 * ((double)b.cb * b.u + (double)b.c2 * e);
            z1 = fmax(-2147483648.0, fmin(2147483647.0, z1));
            double z2 = fmax(-2147483648.0, fmin(2147483647.0, b.z2 + 2.0 * b.c3 * e));
            double ev = fmax(-32768, fmin(32767, r - floor(z1 / 65536)));
            double v = fmax(-2147483648.0, fmin(2147483647.0, 2 * (double)b.kp * ev - floor(2 * (double)b.kz * z2 / 65536)));
            for (int j = 0; j < b.sh; j++)
                v = fmax(-2147483648.0, fmin(2147483647.0, 2 * v));
            double u = floor(v / 65536);
            if (u < b.umin) u = b.umin;
            if (u > b.umax) u = b.umax;
            frac16 ru = dsp_adrc(&b, r, yy);
            bad += ru != u || b.u != u || b.e != e || b.z1 != z1 || b.z2 != z2;
        }
#undef ALCG
        printf("%-14s %ld mismatches (100k random); step 0.5: overshoot %.4f, error %.5f; load step: dip %.4f, "
               "back within 0.002 after %d samples, error %.5f; step to 0.95 through the u clamp: overshoot %.4f, "
               "error %.5f\n", "adrc", bad, over, fin1, dip, rec, fin2, over2, fin3);
        if (bad || over > 0.01 || fin1 > 0.0005 || fin2 > 0.0005 || fin3 > 0.0005 || over2 > 0.01 || rec < 0
            || rec > 300)
            fail = 1;
    }

    /* fal (NLPID): every e against sign(e) |e|^alpha in double for several
     * alpha, the linear region against kd e 2^sh, continuity at delta. */
    {
        const double al[] = {0.25, 0.5, 0.75, 0.9, 1.0};
        double w = 0, wl = 0, jump = 0;
        for (int n = 0; n < 5; n++) {
            double dv = 0.01, kv = pow(dv, al[n] - 1);
            int sh = 0;
            while (kv >= 1 && sh < 7)
                kv /= 2, sh++;
            dsp_fal_t c = {(frac16)(al[n] >= 1 ? 32767 : lrint(al[n] * 32768)), (frac16)lrint(dv * 32768),
                          (frac16)lrint(kv * 32768), (int16_t)sh};
            double alpha = q(c.alpha);
            for (int e = -32768; e < 32768; e++) {
                double ae = e == -32768 ? 32767 : abs(e);
                frac16 r = dsp_fal(&c, (frac16)e);
                if (ae > c.delta) {
                    double ex = pow(ae / 32768, alpha) * 32768 * (e < 0 ? -1 : 1);
                    w = fmax(w, fabs(r - ex));
                } else
                    wl = fmax(wl, fabs(r - floor((double)c.kd * e * (1 << sh) / 32768)));
            }
            jump = fmax(jump, abs(dsp_fal(&c, (frac16)(c.delta + 1)) - dsp_fal(&c, c.delta)));
        }
        printf("%-14s worst error %.2f LSB against |e|^alpha (5 alphas, every e); linear region "
               "%.0f LSB; step at delta %.0f LSB\n", "fal", w, wl, jump);
        if (w > 3 || wl > 0 || jump > 8)
            fail = 1;
    }

    /* atan2: against double, over a grid that covers every quadrant */
    {
        double w = 0;
        for (int y = -32768; y < 32768; y += 97)
            for (int x = -32768; x < 32768; x += 89) {
                if (abs(x) < 256 && abs(y) < 256)
                    continue;                   /* coarse near the origin */
                double a = atan2(y, x) / M_PI, e = q(dsp_atan2((frac16)y, (frac16)x)) - a;
                e -= 2 * floor((e + 1) / 2);
                w = fmax(w, fabs(e) * 32768);
            }
        report("atan2", w, 1.0);
    }

    /* Goertzel: N = 200, bin 3, a 0.7 sine on the bin plus a 3rd harmonic,
     * an offset and noise; against the exact DFT (at the quantised
     * frequency) times e^{jw(N-1)} / 2^sh, and amplitude and phase back. */
    {
        const int N2 = 200, sh = 11;                    /* N / (2 sin w) = 1064 */
        double w = 2 * M_PI * 3 / N2;
        dsp_goertzel_t g = {0, 0, (frac32)lround(2147483648.0 * cos(w)), (frac32)lround(2147483648.0 * sin(w)), sh};
        double wq = atan2(g.sn, g.c), xr = 0, xi = 0, phi = 0.6;
        uint32_t r = 5;
        for (int n = 0; n < N2; n++) {
            r = r * 1664525u + 1013904223u;
            frac16 x = FRAC16(0.7 * sin(w * n + phi) + 0.15 * sin(3 * w * n) + 0.1 + ((int)(r >> 16) % 201 - 100) / 32768.0);
            dsp_goertzel(&g, x);
            xr += x * cos(wq * n);
            xi -= x * sin(wq * n);
        }
        dsp_2ph_t o;
        dsp_goertzel_get(&g, &o);
        double c = cos(wq * (N2 - 1)), s_ = sin(wq * (N2 - 1));
        double er = (xr * c - xi * s_) / (1 << sh), ei = (xr * s_ + xi * c) / (1 << sh);
        double e = fmax(fabs(o.alpha - er), fabs(o.beta - ei));
        /* the bin's DFT value X = sum x e^{-jwn} = (N a / 2) e^{j(phi - pi/2)} */
        double yr = o.alpha * cos(-w * (N2 - 1)) - o.beta * sin(-w * (N2 - 1));
        double yi = o.alpha * sin(-w * (N2 - 1)) + o.beta * cos(-w * (N2 - 1));
        double amp = hypot(yr, yi) * (1 << (sh + 1)) / N2 / 32768;
        double ph = atan2(yi, yr) + M_PI / 2;
        printf("%-14s within %.2f LSB of the exact DFT; amplitude %.5f (0.7), phase %.4f rad (0.6)\n",
               "goertzel", e, amp, ph);
        if (e > 3 || fabs(amp - 0.7) > 0.001 || fabs(ph - phi) > 0.002)
            fail = 1;
    }

    /* notch: coefficients against double, and the filter's gain at w0 and
     * well away from it */
    {
        double wc = 0;
        for (int k = 0; k < 2000; k++) {
            frac16 w0 = (frac16)(rand() % 65536 - 32768), r = (frac16)(rand() % 32768);
            dsp_df22_t f;
            dsp_notch(w0, r, &f);
            double c = cos(M_PI * q(w0)), rr = q(r);
            double ex[5] = {1, -2 * c, 1, 2 * rr * c, -rr * rr};
            short got[5] = {f.b0, f.b1, f.b2, f.a1, f.a2};
            for (int j = 0; j < 5; j++)
                wc = fmax(wc, fabs(got[j] / 16384.0 - fmin(ex[j], 32767 / 16384.0)) * 16384);
        }
        report("notch coefs", wc, 4.0);                 /* cos from dsp_sincos: <= 3.5 LSB */
        dsp_df22_t f = {0, 0, 0, 0, 0, 32767, -32768, 0, 0, 0, 0};
        dsp_notch(FRAC16(0.1), FRAC16(0.95), &f);
        double g[2];
        for (int t = 0; t < 2; t++) {
            double wt = t ? 0.5 : 0.1, amp = 0;
            f.x1 = f.x2 = f.y1 = f.y2 = 0;
            for (int k = 0; k < 4000; k++) {
                frac16 y = dsp_df22(&f, FRAC16(0.4 * sin(M_PI * wt * k)));
                if (k > 2000)
                    amp = fmax(amp, fabs(q(y)));
            }
            g[t] = amp / 0.4;
        }
        printf("%-14s w0 0.1, r 0.95: gain %.4f at w0, %.3f at 0.5\n", "notch", g[0], g[1]);
        if (g[0] > 0.01 || g[1] < 0.9 || g[1] > 1.1)
            fail = 1;
    }

    /* dither: the period and compare against the definition in double for
     * 200k calls with random spans, steps and duties; the LFSR must run
     * through all 65535 nonzero states; then the spectrum of a 50 % PWM
     * waveform over 4096 periods (Fourier transform of the pulses, a scan
     * of 0.8 .. 1.2 times the nominal frequency) must have its highest line
     * at least 8 dB below that of the fixed-period PWM. */
    {
        uint32_t s = 4242;
#define DLCG() (s = s * 1103515245u + 12345u, (int16_t)(s >> 16))
        dsp_dither_t d = {1000, 50, 30, 400, 0, 1, 0, 0};
        long bad = 0;
        for (long k = 0; k < 200000; k++) {
            if ((k & 1023) == 0) {
                d.pnom = DLCG();
                d.tspan = DLCG();
                d.rspan = DLCG();
                d.step = (frac16)(DLCG() | 1);
                if (d.step == -32768)
                    d.step = 1;
                if (d.lfsr == 0)
                    d.lfsr = 1;
            }
            frac16 duty = DLCG();
            double t = (double)d.tri + d.step;
            double st = d.step;
            if (t > 32767) { t = 65534 - t; st = -st; }
            else if (t < -32767) { t = -65534 - t; st = -st; }
            unsigned l = (d.lfsr >> 1) ^ (d.lfsr & 1 ? 0xB400u : 0);
            double p = d.pnom + floor((t * d.tspan + (double)(int16_t)l * d.rspan) / 32768 + 0.5);
            p = p > 32767 ? 32767 : p < -32768 ? -32768 : p;
            double c = floor(duty * p / 32768);
            int16_t r = dsp_dither(&d, duty);
            bad += r != p || d.period != p || (int16_t)c != d.cmp || d.tri != t || d.step != st || d.lfsr != l;
        }
        dsp_dither_t g = {1000, 0, 0, 0, 0, 1, 0, 0};
        long per = 0;
        do {
            dsp_dither(&g, 0);
            per++;
        } while (g.lfsr != 1 && per < 70000);
        /* spectra: fixed, and +-4 % triangle (period 200 PWM periods) with
         * +-2 % random */
        double peak[2];
        for (int v = 0; v < 2; v++) {
            dsp_dither_t e = {1000, v ? 40 : 0, v ? 20 : 0, 655, 0, 0xACE1, 0, 0};
            static double t0[4096], on[4096];
            double t = 0;
            for (int k = 0; k < 4096; k++) {
                int16_t pp = dsp_dither(&e, 16384);
                t0[k] = t;
                on[k] = e.cmp;
                t += pp;
            }
            peak[v] = 0;
            for (int f = 0; f <= 4000; f++) {
                double w = 2 * M_PI * (0.8 + 0.4 * f / 4000) / 1000;
                double re = 0, im = 0;
                for (int k = 0; k < 4096; k++) {
                    re += sin(w * (t0[k] + on[k])) - sin(w * t0[k]);
                    im += cos(w * (t0[k] + on[k])) - cos(w * t0[k]);
                }
                double m = sqrt(re * re + im * im) / w;
                peak[v] = fmax(peak[v], m);
            }
        }
        double db = 20 * log10(peak[0] / peak[1]);
        printf("%-14s %ld mismatches (200k calls); LFSR period %ld; highest line near the carrier "
               "%.1f dB below fixed-period PWM\n", "dither", bad, per, db);
        if (bad || per != 65535 || db < 8)
            fail = 1;
#undef DLCG
    }

    /* framp: random inputs and states against the definition; then a step
     * of 0.9 with n 1000 must be reached in exactly 1000 calls, with
     * imax 2^20 in ceil(0.9 2^31 / 2^20) = 1844, and a new target half way
     * must be reached n calls after it changed. */
    {
        long bad = 0;
        uint32_t s = 5150;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            dsp_framp_t r = {(frac16)PLCG(), (k & 1) ? 1 + (PLCG() & 0x7ffe) : 1 + (PLCG() & 15), 0, 0,
                            (frac32)((uint32_t)(PLCG() & 0x7fff) << 16 | (uint32_t)(PLCG() & 0xffff)), 0,
                            (frac32)((uint32_t)PLCG() << 16 | (uint32_t)(PLCG() & 0xffff))};
            if (k & 2)
                r.imax >>= PLCG() & 31;
            if (k & 4)
                r.incr = (frac32)((uint32_t)(PLCG() & 0x7fff) << 16 | (uint32_t)(PLCG() & 0xffff)) >> (PLCG() & 31);
            dsp_framp_t o = r;
            frac16 tg = (k & 8) ? o.tprev : (frac16)PLCG();
            frac16 y = dsp_framp(&r, tg);
            int64_t t = (int64_t)tg * 65536, incr = o.incr, st = o.state;
            if (tg != o.tprev) {
                int64_t d = llabs(t - st);
                int64_t q = (d + o.n - 1) / o.n;
                incr = q > o.imax ? o.imax : q;
            }
            if (t > st)
                st = t - st <= incr ? t : st + incr;
            else
                st = st - t <= incr ? t : st - incr;
            bad += y != (frac16)(st >> 16) || r.state != st || r.incr != incr || r.tprev != tg ||
                   r.reached != (st == t);
        }
#undef PLCG
        int nrun[3] = {-1, -1, -1};
        for (int run = 0; run < 3; run++) {
            dsp_framp_t r = {0, 1000, 0, 0, run == 1 ? 1 << 20 : INT32_MAX, 0, 0};
            frac16 tg = FRAC16(0.9);
            int changed = 0;
            for (int n = 0; n < 5000; n++) {
                if (run == 2 && n == 500)
                    tg = FRAC16(-0.3), changed = n;
                dsp_framp(&r, tg);
                if (r.reached && nrun[run] < 0)
                    nrun[run] = n + 1 - changed;
            }
        }
        printf("%-14s %ld mismatches (300k random); step reached after %d calls (n 1000), %d with imax 2^20 "
               "(1844), new target half way after %d\n", "framp", bad, nrun[0], nrun[1], nrun[2]);
        if (bad || nrun[0] != 1000 || nrun[1] != 1844 || nrun[2] != 1000)
            fail = 1;
    }

    /* fir: random coefficients (n 1..16) and inputs against a plain ring
     * buffer in double; then a 31-tap windowed-sinc lowpass (cutoff
     * 0.1 fs, Hamming): gain at 0.02 fs within 0.05 dB of 0, at 0.3 fs
     * below -40 dB, measured on sines after the delay line has filled. */
    {
        long bad = 0;
        uint32_t s = 8181;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int t = 0; t < 400; t++) {
            int n = 1 + t % 16;
            frac16 c[16], buf[32] = {0}, ring[16] = {0};
            for (int k = 0; k < n; k++)
                c[k] = (frac16)PLCG();
            dsp_fir_t f = {c, buf, (int16_t)n, 0};
            for (int j = 0; j < 500; j++) {
                frac16 x = (frac16)PLCG();
                if (t & 1)
                    x >>= 4;
                for (int k = n - 1; k > 0; k--)
                    ring[k] = ring[k - 1];
                ring[0] = x;
                double acc = 16384;
                for (int k = 0; k < n; k++)
                    acc += (double)c[k] * ring[k];
                double e = fmin(fmax(floor(acc / 32768), -32768), 32767);
                bad += dsp_fir(&f, x) != e;
            }
        }
#undef PLCG
        frac16 c[31], buf[62] = {0};
        for (int k = 0; k < 31; k++) {
            double m = k - 15, h = m == 0 ? 0.2 : sin(0.2 * M_PI * m) / (M_PI * m);
            c[k] = (frac16)lround(h * (0.54 - 0.46 * cos(2 * M_PI * k / 30)) * 32768);
        }
        double gdb[2];
        const double fr[2] = {0.02, 0.3};
        for (int j = 0; j < 2; j++) {
            dsp_fir_t f = {c, buf, 31, 0};
            double pk = 0;
            for (int i = 0; i < 2000; i++) {
                frac16 y = dsp_fir(&f, (frac16)lround(0.5 * sin(2 * M_PI * fr[j] * i) * 32768));
                if (i > 100)
                    pk = fmax(pk, fabs(q(y)));
            }
            gdb[j] = 20 * log10(pk / 0.5);
        }
        printf("%-14s %ld mismatches (400 filters x 500 samples); 31-tap lowpass: %.3f dB at 0.02 fs, "
               "%.1f dB at 0.3 fs\n", "fir", bad, gdb[0], gdb[1]);
        if (bad || fabs(gdb[0]) > 0.05 || gdb[1] > -40)
            fail = 1;
    }

    /* svm3l: random references and dnp against the definition; then
     * balanced references (amplitude 0.05 .. 1.15 of Vdc / 2, every 0.5
     * degree) with dnp 0: line voltages unchanged, and the redundant small
     * vector at the two ends of the carrier period (32768 - max x' and
     * min x' of the final band positions) equal within 1 LSB, against up
     * to half a period apart without c2; with dnp 4000 the line voltages
     * stay and the offset moves by 4000 where the levels leave room. */
    {
        long bad = 0;
        uint32_t s = 3303;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            dsp_3ph_t v = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG()}, u;
            if (k & 1)
                v.b = (frac16)(v.a + (PLCG() >> 4)), v.c = (frac16)(v.a - (PLCG() >> 4));
            frac16 dnp = (k & 2) ? (frac16)PLCG() : (frac16)(PLCG() >> 5);
            frac16 r = dsp_svm3l(&v, dnp, &u);
            long vv[3] = {v.a, v.b, v.c}, w[3], x[3];
            long mx = vv[0], mn = vv[0];
            for (int j = 1; j < 3; j++)
                mx = vv[j] > mx ? vv[j] : mx, mn = vv[j] < mn ? vv[j] : mn;
            long c1 = -(long)floor((mx + mn) / 2.0);
            for (int j = 0; j < 3; j++) {
                w[j] = vv[j] + c1;
                w[j] = w[j] > 32767 ? 32767 : w[j] < -32768 ? -32768 : w[j];
                x[j] = ((w[j] % 32768) + 32768) % 32768;
            }
            long xm = x[0], xn = x[0], wm = w[0], wn = w[0];
            for (int j = 1; j < 3; j++) {
                xm = x[j] > xm ? x[j] : xm, xn = x[j] < xn ? x[j] : xn;
                wm = w[j] > wm ? w[j] : wm, wn = w[j] < wn ? w[j] : wn;
            }
            long off = 16384 - (long)floor((xm + xn) / 2.0) + dnp;
            if (wm + off > 32767)
                off = 32767 - wm;
            if (wn + off < -32768)
                off = -32768 - wn;
            long re = off > 32767 ? 32767 : off < -32768 ? -32768 : off;
            bad += u.a != w[0] + off || u.b != w[1] + off || u.c != w[2] + off || r != re;
        }
#undef PLCG
        long llbad = 0, asym = 0, asym0 = 0, npbad = 0, npmoved = 0, nppts = 0;
        for (int ia = 1; ia <= 23; ia++) {
            double m = ia * 0.05;
            for (int t = 0; t < 720; t++) {
                double th = t * M_PI / 360;
                dsp_3ph_t v = {(frac16)lround(m * cos(th) * 32767), (frac16)lround(m * cos(th - 2 * M_PI / 3) * 32767),
                              (frac16)lround(m * cos(th + 2 * M_PI / 3) * 32767)}, u, un;
                frac16 o = dsp_svm3l(&v, 0, &u);
                llbad += (u.a - u.b) != (v.a - v.b) || (u.b - u.c) != (v.b - v.c);
                long xs[3] = {u.a & 0x7fff, u.b & 0x7fff, u.c & 0x7fff};
                long xm = xs[0], xn = xs[0];
                for (int j = 1; j < 3; j++)
                    xm = xs[j] > xm ? xs[j] : xm, xn = xs[j] < xn ? xs[j] : xn;
                asym = labs(32768 - xm - xn) > asym ? labs(32768 - xm - xn) : asym;
                long w[3] = {u.a - o, u.b - o, u.c - o}, ym = 0, yn = 32767;
                for (int j = 0; j < 3; j++) {
                    long y = w[j] & 0x7fff;
                    ym = y > ym ? y : ym, yn = y < yn ? y : yn;
                }
                asym0 = labs(32768 - ym - yn) > asym0 ? labs(32768 - ym - yn) : asym0;
                frac16 o2 = dsp_svm3l(&v, 4000, &un);
                npbad += (un.a - un.b) != (v.a - v.b);
                nppts++;
                npmoved += o2 - o == 4000;
            }
        }
        printf("%-14s %ld mismatches (300k random); balanced 0.05 .. 1.15: line voltages changed %ld, redundant "
               "vector ends differ by %ld LSB (%ld without c2); dnp 4000: offset moved fully in %ld of %ld, line "
               "voltages changed %ld\n", "svm3l", bad, llbad, asym, asym0, npmoved, nppts, npbad);
        if (bad || llbad || asym > 1 || asym0 < 8000 || npbad || npmoved == 0)
            fail = 1;
    }

    /* refgen: every mode with random settings against the definition
     * (sines from dsp_sincos); then a sine of freq 131 (period 500.3
     * calls) ramping from 0 to amplitude 0.8 at 40 LSB per call: amp at
     * 0.8 after ceil(26214 / 40) = 656 calls, 2 rising zero crossings in
     * 1001 calls (1.0 expected per 500.3), peak within 4 LSB of 0.8; the
     * three-phase mode sums to within 12 LSB of 0 (three sines of up to
     * 3.5 LSB error and three floors). */
    {
        long bad = 0;
        uint32_t s = 6464;
#define SINQ(x) (dsp_sincos((frac16)(x), &scr), scr.sin)
        dsp_sincos_t scr;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            dsp_refgen_t g = {k % 8, (int16_t)PLCG(), (frac16)PLCG(), (frac16)(PLCG() & 0x7fff), (frac16)PLCG(),
                             (frac16)(PLCG() & 0x7fff), (uint16_t)PLCG(), (frac16)PLCG(), 0, 7, 9};
            if (k & 8)
                g.offset >>= 3, g.atgt >>= 1;
            dsp_refgen_t o = g;
            frac16 r = dsp_refgen(&g);
            long a = o.amp < o.atgt ? (o.amp + o.arate > o.atgt ? o.atgt : o.amp + o.arate)
                                    : (o.amp - o.arate < o.atgt ? o.atgt : o.amp - o.arate);
            unsigned p = o.p;
            long w = 0, y2 = 7, y3 = 9, y1;
            switch (o.mode) {
            case 1: w = SINQ(p); break;
            case 2: w = p < 32768 ? 32767 : -32767; break;
            case 3: w = (long)p - 32768; break;
            case 4: w = (p < 32768 ? 2 * (long)p : 2 * (65535 - (long)p)) - 32768; break;
            case 5: w = p < 2u * (unsigned)o.duty ? 32767 : 0; break;
            case 6: w = SINQ(p); break;
            }
#define RGY(ww) fmin(fmax(floor(((double)o.offset * 65536 + 2.0 * a * (ww)) / 65536), -32768), 32767)
            if (o.mode >= 1 && o.mode <= 6)
                y1 = (long)RGY(w);
            else
                y1 = o.offset + a > 32767 ? 32767 : o.offset + a < -32768 ? -32768 : o.offset + a;
            if (o.mode == 6) {
                y2 = (long)RGY(SINQ((uint16_t)(p - 21845)));
                y3 = (long)RGY(SINQ((uint16_t)(p + 21845)));
            }
#undef RGY
            bad += r != y1 || g.y1 != y1 || g.y2 != y2 || g.y3 != y3 || g.amp != a ||
                   g.p != (uint16_t)(p + (uint16_t)o.freq);
        }
#undef PLCG
#undef SINQ
        dsp_refgen_t g = {1, 131, FRAC16(0.8), 40, 0, 0, 0, 0, 0, 0, 0};
        int tamp = -1, zc = 0;
        frac16 prev = 0, pk = 0;
        for (int n = 0; n < 3000; n++) {
            frac16 y = dsp_refgen(&g);
            if (g.amp == FRAC16(0.8) && tamp < 0)
                tamp = n + 1;
            if (n >= 1000 && n < 2001 && prev < 0 && y >= 0)
                zc++;
            if (n >= 1000)
                pk = y > pk ? y : pk;
            prev = y;
        }
        dsp_refgen_t g3 = {6, 997, FRAC16(0.9), 32767, 0, 0, 0, 0, 0, 0, 0};
        long sum3 = 0;
        for (int n = 0; n < 5000; n++) {
            dsp_refgen(&g3);
            long t = labs((long)g3.y1 + g3.y2 + g3.y3);
            sum3 = t > sum3 ? t : sum3;
        }
        printf("%-14s %ld mismatches (300k random, all modes); amplitude reached after %d calls (656), %d rising "
               "crossings in 1001 calls, peak %d (0.8 = 26214), three-phase sum within %ld LSB\n", "refgen", bad,
               tamp, zc, pk, sum3);
        if (bad || tamp != 656 || zc != 2 || abs(pk - 26214) > 4 || sum3 > 12)
            fail = 1;
    }

    /* mpc: random inputs and states against the definition; then an RL
     * load with a rotating back EMF (0.3, one turn per 200 samples) and the
     * vector applied one sample late, as the controller assumes: a rotating
     * reference of 0.5 must be followed with a small rms error, and the
     * prediction i1 must equal the plant's current one sample later. */
    {
        long bad = 0;
        uint32_t s = 2323;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            dsp_mpc_t t = {(frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff),
                          (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), PLCG() % 7,
                          0, 0, 0, 0, 0, 0, 0};
            if (k & 1)
                t.kv >>= 4, t.kr >>= 6;
            dsp_mpc_t o = t;
            frac16 ia = (frac16)PLCG(), ib = (frac16)PLCG();
            if ((k & 63) == 0)
                ia = ib = -32768, o.ea = t.ea = 32767;
            int r = dsp_mpc(&t, ia, ib);
            long d = ((long)o.vdc * 21845) >> 15, h = d >> 1, sv = (d * 28378) >> 15;
            long gd = (o.kv * d) >> 15, gh = (o.kv * h) >> 15, gs = (o.kv * sv) >> 15;
            long ca[7] = {0, gd, gh, -gh, -gd, -gh, gh}, cb[7] = {0, 0, gs, gs, 0, -gs, -gs};
            long fa = ((long)o.kv * o.ea) >> 15, fb = ((long)o.kv * o.eb) >> 15;
#define S16(x) ((x) > 32767 ? 32767 : (x) < -32768 ? -32768 : (x))
            long i1a = ia - (((long)o.kr * ia) >> 15) - fa + ca[o.v], i1b = ib - (((long)o.kr * ib) >> 15) - fb + cb[o.v];
            i1a = S16(i1a), i1b = S16(i1b);
            long xa = o.ra - (i1a - ((o.kr * i1a) >> 15) - fa), xb = o.rb - (i1b - ((o.kr * i1b) >> 15) - fb);
            xa = S16(xa), xb = S16(xb);
#undef S16
            long bc = 0;
            int bv = 0;
            for (int j = 0; j < 7; j++) {
                long c = labs(xa - ca[j]) + labs(xb - cb[j]);
                if (j == 0 || c < bc)
                    bc = c, bv = j;
            }
            bad += r != bv || t.v != bv || t.i1a != i1a || t.i1b != i1b || t.cost != bc || t.gd != gd ||
                   t.gs != gs;
        }
#undef PLCG
        dsp_mpc_t t = {1638, 33, 32767, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
        double ia = 0, ib = 0, e2 = 0, perr = 0;
        int applied = 0, sw = 0;
        static const int bits[7] = {0, 1, 3, 2, 6, 4, 5};
        for (int n = 0; n < 2000; n++) {
            double th = 2 * M_PI * n / 200, kv = 1638 / 32768.0, kr = 33 / 32768.0;
            double ea = 0.3 * cos(th), eb = 0.3 * sin(th);
            t.ea = (frac16)lround(ea * 32768), t.eb = (frac16)lround(eb * 32768);
            t.ra = (frac16)lround(0.5 * cos(th + 2 * M_PI / 200) * 32768);
            t.rb = (frac16)lround(0.5 * sin(th + 2 * M_PI / 200) * 32768);
            if (n >= 1000)
                e2 += pow(ia - 0.5 * cos(th), 2) + pow(ib - 0.5 * sin(th), 2);
            int v = dsp_mpc(&t, (frac16)lround(ia * 32768), (frac16)lround(ib * 32768));
            double va = applied ? 2.0 / 3 * cos((applied - 1) * M_PI / 3) : 0;
            double vb = applied ? 2.0 / 3 * sin((applied - 1) * M_PI / 3) : 0;
            ia += kv * (va - ea) - kr * ia;
            ib += kv * (vb - eb) - kr * ib;
            if (n >= 1000)
                perr = fmax(perr, fmax(fabs(ia * 32768 - t.i1a), fabs(ib * 32768 - t.i1b)));
            sw += __builtin_popcount((unsigned)(bits[v] ^ bits[applied]));
            applied = v;
        }
        double rms = sqrt(e2 / 1000);
        printf("%-14s %ld mismatches (300k random); RL load + rotating EMF, one-sample delay: rms current "
               "error %.4f (step 2/3 kv = %.4f), prediction within %.1f LSB, %.2f switchings per sample\n", "mpc",
               bad, rms, 2.0 / 3 * 1638 / 32768, perr, sw / 2000.0);
        if (bad || rms > 0.03 || perr > 4)
            fail = 1;
    }

    /* sinc: every output of ndec 1..8 on random bit streams (several
     * densities, all ones through the integrators' wrap) against the
     * direct convolution with the sinc^3 impulse response; then a sine of
     * 0.7 through a second-order sigma-delta modulator, OSR 64, against
     * the input delayed by the filter's group delay. */
    {
        long bad = 0, outs = 0;
        uint32_t s = 4242;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        static uint8_t bitv[16 * 2000];
        static int64_t h[3 * 256];
        for (int nd = 1; nd <= 8; nd++) {
            int osr = 16 * nd, sh = 0;
            while ((2048L * nd * nd * nd >> sh) > 128)
                sh++;
            int hn = 3 * osr - 2;
            for (int k = 0; k < hn; k++) {      /* boxcar * boxcar * boxcar */
                int64_t v = 0;
                for (int a = 0; a < osr; a++)
                    for (int b = 0; b < osr; b++)
                        v += (k - a - b >= 0 && k - a - b < osr);
                h[k] = v;
            }
            for (int run = 0; run < 4; run++) {
                dsp_sinc_t f = {(int16_t)nd, (int16_t)sh, 0, 0, 2048u * nd * nd * nd, 0, 0, 0, 0, 0, 0};
                int words = run == 3 ? 2000 : 600, thr = run == 0 ? 32768 : run == 1 ? 6000 : 60000;
                for (int w = 0; w < words; w++) {
                    uint16_t wd = 0;
                    for (int j = 0; j < 16; j++) {
                        int b = run == 3 ? 1 : (PLCG() & 0xffff) < thr;
                        bitv[16 * w + j] = (uint8_t)b;
                        wd = (uint16_t)(wd | b << (15 - j));
                    }
                    frac16 y = dsp_sinc(&f, wd);
                    if ((w + 1) % nd)
                        continue;
                    int last = 16 * w + 15;
                    int64_t c = 0;
                    for (int k = 0; k < hn && last - k >= 0; k++)
                        c += h[k] * bitv[last - k];
                    int64_t v = ((c - 2048L * nd * nd * nd) * 256) >> sh;
                    v = v > 32767 ? 32767 : v < -32768 ? -32768 : v;
                    bad += y != v || f.cnt != 0;
                    outs++;
                }
            }
        }
#undef PLCG
        /* second-order modulator (two integrators, 1-bit quantizer) */
        dsp_sinc_t f = {4, 10, 0, 0, 2048u * 64, 0, 0, 0, 0, 0, 0};
        double u1 = 0, u2 = 0, emax = 0, esum = 0;
        int ne = 0, prevb = 0;
        const double fin = 1.0 / (64 * 200.0);  /* cycles per bit: 200 outputs per period */
        for (int w = 0; w < 4 * 2000; w++) {
            uint16_t wd = 0;
            for (int j = 0; j < 16; j++) {
                double x = 0.7 * sin(2 * M_PI * fin * (16 * w + j)), q = prevb ? 1 : -1;
                u1 += x - q;
                u2 += u1 - q;
                prevb = u2 >= 0;
                wd = (uint16_t)(wd | prevb << (15 - j));
            }
            frac16 y = dsp_sinc(&f, wd);
            if ((w & 3) != 3 || w < 40)
                continue;
            double tc = 16 * w + 15 - 3 * 63 / 2.0, ref = 0.7 * sin(2 * M_PI * fin * tc) * 32768;
            double e = fabs(y - ref);
            emax = e > emax ? e : emax;
            esum += e * e;
            ne++;
        }
        printf("%-14s %ld mismatches (%ld outputs, ndec 1..8); sigma-delta sine 0.7, OSR 64: error rms %.1f LSB, "
               "max %.1f LSB\n", "sinc", bad, outs, sqrt(esum / ne), emax);
        if (bad || sqrt(esum / ne) > 5 || emax > 30)
            fail = 1;
    }

    /* fll: random inputs and states against the definition written out
     * again here; then a 50 Hz-nominal FLL at 10 kHz on v = 0.8 cos at
     * 52 Hz, a step to 48 Hz, and 52 Hz at amplitude 0.1. */
    {
        long bad = 0;
        uint32_t s = 5151;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
#define S16(x) ((x) > 32767 ? 32767 : (x) < -32768 ? -32768 : (int64_t)(x))
#define S32(x) ((x) > INT32_MAX ? INT32_MAX : (x) < INT32_MIN ? INT32_MIN : (int64_t)(x))
        for (int k = 0; k < 300000; k++) {
            int16_t wa = (int16_t)PLCG(), wb = (int16_t)PLCG();
            dsp_fll_t t = {(frac16)PLCG(), (frac16)PLCG(), (frac16)(1 + (PLCG() & 0x7ffe)), wa < wb ? wa : wb,
                          wa < wb ? wb : wa, (frac16)PLCG(), (frac16)PLCG(), 0, 0, (int16_t)(PLCG() & 15),
                          (frac32)((uint32_t)PLCG() << 16 | (uint16_t)PLCG()),
                          (frac32)((uint32_t)PLCG() << 16 | (uint16_t)PLCG()),
                          (frac32)((uint32_t)PLCG() << 16 | (uint16_t)PLCG())};
            if (k & 1)
                t.g = (frac16)(t.g >> 4), t.al >>= 3, t.be >>= 3;
            if ((k & 255) == 0)
                t.g = -32768, t.amin = 1, t.sh = 0;
            dsp_fll_t o = t;
            frac16 v = (frac16)PLCG();
            frac16 r = dsp_fll(&t, v);
            int64_t wt = S16(((int64_t)o.w * 25736) >> 13), ah = o.al >> 16, bh = o.be >> 16;
            int64_t d = S16(v - ah), err = S16(((4 * o.k * d) >> 16) - bh);
            int64_t al = S32(o.al + 2 * wt * err), ah2 = al >> 16;
            int64_t be = S32(o.be + 2 * wt * ah2), q = (o.be + be) >> 17;
            int64_t e = S16((d * q) >> 15), a2 = S16((ah2 * ah2 + q * q) >> 15);
            a2 = a2 < o.amin ? o.amin : a2;
            int64_t n = dsp_div((frac16)e, (frac16)a2);
            int64_t wi = S32(o.wi - ((2 * o.g * n) >> o.sh));
            int64_t w = o.wff + (wi >> 16);
            w = w > o.wmax ? o.wmax : w;
            w = w < o.wmin ? o.wmin : w;
            bad += r != w || t.w != w || t.al != al || t.be != be || t.wi != wi || t.f != ah2 || t.q != q;
        }
#undef S16
#undef S32
#undef PLCG
        dsp_fll_t t = {23170, 1024, 64, 100, 1000, 328, 328, 0, 0, 8, 0, 0, 0};
        double ph = 0, f = 52, amp = 0.8;
        int lock[3] = {-1, -1, -1}, wr = 0;
        double eres[3] = {0, 0, 0};
        for (int seg = 0; seg < 3; seg++) {
            f = seg == 1 ? 48 : 52;
            amp = seg == 2 ? 0.1 : 0.8;
            double wtrue = 2 * f / 10000 * 32768;
            for (int n = 0; n < 10000; n++) {
                ph += 2 * M_PI * f / 10000;
                wr = dsp_fll(&t, (frac16)lround(amp * 32767 * cos(ph)));
                if (fabs(wr - wtrue) > 2)
                    lock[seg] = -1;
                else if (lock[seg] < 0)
                    lock[seg] = n;
                if (n >= 5000 && fabs(wr - wtrue) > eres[seg])
                    eres[seg] = fabs(wr - wtrue);
            }
        }
        printf("%-14s %ld mismatches (300k random); 50 -> 52 Hz: within 2 LSB after %.1f cycles (then %.1f LSB max), "
               "52 -> 48 Hz: %.1f cycles (%.1f), 52 Hz at 0.1: %.1f cycles (%.1f)\n", "fll", bad,
               lock[0] * 52 / 1e4, eres[0], lock[1] * 48 / 1e4, eres[1], lock[2] * 52 / 1e4, eres[2]);
        if (bad || lock[0] < 0 || lock[1] < 0 || lock[2] < 0 || lock[0] > 2000 || lock[1] > 2000 ||
            eres[0] > 1 || eres[1] > 1 || eres[2] > 2)
            fail = 1;
    }

    /* tj: random inputs and states against the definition written out
     * again here; then a module model at 1 kHz (rth 0.1 0.2 0.3 0.4 of the
     * total, tau 5 ms, 50 ms, 0.5 s, 3 s) on random current steps, against
     * the same network in double, and the steady state at constant current. */
    {
        long bad = 0;
        uint32_t s = 6161;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
#define S16(x) ((x) > 32767 ? 32767 : (x) < -32768 ? -32768 : (int64_t)(x))
#define S32(x) ((x) > INT32_MAX ? INT32_MAX : (x) < INT32_MIN ? INT32_MIN : (int64_t)(x))
        for (int k = 0; k < 300000; k++) {
            dsp_tj_t t;
            t.vce0 = (frac16)PLCG(), t.r = (frac16)PLCG(), t.ksw = (frac16)PLCG(), t.tc = (frac16)PLCG();
            for (int j = 0; j < 4; j++) {
                t.rth[j] = (frac16)PLCG(), t.a[j] = (frac16)PLCG();
                t.t[j] = (frac32)((uint32_t)PLCG() << 16 | (uint16_t)PLCG());
                if (k & 1)
                    t.t[j] >>= 2, t.a[j] = (frac16)(t.a[j] >> 4);
            }
            t.tj = t.p = 0;
            frac16 i = (k & 63) == 0 ? (frac16)-32768 : (frac16)PLCG();
            dsp_tj_t o = t;
            frac16 r = dsp_tj(&t, i);
            int64_t ia = i < 0 ? -(int64_t)i : i;
            ia = ia > 32767 ? 32767 : ia;
            int64_t i2 = ia * ia >> 15;
            int64_t p = S16(S16((o.vce0 * ia + o.r * i2) >> 15) + (o.ksw * ia >> 15)), sum = o.tc;
            int ok = t.p == p;
            for (int j = 0; j < 4; j++) {
                int64_t tg = S16(o.rth[j] * p >> 15), d = S16(tg - (o.t[j] >> 16));
                int64_t tt = S32((int64_t)o.t[j] + 2 * o.a[j] * d);
                ok &= t.t[j] == tt;
                sum += tt >> 16;
            }
            bad += !ok || r != S16(sum) || t.tj != r;
        }
#undef S16
#undef S32
        dsp_tj_t t = {8000, 6000, 10000, 8192, {3277, 6554, 9830, 13107}, {6554, 655, 66, 11}, 0, 0, {0, 0, 0, 0}};
        double x[4] = {0, 0, 0, 0}, emax = 0;
        frac16 i = 0;
        for (int n = 0; n < 40000; n++) {
            if (n % 2000 == 0)
                i = (frac16)(PLCG() % 26000);
            frac16 r = dsp_tj(&t, i);
            double ia = fabs((double)i), p = (8000 * ia + 6000 * ia * ia / 32768) / 32768 + 10000 * ia / 32768, y = 8192;
            for (int j = 0; j < 4; j++) {
                x[j] += 2.0 * t.a[j] / 65536 * (t.rth[j] * p / 32768 - x[j]);
                y += x[j];
            }
            emax = fabs(r - y) > emax ? fabs(r - y) : emax;
        }
#undef PLCG
        for (int n = 0; n < 60000; n++)
            dsp_tj(&t, 19661);
        double ia = 19661, p = (8000 * ia + 6000 * ia * ia / 32768) / 32768 + 10000 * ia / 32768;
        double ss = 8192 + p * (3277 + 6554 + 9830 + 13107) / 32768.0;
        printf("%-14s %ld mismatches (300k random); 4-stage network, 20 random current steps: within %.1f LSB of "
               "double; steady state at 0.6: %d for %.1f\n", "tj", bad, emax, t.tj, ss);
        if (bad || emax > 8 || fabs(t.tj - ss) > 8)
            fail = 1;
    }

    /* scurve: random consistent states against the definition (with D from
     * its closed form); then a step 0 to 0.9 from rest (nmax 100, j 20000)
     * must land without overshoot in about dv / amax + nmax calls with every
     * acceleration change within j (the landing within 2 j), and a target
     * reversed half way, or moved just ahead of a fast state, must settle
     * with the same jerk bound. */
    {
        long bad = 0;
        uint32_t s = 7121;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            int nmax = (k & 1) ? 1 + (PLCG() & 0x7fff) % 2000 : 1 + (PLCG() & 7);
            int64_t jlim = INT64_C(0x7fffffff) / ((int64_t)nmax * (nmax + 1) / 2 + 1);
            int64_t j = 1 + ((int64_t)((uint32_t)PLCG() << 16 | (uint32_t)(PLCG() & 0xffff)) % jlim);
            if (k & 2)
                j = 1 + (j >> (PLCG() & 31));
            int m = (k & 4) ? (PLCG() & 0x7fff) % (nmax + 1) : (k & 8) ? nmax : PLCG() & 1;
            int n = (PLCG() & 1) ? -m : m;
            dsp_scurve_t c = {(int16_t)nmax, (int16_t)n, (frac32)j, (frac32)(n * j),
                             (frac32)(j * m * (m - 1) / 2), (frac32)((uint32_t)PLCG() << 16 | (uint32_t)(PLCG() & 0xffff))};
            if (k & 16)
                c.v = (frac32)(((uint32_t)c.v & 0xffff0000u) + (uint32_t)(PLCG() & 3) - 1u);
            dsp_scurve_t o = c;
            frac16 tg = (k & 16) ? (frac16)(o.v >> 16) : (frac16)PLCG();
            frac16 y = dsp_scurve(&c, tg);
            int64_t t = (int64_t)tg * 65536, e = t - o.v;
            int sg = e < 0 ? -1 : 1, np = sg * o.n, dn;
            int64_t ap = sg * (int64_t)o.a, ep = sg * e, D = o.d;
            if (np < 0)
                dn = 1;
            else if (np < nmax && ep >= D + 2 * ap + j)
                dn = 1;
            else
                dn = ep >= D + ap ? 0 : -1;
            int n2 = o.n + sg * dn, m2 = abs(n2);
            int64_t a2 = n2 * j, v2, d2 = j * m2 * (m2 - 1) / 2;
            if (sg * n2 >= 0 && sg * n2 <= 1 && ep - sg * a2 < j)
                n2 = 0, a2 = 0, d2 = 0, v2 = t;
            else {
                v2 = o.v + a2;
                v2 = v2 > INT32_MAX ? INT32_MAX : v2 < INT32_MIN ? INT32_MIN : v2;
            }
            bad += y != (frac16)(v2 >> 16) || c.n != n2 || c.a != a2 || c.d != d2 || c.v != v2;
        }
#undef PLCG
        int land = -1, over = 0, jbad = 0, settle[2] = {-1, -1};
        int64_t amaxseen = 0;
        for (int run = 0; run < 3; run++) {
            dsp_scurve_t c = {100, 0, 20000, 0, 0, 0};
            frac16 tg = FRAC16(0.9);
            int64_t pa = 0, t = (int64_t)tg * 65536;
            int changed = 0;
            for (int n = 0; n < 20000; n++) {
                if (run == 1 && n == 500)
                    tg = FRAC16(-0.3), changed = n, t = (int64_t)tg * 65536;
                if (run == 2 && n == 700)
                    tg = (frac16)((c.v >> 16) + 600), changed = n, t = (int64_t)tg * 65536;
                dsp_scurve(&c, tg);
                int64_t da = llabs(c.a - pa);
                int done = c.v == t && c.a == 0;
                jbad += da > (done ? 40000 : 20000);
                pa = c.a;
                if (llabs(c.a) > amaxseen)
                    amaxseen = llabs(c.a);
                if (run == 0 && c.v > t)
                    over = 1;
                if (done && n >= changed) {
                    if (run == 0 && land < 0)
                        land = n + 1;
                    if (run > 0 && settle[run - 1] < 0)
                        settle[run - 1] = n + 1 - changed;
                }
            }
        }
        double ideal = 0.9 * 2147483648.0 / 2000000.0 + 100;
        printf("%-14s %ld mismatches (300k random); step 0.9 lands after %d calls (ideal %.0f), overshoot %d, "
               "jerk breaches %d, max |a| %lld; reversal settles after %d, target just ahead after %d\n",
               "scurve", bad, land, ideal, over, jbad, (long long)amaxseen, settle[0], settle[1]);
        if (bad || over || jbad || amaxseen > 2000000 || land < 0 || land > ideal + 5 || settle[0] < 0 ||
            settle[1] < 0)
            fail = 1;
    }

    /* npbal: random inputs against the definition; then an averaged NPC
     * inverter (m 0.8, current 0.5 at 0.3 rad lag, 50 Hz at 10 kHz) whose
     * capacitor difference dv starts at 0.2 and is pushed by a leakage of
     * 0.02 into the neutral point: without balancing dv runs away, with
     * kp 0.5 (sh 3, gain 4) it must settle near 0 with |d| <= dmax. */
    {
        long bad = 0;
        uint32_t s = 9001;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            dsp_npbal_t c = {(frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() % 5), (frac16)((k & 1) ? PLCG() & 0x7fff : PLCG() & 0x3ff),
                            (frac16)((k & 2) ? 32767 : PLCG() & 0x7fff)};
            int dm = c.dmax;
            dsp_3ph_t d, i = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG()};
            int dd[3];
            for (int x = 0; x < 3; x++)
                dd[x] = (k & 4) && x == 1 ? 0 : (int)((uint32_t)PLCG() % (uint32_t)(2 * dm + 1)) - dm;
            d.a = (frac16)dd[0], d.b = (frac16)dd[1], d.c = (frac16)dd[2];
            frac16 dv = (frac16)PLCG();
            frac16 y = dsp_npbal(&c, &d, &i, dv);
            int ii[3] = {i.a, i.b, i.c};
            long sum = 0, mx = dd[0], mn = dd[0];
            for (int x = 0; x < 3; x++) {
                sum += dd[x] >= 0 ? ii[x] : -ii[x];
                mx = dd[x] > mx ? dd[x] : mx;
                mn = dd[x] < mn ? dd[x] : mn;
            }
            double pr = floor((double)c.kp * dv * (1 << (c.sh + 1)) / 65536.0);
            long p = pr > 32767 ? 32767 : pr < -32767 ? -32767 : (long)pr, v0 = 0;
            if (labs(sum) > c.smin)
                v0 = sum > 0 ? p : -p;
            if (v0 > dm - mx)
                v0 = dm - mx;
            if (v0 < -dm - mn)
                v0 = -dm - mn;
            bad += y != v0 || d.a != dd[0] + v0 || d.b != dd[1] + v0 || d.c != dd[2] + v0;
        }
#undef PLCG
        double fin[2] = {0, 0};
        int range = 0;
        for (int run = 0; run < 2; run++) {
            dsp_npbal_t c = {run ? 16384 : 0, 3, 655, 32767};
            double dv = 0.2, th = 0, acc = 0;
            for (int n = 0; n < 20000; n++) {
                double ph[3];
                dsp_3ph_t d, i;
                for (int x = 0; x < 3; x++)
                    ph[x] = th - x * 2.0943951023931957;
                d.a = (frac16)lrint(0.8 * 32767 * sin(ph[0]));
                d.b = (frac16)lrint(0.8 * 32767 * sin(ph[1]));
                d.c = (frac16)lrint(0.8 * 32767 * sin(ph[2]));
                double cur[3] = {0.5 * sin(ph[0] - 0.3), 0.5 * sin(ph[1] - 0.3), 0.5 * sin(ph[2] - 0.3)};
                i.a = (frac16)lrint(cur[0] * 32768), i.b = (frac16)lrint(cur[1] * 32768), i.c = (frac16)lrint(cur[2] * 32768);
                double dq = dv > 0.999 ? 0.999 : dv < -1 ? -1 : dv;
                dsp_npbal(&c, &d, &i, (frac16)lrint(dq * 32768));
                double dd[3] = {d.a / 32768.0, d.b / 32768.0, d.c / 32768.0}, inp = 0.02;
                for (int x = 0; x < 3; x++) {
                    inp += (1 - fabs(dd[x])) * cur[x];
                    range |= fabs(dd[x]) > 1.0;
                }
                dv += 0.0005 * inp;
                th += 2 * M_PI * 50 / 10000;
                if (n >= 19800)
                    acc += fabs(dv);
            }
            fin[run] = acc / 200;
        }
        printf("%-14s %ld mismatches (300k random); |dv| after 2 s: %.4f without balancing, %.4f with (start 0.2, "
               "leakage 0.02)\n", "npbal", bad, fin[0], fin[1]);
        if (bad || range || fin[0] < 0.3 || fin[1] > 0.01)
            fail = 1;
    }

    /* minpulse: random inputs and carries against the definition; then a
     * slow sine (amplitude 0.49 around 0.5, so duties near 0 and 1) with
     * dmin 1000: every output must be 0, 32767 or within [dmin, 32767 -
     * dmin], and the running volt-second error (sum of out - in) per phase
     * must stay within dmin - dmin / 2, where plain snapping (no carry) drifts by
     * many pulses within each half cycle. */
    {
        long bad = 0;
        uint32_t s = 6161;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            int dmin = (k & 1) ? (PLCG() & 0x3fff) : (PLCG() & 0x3ff);
            dsp_minp_t m = {(frac16)dmin, {0, 0, 0}};
            int h0 = dmin >> 1;
            dsp_3ph_t d;
            frac16 *p = &d.a;
            int in[3];
            for (int x = 0; x < 3; x++) {
                int mag = PLCG() % (dmin - h0 + 1);
                m.e[x] = (frac16)((PLCG() & 1) ? mag : -mag);
                int r = PLCG() & 3;
                in[x] = r == 0 ? PLCG() % (2 * dmin + 2) : r == 1 ? 32767 - PLCG() % (2 * dmin + 2) : PLCG() & 0x7fff;
                if (in[x] < 0)
                    in[x] = 0;
                p[x] = (frac16)in[x];
            }
            dsp_minp_t o = m;
            int y = dsp_minpulse(&m, &d), cnt = 0, h = dmin >> 1;
            for (int x = 0; x < 3; x++) {
                int v = in[x] + o.e[x];
                int out;
                if (v < h)
                    out = 0;
                else if (v < dmin)
                    out = dmin;
                else if (v > 32767 - h)
                    out = 32767;
                else if (v > 32767 - dmin)
                    out = 32767 - dmin;
                else
                    out = v;
                cnt += out != v;
                bad += p[x] != out || m.e[x] != v - out;
            }
            bad += y != cnt;
        }
#undef PLCG
        dsp_minp_t m = {1000, {0, 0, 0}};
        double ic[3] = {0, 0, 0}, ip[3] = {0, 0, 0}, wc = 0, wp = 0;
        int illegal = 0, emax = 0;
        for (int n = 0; n < 100000; n++) {
            double th = 2 * M_PI * n / 2000.0;
            dsp_3ph_t d;
            frac16 *p = &d.a;
            for (int x = 0; x < 3; x++) {
                p[x] = (frac16)lrint(32767 * (0.5 + 0.49 * sin(th - x * 2.0943951023931957)));
                int q = p[x];
                ic[x] -= q;
                ip[x] += (q < 500 ? 0 : q < 1000 ? 1000 : q > 32267 ? 32767 : q > 31767 ? 31767 : q) - q;
                wp = fmax(wp, fabs(ip[x]));
            }
            dsp_minpulse(&m, &d);
            for (int x = 0; x < 3; x++) {
                ic[x] += p[x];
                emax = abs(m.e[x]) > emax ? abs(m.e[x]) : emax;
                wc = fmax(wc, fabs(ic[x]));
                illegal += p[x] != 0 && p[x] != 32767 && (p[x] < 1000 || p[x] > 31767);
            }
        }
        printf("%-14s %ld mismatches (300k random); sine with dmin 1000: running volt-second error within %.0f LSB "
               "periods with the carry, %.0f plain snapping, %d pulses below dmin\n", "minpulse", bad, wc, wp, illegal);
        if (bad || illegal || wc > 500 || wp < 5000 || emax > 500)
            fail = 1;
    }

    /* anf: random inputs and states against the definition; then a tone
     * 0.5 at 0.05 cycles per sample with +-0.03 noise from a = 0 (rho 0.95,
     * mu 2000): a must reach -2 cos w0 within 0.5 % by 20000 samples, track
     * a step to 0.08 within 4000 samples, and the tone fall below 1 %. */
    {
        long bad = 0;
        uint32_t s = 1212;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
#define S16(v) ((v) > 32767 ? 32767 : (v) < -32768 ? -32768 : (v))
        for (int k = 0; k < 300000; k++) {
            dsp_anf_t f = {(frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & ((k & 1) ? 0x7fff : 0xfff)),
                          (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), 0,
                          (frac32)((uint32_t)PLCG() << 16 | (uint32_t)(PLCG() & 0xffff))};
            if (k & 2)
                f.x1 >>= 4, f.x2 >>= 4, f.y1 >>= 4, f.y2 >>= 4;
            dsp_anf_t o = f;
            frac16 x = (frac16)PLCG();
            frac16 y = dsp_anf(&f, x);
            long long a = o.a >> 16, ra = (long long)floor(2.0 * o.rho * a / 65536);
            long long acc = ((long long)x + o.x2) * 65536 + 4 * a * o.x1 - 4 * ra * o.y1 - 2LL * o.rho2 * o.y2;
            long long yy = S16((long long)floor(acc / 65536.0));
            long long g = S16((long long)floor(((long long)o.x1 * 65536 - 2LL * o.rho * o.y1) / 65536.0));
            long long d = S16((long long)floor(2.0 * yy * g / 65536));
            long long A = (long long)o.a - 2LL * o.mu * d;
            A = A > INT32_MAX ? INT32_MAX : A < INT32_MIN ? INT32_MIN : A;
            bad += y != yy || f.a != A || f.x1 != x || f.x2 != o.x1 || f.y1 != yy || f.y2 != o.y1;
        }
#undef PLCG
#undef S16
        dsp_anf_t f = {31130, 29573, 2000, 0, 0, 0, 0, 0, 0};
        uint32_t s2 = 3;
        double ph = 0, fr = 0.05, e1 = 0, e2 = 0, yr = 0;
        for (int n = 0; n < 40000; n++) {
            if (n == 20000)
                fr = 0.08;
            s2 = s2 * 1103515245u + 12345u;
            ph += 2 * M_PI * fr;
            double x = 0.5 * sin(ph) + 0.03 * (((int)((s2 >> 16) % 2001) - 1000) / 1000.0);
            double y = dsp_anf(&f, (frac16)lrint(x * 32767)) / 32768.0;
            double ae = fabs((f.a >> 16) / 16384.0 + 2 * cos(2 * M_PI * fr)) / (2 * cos(2 * M_PI * fr));
            if (n == 19999)
                e1 = ae;
            if (n == 23999)
                e2 = ae;
            if (n >= 30000)
                yr += y * 0.5 * sin(ph) * 2;
        }
        yr = fabs(yr / 10000) / 0.25;
        printf("%-14s %ld mismatches (300k random); tone at 0.05 with noise: a within %.3f %% of -2 cos w0 after 20000 "
               "samples, %.3f %% 4000 after a step to 0.08; tone left in the output %.3f %%\n", "anf", bad, 100 * e1,
               100 * e2, 100 * yr);
        if (bad || e1 > 0.005 || e2 > 0.005 || yr > 0.01)
            fail = 1;
    }

    /* asin: every input against asin in double and against its
     * definition (dsp_atan2 of x and dsp_sqrt of 1 - x^2). */
    {
        long bad = 0;
        double worst = 0;
        for (long x = -32768; x <= 32767; x++) {
            frac16 y = dsp_asin((frac16)x);
            frac32 r = (frac32)(2147483647 - 2 * (int64_t)x * x);
            bad += y != dsp_atan2((frac16)x, dsp_sqrt(r));
            double e = fabs(y - asin(x / 32768.0) / M_PI * 32768);
            worst = e > worst ? e : worst;
        }
        printf("%-14s %ld mismatches; worst error %.2f LSB against asin (every input)\n", "asin", bad, worst);
        if (bad || worst > 1.2)
            fail = 1;
    }

    /* capmon: random inputs against the definition; then a DC link with
     * Ts / C = 0.002 and ESR 0.05 (trapezoidal charge), capacitor current
     * 0.3 sin(2 pi n / 20) + 0.2 random, +-2 LSB noise on v, bus at 0.6,
     * sh 3 (ESR 2^sh must stay below 1), mu 0.25: Ts / C and ESR after 20000 samples, then ESR doubles
     * (aging) and is tracked again. */
    {
        long bad = 0;
        uint32_t s = 14141;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 300; r++) {
            dsp_capmon_t c = {(frac32)((uint32_t)PLCG() << 16 | (uint32_t)PLCG()), (frac32)((uint32_t)PLCG() << 16 | (uint32_t)PLCG()),
                             (frac16)PLCG(), (frac16)PLCG(), (frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() & 15)};
            for (int n = 0; n < 1000; n++) {
                frac16 v = (frac16)PLCG(), ic = (frac16)PLCG();
                if (n & 1)
                    v = (frac16)(c.vp + (PLCG() & 0xff) - 128);
                long long a = c.a, b = c.b;
                long dd = (long)v - c.vp;
                dd = dd > 32767 ? 32767 : dd < -32768 ? -32768 : dd;
                long long d = (long long)dd << c.sh;
                d = d > 32767 ? 32767 : d < -32768 ? -32768 : d;
                long s1 = (long)floor(((double)ic + c.ip) / 2), s2 = (long)ic - c.ip;
                s2 = s2 > 32767 ? 32767 : s2 < -32768 ? -32768 : s2;
                long long ps = 2 * (long long)(int16_t)(a >> 16) * s1 + 2 * (long long)(int16_t)(b >> 16) * s2;
                ps = ps > INT32_MAX ? INT32_MAX : ps < INT32_MIN ? INT32_MIN : ps;
                long p = (long)floor(ps / 65536.0), e = (long)d - p;
                e = e > 32767 ? 32767 : e < -32768 ? -32768 : e;
                long g = (long)floor((2.0 * c.mu * e + 32768) / 65536);
                a += 2LL * g * s1, b += 2LL * g * s2;
                a = a > INT32_MAX ? INT32_MAX : a < INT32_MIN ? INT32_MIN : a;
                b = b > INT32_MAX ? INT32_MAX : b < INT32_MIN ? INT32_MIN : b;
                frac16 y = dsp_capmon(&c, v, ic);
                bad += y != e || c.a != a || c.b != b;
            }
        }
#undef PLCG
        dsp_capmon_t c = {0, 0, 0, 0, 8192, 3};
        double vc = 0.6, ip = 0, est[4];
        uint32_t ns = 99;
        for (int n = 0; n < 40000; n++) {
            double esr = n < 20000 ? 0.05 : 0.1;
            ns = ns * 1103515245u + 12345u;
            double ic = 0.3 * sin(2 * M_PI * n / 20) + 0.2 * ((int)(ns >> 16 & 0xffff) / 32768.0 - 1);
            vc += 0.002 * (ic + ip) / 2, ip = ic;
            ns = ns * 1103515245u + 12345u;
            double v = vc + esr * ic + (((int)(ns >> 16) % 5) - 2) / 32768.0;
            dsp_capmon(&c, FRAC16(v), FRAC16(ic));
            if (n == 19999 || n == 39999) {
                int k = n == 19999 ? 0 : 2;
                est[k] = (c.a >> 16) / 32768.0 / 8, est[k + 1] = (c.b >> 16) / 32768.0 / 8;
            }
        }
        printf("%-14s %ld mismatches (300 x 1000 random); DC link Ts/C 0.002, ESR 0.05: estimated %.5f and %.4f; ESR "
               "doubled: %.5f and %.4f\n", "capmon", bad, est[0], est[1], est[2], est[3]);
        if (bad || fabs(est[0] / 0.002 - 1) > 0.05 || fabs(est[1] / 0.05 - 1) > 0.05 || fabs(est[2] / 0.002 - 1) > 0.05 ||
            fabs(est[3] / 0.1 - 1) > 0.05)
            fail = 1;
    }

    /* hcc: random inputs against the definition; then a half bridge
     * into R-L with a 50 Hz back EMF, sampled at 200 kHz, iref 0.3 sin,
     * target 10 kHz (ntgt 200 per 20 ms window), k 32767 (the band moves d LSB per window), band 0.002 .. 0.2
     * starting at 0.02. Three plants: base (+-V / L = 0.01 per sample),
     * twice the inductance, 1.5 times the bus voltage, and the same with a fixed band. After 0.9 s the
     * switching frequency must be within 3 % of 10 kHz in each. */
    {
        long bad = 0;
        uint32_t s = 1990;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            int lo = PLCG() & 0x7fff, hi = PLCG() & 0x7fff;
            if (lo > hi) {
                int t = lo;
                lo = hi, hi = t;
            }
            dsp_hcc_t c = {(frac16)(PLCG() & 0x7fff), (frac16)lo, (frac16)hi, (frac16)PLCG(), (int16_t)(PLCG() % 40 + 1),
                          (int16_t)(PLCG() & 31), 0, (int16_t)(PLCG() & 31), (int16_t)(PLCG() & 1)};
            if (r & 1)
                c.hb &= 0x3ff;
            if ((r & 7) == 3)
                c.cnt = 32767, c.ntgt = (int16_t)PLCG();
            c.n = (int16_t)(PLCG() % c.nwin);
            for (int n = 0; n < 100; n++) {
                frac16 ir = (frac16)PLCG(), i = (frac16)((r & 2) ? PLCG() : ir + (PLCG() & 0x7ff) - 1024);
                double e = fmin(32767, fmax(-32768, (double)ir - i));
                int st = c.s, cnt = c.cnt, hb = c.hb, nn = c.n + 1;
                if (!st) {
                    if (e > hb)
                        st = 1, cnt = cnt < 32767 ? cnt + 1 : 32767;
                } else if (e < -hb)
                    st = 0;
                if (nn >= c.nwin) {
                    double d = fmin(32767, fmax(-32768, (double)cnt - c.ntgt));
                    double h = fmax(c.hmin * 65536.0, fmin(c.hmax * 65536.0, hb * 65536.0 + 2.0 * c.k * d));
                    hb = (int)floor(h / 65536), cnt = 0, nn = 0;
                }
                int y = dsp_hcc(&c, ir, i);
                bad += y != st || c.s != st || c.cnt != cnt || c.hb != hb || c.n != nn;
            }
        }
#undef PLCG
        double fsw[6], band[6], rip[6];
        for (int pl = 0; pl < 6; pl++) {
            double a = pl % 3 == 1 ? 0.005 : pl % 3 == 2 ? 0.015 : 0.01, i = 0, emax = 0;
            dsp_hcc_t c = {FRAC16(0.02), FRAC16(0.002), FRAC16(0.2), pl < 3 ? 32767 : 0, 4000, 200, 0, 0, 0};
            int on = 0;
            for (int n = 0; n < 200000; n++) {
                double t = n / 200000.0, ir = 0.3 * sin(2 * M_PI * 50 * t), bemf = 0.4 * sin(2 * M_PI * 50 * t + 0.2);
                int prev = c.s, sw = dsp_hcc(&c, FRAC16(ir), FRAC16(i));
                on += n >= 180000 && sw && !prev;
                if (n >= 180000)
                    emax = fmax(emax, fabs(ir - i));
                i += (sw ? a : -a) - a * bemf - 0.001 * i;   /* V = 1, e and R scaled to it */
            }
            fsw[pl] = on / 0.1, band[pl] = c.hb / 32768.0, rip[pl] = emax;
        }
        printf("%-14s %ld mismatches (300k random); half bridge at 200 kHz, target 10 kHz: %.0f / %.0f / %.0f Hz (base, 2 L, "
               "1.5 V) with bands %.4f / %.4f / %.4f, worst error %.3f / %.3f / %.3f; fixed band 0.02: %.0f / %.0f / %.0f Hz\n", "hcc", bad, fsw[0], fsw[1], fsw[2],
               band[0], band[1], band[2], rip[0], rip[1], rip[2], fsw[3], fsw[4], fsw[5]);
        if (bad || fabs(fsw[0] - 10000) > 300 || fabs(fsw[1] - 10000) > 300 || fabs(fsw[2] - 10000) > 300)
            fail = 1;
    }

    /* pi2: random inputs against the definition; then a first-order
     * plant (tau 50 samples) under kp 0.5 2^1, ki 0.04 2^1, limits +-0.95:
     * setpoint step 0 -> 0.5 and, at steady state, a 0.2 load step at the
     * plant input. Overshoot and the load-step IAE for b = 1, 0.6, 0.3. */
    {
        long bad = 0;
        uint32_t s = 2002;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            int lo = (int16_t)PLCG(), hi = (int16_t)PLCG();
            if (lo > hi) {
                int t = lo;
                lo = hi, hi = t;
            }
            dsp_pi2_t c = {(frac16)PLCG(), (frac16)PLCG(), (int16_t)(PLCG() & 3), (frac16)hi, (frac16)lo, (frac16)PLCG(),
                          (frac32)(((int64_t)lo * 65536 + (int64_t)(hi - lo) * 65536 * (PLCG() & 0xff) / 256))};
            for (int n = 0; n < 100; n++) {
                frac16 rr = (frac16)PLCG(), y = (frac16)((r & 2) ? PLCG() : rr + (PLCG() & 0x7ff) - 1024);
                if ((r & 7) == 5)
                    rr = y = -32768, c.b = -32768;
                double e = fmin(32767, fmax(-32768, (double)rr - y));
                double ep = fmin(32767, fmax(-32768, fmin(32767, floor((double)c.b * rr / 32768)) - y));
                double L = lo * 65536.0, H = hi * 65536.0;
                double ii = fmax(L, fmin(H, c.integ + 2.0 * c.ki * e * (1 << c.sh)));
                double u = floor(fmax(L, fmin(H, 2.0 * c.kp * ep * (1 << c.sh) + ii)) / 65536);
                int got = dsp_pi2(&c, rr, y);
                bad += got != u || c.integ != ii;
            }
        }
#undef PLCG
        static const frac16 bw[3] = {32767, FRAC16(0.6), FRAC16(0.3)};
        double os[3], iae[3];
        for (int k = 0; k < 3; k++) {
            dsp_pi2_t c = {FRAC16(0.5), FRAC16(0.04), 1, FRAC16(0.95), FRAC16(-0.95), bw[k], 0};
            double y = 0, mx = 0, ia = 0;
            for (int n = 0; n < 3000; n++) {
                double d = n >= 1500 ? 0.2 : 0;
                frac16 u = dsp_pi2(&c, FRAC16(0.5), FRAC16(y));
                y += (u / 32768.0 + d - y) / 50;
                if (n < 1500)
                    mx = fmax(mx, y);
                else
                    ia += fabs(0.5 - y);
            }
            os[k] = (mx - 0.5) / 0.5 * 100, iae[k] = ia;
        }
        printf("%-14s %ld mismatches (300k random); first-order plant: setpoint overshoot %.1f / %.1f / %.1f %% for b = 1 / 0.6 / "
               "0.3, load-step IAE %.2f / %.2f / %.2f\n", "pi2", bad, os[0], os[1], os[2], iae[0], iae[1], iae[2]);
        if (bad || os[2] > 0.5 * os[0] || fabs(iae[1] - iae[0]) > 0.02 * iae[0] || fabs(iae[2] - iae[0]) > 0.02 * iae[0])
            fail = 1;
    }

    /* pibc: random inputs against the definition; then windup: a
     * first-order plant (gain 2, tau 50), output limits +-0.25, kp 0.5 2^1, ki
     * 0.04 2^1; the set point asks for 0.9 (unreachable) for 1000 calls,
     * then 0.3: calls until y stays within 0.006 of 0.3, and the worst
     * undershoot, for kb 0 (no anti-windup), kb 0.5 (back-calculation) and
     * dsp_pi's clamped integrator. Also a reachable step (0.45) that
     * saturates on the way up (kp 0.2, ki 0.02): overshoot and settling.
     * Back-calculation is no better than clamping when the proportional
     * part alone exceeds the limit (the integrator settles at u - kp e). */
    {
        long bad = 0;
        uint32_t s = 9393;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            int lo = (int16_t)PLCG(), hi = (int16_t)PLCG();
            if (lo > hi) {
                int t = lo;
                lo = hi, hi = t;
            }
            dsp_pibc_t c = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (int16_t)(PLCG() & 3), (frac16)hi, (frac16)lo,
                           (frac32)((uint32_t)PLCG() << 16 | PLCG())};
            for (int n = 0; n < 100; n++) {
                frac16 e = (frac16)PLCG();
                if ((n & 15) == 9)
                    e = -32768, c.kp = c.ki = c.kb = -32768;
                double v = 2.0 * c.kp * e * (1 << c.sh) + c.integ, H = hi * 65536.0, L = lo * 65536.0, x, u;
                if (H - v < 0)
                    u = hi, x = H - v;
                else if (L - v > 0)
                    u = lo, x = L - v;
                else
                    u = floor(v / 65536), x = 0;
                x = floor(fmin(2147483647.0, fmax(-2147483648.0, x)) / 65536);
                double ni = fmin(2147483647.0, fmax(-2147483648.0, c.integ + 2.0 * c.kb * x + 2.0 * c.ki * e * (1 << c.sh)));
                int y = dsp_pibc(&c, e);
                bad += y != u || c.integ != ni;
            }
        }
#undef PLCG
        double rec[3], und[3], os[3], st[3];
        for (int k = 0; k < 3; k++) {
            /* a reachable step that saturates on the way up: overshoot */
            dsp_pibc_t c = {FRAC16(0.2), FRAC16(0.02), k == 1 ? FRAC16(0.3) : 0, 1, FRAC16(0.25), FRAC16(-0.25), 0};
            dsp_pi_t pc = {FRAC16(0.2), FRAC16(0.02), 1, FRAC16(0.25), FRAC16(-0.25), 0, 0};
            double y = 0, mx = 0;
            int last = 0;
            for (int n = 0; n < 4000; n++) {
                frac16 e = FRAC16(0.45 - y);
                frac16 u = k == 2 ? dsp_pi(&pc, e) : dsp_pibc(&c, e);
                y += (2 * u / 32768.0 - y) / 50;
                mx = fmax(mx, y);
                if (fabs(y - 0.45) > 0.009)
                    last = n;
            }
            os[k] = (mx - 0.45) / 0.45 * 100, st[k] = last;
        }
        for (int k = 0; k < 3; k++) {
            dsp_pibc_t c = {FRAC16(0.5), FRAC16(0.04), k == 1 ? FRAC16(0.5) : 0, 1, FRAC16(0.25), FRAC16(-0.25), 0};
            dsp_pi_t pc = {FRAC16(0.5), FRAC16(0.04), 1, FRAC16(0.25), FRAC16(-0.25), 0, 0};
            double y = 0, mn = 1;
            int last = -1;
            for (int n = 0; n < 6000; n++) {
                double r = n < 1000 ? 0.9 : 0.3;
                frac16 e = FRAC16(r - y);
                frac16 u = k == 2 ? dsp_pi(&pc, e) : dsp_pibc(&c, e);
                y += (2 * u / 32768.0 - y) / 50;
                if (n >= 1000) {
                    mn = fmin(mn, y);
                    if (fabs(y - 0.3) > 0.006)
                        last = n;
                }
            }
            rec[k] = last - 1000, und[k] = 0.3 - mn;
        }
        printf("%-14s %ld mismatches (300k random); step saturating on the way up: overshoot %.1f / %.1f / %.1f %%, settled "
               "after %.0f / %.0f / %.0f calls; after 1000 calls of an unreachable set point: settled after %.0f / %.0f / %.0f "
               "calls, undershoot %.3f / %.3f / %.3f (no anti-windup / back-calculation / dsp_pi clamping)\n", "pibc", bad, os[0],
               os[1], os[2], st[0], st[1], st[2], rec[0], rec[1], rec[2], und[0], und[1], und[2]);
        if (bad || os[1] > 0.5 * os[0] || rec[1] > rec[0])
            fail = 1;
    }

    /* LUT: exact against the integer definition for random tables, and a
     * sine table interpolated against sin() */
    {
        static frac16 t[(1 << 8) + 1];
        long bad = 0;
        for (int n = 0; n <= 8; n++) {
            for (int j = 0; j <= (1 << n); j++)
                t[j] = (frac16)(j & 1 ? (rand() & 1 ? 32767 : -32768) : rand() % 65536 - 32768);
            for (int x = -32768; x < 32768; x += 3) {
                unsigned u = (unsigned)(x + 32768), i = u >> (16 - n), f = (u << n) & 0xffff;
                long long ex = t[i] + (((long long)(t[i + 1] - t[i]) * f) >> 16);
                if (dsp_lut1d(t, (frac16)x, (int16_t)n) != ex)
                    bad++;
            }
        }
        for (int j = 0; j <= 256; j++)
            t[j] = FRAC16(0.9 * sin(M_PI * (j / 128.0 - 1)));
        double w = 0;
        for (int x = -32768; x < 32768; x++)
            w = fmax(w, fabs(q(dsp_lut1d(t, (frac16)x, 8)) - 0.9 * sin(M_PI * q(x))) * 32768);
        printf("%-14s %ld mismatches against the definition; 257-point sine within %.2f LSB\n", "lut1d", bad, w);
        if (bad || w > 6)
            fail = 1;
    }

    /* dsogi: an unbalanced three-phase grid in alpha-beta, 0.6 positive and
     * 0.2 negative sequence (plus 0.1 of 5th harmonic, negative sequence,
     * in a second run), at w = 328 (50.05 Hz at 10 kHz); after 3 cycles pos
     * and neg against the true sequences one sample ahead. Plus random
     * states against the definition. */
    {
        double wp[2] = {0, 0}, wn[2] = {0, 0};
        for (int h5 = 0; h5 < 2; h5++) {
            dsp_dsogi_t d = {23170, 328, 0, 0, 0, 0, {0, 0}, {0, 0}, {0, 0}, {0, 0}};
            double dw = 328 * M_PI / 32768;
            for (int n = 0; n < 2000; n++) {
                double th = dw * n;
                double va = 0.6 * cos(th) + 0.2 * cos(-th + 0.5) + 0.1 * h5 * cos(-5 * th);
                double vb = 0.6 * sin(th) + 0.2 * sin(-th + 0.5) + 0.1 * h5 * sin(-5 * th);
                dsp_dsogi(&d, (frac16)lrint(va * 32768), (frac16)lrint(vb * 32768));
                if (n >= 600) {
                    double t1 = th + dw;
                    wp[h5] = fmax(wp[h5], fmax(fabs(d.pos.alpha - 0.6 * cos(t1) * 32768), fabs(d.pos.beta - 0.6 * sin(t1) * 32768)));
                    wn[h5] = fmax(wn[h5], fmax(fabs(d.neg.alpha - 0.2 * cos(-t1 + 0.5) * 32768),
                                               fabs(d.neg.beta - 0.2 * sin(-t1 + 0.5) * 32768)));
                }
            }
        }
        uint32_t s = 5150;
        long bad = 0;
#define GLCG() (s = s * 1103515245u + 12345u, (int16_t)(s >> 16))
#define GL32() ((int32_t)((uint32_t)GLCG() << 16 | (uint16_t)GLCG()))
        for (long k = 0; k < 100000; k++) {
            dsp_dsogi_t d = {GLCG(), GLCG(), GL32(), GL32(), GL32(), GL32(), {0, 0}, {0, 0}, {0, 0}, {0, 0}};
            frac16 a = GLCG(), b = GLCG();
            if ((k & 63) == 1)
                d.k = d.w = a = b = -32768, d.al_a = d.be_b = INT32_MAX;
            double wt = fmax(-32768, fmin(32767, floor(d.w * 25736.0 / 8192)));
            double f[2], q[2], al[2], be[2];
            frac32 st[4] = {d.al_a, d.be_a, d.al_b, d.be_b};
            frac16 v[2] = {a, b};
            for (int c = 0; c < 2; c++) {
                double A = st[2 * c], B = st[2 * c + 1];
                double dd = fmax(-32768, fmin(32767, v[c] - floor(A / 65536)));
                double e = fmax(-32768, fmin(32767, floor(4.0 * d.k * dd / 65536) - floor(B / 65536)));
                A = fmax(-2147483648.0, fmin(2147483647.0, A + 2 * wt * e));
                double B1 = fmax(-2147483648.0, fmin(2147483647.0, B + 2 * wt * floor(A / 65536)));
                f[c] = floor(A / 65536);
                q[c] = floor((B + B1) / 131072);
                al[c] = A;
                be[c] = B1;
            }
            dsp_dsogi(&d, a, b);
            bad += d.al_a != al[0] || d.be_a != be[0] || d.al_b != al[1] || d.be_b != be[1]
                || d.f.alpha != f[0] || d.f.beta != f[1] || d.q.alpha != q[0] || d.q.beta != q[1]
                || d.pos.alpha != floor((f[0] - q[1]) / 2) || d.pos.beta != floor((q[0] + f[1]) / 2)
                || d.neg.alpha != floor((f[0] + q[1]) / 2) || d.neg.beta != floor((f[1] - q[0]) / 2);
        }
#undef GL32
#undef GLCG
        printf("%-14s %ld mismatches (100k random); unbalanced grid 0.6 / 0.2: pos within %.1f LSB, neg within "
               "%.1f LSB; with 10 %% 5th harmonic: %.1f, %.1f LSB\n", "dsogi", bad, wp[0], wn[0], wp[1], wn[1]);
        if (bad || wp[0] > 40 || wn[0] > 40)
            fail = 1;
    }

    /* rc: random buffers and states against the definition; then a
     * voltage loop (plant y' = 0.8 y + 0.2 u, P gain 1, N = 200 samples
     * per period) with a 0.6 sine reference and a disturbance of 5th, 7th
     * and 11th harmonics (0.1 each): with the repetitive controller added
     * (qg 1, kr 0.6, lead 2) the RMS error after 100 periods must drop
     * below 1/40 of the P-only error (the Q filter leaves a little of the
     * 11th). */
    {
        long bad = 0;
        uint32_t s = 6150;
        static frac16 buf[64], ref[64];
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 100000; k++) {
            dsp_rc_t r;
            r.len = 3 + PLCG() % 62;
            r.m = PLCG() % (r.len - 1);
            r.qg = (frac16)PLCG();
            r.kr = (frac16)PLCG();
            r.k = PLCG() % r.len;
            for (int j = 0; j < r.len; j++)
                buf[j] = ref[j] = (frac16)PLCG();
            frac16 e = (frac16)PLCG();
            int k0 = r.k, n = r.len;
            frac16 u = dsp_rc(&r, buf, e);
            double f = floor((ref[k0] + 2.0 * ref[(k0 + 1) % n] + ref[(k0 + 2) % n]) / 4);
            double w = floor(fmax(fmin(2.0 * r.qg * f + 2.0 * r.kr * e, 2147483647.0), -2147483648.0) / 65536);
            frac16 ue = ref[(k0 + 1 + r.m) % n];
            ref[k0] = (frac16)w;
            bad += u != ue || r.u != ue || r.k != (k0 + 1) % n || memcmp(buf, ref, sizeof buf) != 0;
        }
#undef PLCG
        double rms[2];
        for (int run = 0; run < 2; run++) {
            static frac16 b[201];
            memset(b, 0, sizeof b);
            dsp_rc_t r = {201, 2, 32767, 19661, 0, 0};
            double y = 0, se = 0;
            for (int n = 0; n < 200 * 120; n++) {
                double ph = 2 * M_PI * (n % 200) / 200;
                double rf = 0.6 * sin(ph);
                double d = 0.1 * (sin(5 * ph) + sin(7 * ph + 1) + sin(11 * ph + 2));
                double e = rf - y;
                frac16 eq = (frac16)lround(e * 32768);
                double u = e + (run ? q(dsp_rc(&r, b, eq)) : 0);
                y = 0.8 * y + 0.2 * u + 0.2 * d;
                if (n >= 200 * 100)
                    se += e * e;
            }
            rms[run] = sqrt(se / (200 * 20));
        }
        printf("%-14s %ld mismatches (100k random); 5th/7th/11th harmonic disturbance: RMS error "
               "%.4f with P only, %.5f with the repetitive controller (%.0fx lower)\n", "rc", bad,
               rms[0], rms[1], rms[0] / rms[1]);
        if (bad || rms[1] * 40 > rms[0])
            fail = 1;
    }

    /* zcd: a 0.5 amplitude sine sampled at 10 kHz, f in units of 100 Hz
     * (k = 16 fs 2^15 / 100). 50.3 Hz (198.8 samples): f within the 1/16-sample bound; with
     * noise (0.02, which moves each crossing by up to 0.6 samples): one
     * crossing per cycle; a 49 -> 51 Hz ramp at 2 Hz/s: mean rocof against
     * 0.04 Hz per cycle; then no signal (0, one last crossing): f drops to
     * 0 once c saturates, 2047 samples later. */
    {
        uint32_t s = 99;
#define ZRND() (s = s * 1103515245u + 12345u, (double)((s >> 16) & 0x7fff) / 32768 - 0.5)
        dsp_zcd_t z = {52428800u, FRAC16(0.03), 0, 0, 32767, 0, 0, 0};
        double ph = 0.3, wf = 0, rsum = 0;
        int cross = 0, ncyc = 0, rn = 0;
        for (int k = 0; k < 40000; k++) {
            double fr = k < 20000 ? 50.3 : 49 + 2.0 * (k - 20000) / 10000;     /* Hz */
            ph += 2 * M_PI * fr / 10000;
            double x = 0.5 * sin(ph) + (k >= 10000 && k < 20000 ? 0.02 * ZRND() : 0);
            int c = dsp_zcd(&z, (frac16)lrint(x * 32768));
            if (c && k > 300 && k < 10000)
                wf = fmax(wf, fabs(z.f - 50.3 / 100.0 * 32768));
            if (c && k >= 10000 && k < 20000)
                cross++;
            if (c && k > 21000 && k < 39000)
                rsum += z.rocof, rn++;
        }
        ncyc = cross;
        int timeout = 0;
        for (int k = 0; k < 2100; k++) {
            dsp_zcd(&z, 0);
            if (z.f == 0 && !timeout)
                timeout = k + 1;
        }
        double rm = rsum / rn, rex = 2.0 * 0.02 / 100 * 32768;   /* 2 Hz/s over one 50 Hz cycle */
        printf("%-14s f within %.1f LSB of 50.3 Hz (bound 5.1: 1/16 sample); %d crossings in 50 noisy "
               "cycles (noise 0.02, hyst 0.03); mean rocof %.2f LSB/cycle on a 2 Hz/s ramp (%.2f); "
               "f = 0 after %d samples without signal\n", "zcd", wf, ncyc, rm, rex, timeout);
#undef ZRND
        if (ncyc != 50 || wf > 5.2 || fabs(rm - rex) > 0.5 || timeout > 2050 || timeout < 2040)
            fail = 1;
    }

    /* LUT2D: against exact bilinear interpolation of the table in double
     * (random full-range tables, several sizes; the floor in each of the
     * three steps), and a 33 x 17 map of a smooth function against it */
    {
        static frac16 t[33 * 17];
        static const int16_t sz[4][2] = {{0, 0}, {5, 4}, {2, 6}, {4, 1}};
        uint32_t g = 99;
#define R16() (g = g * 1664525u + 1013904223u, (int16_t)(g >> 16))
        double wb = 0, wf = 0;
        for (int s = 0; s < 4; s++) {
            int nx = sz[s][0], ny = sz[s][1], w = (1 << nx) + 1;
            for (int j = 0; j < w * ((1 << ny) + 1); j++)
                t[j] = R16();
            dsp_lut2d_t l = {t, (int16_t)nx, (int16_t)ny};
            for (int k = 0; k < 200000; k++) {
                frac16 x = R16(), y = R16();
                unsigned ux = (unsigned)(x + 32768), uy = (unsigned)(y + 32768);
                double gx = ux / 65536.0 * (1 << nx), gy = uy / 65536.0 * (1 << ny);
                int ix = (int)gx, iy = (int)gy;
                double fx = gx - ix, fy = gy - iy;
                const frac16 *p = t + iy * w + ix;
                double r0 = p[0] + (p[1] - p[0]) * fx, r1 = p[w] + (p[w + 1] - p[w]) * fx;
                wb = fmax(wb, fabs(dsp_lut2d(&l, x, y) - (r0 + (r1 - r0) * fy)));
            }
        }
        for (int j = 0; j <= 16; j++)
            for (int i = 0; i <= 32; i++)
                t[j * 33 + i] = FRAC16(0.8 * sin(M_PI * (i / 16.0 - 1) / 2) * cos(M_PI * (j / 8.0 - 1) / 2));
        dsp_lut2d_t l = {t, 5, 4};
        for (int k = 0; k < 200000; k++) {
            frac16 x = R16(), y = R16();
            wf = fmax(wf, fabs(q(dsp_lut2d(&l, x, y)) - 0.8 * sin(M_PI * q(x) / 2) * cos(M_PI * q(y) / 2)) * 32768);
        }
#undef R16
        /* the map's own interpolation error, h^2 / 8 |f''| per axis: 31 + 126 LSB */
        printf("%-14s within %.3f LSB of bilinear interpolation in double (random full-range tables, "
               "4 sizes); 33 x 17 map of sin x cos y within %.1f LSB (grid error bound 158)\n", "lut2d",
               wb, wf);
        if (wb >= 2 || wf > 160)
            fail = 1;
    }

    /* integrator: a constant input ramps by k x per sample; a sine gives
     * -cos / w; a speed integrates into a wrapping angle */
    {
        dsp_integ_t g = {0, 0, FRAC16(0.01)};
        double w = 0, wv = 0.02 * M_PI, ref = 0, xp = 0;
        for (int k = 1; k <= 20000; k++) {
            frac16 xq = FRAC16(0.5 * sin(wv * k));
            frac16 y = dsp_integ(&g, xq);
            ref += q(g.k) * (q(xq) + xp) / 2;                  /* same quantized k and x */
            xp = q(xq);
            w = fmax(w, fabs(q(y) - ref) * 32768);
        }
        dsp_integ_t a = {0, 0, 32767};
        for (int k = 0; k < 1000; k++)
            dsp_integ(&a, 1000);
        /* 1000 * 32767 * 2 per sample minus the first half step: wraps */
        long long ex = ((long long)1000 * 32767 * 2 * 1000 - 1000LL * 32767) & 0xffffffffLL;
        int ok = (uint32_t)a.acc == (uint32_t)ex;
        printf("%-14s sine within %.2f LSB of the trapezoid in double; angle wrap %s\n", "integ", w, ok ? "ok" : "WRONG");
        if (w > 2 || !ok)
            fail = 1;
    }

    /* moving average: against the exact floor of the window mean */
    {
        for (int sh = 0; sh <= 15; sh += 5) {
            static frac16 buf[1 << 15], hist[1 << 15];
            memset(buf, 0, sizeof buf);
            memset(hist, 0, sizeof hist);
            dsp_mavg_t f = {0, buf, (int16_t)sh, 0};
            long bad = 0;
            int n = 1 << sh;
            for (int k = 0; k < 3 * n + 5000; k++) {
                frac16 x = (frac16)(k & 1 ? 32767 - rand() % 9 : rand() % 65536 - 32768);
                hist[k % n] = x;
                long long s = 0;
                if (k < 5000 || k % 97 == 0) {
                    for (int j = 0; j < n; j++)
                        s += hist[j];
                    frac16 y = dsp_mavg(&f, x);
                    if (y != (frac16)(s >> sh))      /* arithmetic shift = floor */
                        bad++;
                } else {
                    dsp_mavg(&f, x);
                }
            }
            if (bad) {
                printf("mavg sh %d: %ld mismatches\n", sh, bad);
                fail = 1;
            }
        }
        printf("%-14s exact (floor of the window mean), sh 0..15\n", "mavg");
    }
    /* median: random window lengths (1 .. 31, even ones too), inputs
     * with long runs of equal values and the extremes, against a sort of
     * the window each sample (srt must equal it); then a 0.5 sine with
     * full-scale spikes (single ones every 37 samples, a pair every 101:
     * at most two in a window), n 5: no spike gets through (output
     * within 0.04 of the sine two samples back, the slope over the
     * ranks two spikes shift the pick by). */
    {
        long bad = 0;
        uint32_t s = 9917;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 400; r++) {
            int16_t n = (int16_t)(1 + PLCG() % 31), buf[31], srt[31], ref[31];
            int16_t v0 = (int16_t)PLCG();
            for (int k = 0; k < n; k++)
                buf[k] = srt[k] = v0;
            dsp_median_t m = {buf, srt, n, (int16_t)(PLCG() % n)};
            for (int k = 0; k < 800; k++) {
                int q = PLCG();
                frac16 x = (r & 3) == 1 ? (frac16)(q % 5 - 2) : (q & 31) == 3 ? -32768 : (q & 31) == 4 ? 32767
                                                                                         : (frac16)PLCG();
                int y = dsp_median(&m, x);
                memcpy(ref, buf, n * sizeof ref[0]);
                qsort(ref, n, sizeof ref[0], cmp_i16);
                bad += y != ref[n >> 1] || memcmp(ref, srt, n * sizeof ref[0]) != 0;
            }
        }
#undef PLCG
        int16_t buf[5], srt[5];
        for (int k = 0; k < 5; k++)
            buf[k] = srt[k] = 0;
        dsp_median_t m = {buf, srt, 5, 0};
        double worst = 0;
        for (int k = 0; k < 20000; k++) {
            double v = 0.5 * sin(2 * M_PI * k / 200);
            frac16 x = k % 37 == 0 || k % 101 < 2 ? (k & 1 ? 32767 : -32768) : FRAC16(v);
            int y = dsp_median(&m, x);
            if (k > 10)
                worst = fmax(worst, fabs(y / 32768.0 - 0.5 * sin(2 * M_PI * (k - 2) / 200)));
        }
        printf("%-14s %ld mismatches (320k random, n 1 .. 31); sine with full-scale spikes and spike pairs, n 5: "
               "worst error "
               "%.4f\n", "median", bad, worst);
        if (bad || worst > 0.04)
            fail = 1;
    }
    printf("%s\n", fail ? "FAIL" : "ok");
    return fail;
}
