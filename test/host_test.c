/* Host test: every function against a double-precision reference on
 * random and edge-case inputs; prints the worst error in LSB (Q15) and
 * fails if a function exceeds its bound. Build: make host-test */
#define _DEFAULT_SOURCE
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "mclib.h"

static double q(int v) { return v / 32768.0; }
static int fail;

static void report(const char *name, double worst, double bound)
{
    printf("%-14s worst error %6.2f LSB (bound %.1f)  %s\n", name, worst, bound,
           worst <= bound ? "ok" : "FAIL");
    if (worst > bound)
        fail = 1;
}

static double sat(double v)
{
    return v > 32767.0 / 32768 ? 32767.0 / 32768 : v < -1 ? -1 : v;
}

static double err(int got, double want)
{
    return fabs(q(got) - sat(want)) * 32768;
}

static frac16 rnd16(void)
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

    w = 0;
    for (int i = 0; i < N; i++) {
        mc_3ph_t x = {rnd16(), rnd16(), 0};
        mc_2ph_t y;
        mc_clarke(&x, &y);
        w = fmax(w, err(y.alpha, q(x.a)));
        w = fmax(w, err(y.beta, (q(x.a) + 2 * q(x.b)) / sqrt(3)));
    }
    report("clarke", w, 2.0);              /* truncation + 1/sqrt3 rounding times up to 3 */

    w = 0;
    for (int i = 0; i < N; i++) {
        mc_2ph_t x = {rnd16(), rnd16()};
        mc_3ph_t y;
        mc_clarke_inv(&x, &y);
        w = fmax(w, err(y.a, q(x.alpha)));
        w = fmax(w, err(y.b, -q(x.alpha) / 2 + q(x.beta) * sqrt(3) / 2));
        w = fmax(w, err(y.c, -q(x.alpha) / 2 - q(x.beta) * sqrt(3) / 2));
    }
    report("clarke_inv", w, 1.5);

    double wp = 0, wi = 0;
    for (int i = 0; i < N; i++) {
        double th = (rand() / (double)RAND_MAX) * 2 * M_PI;
        mc_sincos_t sc = {FRAC16(sin(th)), FRAC16(cos(th))};
        mc_2ph_t x = {rnd16(), rnd16()};
        mc_dq_t y;
        mc_park(&x, &sc, &y);
        wp = fmax(wp, err(y.d, q(x.alpha) * q(sc.cos) + q(x.beta) * q(sc.sin)));
        wp = fmax(wp, err(y.q, -q(x.alpha) * q(sc.sin) + q(x.beta) * q(sc.cos)));
        mc_dq_t d = {x.alpha, x.beta};
        mc_2ph_t z;
        mc_park_inv(&d, &sc, &z);
        wi = fmax(wi, err(z.alpha, q(d.d) * q(sc.cos) - q(d.q) * q(sc.sin)));
        wi = fmax(wi, err(z.beta, q(d.d) * q(sc.sin) + q(d.q) * q(sc.cos)));
    }
    report("park", wp, 1.0);
    report("park_inv", wi, 1.0);

    w = 0;
    for (int a = -32768; a < 32768; a++) {
        mc_sincos_t sc;
        mc_sincos((frac16)a, &sc);
        w = fmax(w, err(sc.sin, sin(M_PI * q(a))));
        w = fmax(w, err(sc.cos, cos(M_PI * q(a))));
    }
    report("sincos (all)", w, 3.5);

    w = 0;
    for (int i = 0; i < N; i++) {
        /* inside the hexagon's inscribed circle (radius 1) */
        double r = sqrt(rand() / (double)RAND_MAX) * 0.999, th = rand() / (double)RAND_MAX * 2 * M_PI;
        mc_2ph_t x = {FRAC16(r * cos(th)), FRAC16(r * sin(th))};
        mc_3ph_t d;
        mc_svm(&x, &d);
        double va = q(x.alpha), vb = -q(x.alpha) / 2 + q(x.beta) * sqrt(3) / 2,
               vc = -q(x.alpha) / 2 - q(x.beta) * sqrt(3) / 2;
        double off = (fmax(va, fmax(vb, vc)) + fmin(va, fmin(vb, vc))) / 2;
        w = fmax(w, err(d.a, 0.5 + (va - off) / sqrt(3)));
        w = fmax(w, err(d.b, 0.5 + (vb - off) / sqrt(3)));
        w = fmax(w, err(d.c, 0.5 + (vc - off) / sqrt(3)));
        /* line-to-line voltages must be reproduced: (da - db) sqrt3 = va - vb */
    }
    report("svm", w, 2.0);

    /* PI: closed loop on a first-order plant must settle on the setpoint,
     * and the output and integrator must stay within the limits. */
    {
        mc_pi_t p = {FRAC16(0.5), FRAC16(0.05), 1, FRAC16(0.8), FRAC16(-0.8), 0, 0};
        double y = 0, ok = 1, maxu = 0;
        for (int k = 0; k < 2000; k++) {
            frac16 e = FRAC16(0.3 - y);
            frac16 u = mc_pi(&p, e);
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
        mc_pi_t s = {FRAC16(0.9), FRAC16(0.9), 4, FRAC16(0.5), FRAC16(-0.5), 0, 0};
        frac16 u = 0;
        for (int k = 0; k < 100; k++)
            u = mc_pi(&s, 32767);
        printf("%-14s saturates at %d (upper %d), integrator %ld (upper << 16 = %ld)\n", "pi limit",
               u, s.upper, (long)s.integ, (long)s.upper << 16);
        if (u != s.upper || s.integ != (frac32)s.upper << 16)
            fail = 1;
    }

    /* IIR1 as a low-pass: step response reaches the DC gain. */
    {
        double a = 0.9;                         /* y = (1-a)/2 (x + x1) + a y1, DC gain 1 */
        mc_iir1_t f = {(frac16)((1 - a) / 2 * 16384), (frac16)((1 - a) / 2 * 16384),
                       (frac16)(a * 16384), 0, 0};
        frac16 y = 0;
        double yd = 0, x1 = 0, we = 0;
        for (int k = 0; k < 400; k++) {
            y = mc_iir1(&f, FRAC16(0.5));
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
        mc_ramp_t r = {0, 1000, 250};
        int steps = 0;
        while (r.state != 30000 && steps < 1000) {
            frac16 prev = r.state;
            mc_ramp(&r, 30000);
            if (r.state > 30000 || r.state - prev > 1000)
                fail = 1;
            steps++;
        }
        int down = 0;
        while (r.state != -32768 && down < 1000) {
            mc_ramp(&r, -32768);
            down++;
        }
        printf("%-14s 0 -> 30000 in %d steps (30 expected), 30000 -> -32768 in %d (252 expected)\n",
               "ramp", steps, down);
        if (steps != 30 || down != 252)
            fail = 1;
    }

    /* EMA: against the same recursion in double, and its step response. */
    {
        mc_ema_t f = {0, 4};
        double a = 0, we = 0;
        for (int k = 0; k < 2000; k++) {
            frac16 x = (frac16)((k / 300) % 2 ? 20000 : -12000) + (frac16)(rand() % 2001 - 1000);
            frac16 y = mc_ema(&f, x);
            a += (q(x) - a) / 16;
            we = fmax(we, fabs(q(y) - a) * 32768);
        }
        printf("%-14s sh 4: worst deviation from double %.2f LSB\n", "ema", we);
        if (we > 2.0)
            fail = 1;
    }
    printf("%s\n", fail ? "FAIL" : "ok");
    return fail;
}
