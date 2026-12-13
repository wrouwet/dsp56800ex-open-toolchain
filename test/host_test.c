/* Host test: every function against a double-precision reference on
 * random and edge-case inputs; prints the worst error in LSB (Q15) and
 * fails if a function exceeds its bound. Build: make host-test */
#define _DEFAULT_SOURCE
#include <complex.h>
#include <math.h>
#include <string.h>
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

    /* DPWM and sine PWM: against the same offsets in double; the clamped
     * phase must sit at exactly 0 or 32767 */
    {
        const char *names[] = {"dpwm_min", "dpwm_max", "dpwm_60", "spwm"};
        for (int16_t m = 0; m < 4; m++) {
            double wd = 0;
            int clampbad = 0;
            for (int i = 0; i < N; i++) {
                double r = sqrt(rand() / (double)RAND_MAX) * (m == MC_SPWM ? 0.865 : 0.999);
                double th = rand() / (double)RAND_MAX * 2 * M_PI;
                mc_2ph_t x = {FRAC16(r * cos(th)), FRAC16(r * sin(th))};
                mc_3ph_t d;
                mc_svm_dpwm(&x, m, &d);
                double va = q(x.alpha), vb = -q(x.alpha) / 2 + q(x.beta) * sqrt(3) / 2,
                       vc = -q(x.alpha) / 2 - q(x.beta) * sqrt(3) / 2;
                double mx = fmax(va, fmax(vb, vc)), mn = fmin(va, fmin(vb, vc));
                int top = m == MC_DPWM_MAX || (m == MC_DPWM_60 && mx + mn >= 0);
                if (m == MC_DPWM_60 && fabs(mx + mn) < 4 / 32768.0)
                    top = d.a == 32767 || d.b == 32767 || d.c == 32767;   /* tie: either clamp */
                double off = m == MC_SPWM ? 0 : top ? mx - sqrt(3) / 2 : mn + sqrt(3) / 2;
                wd = fmax(wd, err(d.a, fmin(fmax(0.5 + (va - off) / sqrt(3), 0), 32767 / 32768.0)));
                wd = fmax(wd, err(d.b, fmin(fmax(0.5 + (vb - off) / sqrt(3), 0), 32767 / 32768.0)));
                wd = fmax(wd, err(d.c, fmin(fmax(0.5 + (vc - off) / sqrt(3), 0), 32767 / 32768.0)));
                frac16 dm = d.a, dn = d.a;
                if (d.b > dm) dm = d.b;
                if (d.c > dm) dm = d.c;
                if (d.b < dn) dn = d.b;
                if (d.c < dn) dn = d.c;
                if (m != MC_SPWM && !(top ? dm == 32767 : dn == 0))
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
            mc_2ph_t x = {FRAC16(r * cos(th)), FRAC16(r * sin(th))};
            mc_3ph_t d;
            frac16 gn = mc_svm_ovm(&x, &d);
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

    /* Phase voltages: against (2da - db - dc)/3 udc, (db - dc)/sqrt3 udc in
     * double for random duties and bus voltages; and the round trip
     * through mc_svm_ovm (inside the hexagon, udc = 1) gives alpha-beta back. */
    {
        uint32_t g = 31337;
#define R16() (g = g * 1664525u + 1013904223u, (int16_t)(g >> 16))
        double w = 0, wr = 0;
        for (int k = 0; k < 300000; k++) {
            mc_3ph_t d = {(frac16)(R16() & 0x7fff), (frac16)(R16() & 0x7fff), (frac16)(R16() & 0x7fff)};
            frac16 udc = R16();
            mc_2ph_t o;
            mc_phvolt(&d, udc, &o);
            double ea = (2.0 * d.a - d.b - d.c) / 3 * udc / 32768, eb = (d.b - d.c) / sqrt(3) * udc / 32768;
            w = fmax(w, fmax(fabs(o.alpha - ea), fabs(o.beta - eb)));
            mc_2ph_t x = {(frac16)(R16() / 2), (frac16)(R16() / 2)}, y;
            if (mc_svm_ovm(&x, &d) == 32767) {
                mc_phvolt(&d, 32767, &y);
                wr = fmax(wr, fmax(abs(y.alpha - x.alpha), abs(y.beta - x.beta)));
            }
        }
#undef R16
        printf("%-14s within %.2f LSB of the formula in double; svm_ovm round trip within %.0f LSB\n",
               "phvolt", w, wr);
        if (w > 3 || wr > 4)        /* coefficient rounding ~1 LSB, two floors */
            fail = 1;
    }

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

    /* PR: the resonant part rings at acos(1 - wt^2 / 2) per sample
     * without growing or decaying much; in closed loop with a first-order
     * plant it tracks a sinusoid with no steady-state error, also after
     * the frequency (wt) changes from 50 to 60 Hz. */
    {
        mc_pr_t r = {0, 0, 0, 32767, 1029, 32767};      /* 50 Hz at 10 kHz */
        double wt = 1029 / 32768.0, th = acos(1 - wt * wt / 2);
        mc_pr(&r, 1000);
        int first = -1, last = -1, ncross = 0;
        double a0 = 0, a1 = 0;
        int32_t prev = r.v1;
        for (int k = 1; k < 4100; k++) {
            mc_pr(&r, 0);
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
            mc_pr_t c = {0, 0, FRAC16(0.5), withr ? FRAC16(0.02) : 0, 1029, 32767};
            double y = 0, ph = 0;
            for (int part = 0; part < 2; part++) {
                double f = part ? 60 : 50;
                c.wt = (frac16)lrint(2 * M_PI * f / 10000 * 32768);
                double we = 0;
                for (int k = 0; k < 30000; k++) {
                    ph += 2 * M_PI * f / 10000;
                    double ref = 0.5 * sin(ph);
                    frac16 u = mc_pr(&c, FRAC16(ref - y));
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
        mc_pr_t s = {0, 0, 32767, 32767, 3000, 10000};
        int ok = 1;
        for (int k = 0; k < 5000; k++) {
            frac16 u = mc_pr(&s, k & 64 ? 32767 : -32768);
            if (u > 10000 || u < -10000 || s.v1 > 10000L << 16 || s.v1 < -(10000L << 16) ||
                s.v2 > 10000L << 16 || s.v2 < -(10000L << 16))
                ok = 0;
        }
        printf("%-14s output and states within lim: %s\n", "pr limit", ok ? "yes" : "NO");
        if (!ok)
            fail = 1;
    }

    /* rev-up: the speed reaches the target after W / acc samples on a
     * straight line, the angle follows the integral of the speed ramp,
     * the same down to a negative target; merging: exact against the
     * definition, lam 0 gives a, 32767 b within 1 LSB, the short way
     * round across the wrap */
    {
        mc_revup_t r = {0, 0, 400000, 3277};                 /* 0.1 per sample */
        int64_t W = 3277LL << 16, want = (W + 399999) / 400000, reach = -1;
        double th = 0, worst = 0;
        int64_t sum = 0;
        for (int k = 1; k <= 1200; k++) {
            mc_revup(&r);
            int64_t wv = (int64_t)k * 400000 < W ? (int64_t)k * 400000 : W;
            if (r.w != wv)
                fail = 1;
            if (reach < 0 && r.w == W)
                reach = k;
            sum += wv;
            th += wv / 2147483648.0;
            double e = (int32_t)(uint32_t)sum / 2147483648.0 - r.theta / 2147483648.0;
            worst = fmax(worst, fabs(e));
        }
        double ang = th - 2 * floor((th + 1) / 2), e = ang - r.theta / 2147483648.0;
        printf("%-14s target after %lld samples (W / acc %lld), angle exact (%g), against double %.2g\n",
               "revup", (long long)reach, (long long)want, worst, fabs(e));
        if (reach != want || worst != 0 || fabs(e) > 1e-9)
            fail = 1;
        r.wtarget = -3277;
        for (int k = 0; k < 1100; k++)
            mc_revup(&r);
        printf("%-14s reversed to %ld (target %ld)\n", "revup down", (long)r.w, -(3277L << 16));
        if (r.w != -(3277L << 16))
            fail = 1;

        int bad = 0;
        double near = 0;
        for (int k = 0; k < 300000; k++) {
            frac16 a = rnd16(), b = rnd16(), lam = rnd16() & 0x7fff;
            int d = (int16_t)(uint16_t)(b - a);
            if (mc_amerge(a, b, lam) != (frac16)(uint16_t)(a + (int)floor(lam * (double)d / 32768)))
                bad++;
            if (mc_amerge(a, b, 0) != a)
                bad++;
            near = fmax(near, abs((int16_t)(uint16_t)(mc_amerge(a, b, 32767) - b)));
        }
        frac16 m = mc_amerge(32000, -32000, 16384);           /* 1536 apart through +-1 */
        printf("%-14s %d mismatches against the definition; lam 32767 within %.0f LSB of b; "
               "midpoint of 32000 and -32000: %d\n", "amerge", bad, near, m);
        if (bad || near > 1 || m != -32768)
            fail = 1;
    }

    /* single shunt: simulate the DC-link current over the first half of
     * the period with the edges returned. Every pulse keeps its width; the
     * windows are at least tmin where ok is set (pulses too short or an
     * edge at the period end clear it); the samples at t1 and t2 give i[imax] and -i[imin], and
     * mc_1sh_cur rebuilds all three currents exactly. */
    {
        int widthbad = 0, winbad = 0, curbad = 0, clipped = 0, shifted = 0;
        for (int k = 0; k < 300000; k++) {
            mc_3ph_t d = {rnd16() & 0x7fff, rnd16() & 0x7fff, rnd16() & 0x7fff};
            if (k & 1)
                d.b = d.a + (rnd16() & 255) - 128 < 0 ? 0 : d.a;   /* near ties */
            frac16 tmin = 1000 + (rnd16() & 1023), toff = tmin / 2;
            mc_3ph_t i = {rnd16() / 4, rnd16() / 4, 0};
            i.c = (frac16)(-i.a - i.b);
            mc_1sh_t o;
            mc_1sh_pwm(&d, tmin, toff, &o);
            const frac16 *dv = &d.a, *iv = &i.a;
            for (int p = 0; p < 3; p++)
                if (o.fall[p] - o.rise[p] != 2 * dv[p])
                    widthbad++;
            int hi = o.imax, lo = o.imin, mid = 3 - hi - lo;
            if (!o.ok) {
                clipped++;
                continue;
            }
            if (o.rise[hi] != -dv[hi] || o.rise[lo] != -dv[lo])
                shifted++;
            if (o.rise[mid] - o.rise[hi] < tmin || o.rise[lo] - o.rise[mid] < tmin)
                winbad++;
            int s[2], t[2] = {o.t1, o.t2};
            for (int n = 0; n < 2; n++) {
                s[n] = 0;
                for (int p = 0; p < 3; p++)
                    if (o.rise[p] <= t[n] && t[n] < o.fall[p])
                        s[n] += iv[p];
            }
            mc_3ph_t r;
            mc_1sh_cur(&o, (frac16)s[0], (frac16)s[1], &r);
            if (s[0] != iv[hi] || s[1] != -iv[lo] || r.a != i.a || r.b != i.b || r.c != i.c)
                curbad++;
        }
        printf("%-14s widths kept (%d bad), windows >= tmin (%d bad), currents rebuilt exactly "
               "(%d bad); %d of 300000 shifted, %d not measurable (ok = 0)\n", "1sh", widthbad, winbad,
               curbad, shifted, clipped);
        if (widthbad || winbad || curbad || shifted < 10000 || clipped > 30000)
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
                frac16 got = mc_div((frac16)x, (frac16)y);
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

    /* encoder: a shaft turning at constant speed (fractional counts per
     * sample) through the 16-bit counter wrap, both directions, for
     * several line counts: theta against pp 2^16 (count mod cpr) / cpr
     * (floor and the rounding of kth: under 1.25 LSB), w against
     * d pp 2^16 / cpr with d the counts moved (under 1 + 1/8 LSB) */
    {
        static const int cprs[] = {4000, 4096, 10000, 32767, 1000}, pps[] = {4, 1, 7, 2, 3};
        double worst = 0, wworst = 0;
        for (int n = 0; n < 5; n++) {
            uint32_t kth = (uint32_t)llround(pps[n] * 4294967296.0 / cprs[n]);
            for (int dir = -1; dir <= 1; dir += 2) {
                double pos = 1234.5, v = dir * cprs[n] / (2.0 * pps[n]) * 0.37;   /* counts / sample */
                int64_t c0 = (int64_t)floor(pos);
                mc_enc_t e = {kth, (int16_t)cprs[n], (uint16_t)c0, (int16_t)(c0 % cprs[n]), 0};
                for (int k = 0; k < 20000; k++) {
                    pos += v;
                    int64_t c = (int64_t)floor(pos);
                    frac16 th = mc_enc(&e, (uint16_t)(c & 0xffff));
                    int64_t m = ((c % cprs[n]) + cprs[n]) % cprs[n];
                    double want = fmod(pps[n] * 65536.0 * m / cprs[n], 65536);
                    worst = fmax(worst, fabs(remainder((uint16_t)th - want, 65536)));
                    wworst = fmax(wworst, fabs(e.w - (c - c0) * pps[n] * 65536.0 / cprs[n]));
                    c0 = c;
                }
            }
        }
        printf("%-14s theta within %.2f LSB of pp (count mod cpr) / cpr, w within %.2f LSB of "
               "d pp / cpr (5 line counts, both ways, counter wrap)\n", "enc", worst, wworst);
        if (worst >= 1.25 || wworst >= 1.125)
            fail = 1;
    }

    /* I2t: heating against a double first-order model (random currents and
     * steps, three time constants); trip time at 1.5x nominal against
     * tau ln(I^2 / (I^2 - lim)); hysteresis. */
    {
        static const int16_t ks[3] = {33, 328, 3277};
        uint32_t g = 12345;
        double worst = 0;
        for (int n = 0; n < 3; n++) {
            mc_i2t_t p = {0, ks[n], 32767, 0, 0};
            double y = 0, a = ks[n] / 32768.0;
            for (long j = 0; j < 400000; j++) {
                g = g * 1664525u + 1013904223u;
                int16_t i = (j / 20000) & 1 ? (int16_t)(g >> 16) : (int16_t)((j / 40000) * 3000);
                if (j % 100000 == 99999)
                    i = -32768;
                mc_i2t(&p, i);
                double i2 = (double)i * i / 32768.0;
                y += a * (i2 - y);
                worst = fmax(worst, fabs(p.t / 65536.0 - y));
            }
        }
        /* nominal current 0.5 (i2 8192), trip at 1.15^2 x nominal, 1.5x applied */
        mc_i2t_t p = {0, 33, (frac16)(8192 * 1.3225), (frac16)(8192 * 1.2), 0};
        long n = 0, back = -1;
        while (!mc_i2t(&p, 24576) && n < 2000000)
            n++;
        double tau = -1 / log(1 - 33 / 32768.0), want = tau * log(1.5 * 1.5 / (1.5 * 1.5 - 1.3225));
        for (long j = 0; j < 2000000 && back < 0; j++)
            if (!mc_i2t(&p, 8192))
                back = j;
        double wantb = tau * log((1.3225 * 4 - 1) / (1.2 * 4 - 1));   /* 0.5x nominal current, from lim to hys */
        printf("%-14s within %.2f LSB of a double first-order model (3 time constants); trip at 1.5x "
               "after %ld samples (want %.0f), clears after %ld (want %.0f)\n", "i2t", worst, n, want,
               back, wantb);
        if (worst > 2 || fabs(n - want) > 0.01 * want || fabs(back - wantb) > 0.01 * wantb)
            fail = 1;
    }

    /* Speed from the period: a pulse train decelerating to a stop, then
     * restarting (calls every 37 ticks, edges captured between calls).
     * At each edge w = trunc(k / period); between edges w never exceeds
     * k / (time since the edge); the stall is flagged once an edge is
     * 32768 ticks late (each of the slowest periods) and the first edge
     * after it gives 0. */
    {
        mc_speedpr_t s = {32767UL * 400, 0, 0, 0};     /* w = 1.0 at 400 ticks */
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
            frac16 w = mc_speedpr(&s, cap, (int16_t)edge);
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
        mc_speedpr_t c = {32767UL * 400, 0, 0, 0};
        int exact = 1;
        for (uint16_t p = 300; p < 30000; p += 997) {
            mc_speedpr(&c, (uint16_t)(c.prev + p), 1);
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

    /* Foldback: every x against the definition in double, several slopes;
     * a 32767 -> 0 derating over 20000 .. 26000. */
    {
        static const mc_foldback_t fs[4] = {
            {20000, 22369, 12, 32767, 0}, {-32768, 32767, 0, 32767, -32768},
            {0, 1, 15, 16000, -16000}, {-1000, 32767, 15, -5000, -20000}};
        long bad = 0;
        for (int n = 0; n < 4; n++)
            for (int x = -32768; x < 32768; x++) {
                const mc_foldback_t *f = &fs[n];
                double w = x <= f->x0 ? f->lim : f->lim - floor((double)(x - f->x0) * f->g / ldexp(1, f->sh));
                if (w < f->omin)
                    w = f->omin;
                bad += mc_foldback(f, (frac16)x) != w;
            }
        frac16 at1 = mc_foldback(&fs[0], 26000), before = mc_foldback(&fs[0], 25999);
        printf("%-14s %ld mismatches against the definition (all x, 4 slopes); 32767 at 20000 "
               "derated to %d at 25999, %d at 26000\n", "foldback", bad, before, at1);
        if (bad || at1 != 0 || before > 6)
            fail = 1;
    }

    /* V/f: every f against the definition in double, for a typical profile
     * (boost 0.05 to 0.1 of rated frequency, rated voltage at 0.5), one with
     * the full shift and a full-range one; the angle against the sum of the
     * steps modulo 2^16. */
    {
        static const mc_vhz_t vs[3] = {
            {3277, 16384, 1638, 29491, 17408, 2, 1000, 0},
            {0, 4096, 0, 32767, 32760, 3, -32768, 0},
            {100, 32767, -32768, 32767, 32767, 1, 32767, 0}};
        long bad = 0, abad = 0;
        for (int n = 0; n < 3; n++) {
            mc_vhz_t c = vs[n];
            long th = 0;
            for (int f = -32768; f < 32768; f++) {
                int af = f < 0 ? (f == -32768 ? 32767 : -f) : f;
                double w = af <= c.flo ? c.vmin : af >= c.fhi ? c.vmax
                         : fmin(c.vmax, c.vmin + floor((double)(af - c.flo) * c.slope * ldexp(1, c.sh) / 32768));
                bad += mc_vhz(&c, (frac16)f) != w;
                th += (long)floor((double)c.kth * f / 32768);
                abad += c.theta != (frac16)(uint16_t)(th & 0xffff);
            }
        }
        mc_vhz_t c = vs[0];
        frac16 v0 = mc_vhz(&c, 0), vb = mc_vhz(&c, 3277), vm = mc_vhz(&c, 9830), vr = mc_vhz(&c, 16384);
        printf("%-14s %ld mismatches against the definition (all f, 3 profiles), %ld in the angle; "
               "V %d at 0, %d at 0.1, %d at 0.3, %d at 0.5\n", "vhz", bad, abad, v0, vb, vm, vr);
        if (bad || abad || v0 != 1638 || vr != 29491 || abs(vm - (1638 + 29491) / 2) > 2)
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
    /* DF22 / DF23: against the same difference equation in double (with
     * the output clamp), on a noisy square wave. Coefficients: a 2P2Z and
     * a 3P3Z compensator with poles inside the unit circle. */
    {
        mc_df22_t f = {FRAC16(0.30 / 2), FRAC16(-0.25 / 2), FRAC16(0.05 / 2), FRAC16(1.2 / 2),
                       FRAC16(-0.36 / 2), FRAC16(0.9), FRAC16(-0.9), 0, 0, 0, 0};
        double x1 = 0, x2 = 0, y1 = 0, y2 = 0, w = 0;
        for (int k = 0; k < 4000; k++) {
            frac16 x = (frac16)((k / 400) % 2 ? 9000 : -7000) + (frac16)(rand() % 3001 - 1500);
            frac16 y = mc_df22(&f, x);
            double c[5] = {f.b0 / 16384.0, f.b1 / 16384.0, f.b2 / 16384.0, f.a1 / 16384.0, f.a2 / 16384.0};
            double yd = c[0] * q(x) + c[1] * x1 + c[2] * x2 + c[3] * y1 + c[4] * y2;
            yd = fmin(fmax(yd, q(f.lower)), q(f.upper));
            w = fmax(w, fabs(q(y) - yd) * 32768);
            x2 = x1; x1 = q(x); y2 = y1; y1 = q(y);     /* same state as the fixed point */
        }
        report("df22", w, 1.0);
        mc_df23_t g = {FRAC16(0.20 / 2), FRAC16(-0.10 / 2), FRAC16(0.04 / 2), FRAC16(-0.01 / 2),
                       FRAC16(1.5 / 2), FRAC16(-0.74 / 2), FRAC16(0.12 / 2), FRAC16(0.9), FRAC16(-0.9),
                       0, 0, 0, 0, 0, 0};
        double u1 = 0, u2 = 0, u3 = 0, v1 = 0, v2 = 0, v3 = 0;
        w = 0;
        for (int k = 0; k < 4000; k++) {
            frac16 x = (frac16)((k / 400) % 2 ? 9000 : -7000) + (frac16)(rand() % 3001 - 1500);
            frac16 y = mc_df23(&g, x);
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
            if (mc_sqrt(x) != want)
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
            mc_dq_t v = {(frac16)(rand() - RAND_MAX / 2), (frac16)(rand() - RAND_MAX / 2)}, o = v;
            frac16 max = (frac16)(rand() % 32768);
            mc_dqlimit(&v, max);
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
            mc_2ph_t in = {(frac16)(rand() - RAND_MAX / 2), (frac16)(rand() - RAND_MAX / 2)}, out;
            frac16 mod = (frac16)(rand() - RAND_MAX / 2);
            frac16 udc = (frac16)(k < 1000 ? k % 4 : rand() % 32768);
            mc_ripple(&in, mod, udc, &out);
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
        mc_pid_t p = {FRAC16(0.5), FRAC16(0.05), FRAC16(0.2), FRAC16(0.5), 1, FRAC16(0.8), FRAC16(-0.8),
                      0, 0, 0, 0};
        double y = 0;
        for (int k = 0; k < 3000; k++) {
            frac16 u = mc_pid(&p, FRAC16(0.3 - y));
            y += 0.02 * (q(u) - y);
        }
        int bad = fabs(y - 0.3) > 0.001;
        mc_pid_t d = {0, 0, FRAC16(0.7), 0, 0, 32767, -32768, 0, 0, 0, 0};
        frac16 e1 = 0;
        for (int k = 0; k < 20000; k++) {
            frac16 e = (frac16)(rand() - RAND_MAX / 2);
            long long want = ((long long)d.kd * e - (long long)d.kd * e1) >> 15;
            want = want > 32767 ? 32767 : want < -32768 ? -32768 : want;
            if (mc_pid(&d, e) != want)
                bad++;
            e1 = e;
        }
        mc_pid_t f = {0, 0, FRAC16(0.3), FRAC16(0.6), 0, 32767, -32768, 0, 0, 0, 0};
        double df = 0, ep = 0, w = 0;
        for (int k = 0; k < 4000; k++) {
            frac16 e = (frac16)((k / 200) % 2 ? 8000 : -8000) + (frac16)(rand() % 801 - 400);
            frac16 u = mc_pid(&f, e);
            df = q(f.c) * df + q(f.kd) * (q(e) - ep);
            ep = q(e);
            w = fmax(w, fabs(q(u) - df) * 32768);
            df = q(f.d1);                                 /* same state as the fixed point */
        }
        printf("%-14s settles at %.4f, %d D-term mismatches, filtered D worst %.2f LSB\n", "pid", y, bad, w);
        if (bad || w > 1.0)
            fail = 1;
    }
    /* power: a 50-period sine pair with a phase shift; after settling,
     * Vrms, Irms and P against the exact values (EMA ripple included). */
    {
        mc_pmeas_t m = {0, 0, 0, 12};
        mc_power_t o;
        double va = 0.8, ia = 0.5, ph = 0.6;
        double wv = 0, wi = 0, wp = 0;
        for (int k = 0; k < 100000; k++) {
            double t = 2 * M_PI * k / 200.0;
            mc_pmeas(&m, FRAC16(va * sin(t)), FRAC16(ia * sin(t - ph)));
            if (k > 60000) {
                mc_pmeas_get(&m, &o);
                wv = fmax(wv, fabs(q(o.vrms) - va / sqrt(2)));
                wi = fmax(wi, fabs(q(o.irms) - ia / sqrt(2)));
                wp = fmax(wp, fabs(q(o.p) - va * ia / 2 * cos(ph)));
            }
        }
        printf("%-14s sh 12, 200 samples/period: Vrms %.4f Irms %.4f P %.4f off at most\n", "pmeas",
               wv, wi, wp);
        if (wv > 0.005 || wi > 0.005 || wp > 0.005)
            fail = 1;
        mc_pmeas_t f = {0, 0, 0, 0};                    /* sh 0: last sample, full scale */
        mc_pmeas(&f, -32768, -32768);
        mc_pmeas_get(&f, &o);
        if (o.vrms != 32767 || o.irms != 32767 || o.p != 32767) {
            printf("pmeas full scale: %d %d %d  FAIL\n", o.vrms, o.irms, o.p);
            fail = 1;
        }
    }
    /* MPPT P&O on a single-diode PV curve (V, I per unit, Isc 0.9, open
     * circuit near 0.85): Vref must end up oscillating around the maximum
     * power voltage, within a few steps. */
    {
        mc_mppt_t m = {FRAC16(0.3), 64, FRAC16(0.05), FRAC16(0.95), 0, 0};
        double bestv = 0, bestp = 0;
        for (double v = 0; v < 0.9; v += 1e-5) {
            double i = 0.9 - 1e-9 * (exp(v / 0.035) - 1);
            if (i > 0 && v * i > bestp) { bestp = v * i; bestv = v; }
        }
        double lo = 1, hi = 0;
        for (int k = 0; k < 3000; k++) {
            double v = q(m.vref), i = 0.9 - 1e-9 * (exp(v / 0.035) - 1);
            mc_mppt_po(&m, FRAC16(v), FRAC16(i > 0 ? i : 0));
            if (k > 2000) { lo = fmin(lo, q(m.vref)); hi = fmax(hi, q(m.vref)); }
        }
        printf("%-14s MPP at %.4f; Vref settles in [%.4f, %.4f]\n", "mppt_po", bestv, lo, hi);
        if (lo > bestv + 0.01 || hi < bestv - 0.01 || hi - lo > 6 * 64 / 32768.0)
            fail = 1;
    }
    /* MPPT IncCond on the same PV curve. */
    {
        mc_mppt_t m = {FRAC16(0.3), 64, FRAC16(0.05), FRAC16(0.95), 0, 0};
        double lo = 1, hi = 0, bestv = 0.6191;
        for (int k = 0; k < 3000; k++) {
            double v = q(m.vref), i = 0.9 - 1e-9 * (exp(v / 0.035) - 1);
            mc_mppt_ic(&m, FRAC16(v), FRAC16(i > 0 ? i : 0));
            if (k > 2000) { lo = fmin(lo, q(m.vref)); hi = fmax(hi, q(m.vref)); }
        }
        printf("%-14s Vref settles in [%.4f, %.4f] (MPP %.4f)\n", "mppt_ic", lo, hi, bestv);
        if (lo > bestv + 0.01 || hi < bestv - 0.01 || hi - lo > 6 * 64 / 32768.0)
            fail = 1;
    }
    /* SRF-PLL: (alpha, beta) of a 0.8 amplitude grid at 1.04 times the
     * feed-forward frequency (200 samples per period nominal), with a
     * 60 degree phase jump halfway: after settling, phase error and
     * frequency against the truth. */
    {
        mc_spll3_t p = {{FRAC16(0.5), FRAC16(0.02), 0, 4000, -4000, 0, 0}, 0, 328, 0, {0, 0}};
        double step = 2.0 / 200 * 1.04, ang = 0.3, werr = 0, perr = 0;
        for (int k = 0; k < 20000; k++) {
            if (k == 10000) ang += 1.0 / 3;                      /* +60 degrees (1.0 = pi) */
            mc_spll3(&p, FRAC16(0.8 * cos(M_PI * ang)), FRAC16(0.8 * sin(M_PI * ang)));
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
        mc_spll1_t p = {{164, 1, 0, 160, -160, 0, 0}, 0, 328, 328, {0, 0},
                        23170, 0, 0};
        double step = 2.0 / 200 * 1.04, ang = 0.3, werr = 0, perr = 0;
        for (int k = 0; k < 20000; k++) {
            if (k == 10000) ang += 1.0 / 3;                      /* +60 degrees (1.0 = pi) */
            double v = 0.8 * cos(M_PI * ang) + (h ? 0.04 * cos(3 * M_PI * ang) : 0);
            mc_spll1(&p, FRAC16(v));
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
    /* dq decoupling: against the formula in double, away from saturation */
    {
        double w = 0;
        for (int k = 0; k < 200000; k++) {
            mc_decoup_t c = {(frac16)(rand() % 65536 - 32768), (frac16)(rand() % 65536 - 32768),
                             (frac16)(rand() % 65536 - 32768), (frac16)(rand() % 65536 - 32768),
                             {(frac16)(rand() % 16384 - 8192), (frac16)(rand() % 16384 - 8192)}};
            mc_dq_t u = {(frac16)(rand() % 16384 - 8192), (frac16)(rand() % 16384 - 8192)}, u0 = u;
            mc_decouple(&c, &u);
            double ud = q(u0.d) - q(c.w) * q(c.lq) * q(c.i.q);
            double uq = q(u0.q) + q(c.w) * q(c.ld) * q(c.i.d) + q(c.w) * q(c.psi);
            if (fabs(ud) < 0.99)
                w = fmax(w, fabs(q(u.d) - ud) * 32768);
            if (fabs(uq) < 0.99)
                w = fmax(w, fabs(q(u.q) - uq) * 32768);
            if ((ud >= 1 && u.d != 32767) || (uq >= 1 && u.q != 32767) ||
                (ud < -1 && u.d != -32768) || (uq < -1 && u.q != -32768))
                fail = 1;
        }
        report("decouple", w, 1.5);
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
            mc_dbeat_t c = {FRAC16(0.1), (frac16)lrint(32768 / gl), (frac16)lrint(gl * 4096), 3, 0};
            double i = 0, ua = 0, late = 0, over = 0;
            int settle = 0;
            for (int k = 0; k < 240; k++) {
                double ir = (k / 60) & 1 ? 0.15 : 0.25;  /* steps within the voltage */
                int kk = k % 60;
                frac16 is = (frac16)lrint(i * 32768);
                frac16 u = mc_dbeat(&c, (frac16)lrint(ir * 32768), is, FRAC16(0.1));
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
    /* torque: against (psi + dl id) iq 2^sh in double over random currents
     * (every shift, saturation checked); for an interior PMSM, the MTPA
     * point of mc_mtpa gives the most torque on its current circle. */
    {
        double w = 0;
        uint32_t s = 12345;
#define TRND() (s = s * 1103515245u + 12345u, (frac16)(s >> 16))
        for (int n = 0; n < 400000; n++) {
            mc_torque_t k = {TRND(), TRND(), n & 3};
            mc_dq_t i = {TRND(), TRND()};
            double f = q(k.psi) + q(k.dl) * q(i.d);
            double t = fmax(-1, fmin(f, 32767 / 32768.0)) * q(i.q) * (1 << k.sh);
            frac16 r = mc_torque(&k, &i);
            if (fabs(t) < 0.999)
                w = fmax(w, fabs(q(r) - t) * 32768 / (1 << k.sh));
            else if (fabs(t) >= 1 && ((t > 0 && r != 32767) || (t < 0 && r != -32768)))
                fail = 1;
        }
#undef TRND
        report("torque", w, 2.0);
        /* psi 0.25, Lq - Ld 0.5: k = psi / (2 (Lq - Ld)) = 0.25 */
        mc_torque_t k = {8192, -16384, 0};
        int worse = 0;
        for (int iq = 2000; iq <= 24000; iq += 2000) {
            mc_dq_t m = {mc_mtpa(8192, (frac16)iq), (frac16)iq};
            double mag = hypot(m.d, m.q), a0 = atan2(m.q, m.d);
            frac16 tm = mc_torque(&k, &m);
            for (int j = -1; j <= 1; j += 2) {
                double a = a0 + j * 0.05;
                mc_dq_t o = {(frac16)lrint(mag * cos(a)), (frac16)lrint(mag * sin(a))};
                worse += mc_torque(&k, &o) > tm;
            }
        }
        printf("%-14s MTPA point beats +/-0.05 rad on its current circle: %d of 24 exceptions\n",
               "torque", worse);
        if (worse)
            fail = 1;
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
        mc_adrc_t a = {FRAC16(cb), FRAC16(2 * wo), FRAC16(wo * wo), FRAC16(wc / cb / 32), FRAC16(1 / cb / 32),
                       (int16_t)sh, FRAC16(-0.15), FRAC16(0.15), 0, 0, 0, 0};
        double y = 0, d = 0, over = 0, dip = 0, over2 = 0, fin1 = 0, fin2 = 0, fin3 = 0;
        int rec = -1;
        for (int k = 0; k < 4500; k++) {
            double r = k < 3000 ? 0.5 : 0.95;
            if (k == 1500)
                d = -0.004;
            frac16 u = mc_adrc(&a, FRAC16(r), (frac16)lrint(y * 32768));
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
            mc_adrc_t b = {ALCG(), ALCG(), ALCG(), ALCG(), ALCG(), (int16_t)(ALCG() & 15), ALCG(), ALCG(), ALCG(), 0,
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
            frac16 ru = mc_adrc(&b, r, yy);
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
            mc_fal_t c = {(frac16)(al[n] >= 1 ? 32767 : lrint(al[n] * 32768)), (frac16)lrint(dv * 32768),
                          (frac16)lrint(kv * 32768), (int16_t)sh};
            double alpha = q(c.alpha);
            for (int e = -32768; e < 32768; e++) {
                double ae = e == -32768 ? 32767 : abs(e);
                frac16 r = mc_fal(&c, (frac16)e);
                if (ae > c.delta) {
                    double ex = pow(ae / 32768, alpha) * 32768 * (e < 0 ? -1 : 1);
                    w = fmax(w, fabs(r - ex));
                } else
                    wl = fmax(wl, fabs(r - floor((double)c.kd * e * (1 << sh) / 32768)));
            }
            jump = fmax(jump, abs(mc_fal(&c, (frac16)(c.delta + 1)) - mc_fal(&c, c.delta)));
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
                double a = atan2(y, x) / M_PI, e = q(mc_atan2((frac16)y, (frac16)x)) - a;
                e -= 2 * floor((e + 1) / 2);
                w = fmax(w, fabs(e) * 32768);
            }
        report("atan2", w, 1.0);
    }
    /* BEMF observer: a surface PMSM in the estimated frame, offset from the
     * rotor by a constant angle, constant speed, constant voltage; after
     * settling, the returned angle error must equal minus the offset. */
    {
        double worst = 0;
        const double offs[] = {0, 30, -60, 120, -170};
        for (int n = 0; n < 5; n++) {
            double dl = offs[n] * M_PI / 180, kiv = 0.98, kuv = 0.2, kwv = 0.1, wv = 0.5, E = 0.3;
            mc_bemfdq_t o = {{FRAC16(0.5), FRAC16(0.05), 0, 32767, -32768, 0, 0},
                             {FRAC16(0.5), FRAC16(0.05), 0, 32767, -32768, 0, 0},
                             FRAC16(0.98), FRAC16(0.2), FRAC16(0.1), FRAC16(0.5),
                             {0, 0}, {0, 0}, {0, 0}, {0, 0}};
            double id = 0, iq = 0, ed = E * sin(dl), eq = E * cos(dl);
            double ud = ed + 0.03, uq = eq + 0.02;         /* as a current loop would */
            frac16 r = 0;
            for (int k = 0; k < 3000; k++) {
                o.i.d = FRAC16(id); o.i.q = FRAC16(iq);
                o.u.d = FRAC16(ud); o.u.q = FRAC16(uq);
                r = mc_bemfdq(&o);
                double nd = kiv * id + kuv * (ud - ed) + kwv * wv * iq;
                iq = kiv * iq + kuv * (uq - eq) - kwv * wv * id;
                id = nd;
            }
            double e = q(r) + dl / M_PI;
            e -= 2 * floor((e + 1) / 2);
            worst = fmax(worst, fabs(e) * 180);
        }
        printf("%-14s settled angle error within %.3f deg of the true offset\n", "bemfdq", worst);
        if (worst > 0.3)
            fail = 1;
    }
    /* angle tracking observer: sin/cos of an angle turning at a constant
     * speed; after lock, theta must follow and w match the speed */
    {
        mc_ato_t o = {{16384, 655, 0, 32767, -32768, 0, 0}, 0, 0, 32767, {0, 0}};
        double ang = 0.3, step = 0.01, perr = 0, werr = 0;
        for (int k = 0; k < 20000; k++) {
            if (k == 10000)
                step = -0.004;                          /* reversal */
            mc_ato(&o, FRAC16(sin(M_PI * ang)), FRAC16(cos(M_PI * ang)));
            ang += step;
            if (ang >= 1) ang -= 2;
            if (ang < -1) ang += 2;
            if ((k > 4000 && k < 10000) || k > 14000) {
                double e = ang - q(o.theta);
                e -= 2 * floor((e + 1) / 2);
                perr = fmax(perr, fabs(e) * 180);
                werr = fmax(werr, fabs(o.w * (32767 / 32768.0) - step * 32768));
            }
        }
        /* w is the raw PI output: theta moves in whole LSBs, so w jitters */
        printf("%-14s locked: angle error %.3f deg, speed within %.1f LSB\n", "ato", perr, werr);
        if (perr > 0.1 || werr > 5)
            fail = 1;
    }
    /* Goertzel: N = 200, bin 3, a 0.7 sine on the bin plus a 3rd harmonic,
     * an offset and noise; against the exact DFT (at the quantised
     * frequency) times e^{jw(N-1)} / 2^sh, and amplitude and phase back. */
    {
        const int N2 = 200, sh = 11;                    /* N / (2 sin w) = 1064 */
        double w = 2 * M_PI * 3 / N2;
        mc_goertzel_t g = {0, 0, (frac32)lround(2147483648.0 * cos(w)), (frac32)lround(2147483648.0 * sin(w)), sh};
        double wq = atan2(g.sn, g.c), xr = 0, xi = 0, phi = 0.6;
        uint32_t r = 5;
        for (int n = 0; n < N2; n++) {
            r = r * 1664525u + 1013904223u;
            frac16 x = FRAC16(0.7 * sin(w * n + phi) + 0.15 * sin(3 * w * n) + 0.1 + ((int)(r >> 16) % 201 - 100) / 32768.0);
            mc_goertzel(&g, x);
            xr += x * cos(wq * n);
            xi -= x * sin(wq * n);
        }
        mc_2ph_t o;
        mc_goertzel_get(&g, &o);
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
            mc_df22_t f;
            mc_notch(w0, r, &f);
            double c = cos(M_PI * q(w0)), rr = q(r);
            double ex[5] = {1, -2 * c, 1, 2 * rr * c, -rr * rr};
            short got[5] = {f.b0, f.b1, f.b2, f.a1, f.a2};
            for (int j = 0; j < 5; j++)
                wc = fmax(wc, fabs(got[j] / 16384.0 - fmin(ex[j], 32767 / 16384.0)) * 16384);
        }
        report("notch coefs", wc, 4.0);                 /* cos from mc_sincos: <= 3.5 LSB */
        mc_df22_t f = {0, 0, 0, 0, 0, 32767, -32768, 0, 0, 0, 0};
        mc_notch(FRAC16(0.1), FRAC16(0.95), &f);
        double g[2];
        for (int t = 0; t < 2; t++) {
            double wt = t ? 0.5 : 0.1, amp = 0;
            f.x1 = f.x2 = f.y1 = f.y2 = 0;
            for (int k = 0; k < 4000; k++) {
                frac16 y = mc_df22(&f, FRAC16(0.4 * sin(M_PI * wt * k)));
                if (k > 2000)
                    amp = fmax(amp, fabs(q(y)));
            }
            g[t] = amp / 0.4;
        }
        printf("%-14s w0 0.1, r 0.95: gain %.4f at w0, %.3f at 0.5\n", "notch", g[0], g[1]);
        if (g[0] > 0.01 || g[1] < 0.9 || g[1] > 1.1)
            fail = 1;
    }
    /* jid: a simulated drive w += (te - load - b w) / J per sample (w and te
     * in Q15 LSB, load 300, friction b 0.002 per LSB), speed measured with
     * +-4 LSB noise; n 256, tq 3277, sh 6. J = 1000, 2000, 4000: the
     * estimate (the mean of the last 8 of 16 pairs) against J; plus random
     * states against the definition. */
    {
        double jw = 0, js[3];
        double J[3] = {1000, 2000, 4000};
        uint32_t s = 4711;
#define JLCG() (s = s * 1103515245u + 12345u, (int16_t)(s >> 16))
        for (int c = 0; c < 3; c++) {
            mc_jid_t j = {0, 3277, 256, 6, 0, 0, 0, 0, 0, 0, 0, 0};
            double w = 0, te = j.tb + j.tq, sum = 0;
            int got = 0;
            while (j.cnt < 16) {
                w += (te - 300 - 0.002 * w) / J[c];
                frac16 wm = (frac16)lrint(w + (JLCG() % 9));
                int16_t c0 = j.cnt;
                te = mc_jid(&j, wm);
                if (j.cnt != c0 && j.cnt > 8) {
                    sum += j.jest * 256.0 * (256.0 * 256 - 1) * ldexp(1, 6 - 31) / 3;
                    got++;
                }
            }
            js[c] = sum / got;
            jw = fmax(jw, fabs(js[c] / J[c] - 1));
        }
        long bad = 0;
        for (long k = 0; k < 200000; k++) {
            mc_jid_t j = {JLCG(), (frac16)(JLCG() & 0x7fff), (int16_t)(1 + (JLCG() & 255)), (int16_t)(JLCG() & 15), 0,
                          JLCG() & 1, (int32_t)((uint32_t)JLCG() << 16 | (uint16_t)JLCG()),
                          (int32_t)((uint32_t)JLCG() << 16 | (uint16_t)JLCG()), 0, 0, 0, JLCG()};
            j.k = (int16_t)((JLCG() & 255) % j.n);
            if ((k & 7) == 0)
                j.k = (int16_t)(j.n - 1);           /* phase ends */
            frac16 w = JLCG();
            double wt = 2 * j.k - j.n + 1;
            double s0 = j.s0, s1 = j.s1;
            int ph = j.ph, kk = j.k + 1, cnt = j.cnt;
            double da = 0, je = 0;
            int est = 0;
            if (ph) s1 += wt * w; else s0 += wt * w;
            s0 = (double)(int32_t)(uint32_t)(int64_t)s0;
            s1 = (double)(int32_t)(uint32_t)(int64_t)s1;
            if (kk >= j.n) {
                kk = 0;
                if (ph) {
                    double d = fmax(-2147483648.0, fmin(2147483647.0, s0 - s1));
                    for (int i = 0; i < j.sh; i++)
                        d = fmax(-2147483648.0, fmin(2147483647.0, 2 * d));
                    da = floor(d / 65536);
                    je = da > 0 ? mc_div(j.tq, (frac16)da) : 32767;
                    s0 = s1 = 0;
                    cnt = (int16_t)(cnt + 1);
                    ph = 0;
                    est = 1;
                } else
                    ph = 1;
            }
            double te = fmax(-32768, fmin(32767, j.tb + (ph ? -j.tq : j.tq)));
            frac16 r = mc_jid(&j, w);
            bad += r != te || j.te != te || j.k != kk || j.ph != ph || j.s0 != s0 || j.s1 != s1 || j.cnt != cnt
                || (est && (j.da != da || j.jest != je));
        }
#undef JLCG
        printf("%-14s %ld mismatches (200k random); J 1000 / 2000 / 4000 estimated as %.0f / %.0f / %.0f "
               "(worst %.2f %%)\n", "jid", bad, js[0], js[1], js[2], 100 * jw);
        if (bad || jw > 0.03)
            fail = 1;
    }
    /* speed from angle: constant steps through the wrap-around, forward
     * and backward; the output must settle on step * 2^gsh */
    {
        double worst = 0;
        const int steps[] = {1234, -517, 3, -32768 / 16};
        for (int n = 0; n < 4; n++) {
            mc_speed_t sp = {0, 0, 5, 3};
            uint16_t th = 12345;
            frac16 v = 0;
            for (int k = 0; k < 1500; k++) {
                th = (uint16_t)(th + steps[n]);
                v = mc_speed(&sp, (frac16)th);
            }
            double ex = fmin(steps[n] * 8.0, 32767);
            worst = fmax(worst, fabs(v - ex));
        }
        report("speed", worst, 1.0);
    }
    /* field weakening: |u| of a motor model grows with speed and shrinks
     * with negative id; the loop must find the id that puts |u| at ulim,
     * and leave id at 0 when there is margin */
    {
        double idset[2];
        for (int t = 0; t < 2; t++) {
            double ks = t ? 1.6 : 1.0;
            mc_fw_t f = {{FRAC16(0.2), FRAC16(0.02), 0, 0, FRAC16(-0.5), 0, 0}, FRAC16(0.85)};
            double id = 0;
            for (int k = 0; k < 5000; k++) {
                mc_dq_t u = {FRAC16(0.2), FRAC16(ks * (0.6 + 0.5 * id))};
                id = q(mc_fw(&f, &u));
            }
            idset[t] = id;
        }
        double ex = (sqrt(0.85 * 0.85 - 0.04) / 1.6 - 0.6) / 0.5;
        printf("%-14s id %.4f with margin (0 expected), %.4f at the limit (%.4f expected)\n", "fw",
               idset[0], idset[1], ex);
        if (idset[0] != 0 || fabs(idset[1] - ex) > 0.002)
            fail = 1;
    }
    /* sliding-mode observer: a surface PMSM in alpha-beta at three speeds;
     * the angle must match the rotor angle minus the predicted lag, and e
     * must be half the BEMF */
    {
        double worst = 0, amp = 0;
        const double steps[] = {0.003, 0.01, -0.02};
        for (int n = 0; n < 3; n++) {
            double E = 0.3, step = steps[n], k = 0.1, ia = 0, ib = 0, th = 0;
            mc_smo_t o = {FRAC16(0.98), FRAC16(0.2), FRAC16(0.5), 4, FRAC16(0.5), FRAC16(0.1),
                          {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}};
            double w = M_PI * step, lag = atan2((1 - k) * sin(w), 1 + k - (1 - k) * cos(w));
            for (int t = 0; t < 12000; t++) {
                double ea = -E * sin(M_PI * th), eb = E * cos(M_PI * th);
                double va = ea + 0.02 * cos(M_PI * th + 1), vb = eb + 0.02 * sin(M_PI * th + 1);
                o.i.alpha = FRAC16(ia); o.i.beta = FRAC16(ib);
                o.v.alpha = FRAC16(va); o.v.beta = FRAC16(vb);
                frac16 r = mc_smo(&o);
                double na = 0.98 * ia + 0.2 * (va - ea);
                ib = 0.98 * ib + 0.2 * (vb - eb);
                ia = na;
                if (t > 5000) {
                    double e = q(r) - th + lag / M_PI;
                    e -= 2 * floor((e + 1) / 2);
                    worst = fmax(worst, fabs(e) * 180);
                    amp = fmax(amp, fabs(hypot(q(o.e.alpha), q(o.e.beta)) / (E / 2) - 1));
                }
                th += step;
                if (th >= 1) th -= 2;
                if (th < -1) th += 2;
            }
        }
        printf("%-14s angle within %.3f deg of rotor minus predicted lag; |e| within %.1f %% of BEMF/2\n",
               "smo", worst, amp * 100);
        if (worst > 0.5 || amp > 0.05)
            fail = 1;
    }
    /* PFC current reference: exact against the integer definition, and an
     * in-phase sinusoidal current for a sinusoidal input */
    {
        long bad = 0;
        for (int k = 0; k < 300000; k++) {
            frac16 vpi = (frac16)(rand() % 65536 - 32768), vin = (frac16)(rand() % 65536 - 32768),
                   vr = (frac16)(k & 1 ? rand() % 65536 - 32768 : rand() % 400);
            long den = (long)vr * vr >> 15;
            if (den == 32768) den = -32768;
            long pr = (long)vpi * vin, m = labs(pr), ex;
            if (m == 0) ex = 0;
            else if (den < 2 || m >= den << 15) ex = pr < 0 ? -32768 : 32767;
            else ex = pr < 0 ? -(m / den) : m / den;
            if (mc_pfc_iref(vpi, vin, vr) != ex)
                bad++;
        }
        double worst = 0;
        for (int k = 0; k < 400; k++) {
            double vin = 0.6 * sqrt(2) * sin(2 * M_PI * k / 400);
            frac16 i = mc_pfc_iref(FRAC16(0.25), FRAC16(vin), FRAC16(0.6));
            worst = fmax(worst, fabs(q(i) - 0.25 * vin / 0.36));
        }
        printf("%-14s %ld mismatches against trunc(vpi vin / den); sine input: within %.2f LSB\n",
               "pfc_iref", bad, worst * 32768);
        if (bad || worst * 32768 > 40)      /* den = floor(0.36 * 2^15): 0.01 % */
            fail = 1;
    }
    /* Totem-pole PFC: 10 line cycles with noise of +-vth/4: two polarity
     * changes per half cycle (into the dead band and out), no chatter; dead
     * band where |vac| < vth; soft start reaches the command in
     * ceil(d / step) calls; complementary duty in the positive half. */
    {
        uint32_t g = 4242;
        mc_ttpfc_t t = {1000, 512, 0, 0};
        int changes = 0, bad = 0, prev = 0;
        long since = 0, ramp_bad = 0;
        for (long k = 0; k < 4000; k++) {
            g = g * 1664525u + 1013904223u;
            int noise = (int)(g >> 16) % 501 - 250;
            frac16 vac = (frac16)(30000 * sin(2 * M_PI * k / 400) + noise);
            frac16 out = mc_ttpfc(&t, vac, 20000);
            if (t.pol != prev) {
                changes++;
                since = 0;
            }
            prev = t.pol;
            since++;
            if (t.pol == 0 && out != 0)
                bad++;
            if ((t.pol > 0 && vac < 0) || (t.pol < 0 && vac > 0) || (t.pol == 0 && abs(vac) > 1000))
                bad++;
            if (t.pol) {
                long u = since * 512 < 20000 ? since * 512 : 20000;
                if (out != (t.pol > 0 ? 32767 - u : u))
                    ramp_bad++;
            }
        }
        printf("%-14s %d polarity changes in 10 line cycles (40 expected), %d wrong, %ld soft-start "
               "errors\n", "ttpfc", changes, bad, ramp_bad);
        if (changes != 40 || bad || ramp_bad)
            fail = 1;
    }
    /* DAB phase: against the inverse in double; P(phi) must return p */
    {
        double w = 0, wp = 0;
        for (int p = -32768; p < 32768; p++) {
            frac16 ph = mc_dab_phase((frac16)p);
            double pa = fabs(q(p)), ex = (1 - sqrt(1 - pa)) / 2 * (p < 0 ? -1 : 1);
            w = fmax(w, fabs(q(ph) - ex) * 32768);
            double phi = fabs(q(ph));
            if (pa < 0.99)
                wp = fmax(wp, fabs(4 * phi * (1 - phi) - pa) * 32768);
        }
        printf("%-14s worst error %.2f LSB in phi; P(phi) within %.2f LSB of p (|p| < 0.99)\n", "dab_phase", w, wp);
        if (w > 1.5 || wp > 3)
            fail = 1;
    }
    /* LLC: the period against the definition for every u; a controller
     * output that falls slowly through the burst band with noise of 2/3
     * of the hysteresis (peak to peak) must switch off once and on once, and
     * never be on below uoff or off above uon. */
    {
        mc_llc_t c = {2000, 6000, 1000, 2500, 1, 0};
        long bad = 0;
        for (int u = -32768; u < 32768; u++) {
            mc_llc(&c, (frac16)u);
            bad += c.period != 2000 + (u < 0 ? 0 : (long)floor(u * 6000.0 / 32768));
        }
        c.en = 1;
        uint32_t s = 777;
        int offs = 0, ons = 0, wrong = 0, prev = 1;
        for (int k = 0; k < 8000; k++) {
            double base = k < 4000 ? 4000 - k : k - 4000;        /* 4000 -> 0 -> 4000 */
            s = s * 1103515245u + 12345u;
            int u = (int)base + (int)((s >> 16) % 1001) - 500;
            int en = mc_llc(&c, (frac16)u);
            offs += prev && !en;
            ons += !prev && en;
            wrong += (en && !prev && u <= 2500) || (!en && prev && u >= 1000);
            prev = en;
        }
        printf("%-14s %ld period mismatches (every u); burst band crossed down and up: %d off, %d on, "
               "%d wrong switchings\n", "llc", bad, offs, ons, wrong);
        if (bad || offs != 1 || ons != 1 || wrong)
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
        mc_dither_t d = {1000, 50, 30, 400, 0, 1, 0, 0};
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
            int16_t r = mc_dither(&d, duty);
            bad += r != p || d.period != p || (int16_t)c != d.cmp || d.tri != t || d.step != st || d.lfsr != l;
        }
        mc_dither_t g = {1000, 0, 0, 0, 0, 1, 0, 0};
        long per = 0;
        do {
            mc_dither(&g, 0);
            per++;
        } while (g.lfsr != 1 && per < 70000);
        /* spectra: fixed, and +-4 % triangle (period 200 PWM periods) with
         * +-2 % random */
        double peak[2];
        for (int v = 0; v < 2; v++) {
            mc_dither_t e = {1000, v ? 40 : 0, v ? 20 : 0, 655, 0, 0xACE1, 0, 0};
            static double t0[4096], on[4096];
            double t = 0;
            for (int k = 0; k < 4096; k++) {
                int16_t pp = mc_dither(&e, 16384);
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
    /* PSFB: phase and both dead times against the definition for every u
     * and il (negative spans for the dead times); a load current that
     * falls slowly through the rectifier band with noise of 2/3 of the
     * hysteresis must switch the rectifier off once and on once, never on
     * the wrong side. */
    {
        mc_psfb_t p = {200, 1800, 120, -60, 400, -300, 1500, 3000, 1, 0, 0, 0};
        long bad = 0;
        for (int x = -32768; x < 32768; x++) {
            mc_psfb(&p, (frac16)x, (frac16)x);
            double c = x < 0 ? 0 : x;
            bad += p.phase != 200 + floor(c * 1800 / 32768) || p.dta != 120 + floor(c * -60 / 32768)
                || p.dtb != 400 + floor(c * -300 / 32768);
        }
        p.sren = 1;
        uint32_t s = 31337;
        int offs = 0, ons = 0, wrong = 0, prev = 1;
        for (int k = 0; k < 8000; k++) {
            int base = k < 4000 ? 5000 - k : k - 3000;          /* 5000 -> 1000 -> 5000 */
            s = s * 1103515245u + 12345u;
            int il = base + (int)((s >> 16) % 1001) - 500;
            mc_psfb(&p, 10000, (frac16)il);
            int en = p.sren;
            offs += prev && !en;
            ons += !prev && en;
            wrong += (en && !prev && il <= 3000) || (!en && prev && il >= 1500);
            prev = en;
        }
        printf("%-14s %ld mismatches (every u, il); rectifier band crossed down and up: %d off, %d on, "
               "%d wrong switchings\n", "psfb", bad, offs, ons, wrong);
        if (bad || offs != 1 || ons != 1 || wrong)
            fail = 1;
    }
    /* pcmc: random inputs against the definition in double; then a buck
     * at d = 0.7 (m1 = 0.06, m2 = 0.14 per period), the current simulated
     * from the duties: with ka = 0.5 a valley error of 2000 LSB must die
     * out, the peak must sit at iref - ma d and inext must predict the next
     * valley; with ka = 0 the same start must end in a period-2
     * oscillation. */
    {
        long bad = 0;
        uint32_t s = 8086;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 200000; k++) {
            mc_pcmc_t c;
            c.m1 = (frac16)(PLCG() & 0x7fff);
            c.m2 = (frac16)(PLCG() & 0x7fff);
            c.ka = (frac16)(PLCG() & 0x7fff);
            c.dmin = (frac16)(PLCG() & 0x3fff);
            c.dmax = (frac16)(c.dmin + (PLCG() & 0x7fff) % (32768 - c.dmin));
            if (k % 7 == 0)
                c.m1 = c.ka = 0;
            frac16 iref = (frac16)PLCG(), i0 = (frac16)PLCG();
            if (k % 11 == 0)
                i0 = (frac16)(iref - (PLCG() & 0xff));
            frac16 d = mc_pcmc(&c, iref, i0);
            double ma = floor(2.0 * c.ka * c.m2 / 65536), den = fmin(c.m1 + ma, 32767);
            double num = fmax(fmin((double)iref - i0, 32767), -32768), q;
            if (num == 0)
                q = 0;
            else if (fabs(num) >= den)
                q = num > 0 ? 32767 : -32768;
            else
                q = trunc(num * 32768 / den);
            q = fmax(fmin(q, c.dmax), c.dmin);
            double a = (double)i0 * 65536 + 2.0 * c.m1 * q;
            double b = a + 2.0 * c.m2 * q - (double)c.m2 * 65536;
            double pk = floor(fmax(fmin(a, 2147483647.0), -2147483648.0) / 65536);
            double nx = floor(fmax(fmin(b, 2147483647.0), -2147483648.0) / 65536);
            bad += d != q || c.d != q || c.ipk != pk || c.inext != nx;
        }
#undef PLCG
        double err[2], pkerr = 0, prederr = 0, swing = 0;
        for (int run = 0; run < 2; run++) {
            mc_pcmc_t c = {1966, 4588, run ? 0 : 16384, 0, 31130, 0, 0, 0};
            const double iref = 16000, ma = floor(2.0 * c.ka * c.m2 / 65536);
            const double dss = c.m2 / (double)(c.m1 + c.m2);
            const double vss = iref - (c.m1 + ma) * dss;          /* steady valley */
            double i = vss + 2000;
            int16_t dprev = 0;
            for (int n = 0; n < 400; n++) {
                frac16 i0 = (frac16)floor(i);
                frac16 d = mc_pcmc(&c, (frac16)iref, i0);
                double dd = d / 32768.0;
                double next = i0 + c.m1 * dd - c.m2 * (1 - dd);
                if (n >= 300) {
                    if (run == 0) {
                        pkerr = fmax(pkerr, fabs(c.ipk - (iref - ma * dd)));
                        prederr = fmax(prederr, fabs(c.inext - next));
                    } else
                        swing = fmax(swing, abs(d - dprev));
                }
                i = next + (i - i0);
                dprev = d;
            }
            err[run] = fabs(i - vss);
        }
        printf("%-14s %ld mismatches (200k random); ka 0.5: valley error 2000 -> %.1f LSB, peak "
               "within %.1f LSB of iref - ma d, next valley predicted within %.1f; ka 0: duty "
               "alternates by %.0f LSB\n", "pcmc", bad, err[0], pkerr, prederr, swing);
        if (bad || err[0] > 2 || pkerr > 2 || prederr > 1.5 || swing < 3000)
            fail = 1;
    }
    /* burst: random inputs and states against the definition; then a
     * buck-like stage (output cap, load current, delivered current = 1.2 d)
     * under a PI voltage loop (kp 4) with the integrator frozen while off:
     * at 3 % load the stage must burst with the minimum on and off times
     * respected and the output within 1 % of the reference (the ripple is
     * about (uon - uoff) / kp); at 50 % load it must never stop. */
    {
        long bad = 0;
        uint32_t s = 9050;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_burst_t b = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), PLCG() & 15, PLCG() & 15,
                            PLCG() & 1, (k & 7) ? PLCG() & 31 : 32767, (frac16)PLCG(), 0};
            mc_burst_t o = b;
            frac16 u = (frac16)PLCG();
            frac16 d = mc_burst(&b, u);
            int cnt = o.cnt < 32767 ? o.cnt + 1 : 32767, en = o.en, nb = o.nb;
            if (en) {
                if (u < o.uoff && cnt >= o.minon)
                    en = 0, cnt = 0;
            } else if (u > o.uon && cnt >= o.minoff)
                en = 1, cnt = 0, nb = (int16_t)(nb + 1);
            int de = en ? (u > o.umin ? u : o.umin) : 0;
            bad += d != de || b.d != de || b.en != en || b.cnt != cnt || b.nb != nb;
        }
#undef PLCG
        int bursts[2], short_on = 0, short_off = 0;
        double verr[2];
        for (int run = 0; run < 2; run++) {
            mc_burst_t b = {FRAC16(0.10), FRAC16(0.13), FRAC16(0.2), 20, 20, 1, 0, 0, 0};
            double v = 0.5, integ = 0, il = run ? 0.5 : 0.03, err = 0;
            int len = 0, prev = 1;
            for (int n = 0; n < 200000; n++) {
                double e = 0.5 - v, u = 4 * e + integ;
                if (b.en)
                    integ = fmin(fmax(integ + 0.002 * e, 0), 1);
                u = fmin(fmax(u, -0.99), 0.99);
                frac16 d = mc_burst(&b, (frac16)lround(u * 32768));
                v += 0.002 * (1.2 * q(d) - il);
                if (b.en != prev) {
                    if (n > 1000 && prev && len < 20)
                        short_on++;
                    if (n > 1000 && !prev && len < 20)
                        short_off++;
                    len = 0;
                }
                len++;
                prev = b.en;
                if (n == 1000)
                    b.nb = 0;
                if (n > 100000)
                    err = fmax(err, fabs(v - 0.5));
            }
            bursts[run] = b.nb;
            verr[run] = err;
        }
        printf("%-14s %ld mismatches (300k random); 3 %% load: %d bursts, output within %.4f, %d short on, "
               "%d short off; 50 %% load: %d bursts, output within %.4f\n", "burst", bad, bursts[0], verr[0],
               short_on, short_off, bursts[1], verr[1]);
        if (bad || bursts[0] < 100 || verr[0] > 0.005 || short_on || short_off || bursts[1] != 0)
            fail = 1;
    }
    /* qrv: random inputs and states against the definition; then treq
     * ramped 200 -> 1500 -> 200 ticks with +-25 ticks of noise (tdem 300,
     * tring 100, nmax 10): the off time must end on a valley at or after
     * treq (or the last valley), and with h = 60 the valley must change
     * only at the 18 crossings of the ramp, against many with h = 0. */
    {
        long bad = 0;
        uint32_t s = 6061;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_qrv_t q = {1 + PLCG() % 15, (k & 1) ? PLCG() & 0x7fff : PLCG() & 255, PLCG() % 23 - 2, 0};
            mc_qrv_t o = q;
            int16_t tr = (k & 2) ? PLCG() & 0x7fff : PLCG() & 1023, td = (k & 4) ? PLCG() & 0x7fff : PLCG() & 1023;
            int16_t treq = (k & 8) ? PLCG() & 0x7fff : PLCG() & 8191;
            int16_t t = mc_qrv(&q, treq, td, tr);
            long tv[16];
            for (int v = 1; v <= 15; v++)
                tv[v] = td + tr / 2 + (long)(v - 1) * tr;
            int n = o.n < 1 ? 1 : o.n > o.nmax ? o.nmax : o.n, kk = o.nmax;
            for (int v = o.nmax; v >= 1; v--)
                if (tv[v] >= treq)
                    kk = v;
            if (kk > n || (kk < n && treq + o.h <= tv[n - 1]))
                n = kk;
            long te = tv[n] > 32767 ? 32767 : tv[n];
            bad += t != te || q.toff != te || q.n != n;
        }
#undef PLCG
        int changes[2], early = 0, offvalley = 0;
        for (int run = 0; run < 2; run++) {
            mc_qrv_t q = {10, run ? 60 : 0, 1, 0};
            uint32_t s2 = 5;
            int prev = 1;
            changes[run] = 0;
            for (int n = 0; n < 40000; n++) {
                double r = n < 20000 ? n / 20000.0 : (40000 - n) / 20000.0;
                s2 = s2 * 1103515245u + 12345u;
                int treq = (int)lround(200 + 1300 * r) + (int)(s2 >> 16) % 51 - 25;
                int t = mc_qrv(&q, (int16_t)treq, 300, 100);
                offvalley += (t - 350) % 100 != 0;
                early += t < treq && q.n != 10;
                changes[run] += q.n != prev;
                prev = q.n;
            }
        }
        printf("%-14s %ld mismatches (300k random); ramp with noise: %d valley changes with h 0, %d with h 60 "
               "(18 crossings), %d early, %d off a valley\n", "qrv", bad, changes[0], changes[1], early, offvalley);
        if (bad || changes[1] != 18 || changes[0] < 40 || early || offvalley)
            fail = 1;
    }
    /* catch: random inputs and states against the definition; then a
     * coasting rotor (back-EMF amplitude 0.3, noise 1 % of it, speed
     * +0.02 and -0.011 pi per sample; emin 0.02, ncnt 32, sh 3): spinning
     * must be reported after 32 samples with w within 2 % and th within
     * 0.6 degree (the noise alone moves it up to 0.57); back-EMF 0.005 (below emin) must give standstill after
     * 32 samples. */
    {
        long bad = 0;
        uint32_t s = 4411;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_catch_t c = {(frac16)(PLCG() & 0x7fff), PLCG() & 15, 2 + (PLCG() & 15), (k & 3) ? 0 : PLCG() & 3,
                            (k & 7) ? PLCG() % 41 - 20 : ((k & 8) ? 32767 : -32767), (frac16)PLCG(), 0, 0,
                            (frac32)((uint32_t)PLCG() << 16 | (uint32_t)PLCG())};
            if (k & 16)
                c.emin = (frac16)(c.emin >> 6);
            mc_catch_t o = c;
            frac16 va = (frac16)PLCG(), vb = (frac16)PLCG();
            if (k & 32)
                va >>= 7, vb >>= 7;
            int st = mc_catch(&c, va, vb);
            int big = (double)va * va + (double)vb * vb >= (double)o.emin * o.emin;
            frac16 th = mc_atan2(vb, va), dth = (frac16)(uint16_t)(th - o.th);
            int cnt = o.cnt, est = o.st;
            int64_t w = o.w32;
            if (est == 0) {
                if (big) {
                    cnt = cnt < 0 ? 0 : cnt;
                    cnt += cnt < 32767;
                    if (cnt == 2)
                        w = (int64_t)dth * 65536;
                    else if (cnt > 2)
                        w += (int64_t)floor(((double)dth * 65536 - (double)o.w32) / (1 << o.sh));
                    if (cnt >= o.ncnt)
                        est = 1;
                } else {
                    cnt = cnt > 0 ? 0 : cnt;
                    cnt -= cnt > -32767;
                    if (cnt <= -o.ncnt)
                        est = 2;
                }
            }
            bad += st != est || c.st != est || c.cnt != cnt || c.th != th || c.dth != dth || c.w32 != w;
        }
#undef PLCG
        int nst[3] = {-1, -1, -1}, sts[3];
        double werr[2] = {0, 0}, therr[2] = {0, 0};
        const double ws[3] = {0.02, -0.011, 0.02}, es[3] = {0.3, 0.3, 0.005};
        for (int run = 0; run < 3; run++) {
            mc_catch_t c = {FRAC16(0.02), 3, 32, 0, 0, 0, 0, 0, 0};
            uint32_t s2 = 17 + run;
            double th = 0.37;
            for (int n = 0; n < 200 && c.st == 0; n++) {
                th += ws[run];
                double a = th * M_PI, nz[2];
                for (int j = 0; j < 2; j++) {
                    s2 = s2 * 1103515245u + 12345u;
                    nz[j] = ((double)(s2 >> 16) / 65536 - 0.5) * 0.02 * es[run];
                }
                int st = mc_catch(&c, (frac16)lround((es[run] * cos(a) + nz[0]) * 32768),
                                  (frac16)lround((es[run] * sin(a) + nz[1]) * 32768));
                if (st && nst[run] < 0) {
                    nst[run] = n + 1;
                    if (run < 2) {
                        werr[run] = fabs((c.w32 / 65536.0 / 32768) / ws[run] - 1);
                        double e = remainder(q(c.th) - th, 2.0);
                        therr[run] = fabs(e) * 180;
                    }
                }
            }
            sts[run] = c.st;
        }
        printf("%-14s %ld mismatches (300k random); spinning +0.02: st %d after %d, w within %.2f %%, th within "
               "%.2f deg; -0.011: st %d after %d, w within %.2f %%, th within %.2f deg; 0.005 EMF: st %d after %d\n",
               "catch", bad, sts[0], nst[0], werr[0] * 100, therr[0], sts[1], nst[1], werr[1] * 100, therr[1],
               sts[2], nst[2]);
        if (bad || sts[0] != 1 || sts[1] != 1 || sts[2] != 2 || nst[0] != 32 || nst[1] != 32 || nst[2] != 32 ||
            werr[0] > 0.02 || werr[1] > 0.02 || therr[0] > 0.6 || therr[1] > 0.6)
            fail = 1;
    }
    /* mtpv: random inputs against the definition (built on mc_div and
     * mc_sqrt); then an IPM with ld 0.5, lq 1, psi 0.5 (k 0.5) over flux
     * limits f 0.1 .. 1: psid within 4 LSB (four floored steps) of the exact MTPV flux, and no
     * point on the flux circle (searched in steps of 0.001 degree) with
     * more than 0.03 % more torque (1 LSB is 0.03 % of f = 0.1); id and iqmax within 4 LSB of
     * (psid - psi) / ld and psiq / lq; an SPM (k 0) gives psid 0. */
    {
        long bad = 0;
        uint32_t s = 3133;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int n = 0; n < 200000; n++) {
            mc_mtpv_t m = {(frac16)PLCG(), (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff), (frac16)PLCG(),
                           (frac16)PLCG(), PLCG() & 3, (frac16)(PLCG() | 0x8000), 0, 0, 0, 0, 0};
            if (n & 1)
                m.k >>= PLCG() & 15;
            frac16 w = (n & 2) ? (frac16)PLCG() : (frac16)(PLCG() >> 6);
            frac16 id = mc_mtpv(&m, w);
            long q = labs(mc_div(m.vmax, w));
            long f = q > 32767 ? 32767 : q;
            long kf = (long)floor(2.0 * m.k * f / 65536);
            frac16 h = mc_sqrt((frac32)((long)floor((double)m.psi * m.psi / 8) + kf * kf));
            long psid = -mc_div((frac16)floor((double)kf * f / 65536), (frac16)((m.psi >> 2) + h));
            frac16 psiq = mc_sqrt((frac32)(2 * ((double)f * f - (double)psid * psid)));
            double g[2];
            long x[2] = {psid - m.psi < -32768 ? -32768 : psid - m.psi, psiq}, a[2] = {m.kd, m.kq};
            for (int j = 0; j < 2; j++) {
                double v = 2.0 * a[j] * x[j];
                for (int k = 0; k < m.sh; k++)
                    v = fmin(fmax(2 * v, -2147483648.0), 2147483647.0);
                g[j] = floor(v / 65536);
            }
            double ide = fmin(fmax(g[0], m.idmin), 0);
            bad += m.f != f || m.psid != psid || m.psiq != psiq || id != ide || m.id != ide || m.iqmax != g[1];
        }
#undef PLCG
        double perr = 0, topt = 0, cerr = 0;
        frac16 spm = -1;
        for (int j = 0; j <= 90; j++) {
            double fl = 0.1 + j * 0.01, ld = 0.5, lq = 1, psi = 0.5, k = 1 - ld / lq;
            mc_mtpv_t m = {FRAC16(0.1), FRAC16(0.5), FRAC16(0.5), 16384, 8192, 2, -32768, 0, 0, 0, 0, 0};
            long wl = lround(0.1 / fl * 32768);
            if (wl > 32767)
                continue;
            frac16 w = (frac16)wl;
            mc_mtpv(&m, w);
            double f = q(m.f), pd = (psi - sqrt(psi * psi + 8 * k * k * f * f)) / (4 * k);
            perr = fmax(perr, fabs(q(m.psid) - pd) * 32768);
            double tbest = 0;
            for (int t = 0; t <= 180000; t++) {
                double th = t * 0.001 * M_PI / 180, d = f * cos(th), qq = f * sin(th);
                tbest = fmax(tbest, qq * (d * (1 / lq - 1 / ld) + psi / ld));
            }
            double d = q(m.psid), qq = q(m.psiq), tm = qq * (d * (1 / lq - 1 / ld) + psi / ld);
            topt = fmax(topt, tbest / tm - 1);
            cerr = fmax(cerr, fabs(q(m.id) - fmax((d - psi) / ld, -1)) * 32768);
            cerr = fmax(cerr, fabs(q(m.iqmax) - fmin(qq / lq, 1)) * 32768);
            if (j == 50) {
                m.k = 0;
                mc_mtpv(&m, w);
                spm = m.psid;
            }
        }
        printf("%-14s %ld mismatches (200k random); IPM: psid within %.2f LSB of exact, best torque on the "
               "circle %.4f %% above, id and iqmax within %.2f LSB; SPM psid %d\n", "mtpv", bad, perr, topt * 100,
               cerr, spm);
        if (bad || perr > 4 || topt > 3e-4 || cerr > 4 || spm != 0)
            fail = 1;
    }
    /* stall: random inputs and states against the definition; then an
     * observer at speed 0.3 (kemf 0.8, band 0.5 .. 1.5) with 15 % amplitude
     * noise: no fault in 100k samples; a locked rotor (back-EMF 5 % of the
     * expected) and a diverged estimate (speed reported 2.5 times too
     * high) must fault after nmax = 100 samples; a locked rotor below wmin
     * must not. */
    {
        long bad = 0;
        uint32_t s = 2718;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_stall_t t = {(frac16)PLCG(), (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff),
                            (frac16)((k & 1) ? PLCG() & 0x7fff : PLCG() & 1023), 1 + (PLCG() & 31),
                            (k & 7) ? PLCG() & 31 : 32767, PLCG() & 1};
            mc_stall_t o = t;
            frac16 w = (frac16)PLCG(), ea = (frac16)PLCG(), eb = (frac16)PLCG();
            if (k & 2)
                ea >>= PLCG() & 7, eb >>= PLCG() & 7;
            int r = mc_stall(&t, ea, eb, w);
            int cnt = o.cnt, flt = o.fault;
            if (labs(w) >= o.wmin) {
                double ax = fmin(fabs(floor(2.0 * o.kemf * w / 65536)), 32767);
                double lo = floor(2.0 * o.klo * ax / 65536), hi = fmin(ax + floor(2.0 * o.khm * ax / 65536), 32767);
                double e2 = (double)ea * ea + (double)eb * eb;
                if (e2 < lo * lo || e2 > hi * hi) {
                    cnt += cnt < 32767;
                    if (cnt >= o.nmax)
                        flt = 1;
                } else if (cnt > 0)
                    cnt--;
            }
            bad += r != flt || t.fault != flt || t.cnt != cnt;
        }
#undef PLCG
        int when[4];
        const double amp[4] = {1, 0.05, 0.4, 0.05}, wr[4] = {0.3, 0.3, 0.75, 0.03};
        for (int run = 0; run < 4; run++) {
            mc_stall_t t = {FRAC16(0.8), FRAC16(0.5), FRAC16(0.5), FRAC16(0.05), 100, 0, 0};
            uint32_t s2 = 1 + run;
            when[run] = -1;
            for (int n = 0; n < 100000 && when[run] < 0; n++) {
                s2 = s2 * 1103515245u + 12345u;
                double a = 0.8 * 0.3 * amp[run] * (1 + 0.3 * ((double)(s2 >> 16) / 65536 - 0.5)), th = n * 0.01;
                if (mc_stall(&t, (frac16)lround(a * cos(th) * 32768), (frac16)lround(a * sin(th) * 32768),
                             FRAC16(wr[run])))
                    when[run] = n + 1;
            }
        }
        printf("%-14s %ld mismatches (300k random); running: fault %s; locked rotor: fault after %d; "
               "diverged: after %d; locked below wmin: %s\n", "stall", bad, when[0] < 0 ? "never" : "YES",
               when[1], when[2], when[3] < 0 ? "never" : "YES");
        if (bad || when[0] >= 0 || when[1] != 100 || when[2] != 100 || when[3] >= 0)
            fail = 1;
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
            mc_framp_t r = {(frac16)PLCG(), (k & 1) ? 1 + (PLCG() & 0x7ffe) : 1 + (PLCG() & 15), 0, 0,
                            (frac32)((uint32_t)(PLCG() & 0x7fff) << 16 | (uint32_t)(PLCG() & 0xffff)), 0,
                            (frac32)((uint32_t)PLCG() << 16 | (uint32_t)(PLCG() & 0xffff))};
            if (k & 2)
                r.imax >>= PLCG() & 31;
            if (k & 4)
                r.incr = (frac32)((uint32_t)(PLCG() & 0x7fff) << 16 | (uint32_t)(PLCG() & 0xffff)) >> (PLCG() & 31);
            mc_framp_t o = r;
            frac16 tg = (k & 8) ? o.tprev : (frac16)PLCG();
            frac16 y = mc_framp(&r, tg);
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
            mc_framp_t r = {0, 1000, 0, 0, run == 1 ? 1 << 20 : INT32_MAX, 0, 0};
            frac16 tg = FRAC16(0.9);
            int changed = 0;
            for (int n = 0; n < 5000; n++) {
                if (run == 2 && n == 500)
                    tg = FRAC16(-0.3), changed = n;
                mc_framp(&r, tg);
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
            mc_fir_t f = {c, buf, (int16_t)n, 0};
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
                bad += mc_fir(&f, x) != e;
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
            mc_fir_t f = {c, buf, 31, 0};
            double pk = 0;
            for (int i = 0; i < 2000; i++) {
                frac16 y = mc_fir(&f, (frac16)lround(0.5 * sin(2 * M_PI * fr[j] * i) * 32768));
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
            mc_3ph_t v = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG()}, u;
            if (k & 1)
                v.b = (frac16)(v.a + (PLCG() >> 4)), v.c = (frac16)(v.a - (PLCG() >> 4));
            frac16 dnp = (k & 2) ? (frac16)PLCG() : (frac16)(PLCG() >> 5);
            frac16 r = mc_svm3l(&v, dnp, &u);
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
                mc_3ph_t v = {(frac16)lround(m * cos(th) * 32767), (frac16)lround(m * cos(th - 2 * M_PI / 3) * 32767),
                              (frac16)lround(m * cos(th + 2 * M_PI / 3) * 32767)}, u, un;
                frac16 o = mc_svm3l(&v, 0, &u);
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
                frac16 o2 = mc_svm3l(&v, 4000, &un);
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
     * (sines from mc_sincos); then a sine of freq 131 (period 500.3
     * calls) ramping from 0 to amplitude 0.8 at 40 LSB per call: amp at
     * 0.8 after ceil(26214 / 40) = 656 calls, 2 rising zero crossings in
     * 1001 calls (1.0 expected per 500.3), peak within 4 LSB of 0.8; the
     * three-phase mode sums to within 12 LSB of 0 (three sines of up to
     * 3.5 LSB error and three floors). */
    {
        long bad = 0;
        uint32_t s = 6464;
#define SINQ(x) (mc_sincos((frac16)(x), &scr), scr.sin)
        mc_sincos_t scr;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_refgen_t g = {k % 8, (int16_t)PLCG(), (frac16)PLCG(), (frac16)(PLCG() & 0x7fff), (frac16)PLCG(),
                             (frac16)(PLCG() & 0x7fff), (uint16_t)PLCG(), (frac16)PLCG(), 0, 7, 9};
            if (k & 8)
                g.offset >>= 3, g.atgt >>= 1;
            mc_refgen_t o = g;
            frac16 r = mc_refgen(&g);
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
        mc_refgen_t g = {1, 131, FRAC16(0.8), 40, 0, 0, 0, 0, 0, 0, 0};
        int tamp = -1, zc = 0;
        frac16 prev = 0, pk = 0;
        for (int n = 0; n < 3000; n++) {
            frac16 y = mc_refgen(&g);
            if (g.amp == FRAC16(0.8) && tamp < 0)
                tamp = n + 1;
            if (n >= 1000 && n < 2001 && prev < 0 && y >= 0)
                zc++;
            if (n >= 1000)
                pk = y > pk ? y : pk;
            prev = y;
        }
        mc_refgen_t g3 = {6, 997, FRAC16(0.9), 32767, 0, 0, 0, 0, 0, 0, 0};
        long sum3 = 0;
        for (int n = 0; n < 5000; n++) {
            mc_refgen(&g3);
            long t = labs((long)g3.y1 + g3.y2 + g3.y3);
            sum3 = t > sum3 ? t : sum3;
        }
        printf("%-14s %ld mismatches (300k random, all modes); amplitude reached after %d calls (656), %d rising "
               "crossings in 1001 calls, peak %d (0.8 = 26214), three-phase sum within %ld LSB\n", "refgen", bad,
               tamp, zc, pk, sum3);
        if (bad || tamp != 656 || zc != 2 || abs(pk - 26214) > 4 || sum3 > 12)
            fail = 1;
    }
    /* ipd: random inputs against the definition (the angle through
     * mc_atan2); then synthetic pulse currents I0 + I2 cos 2(phi - th) +
     * I1 cos(phi - th) for 3600 rotor angles: worst angle error, and the
     * polarity must always be right; then with 20 LSB of noise. */
    {
        long bad = 0;
        uint32_t s = 9797;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            frac16 ip[6];
            for (int j = 0; j < 6; j++)
                ip[j] = (frac16)((k & 1) ? (frac16)PLCG() >> (PLCG() & 15) : 16000 + (PLCG() & 1023));
            if ((k & 63) == 0)
                for (int j = 0; j < 6; j++)
                    ip[j] = (k & 64) ? -32768 : 32767;
            int64_t c[2], sn[2];
            int64_t p03 = ip[0] + ip[3], p14 = ip[1] + ip[4], p25 = ip[2] + ip[5];
            int64_t m03 = ip[0] - ip[3], m14 = ip[1] - ip[4], m25 = ip[2] - ip[5];
            c[0] = 2 * p03 - p14 - p25, sn[0] = (28378 * (p14 - p25)) >> 14;
            c[1] = 2 * m03 + m14 - m25, sn[1] = (28378 * (m14 + m25)) >> 14;
            int t[2];
            for (int h = 0; h < 2; h++) {
                int64_t a = c[h], b = sn[h];
                if (a == 0 && b == 0) {
                    t[h] = 0;
                    continue;
                }
                while (llabs(a) > 16383 || llabs(b) > 16383)
                    a >>= 1, b >>= 1;
                while (llabs(a) <= 8191 && llabs(b) <= 8191)
                    a *= 2, b *= 2;
                t[h] = mc_atan2((frac16)b, (frac16)a);
            }
            int ta = t[0] >> 1, d = (int16_t)(ta - t[1]);
            if (d > 16384 || d < -16384)
                ta = (int16_t)(ta ^ 0x8000);
            bad += mc_ipd(ip) != ta;
        }
#undef PLCG
        double worst = 0, worstn = 0;
        int flips = 0, flipsn = 0;
        uint32_t s2 = 77;
        for (int n = 0; n < 3600; n++) {
            double th = n * M_PI / 1800;
            for (int noisy = 0; noisy < 2; noisy++) {
                frac16 ip[6];
                for (int j = 0; j < 6; j++) {
                    double ph = j * M_PI / 3, e = 0;
                    if (noisy) {
                        s2 = s2 * 1103515245u + 12345u;
                        e = 40.0 * ((double)(s2 >> 16) / 65536 - 0.5);
                    }
                    ip[j] = (frac16)lround(16000 + 800 * cos(2 * (ph - th)) + 300 * cos(ph - th) + e);
                }
                double err = fmod(mc_ipd(ip) * M_PI / 32768 - th + 5 * M_PI, 2 * M_PI) - M_PI;
                if (fabs(err) > M_PI / 2)
                    noisy ? flipsn++ : flips++;
                else if (noisy)
                    worstn = fmax(worstn, fabs(err) * 180 / M_PI);
                else
                    worst = fmax(worst, fabs(err) * 180 / M_PI);
            }
        }
        printf("%-14s %ld mismatches (300k random); I2/I0 5%%, I1/I0 1.9%%: max error %.3f deg, polarity "
               "wrong %d/3600; 20 LSB noise: max error %.2f deg, polarity wrong %d\n", "ipd", bad, worst, flips,
               worstn, flipsn);
        if (bad || worst > 0.1 || flips || worstn > 2 || flipsn)
            fail = 1;
    }
    /* shed: random inputs and states against the definition; then a load
     * ramp from 0 to 1 and back with ion 0.25 and 4 phases: the phase
     * count must rise at once at 0.25, 0.5, 0.75 and fall dwell calls after
     * the load is below the thresholds minus hyst, with no chatter. */
    {
        long bad = 0;
        uint32_t s = 4242;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            int nmax = 1 + (PLCG() & 7);
            mc_shed_t t = {nmax, (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & ((k & 1) ? 0x7fff : 0x3ff)),
                           (k & 2) ? PLCG() & 15 : PLCG() & 0x7fff, 1 + PLCG() % nmax,
                           (k & 12) ? PLCG() & 15 : 32767};
            if (k & 16)
                t.ion >>= PLCG() & 7;
            mc_shed_t o = t;
            frac16 i = (frac16)PLCG();
            uint16_t ph[8];
            int r = mc_shed(&t, i, ph);
            int n = o.n, cnt = o.cnt;
            if (n < o.nmax && i > (long)n * o.ion)
                n++, cnt = 0;
            else if (n > 1 && i < (long)(n - 1) * o.ion - o.hyst) {
                cnt += cnt < 32767;
                if (cnt >= o.dwell)
                    n--, cnt = 0;
            } else
                cnt = 0;
            bad += r != n || t.n != n || t.cnt != cnt;
            for (int j = 0; j < nmax; j++)
                bad += ph[j] != (j < n ? (uint16_t)(j * (n == 1 ? 0 : 65536 / n)) : 0);
        }
#undef PLCG
        mc_shed_t t = {4, FRAC16(0.25), FRAC16(0.02), 50, 1, 0};
        uint16_t ph[4];
        int up[4] = {0}, dn[4] = {0}, changes = 0, last = 1, ok3 = 1;
        for (int n = 0; n < 4000; n++) {
            double load = n < 2000 ? n / 2000.0 : (4000 - n) / 2000.0;
            int r = mc_shed(&t, (frac16)lround(fmin(load, 0.99997) * 32768), ph);
            if (r > last)
                up[r - 1] = n;
            if (r < last)
                dn[r] = n;
            changes += r != last;
            last = r;
            if (r == 3 && (ph[1] != 21845 || ph[2] != 43690 || ph[3] != 0))
                ok3 = 0;
        }
        /* rises after 0.25 * 2000 = 500, 1000, 1500; falls when the load is
         * below 0.73, 0.48, 0.23 (from n = 2541, 3041, 3541) for 50 calls */
        printf("%-14s %ld mismatches (300k random); load ramp: up at %d %d %d, down at %d %d %d, %d changes, "
               "3-phase offsets %s\n", "shed", bad, up[1], up[2], up[3], dn[3], dn[2], dn[1], changes,
               ok3 ? "ok" : "WRONG");
        if (bad || up[1] != 501 || up[2] != 1001 || up[3] != 1501 || changes != 6 || !ok3 ||
            dn[3] != 2590 || dn[2] != 3090 || dn[1] != 3590)
            fail = 1;
    }
    /* srllc: random inputs and states against the definition; then a
     * simulated secondary: the current conducts tc ticks per half period,
     * the body diode for tc - ton when ton < tc, a reversal when ton > tc.
     * Enabled by a load step, ton must settle within tgt + kup below tc
     * without a reversal; a 10 % drop of tc must give ceil(90 / kdn) = 3 reversals;
     * then the load falls below ioff and the SR switches off. */
    {
        long bad = 0;
        uint32_t s = 6161;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_srllc_t t = {PLCG() & 63, PLCG() & ((k & 1) ? 0x7fff : 15), PLCG() & ((k & 2) ? 0x7fff : 63),
                            (k & 4) ? (frac16)PLCG() : PLCG() & 255, (k & 8) ? PLCG() & 0x7fff : PLCG() & 63,
                            (frac16)PLCG(), (frac16)PLCG(), PLCG() & 1, (frac16)PLCG()};
            if (t.ioff > t.ion) {
                frac16 x = t.ion;
                t.ion = t.ioff, t.ioff = x;
            }
            mc_srllc_t o = t;
            uint16_t per = (uint16_t)PLCG();
            int16_t tbd = (frac16)PLCG() >> (PLCG() & 15);
            frac16 i = (frac16)PLCG();
            int r = mc_srllc(&t, per, tbd, i);
            int en = i > o.ion ? 1 : i < o.ioff ? 0 : o.en, ton;
            if (!en)
                ton = o.tmin;
            else {
                long x = o.ton, tmax = (long)(per >> 1) - o.tdead;
                if (tbd < 0)
                    x -= o.kdn;
                else if (tbd > o.tgt)
                    x += o.kup;
                x = x > tmax ? tmax : x;
                ton = x < o.tmin ? o.tmin : (int)x;
            }
            bad += r != (en ? ton : 0) || t.en != en || t.ton != ton;
        }
#undef PLCG
        mc_srllc_t t = {4, 2, 40, 50, 30, FRAC16(0.1), FRAC16(0.05), 0, 0};
        int tc = 900, rev = 0, rev2 = 0, settled = -1, r = 0, off = -1;
        for (int n = 0; n < 3000; n++) {
            int tbd = r == 0 ? 0 : r < tc ? tc - r : -1;
            frac16 i = n < 100 ? FRAC16(0.02) : n < 2500 ? FRAC16(0.3) : FRAC16(0.03);
            if (n == 1500)
                tc = 810;
            r = mc_srllc(&t, 2000, tbd, i);
            if (tbd < 0)
                n < 1500 ? rev++ : rev2++;
            if (settled < 0 && n < 1500 && r >= tc - t.tgt - t.kup)
                settled = n;
            if (n == 1499 && (r < tc - t.tgt - t.kup || r > tc))
                settled = 99999;
            if (off < 0 && n >= 2500 && r == 0)
                off = n;
        }
        printf("%-14s %ld mismatches (300k random); simulated SR: settled at call %d, %d reversals; "
               "conduction -10 %%: %d reversal(s), ton %d; off at call %d\n", "srllc", bad, settled, rev, rev2,
               t.ton, off);
        if (bad || settled < 0 || settled > 1000 || rev || rev2 != 3 || off != 2500)
            fail = 1;
    }
    /* pffd: random inputs and states against the definition; then a boost
     * PFC simulated per PWM period, i += 2 (|vac| - (1 - d) vbus) (kl 0.5),
     * vac 0.5 sin, vbus 0.8, 400 periods per mains cycle, iref 0.4 |sin|
     * one period ahead, dpi = 0.3 (iref - i): rms current error over the
     * second cycle with the feedforward and without (kff 0). */
    {
        long bad = 0;
        uint32_t s = 7272;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_pffd_t t = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(),
                           (frac16)PLCG()};
            if (k & 1)
                t.dmin = -32768, t.dmax = 32767;
            mc_pffd_t o = t;
            frac16 vac = (frac16)PLCG(), vb = (frac16)PLCG(), ir = (frac16)PLCG();
            if (k & 2)
                vb = (frac16)(PLCG() & 0x7fff);
            if ((k & 63) == 0)
                vac = -32768, ir = 32767, o.iprev = t.iprev = -32768;
            frac16 r = mc_pffd(&t, vac, vb, ir);
            long di = (long)ir - o.iprev;
            di = di > 32767 ? 32767 : di < -32768 ? -32768 : di;
            long vl = ((long)o.kl * di) >> 15, num = labs((long)vac) - vl;
            num = num > 32767 ? 32767 : num < -32768 ? -32768 : num;
            long q = mc_div((frac16)num, vb), dff = 32767 - q;
            dff = dff > 32767 ? 32767 : dff;
            long d = (((long)o.kff * dff) >> 15) + o.dpi;
            d = d > o.dmax ? o.dmax : d;
            d = d < o.dmin ? o.dmin : d;
            bad += r != d || t.iprev != ir;
        }
#undef PLCG
        double rms[2];
        for (int ff = 0; ff < 2; ff++) {
            mc_pffd_t t = {ff ? 32767 : 0, 16384, 0, 32767, 0, 0};
            double i = 0, e2 = 0;
            for (int n = 0; n < 800; n++) {
                double vac = 0.5 * sin(2 * M_PI * n / 400);
                double ir = 0.4 * fabs(sin(2 * M_PI * n / 400)), irn = 0.4 * fabs(sin(2 * M_PI * (n + 1) / 400));
                if (n >= 400)
                    e2 += (ir - i) * (ir - i);
                t.dpi = (frac16)lround(fmax(fmin(0.3 * (ir - i), 0.99), -1) * 32768);
                frac16 d = mc_pffd(&t, (frac16)lround(vac * 32768), FRAC16(0.8), (frac16)lround(irn * 32768));
                i += 2 * (fabs(vac) - (1 - d / 32768.0) * 0.8);
                i = fmax(i, 0);                         /* diode: no negative current */
            }
            rms[ff] = sqrt(e2 / 400) * 32768;
        }
        printf("%-14s %ld mismatches (300k random); simulated boost PFC, rms current error: %.1f LSB with "
               "feedforward, %.0f LSB PI only\n", "pffd", bad, rms[1], rms[0]);
        if (bad || rms[1] > 30 || rms[0] < 100 * rms[1])
            fail = 1;
    }
    /* lclad: random inputs and states against the definition; then an LCL
     * filter (L1 = L2 = 1, C = 5.07: resonance at fs / 10, no losses,
     * grid shorted) integrated in 200 steps per sample after a 0.1 step of
     * uref: the ringing of vc around its mean u L2 / (L1 + L2) in samples
     * 150..200 against samples 0..50, without (kd 0) and with damping (kd 0.5; kd 2 is unstable). */
    {
        long bad = 0;
        uint32_t s = 8383;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_lclad_t t = {(frac16)PLCG(), (frac16)PLCG(), PLCG() & 15, (frac16)PLCG(),
                            (frac32)((uint32_t)PLCG() << 16 | (uint32_t)(PLCG() & 0xffff))};
            if (k & 1)
                t.kc >>= 4, t.kd >>= 4;
            mc_lclad_t o = t;
            frac16 ur = (frac16)PLCG(), vc = (frac16)PLCG();
            frac16 r = mc_lclad(&t, ur, vc);
            long dv = (long)vc - o.vprev;
            dv = dv > 32767 ? 32767 : dv < -32768 ? -32768 : dv;
            long icr = ((long)o.kc * dv) >> 12;
            icr = icr > 32767 ? 32767 : icr < -32768 ? -32768 : icr;
            int64_t f = o.icf + ((((int64_t)icr << 16) - o.icf) >> o.sh);
            long u = (long)ur - (((long)o.kd * (frac16)(f >> 16)) >> 12);
            u = u > 32767 ? 32767 : u < -32768 ? -32768 : u;
            bad += r != u || t.icf != f || t.vprev != vc;
        }
#undef PLCG
        double ring[2][2];
        for (int damp = 0; damp < 2; damp++) {
            mc_lclad_t t = {(int16_t)lround(5.07 * 4096), damp ? 2048 : 0, 1, 0, 0};
            double i1 = 0, i2 = 0, vc = 0, cap = 5.07, h = 1.0 / 200;
            ring[damp][0] = ring[damp][1] = 0;
            for (int n = 0; n < 200; n++) {
                double dev = fabs(vc - 0.05);
                if (n < 50)
                    ring[damp][0] = fmax(ring[damp][0], dev);
                if (n >= 150)
                    ring[damp][1] = fmax(ring[damp][1], dev);
                double u = mc_lclad(&t, FRAC16(0.1), (frac16)lround(vc * 32768)) / 32768.0;
                for (int j = 0; j < 200; j++) {
                    i1 += h * (u - vc);
                    i2 += h * vc;
                    vc += h * (i1 - i2) / cap;
                }
            }
        }
        printf("%-14s %ld mismatches (300k random); LCL step, vc ringing late / early: %.3f undamped, %.4f "
               "damped\n", "lclad", bad, ring[0][1] / ring[0][0], ring[1][1] / ring[1][0]);
        if (bad || ring[0][1] / ring[0][0] < 0.9 || ring[1][1] / ring[1][0] > 0.005)
            fail = 1;
    }
    /* dtq: random inputs and states against the definition, and the
     * sector against atan2 away from the lines; then an idealised drive:
     * the stator flux moves by 0.01 along the chosen vector per sample, the
     * rotor flux (0.45) turns once per 1000 samples, torque = rotor x
     * stator flux. After settling, the flux amplitude and the torque must
     * stay near their bands and the mean torque near the reference. */
    {
        long bad = 0, sbad = 0;
        uint32_t s = 1919;
        static const int vo[4] = {4, 2, 5, 1}, zv[8] = {0, 0, 7, 0, 7, 0, 7, 7}, sws[8] = {0, 1, 3, 2, 6, 4, 5, 7};
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_dtq_t t = {(frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & ((k & 1) ? 0x7fff : 0x3ff)),
                          (frac16)(PLCG() & 0x7fff), PLCG() & 1, (PLCG() % 3) - 1, PLCG() & 7, 0};
            mc_dtq_t o = t;
            frac16 pa = (frac16)PLCG(), pb = (frac16)PLCG(), et = (frac16)PLCG();
            if (k & 2)
                pa >>= PLCG() & 15, pb >>= PLCG() & 15, et >>= PLCG() & 15;
            if ((k & 63) == 0)
                pa = pb = -32768;
            int r = mc_dtq(&t, pa, pb, et);
            double m = (double)pa * pa + (double)pb * pb;
            long hi = o.psir + o.hf, lo = o.psir - o.hf;
            hi = hi > 32767 ? 32767 : hi;
            lo = lo < 0 ? 0 : lo;
            int cf = m > (double)hi * hi ? 0 : m < (double)lo * lo ? 1 : o.cf;
            int ct = et > o.ht ? 1 : et < -o.ht ? -1 : ((o.ct == 1 && et <= 0) || (o.ct == -1 && et >= 0)) ? 0 : o.ct;
            double u = 56756.0 * pb, p = 32768.0 * pa;
            int sec = u >= p ? (pa > 0 ? 1 : u > -p ? 2 : 3) : (pa < 0 ? 4 : u < -p ? 5 : 0);
            double ang = atan2(pb, pa) * 180 / M_PI;
            double fr = fmod(ang + 30 + 720, 60);
            if (fr > 0.01 && fr < 59.99 && (pa || pb) && (int)(fmod(ang + 30 + 720, 360) / 60) != sec)
                sbad++;
            int v = ct ? (sec + vo[2 * cf + (ct > 0)]) % 6 + 1 : zv[o.v];
            bad += r != v || t.v != v || t.cf != cf || t.ct != ct || t.sw != sws[v];
        }
#undef PLCG
        mc_dtq_t t = {FRAC16(0.5), FRAC16(0.01), FRAC16(0.005), 0, 0, 0, 0};
        double sa = 0.45, sb = 0, fmin_ = 1, fmax_ = 0, tmin = 1, tmax = -1, tsum = 0, tref = 0.05;
        int nz = 0, sw = 0, last = 0;
        for (int n = 0; n < 4000; n++) {
            double th = 2 * M_PI * n / 1000, ra = 0.45 * cos(th), rb = 0.45 * sin(th);
            double tq = ra * sb - rb * sa, amp = hypot(sa, sb);
            if (n >= 1000) {
                fmin_ = fmin(fmin_, amp), fmax_ = fmax(fmax_, amp);
                tmin = fmin(tmin, tq), tmax = fmax(tmax, tq), tsum += tq;
            }
            int v = mc_dtq(&t, (frac16)lround(sa * 32768), (frac16)lround(sb * 32768),
                           (frac16)lround((tref - tq) * 32768));
            if (n >= 1000) {
                nz += v == 0 || v == 7;
                sw += __builtin_popcount((unsigned)(t.sw ^ last));
            }
            last = t.sw;
            if (v && v != 7) {
                sa += 0.01 * cos((v - 1) * M_PI / 3);
                sb += 0.01 * sin((v - 1) * M_PI / 3);
            }
        }
        printf("%-14s %ld mismatches, sector %ld wrong (300k random); drive: flux %.4f .. %.4f (band 0.49 .. "
               "0.51), torque %.4f .. %.4f mean %.4f (ref 0.05, band 0.005), zero vectors %d %%, %.2f switchings "
               "per sample\n", "dtq", bad, sbad, fmin_, fmax_, tmin, tmax, tsum / 3000, nz / 30, sw / 3000.0);
        if (bad || sbad || fmin_ < 0.48 || fmax_ > 0.52 || fabs(tsum / 3000 - tref) > 0.005 || tmin < 0.04 ||
            tmax > 0.06)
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
            mc_mpc_t t = {(frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff),
                          (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), PLCG() % 7,
                          0, 0, 0, 0, 0, 0, 0};
            if (k & 1)
                t.kv >>= 4, t.kr >>= 6;
            mc_mpc_t o = t;
            frac16 ia = (frac16)PLCG(), ib = (frac16)PLCG();
            if ((k & 63) == 0)
                ia = ib = -32768, o.ea = t.ea = 32767;
            int r = mc_mpc(&t, ia, ib);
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
        mc_mpc_t t = {1638, 33, 32767, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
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
            int v = mc_mpc(&t, (frac16)lround(ia * 32768), (frac16)lround(ib * 32768));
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
    /* soc: random inputs and states against the definition; then a cell:
     * linear OCV curve (table of 17), SoC start 0.9 while the counter
     * starts at 0.6 (wrong by 0.3); discharge at 0.5 for 10000 calls must
     * count exactly 2 k i per call, then at rest the count must converge
     * to the OCV SoC within 2 LSB. */
    {
        static frac16 ocv[17];
        for (int j = 0; j < 17; j++)
            ocv[j] = (frac16)(j * 2048 > 32767 ? 32767 : j * 2048);     /* v -1..1 -> SoC 0..1 */
        long bad = 0;
        uint32_t s = 3131;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_soc_t t = {(frac16)PLCG(), (frac16)(PLCG() & 0x7fff), PLCG() & 7, (k & 6) ? PLCG() & 7 : 32767,
                          (frac16)PLCG(), 4, ocv,
                          (frac32)((uint32_t)(PLCG() & 0x7fff) << 16 | (uint32_t)(PLCG() & 0xffff))};
            if (k & 1)
                t.k >>= 8, t.kocv >>= 4;
            mc_soc_t o = t;
            frac16 i = (frac16)PLCG(), v = (frac16)PLCG();
            if (k & 8)
                i >>= 10;
            if ((k & 63) == 0)
                i = -32768, o.k = t.k = -32768;
            frac16 r = mc_soc(&t, i, v);
            int64_t q = (int64_t)o.soc + 2 * (int64_t)o.k * i;
            q = q < 0 ? 0 : q > 0x7fffffff ? 0x7fffffff : q;
            int cnt = labs(i) < o.irest ? (o.cnt < 32767 ? o.cnt + 1 : 32767) : 0;
            if (cnt >= o.nrest) {
                long e = (long)mc_lut1d(ocv, v, 4) - (long)(q >> 16);
                e = e > 32767 ? 32767 : e < -32768 ? -32768 : e;
                q += 2 * (int64_t)o.kocv * e;
                q = q < 0 ? 0 : q > 0x7fffffff ? 0x7fffffff : q;
            }
            bad += r != (frac16)(q >> 16) || t.soc != q || t.cnt != cnt;
        }
#undef PLCG
        mc_soc_t t = {2, 328, 100, 0, 64, 4, ocv, (frac32)(0.6 * 2147483648.0)};
        double cell = 0.9;
        frac32 s0 = t.soc;
        for (int n = 0; n < 10000; n++) {
            cell -= 2.0 * 2 * 16384 / 2147483648.0;
            mc_soc(&t, -16384, (frac16)lround((2 * cell - 1) * 32768));
        }
        long counted = (long)(s0 - t.soc);
        int r = 0, conv = -1;
        for (int n = 0; n < 20000; n++) {
            r = mc_soc(&t, 0, (frac16)lround((2 * cell - 1) * 32768));
            if (conv < 0 && fabs(r - cell * 32768) <= 2)
                conv = n;
        }
        printf("%-14s %ld mismatches (300k random); 10000 calls at -0.5: counted %ld (exact %ld); at rest the "
               "count (0.3 off) reaches the OCV SoC after %d calls, then %.1f LSB off\n", "soc", bad, counted,
               10000L * 2 * 2 * 16384, conv, fabs(r - cell * 32768));
        if (bad || counted != 10000L * 2 * 2 * 16384 || conv < 0 || fabs(r - cell * 32768) > 2)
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
                mc_sinc_t f = {(int16_t)nd, (int16_t)sh, 0, 0, 2048u * nd * nd * nd, 0, 0, 0, 0, 0, 0};
                int words = run == 3 ? 2000 : 600, thr = run == 0 ? 32768 : run == 1 ? 6000 : 60000;
                for (int w = 0; w < words; w++) {
                    uint16_t wd = 0;
                    for (int j = 0; j < 16; j++) {
                        int b = run == 3 ? 1 : (PLCG() & 0xffff) < thr;
                        bitv[16 * w + j] = (uint8_t)b;
                        wd = (uint16_t)(wd | b << (15 - j));
                    }
                    frac16 y = mc_sinc(&f, wd);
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
        mc_sinc_t f = {4, 10, 0, 0, 2048u * 64, 0, 0, 0, 0, 0, 0};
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
            frac16 y = mc_sinc(&f, wd);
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
            mc_fll_t t = {(frac16)PLCG(), (frac16)PLCG(), (frac16)(1 + (PLCG() & 0x7ffe)), wa < wb ? wa : wb,
                          wa < wb ? wb : wa, (frac16)PLCG(), (frac16)PLCG(), 0, 0, (int16_t)(PLCG() & 15),
                          (frac32)((uint32_t)PLCG() << 16 | (uint16_t)PLCG()),
                          (frac32)((uint32_t)PLCG() << 16 | (uint16_t)PLCG()),
                          (frac32)((uint32_t)PLCG() << 16 | (uint16_t)PLCG())};
            if (k & 1)
                t.g = (frac16)(t.g >> 4), t.al >>= 3, t.be >>= 3;
            if ((k & 255) == 0)
                t.g = -32768, t.amin = 1, t.sh = 0;
            mc_fll_t o = t;
            frac16 v = (frac16)PLCG();
            frac16 r = mc_fll(&t, v);
            int64_t wt = S16(((int64_t)o.w * 25736) >> 13), ah = o.al >> 16, bh = o.be >> 16;
            int64_t d = S16(v - ah), err = S16(((4 * o.k * d) >> 16) - bh);
            int64_t al = S32(o.al + 2 * wt * err), ah2 = al >> 16;
            int64_t be = S32(o.be + 2 * wt * ah2), q = (o.be + be) >> 17;
            int64_t e = S16((d * q) >> 15), a2 = S16((ah2 * ah2 + q * q) >> 15);
            a2 = a2 < o.amin ? o.amin : a2;
            int64_t n = mc_div((frac16)e, (frac16)a2);
            int64_t wi = S32(o.wi - ((2 * o.g * n) >> o.sh));
            int64_t w = o.wff + (wi >> 16);
            w = w > o.wmax ? o.wmax : w;
            w = w < o.wmin ? o.wmin : w;
            bad += r != w || t.w != w || t.al != al || t.be != be || t.wi != wi || t.f != ah2 || t.q != q;
        }
#undef S16
#undef S32
#undef PLCG
        mc_fll_t t = {23170, 1024, 64, 100, 1000, 328, 328, 0, 0, 8, 0, 0, 0};
        double ph = 0, f = 52, amp = 0.8;
        int lock[3] = {-1, -1, -1}, wr = 0;
        double eres[3] = {0, 0, 0};
        for (int seg = 0; seg < 3; seg++) {
            f = seg == 1 ? 48 : 52;
            amp = seg == 2 ? 0.1 : 0.8;
            double wtrue = 2 * f / 10000 * 32768;
            for (int n = 0; n < 10000; n++) {
                ph += 2 * M_PI * f / 10000;
                wr = mc_fll(&t, (frac16)lround(amp * 32767 * cos(ph)));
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
            mc_tj_t t;
            t.vce0 = (frac16)PLCG(), t.r = (frac16)PLCG(), t.ksw = (frac16)PLCG(), t.tc = (frac16)PLCG();
            for (int j = 0; j < 4; j++) {
                t.rth[j] = (frac16)PLCG(), t.a[j] = (frac16)PLCG();
                t.t[j] = (frac32)((uint32_t)PLCG() << 16 | (uint16_t)PLCG());
                if (k & 1)
                    t.t[j] >>= 2, t.a[j] = (frac16)(t.a[j] >> 4);
            }
            t.tj = t.p = 0;
            frac16 i = (k & 63) == 0 ? (frac16)-32768 : (frac16)PLCG();
            mc_tj_t o = t;
            frac16 r = mc_tj(&t, i);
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
        mc_tj_t t = {8000, 6000, 10000, 8192, {3277, 6554, 9830, 13107}, {6554, 655, 66, 11}, 0, 0, {0, 0, 0, 0}};
        double x[4] = {0, 0, 0, 0}, emax = 0;
        frac16 i = 0;
        for (int n = 0; n < 40000; n++) {
            if (n % 2000 == 0)
                i = (frac16)(PLCG() % 26000);
            frac16 r = mc_tj(&t, i);
            double ia = fabs((double)i), p = (8000 * ia + 6000 * ia * ia / 32768) / 32768 + 10000 * ia / 32768, y = 8192;
            for (int j = 0; j < 4; j++) {
                x[j] += 2.0 * t.a[j] / 65536 * (t.rth[j] * p / 32768 - x[j]);
                y += x[j];
            }
            emax = fabs(r - y) > emax ? fabs(r - y) : emax;
        }
#undef PLCG
        for (int n = 0; n < 60000; n++)
            mc_tj(&t, 19661);
        double ia = 19661, p = (8000 * ia + 6000 * ia * ia / 32768) / 32768 + 10000 * ia / 32768;
        double ss = 8192 + p * (3277 + 6554 + 9830 + 13107) / 32768.0;
        printf("%-14s %ld mismatches (300k random); 4-stage network, 20 random current steps: within %.1f LSB of "
               "double; steady state at 0.6: %d for %.1f\n", "tj", bad, emax, t.tj, ss);
        if (bad || emax > 8 || fabs(t.tj - ss) > 8)
            fail = 1;
    }
    /* ltob: random inputs and states against the definition written out
     * again here; then a drive at 10 kHz (kt 33: full speed in about 1000
     * samples at iq 1), P speed loop on the measured speed with +-64 LSB
     * noise, load steps of iq 0.3 and -0.2: tl against the load, wh noise
     * against the measurement's. Poles 0.98. */
    {
        long bad = 0;
        uint32_t s = 7171;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
#define S16(x) ((x) > 32767 ? 32767 : (x) < -32768 ? -32768 : (int64_t)(x))
#define S32(x) ((x) > INT32_MAX ? INT32_MAX : (x) < INT32_MIN ? INT32_MIN : (int64_t)(x))
        for (int k = 0; k < 300000; k++) {
            mc_ltob_t t = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (int16_t)(PLCG() & 15), 0, 0,
                           (frac32)((uint32_t)PLCG() << 16 | (uint16_t)PLCG()),
                           (frac32)((uint32_t)PLCG() << 16 | (uint16_t)PLCG())};
            if (k & 1)
                t.T >>= 12, t.kt = (frac16)(t.kt >> 8), t.l2 = (frac16)(t.l2 >> 6);
            mc_ltob_t o = t;
            frac16 w = (frac16)PLCG(), iq = (frac16)PLCG();
            frac16 r = mc_ltob(&t, w, iq);
            int64_t e = S16(w - (o.W >> 16));
            int64_t W = S32((int64_t)o.W + 2 * o.kt * iq - o.T + 2 * o.l1 * e);
            int64_t T = S32((int64_t)o.T - 2 * o.l2 * e);
            int64_t tl = S16(T >> (16 - o.sh));
            bad += r != tl || t.tl != tl || t.W != W || t.T != T || t.wh != (W >> 16);
        }
#undef S16
#undef S32
        mc_ltob_t t = {33, 1311, 13, 11, 0, 0, 0, 0};
        double w = 0, load = 0, en = 0, ew = 0, emax = 0;
        int set[2] = {-1, -1}, nn = 0;
        frac16 iq = 0;
        for (int n = 0; n < 12000; n++) {
            if (n == 2000)
                load = 0.3;
            if (n == 7000)
                load = -0.2;
            w += 33 * (iq / 32768.0 - load);
            frac16 wm = (frac16)lround(w + (PLCG() % 129 - 64));
            mc_ltob(&t, wm, iq);
            double v = 0.004 * (8000 - wm) * 32768 / 32768;
            iq = (frac16)(v > 1 ? 32767 : v < -1 ? -32768 : lround(v * 32768));
            double want = 33 * load * 2048;
            int seg = n >= 7000;
            if (n >= 2000) {
                if (fabs(t.tl - want) > 0.05 * 33 * 0.3 * 2048)
                    set[seg] = -1;
                else if (set[seg] < 0)
                    set[seg] = n - (seg ? 7000 : 2000);
            }
            if ((n > 5000 && n < 7000) || n > 10000) {
                emax = fabs(t.tl - want) > emax ? fabs(t.tl - want) : emax;
                en += (wm - w) * (wm - w);
                ew += (t.wh - w) * (t.wh - w);
                nn++;
            }
        }
#undef PLCG
        printf("%-14s %ld mismatches (300k random); load steps: tl within 5 %% after %d and %d samples, then within "
               "%.0f of %d; speed noise rms %.1f -> %.1f LSB\n", "ltob", bad, set[0], set[1], emax,
               (int)(33 * 0.3 * 2048), sqrt(en / nn), sqrt(ew / nn));
        if (bad || set[0] < 0 || set[1] < 0 || set[0] > 500 || set[1] > 500 || emax > 600 || sqrt(ew / nn) > 8)
            fail = 1;
    }
    /* ophase: random inputs and states against the definition written out
     * again here; then 50 Hz currents at 10 kHz (amplitude 0.5, +-200 LSB
     * noise, one phase 20 % low): no fault in 2 s; phase b opens (ia = -ic):
     * detection time; and nothing at amplitude 0.02 (below imin). */
    {
        long bad = 0;
        uint32_t s = 8181;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_ophase_t t = {(int16_t)(PLCG() & 15), (frac16)PLCG(), (frac16)PLCG(), (int16_t)(PLCG() & 7),
                             (uint16_t)(PLCG() & 7), {(int16_t)PLCG(), (int16_t)PLCG(), (int16_t)PLCG()}, {0, 0, 0}};
            for (int j = 0; j < 3; j++) {
                t.M[j] = (frac32)(((uint32_t)PLCG() << 16 | (uint16_t)PLCG()) & 0x7fffffff);
                if ((k & 7) == 1)
                    t.cnt[j] = 32767;
            }
            if (k & 2)
                t.imin = (frac16)(t.imin & 0x3fff), t.kr = (frac16)(t.kr & 0x7fff);
            mc_3ph_t in = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG()};
            if ((k & 63) == 0)
                in.b = -32768;
            mc_ophase_t o = t;
            uint16_t r = mc_ophase(&t, &in);
            int64_t m[3], x[3] = {in.a, in.b, in.c}, M[3];
            for (int j = 0; j < 3; j++) {
                int64_t ax = x[j] < 0 ? -x[j] : x[j];
                ax = ax > 32767 ? 32767 : ax;
                M[j] = o.M[j] + ((ax * 65536 - o.M[j]) >> o.sh);
                m[j] = M[j] >> 16;
            }
            int64_t sm = (m[0] + m[1] + m[2]) >> 2, cnt[3] = {o.cnt[0], o.cnt[1], o.cnt[2]};
            unsigned fault = o.fault;
            if (sm < o.imin) {
                cnt[0] = cnt[1] = cnt[2] = 0;
            } else {
                int64_t thr = (o.kr * sm) >> 15;
                for (int j = 0; j < 3; j++) {
                    if (m[j] < thr) {
                        cnt[j] += cnt[j] < 32767;
                        if (cnt[j] >= o.n)
                            fault |= 1u << j;
                    } else {
                        cnt[j] = 0;
                    }
                }
            }
            int ok = r == fault && t.fault == fault;
            for (int j = 0; j < 3; j++)
                ok &= t.M[j] == M[j] && t.cnt[j] == cnt[j];
            bad += !ok;
        }
        int falsef = 0, det = -1, lowf = 0;
        for (int run = 0; run < 2; run++) {
            mc_ophase_t t = {9, 13107, 1000, 200, 0, {0, 0, 0}, {0, 0, 0}};
            double amp = run ? 0.02 : 0.5;
            for (int n = 0; n < 40000; n++) {
                double ph = 2 * M_PI * 50 * n / 10000;
                double a = amp * sin(ph), b = 0.8 * amp * sin(ph - 2 * M_PI / 3), c = amp * sin(ph + 2 * M_PI / 3);
                if (n >= 20000)
                    a = amp * sin(ph + M_PI / 6), b = 0, c = -a;
                mc_3ph_t in = {(frac16)lround(a * 32768 + PLCG() % 401 - 200), (frac16)lround(b * 32768 + PLCG() % 401 - 200),
                               (frac16)lround(c * 32768 + PLCG() % 401 - 200)};
                uint16_t f = mc_ophase(&t, &in);
                if (run == 1)
                    lowf |= f;
                else if (n < 20000)
                    falsef |= f;
                else if (det < 0 && f == 2)
                    det = n - 20000;
                else if (f & 5)
                    falsef |= f;
            }
        }
#undef PLCG
        printf("%-14s %ld mismatches (300k random); healthy (one phase 20 %% low, noise) 2 s: fault %u; phase b open: "
               "detected after %d samples (%.1f periods); amplitude 0.02: fault %u\n", "ophase", bad, falsef, det,
               det / 200.0, lowf);
        if (bad || falsef || det < 0 || det > 2000 || lowf)
            fail = 1;
    }
    /* ofs: random inputs and states against the definition written out
     * again here; then offsets 500, -300, 1200 with +-100 LSB noise, sh 10:
     * the offsets found, the corrected outputs, and the fault with omax
     * 1000. */
    {
        long bad = 0;
        uint32_t s = 9191;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            int sh = PLCG() % 15;
            mc_ofs_t t = {(int16_t)sh, (frac16)(PLCG() & 0x7fff), (int16_t)(k & 1 ? 0 : PLCG() % 3),
                          (int16_t)(PLCG() & ((1 << sh) - 1)), {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG()}, 0,
                          {0, 0, 0}};
            if ((k & 6) == 2)
                t.cnt = (int16_t)((1 << sh) - 1);
            for (int j = 0; j < 3; j++)
                t.sum[j] = (int32_t)(PLCG() * (int64_t)(t.cnt + 1));
            mc_3ph_t in = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG()}, out;
            if ((k & 63) == 0)
                in.a = -32768;
            mc_ofs_t o = t;
            int16_t r = mc_ofs(&t, &in, &out);
            int64_t x[3] = {in.a, in.b, in.c}, sum[3], off[3], st = o.st, cnt = o.cnt;
            for (int j = 0; j < 3; j++)
                sum[j] = o.sum[j], off[j] = o.off[j];
            if (st == 0) {
                for (int j = 0; j < 3; j++)
                    sum[j] += x[j];
                if (++cnt >= (1 << sh)) {
                    st = 1;
                    for (int j = 0; j < 3; j++) {
                        off[j] = (int16_t)((sum[j] + ((1 << sh) >> 1)) >> sh);
                        if (off[j] > o.omax || off[j] < -o.omax)
                            st = 2;
                    }
                }
            }
            int64_t y[3];
            for (int j = 0; j < 3; j++) {
                y[j] = st ? x[j] - off[j] : 0;
                y[j] = y[j] > 32767 ? 32767 : y[j] < -32768 ? -32768 : y[j];
            }
            int ok = r == st && t.st == st && t.cnt == cnt && out.a == y[0] && out.b == y[1] && out.c == y[2];
            for (int j = 0; j < 3; j++)
                ok &= t.sum[j] == sum[j] && t.off[j] == off[j];
            bad += !ok;
        }
        int st1 = 0, st2 = 0, calls = 0;
        mc_ofs_t t = {10, 2000, 0, 0, {0, 0, 0}, 0, {0, 0, 0}}, f;
        mc_3ph_t out;
        while (t.st == 0) {
            mc_3ph_t in = {(frac16)(500 + PLCG() % 201 - 100), (frac16)(-300 + PLCG() % 201 - 100),
                           (frac16)(1200 + PLCG() % 201 - 100)};
            st1 = mc_ofs(&t, &in, &out);
            calls++;
        }
        mc_3ph_t in = {10500, -300, 1200};
        mc_ofs(&t, &in, &out);
        f = (mc_ofs_t){10, 1000, 0, 0, {0, 0, 0}, 0, {0, 0, 0}};
        for (int n = 0; n < 1024; n++) {
            mc_3ph_t g = {(frac16)(500 + PLCG() % 201 - 100), (frac16)(-300 + PLCG() % 201 - 100),
                          (frac16)(1200 + PLCG() % 201 - 100)};
            mc_3ph_t o2;
            st2 = mc_ofs(&f, &g, &o2);
        }
#undef PLCG
        printf("%-14s %ld mismatches (300k random); offsets 500 -300 1200 (+-100 noise): st %d after %d calls, found "
               "%d %d %d, raw 10500 -300 1200 -> %d %d %d; omax 1000: st %d\n", "ofs", bad, st1, calls, t.off[0],
               t.off[1], t.off[2], out.a, out.b, out.c, st2);
        if (bad || st1 != 1 || calls != 1024 || abs(t.off[0] - 500) > 5 || abs(t.off[1] + 300) > 5 ||
            abs(t.off[2] - 1200) > 5 || st2 != 2)
            fail = 1;
    }
    /* sccal: random inputs and states against the definition written out
     * again here; then a sin/cos encoder with offsets 0.05 and -0.08,
     * amplitudes 0.7 and 0.55, +-50 LSB noise, 2000 samples per
     * revolution: angle error of the plain atan2 and of the calibrated one
     * after two revolutions. */
    {
        long bad = 0;
        uint32_t s = 1212;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
#define RL() ((frac32)((uint32_t)PLCG() << 16 | (uint16_t)PLCG()))
        for (int k = 0; k < 300000; k++) {
            mc_sccal_t t = {(frac16)(PLCG() & 0x7fff), 0, 0, 0, 0, 0, RL(), RL(), RL(), RL()};
            if (k & 1)
                t.dec = (frac16)(t.dec >> 10);
            if ((k & 63) == 0)
                t.mxs = INT32_MIN, t.mnc = INT32_MAX;
            mc_sccal_t o = t;
            frac16 sn = (frac16)PLCG(), cs = (frac16)PLCG();
            frac16 r = mc_sccal(&t, sn, cs);
            int64_t env[4] = {o.mxs, o.mns, o.mxc, o.mnc}, x[2] = {sn, cs}, off[2], amp[2];
            for (int j = 0; j < 2; j++) {
                int64_t X = x[j] * 65536, mx = env[2 * j] - o.dec, mn = env[2 * j + 1] + o.dec;
                mx = mx < INT32_MIN ? INT32_MIN : mx;
                mn = mn > INT32_MAX ? INT32_MAX : mn;
                mx = X > mx ? X : mx;
                mn = X < mn ? X : mn;
                env[2 * j] = mx, env[2 * j + 1] = mn;
                off[j] = ((mx >> 16) + (mn >> 16)) >> 1;
                amp[j] = ((mx >> 16) - (mn >> 16)) >> 1;
            }
            int64_t ds = x[0] - off[0], dc = x[1] - off[1];
            ds = ds > 32767 ? 32767 : ds < -32768 ? -32768 : ds;
            dc = dc > 32767 ? 32767 : dc < -32768 ? -32768 : dc;
            frac16 th = mc_atan2((frac16)((ds * amp[1]) >> 15), (frac16)((dc * amp[0]) >> 15));
            bad += r != th || t.theta != th || t.mxs != env[0] || t.mns != env[1] || t.mxc != env[2] ||
                   t.mnc != env[3] || t.os != off[0] || t.oc != off[1] || t.as != amp[0] || t.ac != amp[1];
        }
#undef RL
        mc_sccal_t e = {2000, 0, 0, 0, 0, 0, 0, 0, 0, 0};
        double eraw = 0, ecal = 0;
        for (int n = 0; n < 20000; n++) {
            double th = 2 * M_PI * n / 2000.0;
            frac16 sn = (frac16)lround((0.05 + 0.7 * sin(th)) * 32768 + PLCG() % 101 - 50);
            frac16 cs = (frac16)lround((-0.08 + 0.55 * cos(th)) * 32768 + PLCG() % 101 - 50);
            frac16 r = mc_sccal(&e, sn, cs);
            if (n < 4000)
                continue;
            double want = remainder(th, 2 * M_PI) / M_PI * 32768;
            double d1 = remainder((mc_atan2(sn, cs) - want) / 32768 * M_PI, 2 * M_PI) * 180 / M_PI;
            double d2 = remainder((r - want) / 32768 * M_PI, 2 * M_PI) * 180 / M_PI;
            eraw = fabs(d1) > eraw ? fabs(d1) : eraw;
            ecal = fabs(d2) > ecal ? fabs(d2) : ecal;
        }
#undef PLCG
        printf("%-14s %ld mismatches (300k random); encoder with offsets and 0.7 / 0.55 amplitudes: angle error %.2f "
               "degrees plain, %.2f calibrated (offsets %d %d, amplitudes %d %d)\n", "sccal", bad, eraw, ecal, e.os,
               e.oc, e.as, e.ac);
        if (bad || ecal > 0.5)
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
            mc_scurve_t c = {(int16_t)nmax, (int16_t)n, (frac32)j, (frac32)(n * j),
                             (frac32)(j * m * (m - 1) / 2), (frac32)((uint32_t)PLCG() << 16 | (uint32_t)(PLCG() & 0xffff))};
            if (k & 16)
                c.v = (frac32)(((uint32_t)c.v & 0xffff0000u) + (uint32_t)(PLCG() & 3) - 1u);
            mc_scurve_t o = c;
            frac16 tg = (k & 16) ? (frac16)(o.v >> 16) : (frac16)PLCG();
            frac16 y = mc_scurve(&c, tg);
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
            mc_scurve_t c = {100, 0, 20000, 0, 0, 0};
            frac16 tg = FRAC16(0.9);
            int64_t pa = 0, t = (int64_t)tg * 65536;
            int changed = 0;
            for (int n = 0; n < 20000; n++) {
                if (run == 1 && n == 500)
                    tg = FRAC16(-0.3), changed = n, t = (int64_t)tg * 65536;
                if (run == 2 && n == 700)
                    tg = (frac16)((c.v >> 16) + 600), changed = n, t = (int64_t)tg * 65536;
                mc_scurve(&c, tg);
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
            mc_npbal_t c = {(frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() % 5), (frac16)((k & 1) ? PLCG() & 0x7fff : PLCG() & 0x3ff),
                            (frac16)((k & 2) ? 32767 : PLCG() & 0x7fff)};
            int dm = c.dmax;
            mc_3ph_t d, i = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG()};
            int dd[3];
            for (int x = 0; x < 3; x++)
                dd[x] = (k & 4) && x == 1 ? 0 : (int)((uint32_t)PLCG() % (uint32_t)(2 * dm + 1)) - dm;
            d.a = (frac16)dd[0], d.b = (frac16)dd[1], d.c = (frac16)dd[2];
            frac16 dv = (frac16)PLCG();
            frac16 y = mc_npbal(&c, &d, &i, dv);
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
            mc_npbal_t c = {run ? 16384 : 0, 3, 655, 32767};
            double dv = 0.2, th = 0, acc = 0;
            for (int n = 0; n < 20000; n++) {
                double ph[3];
                mc_3ph_t d, i;
                for (int x = 0; x < 3; x++)
                    ph[x] = th - x * 2.0943951023931957;
                d.a = (frac16)lrint(0.8 * 32767 * sin(ph[0]));
                d.b = (frac16)lrint(0.8 * 32767 * sin(ph[1]));
                d.c = (frac16)lrint(0.8 * 32767 * sin(ph[2]));
                double cur[3] = {0.5 * sin(ph[0] - 0.3), 0.5 * sin(ph[1] - 0.3), 0.5 * sin(ph[2] - 0.3)};
                i.a = (frac16)lrint(cur[0] * 32768), i.b = (frac16)lrint(cur[1] * 32768), i.c = (frac16)lrint(cur[2] * 32768);
                double dq = dv > 0.999 ? 0.999 : dv < -1 ? -1 : dv;
                mc_npbal(&c, &d, &i, (frac16)lrint(dq * 32768));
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
    /* lid: random states against the definition; then an RL load (Ts / L
     * 0.1, R Ts / L 0.002, u 0.25, nh 4) whose current is read through a
     * Q15 ADC, clean and with +-20 LSB noise: l must read the true L
     * (16384 for cl 1638) within 1 %, and the voltage must be the square
     * wave until done, 0 after. */
    {
        long bad = 0;
        uint32_t s = 4242;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            int sh = PLCG() % 15, nskip = (PLCG() & 0x7fff) % (32768 - (1 << sh));
            mc_lid_t m = {(frac16)(PLCG() & 0x7fff), (int16_t)(1 + (PLCG() & 7)), (int16_t)nskip, (int16_t)sh,
                          (frac16)PLCG(), 0, 0, (int16_t)(PLCG() & 1), (frac16)PLCG(), (frac16)PLCG(),
                          (int16_t)((PLCG() & 15) == 0), 0, 0};
            m.cnt = (int16_t)(PLCG() % m.nh);
            int r = PLCG() & 3;
            m.k = (int16_t)(r == 0 ? PLCG() % (nskip + 1) : r == 1 ? nskip + (1 << sh) - 1 : nskip + PLCG() % (1 << sh));
            if (m.k >= nskip)
                m.sum = (int32_t)(((uint32_t)PLCG() << 16 | (uint32_t)(PLCG() & 0xffff)) % (uint32_t)(65536 * (m.k - nskip) + 1));
            mc_lid_t o = m;
            frac16 i = (frac16)PLCG();
            frac16 y = mc_lid(&m, i);
            mc_lid_t w = o;
            long out;
            if (w.done)
                out = 0;
            else {
                w.cnt++;
                int fin = 0;
                if (w.cnt >= w.nh) {
                    w.cnt = 0;
                    long d = labs((long)i - w.iprev);
                    w.iprev = i;
                    if (w.k >= w.nskip)
                        w.sum += d;
                    w.k++;
                    w.neg = !w.neg;
                    if (w.k == w.nskip + (1L << w.sh)) {
                        long avg = w.sum >> w.sh;
                        w.l = mc_div(w.cl, (frac16)(avg > 32767 ? 32767 : avg));
                        w.done = 1, fin = 1;
                    }
                }
                out = fin ? 0 : w.neg ? -w.u : w.u;
            }
            bad += y != out || m.cnt != w.cnt || m.k != w.k || m.neg != w.neg || m.iprev != w.iprev ||
                   m.l != w.l || m.done != w.done || m.sum != w.sum;
        }
#undef PLCG
        int lr[2] = {0, 0}, wave = 0, calls[2] = {0, 0};
        for (int run = 0; run < 2; run++) {
            mc_lid_t m = {8192, 4, 8, 6, 1638, 0, 0, 0, 0, 0, 0, 0, 0};
            double i = 0;
            uint32_t s = 77;
            for (int n = 0; n < 2000; n++) {
                s = s * 1103515245u + 12345u;
                int noise = run ? (int)((s >> 16) % 41) - 20 : 0;
                long adc = lrint(i * 32768) + noise;
                frac16 v = mc_lid(&m, (frac16)(adc > 32767 ? 32767 : adc < -32768 ? -32768 : adc));
                int expect = m.done ? 0 : ((n + 1) / 4) & 1 ? -8192 : 8192;
                wave += v != expect;
                if (m.done && !calls[run])
                    calls[run] = n + 1;
                i += 0.1 * (v / 32768.0 - 0.02 * i);
            }
            lr[run] = m.l;
        }
        printf("%-14s %ld mismatches (300k random); RL load: l %d clean, %d with 20 LSB noise (true 16384), done after "
               "%d calls, %d wrong voltages\n", "lid", bad, lr[0], lr[1], calls[0], wave);
        if (bad || wave || abs(lr[0] - 16384) > 164 || abs(lr[1] - 16384) > 164 || calls[0] != 4 * 72)
            fail = 1;
    }
    /* rid: random states against the definition; then an RL load (R 0.5,
     * Ts / L 0.05) behind an inverter that drops 0.02, currents 0.2 and 0.4
     * read through a Q15 ADC with +-20 LSB noise: r must read R (16384)
     * within 1 %, where one point (va / ia) is 20 % high. */
    {
        long bad = 0;
        uint32_t s = 5353;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
#define SAT16(x) ((x) > 32767 ? 32767 : (x) < -32768 ? -32768 : (x))
        for (int k = 0; k < 300000; k++) {
            int sh = PLCG() % 15, nskip = (PLCG() & 0x7fff) % (32768 - (1 << sh));
            mc_rid_t m = {(frac16)PLCG(), (frac16)PLCG(), (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff),
                          (int16_t)nskip, (int16_t)sh, (int16_t)((PLCG() & 15) == 0 ? 2 : PLCG() & 1), 0,
                          (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), 0, 0, 0, 0};
            m.v = (frac32)(((int32_t)(PLCG() % (2 * m.vmax + 1)) - m.vmax) * 65536 + (PLCG() & 0xffff));
            if (m.v > (int32_t)m.vmax * 65536)
                m.v = (int32_t)m.vmax * 65536;
            int r = PLCG() & 3;
            m.cnt = (int16_t)(r == 0 ? PLCG() % (nskip + 1) : r == 1 ? nskip + (1 << sh) - 1 : nskip + PLCG() % (1 << sh));
            int nsum = m.cnt > nskip ? m.cnt - nskip : 0;
            m.sv = nsum ? (int32_t)(PLCG() % 65536 - 32768) * nsum : 0;
            m.si = nsum ? (int32_t)(PLCG() % 65536 - 32768) * nsum : 0;
            mc_rid_t o = m, w = o;
            frac16 i = (frac16)PLCG();
            frac16 y = mc_rid(&m, i);
            long out = 0;
            if (w.st < 2) {
                long e = (long)(w.st ? w.i2 : w.i1) - i;
                e = SAT16(e);
                int64_t v = (int64_t)w.v + 2 * (int64_t)w.ki * e, lim = (int64_t)w.vmax * 65536;
                w.v = (frac32)(v > lim ? lim : v < -lim ? -lim : v);
                out = w.v >> 16;
                w.cnt++;
                if (w.cnt > w.nskip)
                    w.sv += out, w.si += i;
                if (w.cnt == w.nskip + (1L << w.sh)) {
                    long va = w.sv >> w.sh, ia = w.si >> w.sh;
                    if (!w.st)
                        w.va0 = (frac16)va, w.ia0 = (frac16)ia;
                    else
                        w.r = mc_div((frac16)SAT16(va - w.va0), (frac16)SAT16(ia - w.ia0));
                    w.st++, w.cnt = 0, w.sv = 0, w.si = 0;
                    if (w.st == 2)
                        out = 0;
                }
            }
            bad += y != out || memcmp(&m, &w, sizeof m) != 0;
        }
#undef PLCG
#undef SAT16
        int rr = 0, done = 0;
        double one = 0;
        {
            mc_rid_t m = {6554, 13107, 3277, 16384, 300, 8, 0, 0, 0, 0, 0, 0, 0, 0, 0};
            double i = 0;
            uint32_t s = 99;
            for (int n = 0; n < 3000; n++) {
                s = s * 1103515245u + 12345u;
                long adc = lrint(i * 32768) + (long)((s >> 16) % 41) - 20;
                frac16 v = mc_rid(&m, (frac16)adc);
                if (m.st == 1 && !one)
                    one = (double)m.va0 / m.ia0;
                if (m.st == 2 && !done)
                    done = n + 1;
                double vl = v / 32768.0 - (i > 0 ? 0.02 : i < 0 ? -0.02 : 0);
                i += 0.05 * (vl - 0.5 * i);
            }
            rr = m.r;
        }
        printf("%-14s %ld mismatches (300k random); RL load with a 0.02 inverter drop, 20 LSB noise: r %d (true 16384), "
               "one point %.4f (true 0.5), done after %d calls\n", "rid", bad, rr, one, done);
        if (bad || abs(rr - 16384) > 164 || done != 2 * (300 + 256))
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
            mc_minp_t m = {(frac16)dmin, {0, 0, 0}};
            int h0 = dmin >> 1;
            mc_3ph_t d;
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
            mc_minp_t o = m;
            int y = mc_minpulse(&m, &d), cnt = 0, h = dmin >> 1;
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
        mc_minp_t m = {1000, {0, 0, 0}};
        double ic[3] = {0, 0, 0}, ip[3] = {0, 0, 0}, wc = 0, wp = 0;
        int illegal = 0, emax = 0;
        for (int n = 0; n < 100000; n++) {
            double th = 2 * M_PI * n / 2000.0;
            mc_3ph_t d;
            frac16 *p = &d.a;
            for (int x = 0; x < 3; x++) {
                p[x] = (frac16)lrint(32767 * (0.5 + 0.49 * sin(th - x * 2.0943951023931957)));
                int q = p[x];
                ic[x] -= q;
                ip[x] += (q < 500 ? 0 : q < 1000 ? 1000 : q > 32267 ? 32767 : q > 31767 ? 31767 : q) - q;
                wp = fmax(wp, fabs(ip[x]));
            }
            mc_minpulse(&m, &d);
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
    /* keid: random inputs and states against the definition; then a PMSM
     * at steady speed (w 0.6, psi 0.5, R 0.1, L 0.2, id -0.1, iq 0.3)
     * seen in a dq frame 20 degrees off (open-loop I/f), +-20 LSB noise on
     * voltages and currents: psi must read 16384 within 0.5 %, where the
     * q-axis EMF alone reads 6 % low. */
    {
        long bad = 0;
        uint32_t s = 7373;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
#define SAT16(x) ((x) > 32767 ? 32767 : (x) < -32768 ? -32768 : (x))
        for (int k = 0; k < 300000; k++) {
            int sh = PLCG() % 15, nskip = (PLCG() & 0x7fff) % (32768 - (1 << sh));
            mc_keid_t m = {(frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff),
                           (int16_t)nskip, (int16_t)sh, 0, (int16_t)((PLCG() & 15) == 0), (frac16)PLCG(), 0, 0, 0};
            int r = PLCG() & 3;
            m.cnt = (int16_t)(r == 0 ? PLCG() % (nskip + 1) : r == 1 ? nskip + (1 << sh) - 1 : nskip + PLCG() % (1 << sh));
            int nsum = m.cnt > nskip ? m.cnt - nskip : 0;
            if (nsum) {
                m.sd = (int32_t)(PLCG() % 65536 - 32768) * nsum;
                m.sq = (int32_t)(PLCG() % 65536 - 32768) * nsum;
                m.sw = (int32_t)(PLCG() % 65536 - 32768) * nsum;
            }
            mc_dq_t v = {(frac16)PLCG(), (frac16)PLCG()}, i = {(frac16)PLCG(), (frac16)PLCG()};
            frac16 w = (frac16)PLCG();
            mc_keid_t o = m, x = o;
            frac16 y = mc_keid(&m, &v, &i, w);
            if (!x.done && ++x.cnt > x.nskip) {
                long long tq = (2LL * w * x.lq) >> 16, td = (2LL * w * x.ld) >> 16;
                long long e1 = ((long long)v.d * 65536 - 2LL * x.rs * i.d + 2 * tq * i.q) >> 16;
                long long e2 = ((long long)v.q * 65536 - 2LL * x.rs * i.q - 2 * td * i.d) >> 16;
                x.sd += (int32_t)SAT16(e1), x.sq += (int32_t)SAT16(e2), x.sw += w;
                if (x.cnt == x.nskip + (1L << x.sh)) {
                    long long ad = x.sd >> x.sh, aq = x.sq >> x.sh, aw = llabs((long long)(x.sw >> x.sh));
                    long long m2 = 2 * (ad * ad + aq * aq);
                    frac16 mag = mc_sqrt((frac32)(m2 > INT32_MAX ? INT32_MAX : m2));
                    x.psi = mc_div(mag, (frac16)(aw > 32767 ? 32767 : aw));
                    x.done = 1;
                }
            }
            bad += y != x.psi || memcmp(&m, &x, sizeof m) != 0;
        }
#undef PLCG
#undef SAT16
        mc_keid_t m = {3277, 6554, 6554, 100, 10, 0, 0, 0, 0, 0, 0};
        double R = 0.1, L = 0.2, w = 0.6, psi = 0.5, id = -0.1, iq = 0.3, del = 20 * M_PI / 180, qsum = 0;
        double vd = R * id - w * L * iq, vq = R * iq + w * L * id + w * psi;
        double c = cos(del), sn = sin(del);
        uint32_t s2 = 31;
        int nq = 0;
        for (int n = 0; n < 2000 && !m.done; n++) {
            double nz[4];
            for (int x = 0; x < 4; x++) {
                s2 = s2 * 1103515245u + 12345u;
                nz[x] = ((int)((s2 >> 16) % 41) - 20) / 32768.0;
            }
            mc_dq_t v = {(frac16)lrint(32768 * (c * vd + sn * vq + nz[0])), (frac16)lrint(32768 * (-sn * vd + c * vq + nz[1]))};
            mc_dq_t i = {(frac16)lrint(32768 * (c * id + sn * iq + nz[2])), (frac16)lrint(32768 * (-sn * id + c * iq + nz[3]))};
            if (n >= 100)
                qsum += (v.q - R * i.q - w * L * i.d) / (w * 32768), nq++;
            mc_keid(&m, &v, &i, (frac16)lrint(w * 32768));
        }
        printf("%-14s %ld mismatches (300k random); PMSM 20 degrees off the dq frame, 20 LSB noise: psi %d (true 16384), "
               "q-axis EMF alone %.4f (true 0.5)\n", "keid", bad, m.psi, qsum / nq);
        if (bad || !m.done || abs(m.psi - 16384) > 82)
            fail = 1;
    }
    /* dtid: random states against the definition; then an RL load (R 0.2,
     * Ts / L 0.05) behind an inverter losing vdt tanh(i / 0.02), vdt 0.03,
     * swept over 17 levels -0.4 .. 0.4 with +-20 LSB ADC noise: tab - R i
     * must follow the loss within 1 % of vdt, and vdt read within 2 %. */
    {
        long bad = 0;
        uint32_t s = 8484;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
#define SAT16(x) ((x) > 32767 ? 32767 : (x) < -32768 ? -32768 : (x))
        for (int k = 0; k < 300000; k++) {
            frac16 tab[8], tw[8];
            int sh = PLCG() % 15, nskip = (PLCG() & 0x7fff) % (32768 - (1 << sh)), np = 2 + PLCG() % 7;
            mc_dtid_t m = {(frac16)(PLCG() & 0x7fff), (frac16)PLCG(), (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff),
                           (int16_t)nskip, (int16_t)sh, (int16_t)np, (int16_t)(PLCG() % np), 0,
                           (int16_t)((PLCG() & 15) == 0), (frac16)(PLCG() & 0x7fff), (frac16)PLCG(), (frac16)PLCG(), 0,
                           0, 0, tab};
            if (k & 1)
                m.p = (int16_t)(np - 1);
            for (int x = 0; x < 8; x++)
                tab[x] = (frac16)PLCG();
            m.v = (frac32)(((int32_t)(PLCG() % (2 * m.vmax + 1)) - m.vmax) * 65536 + (PLCG() & 0xffff));
            if (m.v > (int32_t)m.vmax * 65536)
                m.v = (int32_t)m.vmax * 65536;
            int r = PLCG() & 3;
            m.cnt = (int16_t)(r == 0 ? PLCG() % (nskip + 1) : r == 1 ? nskip + (1 << sh) - 1 : nskip + PLCG() % (1 << sh));
            int nsum = m.cnt > nskip ? m.cnt - nskip : 0;
            m.sv = nsum ? (int32_t)(PLCG() % 65536 - 32768) * nsum : 0;
            memcpy(tw, tab, sizeof tab);
            mc_dtid_t w = m;
            w.tab = tw;
            frac16 i = (frac16)PLCG();
            frac16 y = mc_dtid(&m, i);
            long out = 0;
            if (!w.done) {
                long e = (long)w.ir - i;
                e = SAT16(e);
                int64_t v = (int64_t)w.v + 2 * (int64_t)w.ki * e, lim = (int64_t)w.vmax * 65536;
                w.v = (frac32)(v > lim ? lim : v < -lim ? -lim : v);
                out = w.v >> 16;
                w.cnt++;
                if (w.cnt > w.nskip)
                    w.sv += out;
                if (w.cnt == w.nskip + (1L << w.sh)) {
                    tw[w.p] = (frac16)(w.sv >> w.sh);
                    w.sv = 0, w.cnt = 0, w.p++;
                    w.ir = (frac16)(w.ir + w.step);
                    if (w.p == w.np) {
                        long d = (long)floor(((long)tw[w.np - 1] - tw[0]) / 2.0) - (long)floor(2.0 * w.rs * w.imax / 65536);
                        w.vdt = (frac16)SAT16(d);
                        w.done = 1, out = 0;
                    }
                }
            }
            w.tab = tab;
            bad += y != out || memcmp(&m, &w, sizeof m) != 0 || memcmp(tab, tw, sizeof tab) != 0;
        }
#undef PLCG
#undef SAT16
        frac16 tab[17];
        mc_dtid_t m = {13107, 1638, 3277, 16384, 1000, 8, 17, 0, 0, 0, 6554, 0, -13107, 0, 0, 0, tab};
        double i = 0, worst = 0;
        uint32_t s2 = 5;
        int n;
        for (n = 0; n < 40000 && !m.done; n++) {
            s2 = s2 * 1103515245u + 12345u;
            frac16 v = mc_dtid(&m, (frac16)(lrint(i * 32768) + (long)((s2 >> 16) % 41) - 20));
            i += 0.05 * (v / 32768.0 - 0.03 * tanh(i / 0.02) - 0.2 * i);
        }
        for (int p = 0; p < 17; p++) {
            double ip = (-13107 + 1638 * p) / 32768.0;
            worst = fmax(worst, fabs(tab[p] / 32768.0 - 0.2 * ip - 0.03 * tanh(ip / 0.02)));
        }
        printf("%-14s %ld mismatches (300k random); inverter loss 0.03 tanh(i / 0.02) over 17 levels: U(I) - R I within "
               "%.2f %% of vdt, vdt %d (true 983), done after %d calls\n", "dtid", bad, 100 * worst / 0.03, m.vdt, n);
        if (bad || !m.done || worst > 0.0003 || abs(m.vdt - 983) > 20)
            fail = 1;
    }
    /* cog: random tables, angles and errors against the definition; then
     * a speed loop (PI) on a rotor with cogging torque 0.05 sin 6 th +
     * 0.02 sin(12 th + 1) and friction 0.01, 500 samples per turn, 64 bins
     * learning from the PI output with g 4000: after 300 turns the speed
     * ripple must be at least 30x lower than with g 0. */
    {
        long bad = 0;
        uint32_t s = 9595;
        static frac16 tab[1 << 15], tw[1 << 15];
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            int n = (k & 7) == 0 ? 0 : (k & 1) ? PLCG() % 16 : 1 + PLCG() % 4;
            int nb = 1 << n;
            mc_cog_t c = {(int16_t)n, (frac16)(PLCG() & 0x7fff), tab};
            uint16_t th = (uint16_t)PLCG();
            int i = n ? th >> (16 - n) : 0, i1 = (i + 1) % nb;
            tab[i] = (frac16)PLCG(), tab[i1] = (frac16)((k & 2) ? PLCG() : tab[i] + (PLCG() & 0xff) - 128);
            if (k & 4)
                tab[i] = (frac16)((PLCG() & 1) ? 32767 - (PLCG() & 0xff) : -32768 + (PLCG() & 0xff));
            tw[i] = tab[i], tw[i1] = tab[i1];
            frac16 e = (frac16)PLCG();
            frac16 y = mc_cog(&c, th, e);
            long t = tw[i] + (long)floor(2.0 * c.g * e / 65536);
            tw[i] = (frac16)(t > 32767 ? 32767 : t < -32768 ? -32768 : t);
            double f = (double)(uint16_t)(th << n);
            long want = tw[i] + (long)floor((double)(tw[i1] - tw[i]) * f / 65536);
            bad += y != want || tab[i] != tw[i] || tab[i1] != tw[i1];
        }
#undef PLCG
        double rip[2];
        for (int run = 0; run < 2; run++) {
            memset(tab, 0, 64 * sizeof tab[0]);
            mc_cog_t c = {6, (frac16)(run ? 4000 : 0), tab};
            double th = 0, w = 0.002, integ = 0;
            for (int rev = 0; rev < 300; rev++) {
                double wmin = 1, wmax = -1;
                for (int k = 0; k < 500; k++) {
                    double e = 0.002 - w;
                    integ += 0.02 * 100 * e;
                    double pi = fmax(-0.9, fmin(0.9, 100 * e + integ));
                    frac16 ff = mc_cog(&c, (uint16_t)(th * 65536), (frac16)lrint(pi * 32767));
                    double tc = 0.05 * sin(2 * M_PI * 6 * th) + 0.02 * sin(2 * M_PI * 12 * th + 1) + 0.01;
                    w += 0.002 * (pi + ff / 32768.0 - tc);
                    th += w;
                    th -= floor(th);
                    wmin = fmin(wmin, w), wmax = fmax(wmax, w);
                }
                rip[run] = wmax - wmin;
            }
        }
        printf("%-14s %ld mismatches (300k random); cogging 0.05 / 0.02 at 6th / 12th, 64 bins: speed ripple %.2f %% of "
               "speed without learning, %.3f %% after 300 turns (%.0fx lower)\n", "cog", bad, 100 * rip[0] / 0.002,
               100 * rip[1] / 0.002, rip[0] / rip[1]);
        if (bad || rip[0] / rip[1] < 30)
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
            mc_anf_t f = {(frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & ((k & 1) ? 0x7fff : 0xfff)),
                          (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), 0,
                          (frac32)((uint32_t)PLCG() << 16 | (uint32_t)(PLCG() & 0xffff))};
            if (k & 2)
                f.x1 >>= 4, f.x2 >>= 4, f.y1 >>= 4, f.y2 >>= 4;
            mc_anf_t o = f;
            frac16 x = (frac16)PLCG();
            frac16 y = mc_anf(&f, x);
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
        mc_anf_t f = {31130, 29573, 2000, 0, 0, 0, 0, 0, 0};
        uint32_t s2 = 3;
        double ph = 0, fr = 0.05, e1 = 0, e2 = 0, yr = 0;
        for (int n = 0; n < 40000; n++) {
            if (n == 20000)
                fr = 0.08;
            s2 = s2 * 1103515245u + 12345u;
            ph += 2 * M_PI * fr;
            double x = 0.5 * sin(ph) + 0.03 * (((int)((s2 >> 16) % 2001) - 1000) / 1000.0);
            double y = mc_anf(&f, (frac16)lrint(x * 32767)) / 32768.0;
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
    /* plim: random inputs against the definition, and the power after
     * limiting within 2 LSB of the limit when q isn't saturated; then a
     * motor (vq = 0.6 w + 0.1 iq, vd = -0.3 w iq) driven with iq 0.8 from
     * standstill, then braked with -0.8: the power must stay within
     * 2 LSB of pmot 0.2 and -pgen -0.1 while the speed still changes. */
    {
        long bad = 0, lim = 0, perr = 0;
        uint32_t s = 4242;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
#define S16(v) ((v) > 32767 ? 32767 : (v) < -32768 ? -32768 : (v))
        for (int k = 0; k < 300000; k++) {
            mc_plim_t l = {(frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff), 0};
            if (k & 1)
                l.pmot >>= 3, l.pgen >>= 3;
            mc_dq_t v = {(frac16)PLCG(), (frac16)PLCG()};
            frac16 id = (frac16)PLCG(), iq = (frac16)PLCG();
            if (k & 2)
                v.d >>= 2, id >>= 2;
            if ((k & 63) == 5)
                v.q = 0;
            frac16 o = mc_plim(&l, &v, id, iq);
            double a = (double)v.d * id, sp = a + (double)v.q * iq, e = iq;
            int lm = 0, over = v.q != 0 && (sp > l.pmot * 32768.0 || sp < -l.pgen * 32768.0);
            if (v.q != 0 && sp > l.pmot * 32768.0)
                lm = l.pmot;
            else if (v.q != 0 && sp < -l.pgen * 32768.0)
                lm = -l.pgen;
            long long num = 0, q = 0;
            if (sp > l.pmot * 32768.0 || sp < -l.pgen * 32768.0) {
                num = S16((long long)floor((lm * 32768.0 - a) / 32768));
                q = llabs(num) >= abs(v.q) ? ((num < 0) != (v.q < 0) ? -32768 : 32767)
                                           : (long long)trunc(num * 32768.0 / v.q);
                if (v.q != 0) {
                    int up = sp > 0 ? v.q > 0 : v.q < 0;
                    e = up ? (iq < q ? iq : q) : (iq > q ? iq : q);
                }
            }
            bad += o != e || l.p != S16((long long)floor(sp / 32768));
            if (over && o == q && q > -32768 && q < 32767 && num > -32768 && num < 32767) {
                double pe = fabs((a + (double)v.q * o) / 32768 - lm);
                lim++;
                perr += pe > 2;
            }
        }
#undef PLCG
#undef S16
        mc_plim_t l = {6554, 3277, 0};
        double w = 0, pmax = -1, pmin = 1, w1 = 0;
        for (int n = 0; n < 4000; n++) {
            double iref = n < 2000 ? 0.8 : -0.8, iq = 0;
            mc_dq_t v = {(frac16)lrint(-0.3 * w * iref * 32767), (frac16)lrint((0.6 * w + 0.1 * iref) * 32767)};
            iq = mc_plim(&l, &v, 0, (frac16)lrint(iref * 32767)) / 32768.0;
            double p = (v.q / 32768.0) * iq;
            pmax = p > pmax ? p : pmax;
            pmin = p < pmin ? p : pmin;
            w += 0.002 * iq;
            if (n == 1999)
                w1 = w;
        }
        printf("%-14s %ld mismatches (300k random), %ld of %ld limited powers off by more than 2 LSB; motor: power "
               "%.4f .. %.4f (limits 0.2, -0.1), speed 0 -> %.3f -> %.3f\n", "plim", bad, perr, lim, pmin, pmax, w1, w);
        if (bad || perr || lim < 10000 || pmax > 0.2 + 2 / 32768.0 || pmin < -0.1 - 2 / 32768.0 || w1 < 0.5 ||
            w > w1 - 0.3)
            fail = 1;
    }
    /* pfccap: random inputs and states against the definition; then a
     * 50 Hz line at 20 kHz (vac 0.8 sin), X capacitor current 1.59 dv per
     * sample (0.02 peak), ideal current loop: the power factor of the line
     * current at iref 0.05 |sin| and 0.2 |sin| must rise with the
     * compensation (kc 26050, sh 14). */
    {
        long bad = 0;
        uint32_t s = 777;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_pfccap_t c = {(frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() & 15), (frac16)PLCG()};
            frac16 vac = (frac16)PLCG(), ir = (frac16)PLCG();
            if (k & 1)
                c.vprev = (frac16)(vac + (PLCG() >> 6));
            if (k & 2)
                ir &= 0x7fff;
            mc_pfccap_t o = c;
            frac16 y = mc_pfccap(&c, vac, ir);
            double d = (double)vac - o.vprev;
            d = d > 32767 ? 32767 : d < -32768 ? -32768 : d;
            double ic = floor(o.kc * d / ldexp(1, o.sh));
            double e = vac >= 0 ? ir - ic : ir + ic;
            e = e < 0 ? 0 : e > 32767 ? 32767 : e;
            bad += y != e || c.vprev != vac;
        }
#undef PLCG
        double pf[2][2];
        for (int a = 0; a < 2; a++)
            for (int m = 0; m < 2; m++) {
                mc_pfccap_t c = {m ? 26050 : 0, 14, 0};
                double vp = 0, svi = 0, svv = 0, sii = 0, amp = a ? 0.2 : 0.05;
                for (int n = 0; n < 8000; n++) {
                    double v = 0.8 * sin(2 * M_PI * n / 400);
                    frac16 vq = (frac16)lrint(v * 32767);
                    double il = mc_pfccap(&c, vq, (frac16)lrint(amp * fabs(v / 0.8) * 32767)) / 32768.0;
                    double i = (v >= 0 ? il : -il) + 1.59 * (v - vp);
                    vp = v;
                    if (n >= 4000)
                        svi += v * i, svv += v * v, sii += i * i;
                }
                pf[a][m] = svi / sqrt(svv * sii);
            }
        printf("%-14s %ld mismatches (300k random); X capacitor current 0.02 peak: power factor at iref 0.05 %.4f "
               "plain, %.4f compensated; at iref 0.2 %.4f, %.4f\n", "pfccap", bad, pf[0][0], pf[0][1], pf[1][0],
               pf[1][1]);
        if (bad || pf[0][1] < pf[0][0] + 0.02 || pf[1][1] < 0.999)
            fail = 1;
    }
    /* mff: random inputs and states against the definition; then a servo
     * (w' = w + (T - 0.2 w - 0.05 sgn w) / 64 per sample) following
     * 0.3 sin(2 pi n / 2000) with a P speed controller (gain 2): the rms
     * speed error with the feedforward must be 20x lower than without. */
    {
        long bad = 0;
        uint32_t s = 9191;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_mff_t f = {(frac16)PLCG(), (int16_t)(PLCG() & 15), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(),
                          (int16_t)(PLCG() & 15), (frac16)PLCG()};
            frac16 w = (frac16)PLCG();
            if (k & 1)
                f.wprev = (frac16)(w + (PLCG() >> 5));
            mc_mff_t o = f;
            frac16 y = mc_mff(&f, w);
            double z = floor((double)o.kz * w / ldexp(1, o.shz));
            z = z > 32767 ? 32767 : z < -32767 ? -32767 : z;
            double dw = (double)w - o.wprev;
            dw = dw > 32767 ? 32767 : dw < -32768 ? -32768 : dw;
            double e = floor(o.kj * dw / ldexp(1, o.shj)) + floor(o.kb * (double)w / 32768) + floor(o.tc * z / 32768);
            e = e > 32767 ? 32767 : e < -32768 ? -32768 : e;
            bad += y != e || f.wprev != w;
        }
#undef PLCG
        double rms[2];
        for (int m = 0; m < 2; m++) {
            mc_mff_t f = {16384, 8, 6554, 1638, 25600, 8, 0};
            double w = 0, se = 0;
            for (int n = 0; n < 8000; n++) {
                double wr = 0.3 * sin(2 * M_PI * n / 2000);
                frac16 wq = (frac16)lrint(wr * 32767);
                double ff = mc_mff(&f, wq) / 32768.0;
                double t = 2 * (wr - w) + (m ? ff : 0);
                t = t > 1 ? 1 : t < -1 ? -1 : t;
                if (n >= 2000)
                    se += (wr - w) * (wr - w);
                w += (t - 0.2 * w - 0.05 * (w > 0 ? 1 : w < 0 ? -1 : 0)) / 64;
            }
            rms[m] = sqrt(se / 6000);
        }
        printf("%-14s %ld mismatches (300k random); servo tracking 0.3 sin: rms speed error %.5f P only, %.5f with the "
               "feedforward (%.0fx lower)\n", "mff", bad, rms[0], rms[1], rms[0] / rms[1]);
        if (bad || rms[0] / rms[1] < 20)
            fail = 1;
    }
    /* idc: random duties and currents against the definition; then
     * mc_svm duties of a rotating vector m = 0.8 with currents 0.5 lagging
     * by 0 .. 90 degrees: idc must stay within 4 LSB of sqrt3 / 2 m I
     * cos(phi) at every angle (power balance with the AC side). */
    {
        long bad = 0;
        uint32_t s = 2468;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_3ph_t d = {(frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff)};
            mc_3ph_t i = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG()};
            if (k & 1)
                d.a = d.b = d.c = 32767, i.a = i.b = i.c = (frac16)((k & 2) ? 32767 : -32768);
            if (k & 4)
                d.a = (frac16)PLCG(), i.a = (frac16)-32768;
            double e = floor(((double)d.a * i.a + (double)d.b * i.b + (double)d.c * i.c) / 32768);
            e = e > 32767 ? 32767 : e < -32768 ? -32768 : e;
            bad += mc_idc(&d, &i) != e;
        }
#undef PLCG
        double worst = 0;
        for (int p = 0; p <= 90; p += 15)
            for (int n = 0; n < 3600; n++) {
                double th = 2 * M_PI * n / 3600, ph = p * M_PI / 180;
                mc_2ph_t ab = {(frac16)lrint(0.8 * cos(th) * 32767), (frac16)lrint(0.8 * sin(th) * 32767)};
                mc_3ph_t d, i = {(frac16)lrint(0.5 * cos(th - ph) * 32767),
                                 (frac16)lrint(0.5 * cos(th - ph - 2 * M_PI / 3) * 32767),
                                 (frac16)lrint(0.5 * cos(th - ph + 2 * M_PI / 3) * 32767)};
                mc_svm(&ab, &d);
                double e = fabs(mc_idc(&d, &i) - sqrt(3) / 2 * 0.8 * 0.5 * cos(ph) * 32768);
                worst = e > worst ? e : worst;
            }
        printf("%-14s %ld mismatches (300k random); svm duties, m 0.8, I 0.5, phi 0 .. 90 deg: within %.2f LSB of "
               "sqrt3/2 m I cos phi\n", "idc", bad, worst);
        if (bad || worst > 4)
            fail = 1;
    }
    /* vienna: random inputs against the definition; then a Vienna
     * rectifier at unity power factor (v = 0.9 cos, i = 0.5 cos, in phase):
     * the line-to-line voltages it makes, sgn(i) (1 - d), are reported
     * against the references (min-max injection keeps u on the sign of its
     * current, so they match), the midpoint current must average 0 over a
     * line cycle with v0 = 0 and take opposite signs for v0 = +-0.05. */
    {
        long bad = 0;
        uint32_t s = 1357;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_3ph_t v = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG()}, i = {(frac16)PLCG(), (frac16)PLCG(),
                                                                                  (frac16)PLCG()}, d;
            frac16 v0 = (frac16)PLCG();
            if (k & 1)
                v0 >>= 4;
            if (k & 2)
                v.a >>= 1, v.b >>= 1, v.c >>= 1;
            frac16 r = mc_vienna(&v, &i, v0, &d);
            double mx = fmax(v.a, fmax(v.b, v.c)), mn = fmin(v.a, fmin(v.b, v.c));
            double vz = v0 - floor((mx + mn) / 2);
            vz = vz > 32767 ? 32767 : vz < -32768 ? -32768 : vz;
            const frac16 *pv = &v.a, *pi = &i.a, *pd = &d.a;
            double sum = 0;
            for (int x = 0; x < 3; x++) {
                double u = pv[x] + vz;
                u = u > 32767 ? 32767 : u < -32768 ? -32768 : u;
                double e = (u >= 0) != (pi[x] >= 0) ? 32767 : fmax(0, 32767 - fabs(u));
                bad += pd[x] != e;
                sum += e * pi[x];
            }
            double e = floor(sum / 32768);
            bad += r != (e > 32767 ? 32767 : e < -32768 ? -32768 : e);
        }
#undef PLCG
        double se = 0, inp[3];
        long nerr = 0;
        for (int m = 0; m < 3; m++) {
            frac16 v0 = m == 0 ? 0 : m == 1 ? 1638 : -1638;
            double si = 0;
            for (int n = 0; n < 3600; n++) {
                double th = 2 * M_PI * n / 3600;
                mc_3ph_t v, i, d;
                frac16 *pv = &v.a, *pi = &i.a, *pd = &d.a;
                for (int x = 0; x < 3; x++) {
                    pv[x] = (frac16)lrint(0.9 * cos(th - x * 2 * M_PI / 3) * 32767);
                    pi[x] = (frac16)lrint(0.5 * cos(th - x * 2 * M_PI / 3) * 32767);
                }
                si += mc_vienna(&v, &i, v0, &d);
                if (m == 0)
                    for (int x = 0; x < 3; x++) {
                        int y = (x + 1) % 3;
                        double ox = (pi[x] >= 0 ? 1 : -1) * (32767 - pd[x]), oy = (pi[y] >= 0 ? 1 : -1) * (32767 - pd[y]);
                        double e = fabs((ox - oy) - (pv[x] - pv[y])) / 32768;
                        se += e * e;
                        nerr += e > 0.001;
                    }
            }
            inp[m] = si / 3600 / 32768;
        }
        double rms = sqrt(se / 3 / 3600);
        printf("%-14s %ld mismatches (300k random); unity power factor m 0.9: line-to-line rms error %.5f (%ld of 10800 "
               "off by > 0.001); midpoint current %.5f at v0 0, %.5f at +0.05, %.5f at -0.05\n",
               "vienna", bad, rms, nerr, inp[0], inp[1], inp[2]);
        if (bad || fabs(inp[0]) > 0.001 || !(inp[1] < -0.001 && inp[2] > 0.001))
            fail = 1;
    }
    /* asin: every input against asin in double and against its
     * definition (mc_atan2 of x and mc_sqrt of 1 - x^2). */
    {
        long bad = 0;
        double worst = 0;
        for (long x = -32768; x <= 32767; x++) {
            frac16 y = mc_asin((frac16)x);
            frac32 r = (frac32)(2147483647 - 2 * (int64_t)x * x);
            bad += y != mc_atan2((frac16)x, mc_sqrt(r));
            double e = fabs(y - asin(x / 32768.0) / M_PI * 32768);
            worst = e > worst ? e : worst;
        }
        printf("%-14s %ld mismatches; worst error %.2f LSB against asin (every input)\n", "asin", bad, worst);
        if (bad || worst > 1.2)
            fail = 1;
    }
    /* gcurve: random curves, inputs and states against the definition;
     * then the IEEE 1547 category B volt-var default (0.92 / 0.98 / 1.02 /
     * 1.08 pu -> +0.44 / 0 / 0 / -0.44, voltage as (V - 1) * 4): every
     * input within 1 LSB of the curve after settling, and 90 % of a step
     * after 2.3 * 2^sh samples (+-3 %). */
    {
        long bad = 0;
        uint32_t s = 5150;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
#define S16(v) ((v) > 32767 ? 32767 : (v) < -32768 ? -32768 : (v))
        for (int k = 0; k < 300000; k++) {
            mc_gcurve_t g;
            int b = PLCG() & 0x3fff;
            for (int j = 0; j < 4; j++) {
                g.x[j] = (frac16)(b - 16384), b += (j == 1 && (k & 4)) ? 0 : PLCG() & 0x1fff;
                g.y[j] = (frac16)((k & 1) ? PLCG() : PLCG() >> 1);
            }
            g.sh = (int16_t)(PLCG() & 15), g.pad = 0;
            g.acc = (frac32)((uint32_t)PLCG() << 16 | (uint32_t)(PLCG() & 0xffff));
            frac16 x = (frac16)((k & 2) ? PLCG() : (PLCG() >> 1));
            mc_gcurve_t o = g;
            frac16 y = mc_gcurve(&g, x);
            long long q;
            if (x <= o.x[0])
                q = o.y[0];
            else if (x >= o.x[3])
                q = o.y[3];
            else {
                int j = x < o.x[1] ? 0 : x < o.x[2] ? 1 : 2;
                long long n = S16((long long)x - o.x[j]), dd = S16((long long)o.x[j + 1] - o.x[j]);
                long long f = (long long)trunc(n * 32768.0 / dd);
                long long dy = S16((long long)o.y[j + 1] - o.y[j]);
                q = S16(o.y[j] + (long long)floor(dy * f / 32768.0));
            }
            long long acc = o.acc + (long long)floor((q * 65536.0 - o.acc) / ldexp(1, o.sh));
            bad += g.acc != acc || y != (frac16)floor(acc / 65536.0);
        }
#undef PLCG
#undef S16
        mc_gcurve_t g = {{-2621, -655, 655, 2621}, {14418, 0, 0, -14418}, 15, 0, 0};
        double worst = 0;
        for (int x = -6000; x <= 6000; x += 7) {
            g.sh = 0;
            frac16 y = mc_gcurve(&g, (frac16)x);
            double v = x <= -2621 ? 14418 : x >= 2621 ? -14418 : x < -655 ? 14418.0 * (-655 - x) / (2621 - 655)
                     : x < 655 ? 0 : -14418.0 * (x - 655) / (2621 - 655);
            worst = fabs(y - v) > worst ? fabs(y - v) : worst;
        }
        g.sh = 6, g.acc = 0;
        int t90 = 0;
        for (int n = 1; n < 1000 && !t90; n++)
            if (mc_gcurve(&g, -6000) >= 0.9 * 14418)
                t90 = n;
        printf("%-14s %ld mismatches (300k random); IEEE 1547 B volt-var: within %.2f LSB of the curve, 90 %% of a step "
               "after %d samples (2.3 * 2^6 = 147)\n", "gcurve", bad, worst, t90);
        if (bad || worst > 1 || t90 < 143 || t90 > 152)
            fail = 1;
    }
    /* vimp: random inputs against the definition; then a grid-forming
     * inverter (E 0.9) on a line of X 0.5, R 0.02 (50 Hz at 10 kHz, dq
     * model) with the grid dipping from 0.85 to 0.3: without the virtual
     * impedance the current settles at 1.2 (overshooting on the way); with
     * rv 0.02, xv 0.05, ith 0.15, kr 0.5, kx 1.0 it must settle below 0.6
     * with less than half the peak, and before the dip the voltage must be
     * exactly the reference less (rv + j xv) i. */
    {
        long bad = 0;
        uint32_t s = 8642;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
#define S16(v) ((v) > 32767 ? 32767 : (v) < -32768 ? -32768 : (v))
        for (int k = 0; k < 300000; k++) {
            mc_vimp_t z = {(frac16)PLCG(), (frac16)PLCG(), (frac16)(PLCG() & 0x7fff), (frac16)PLCG(), (frac16)PLCG()};
            if (k & 1)
                z.rv >>= 4, z.xv >>= 4, z.kr >>= 2, z.kx >>= 2;
            mc_dq_t i = {(frac16)PLCG(), (frac16)PLCG()}, v = {(frac16)PLCG(), (frac16)PLCG()}, o = v;
            if (k & 2)
                i.d >>= 2, i.q >>= 2;
            frac16 m = mc_vimp(&z, &i, &v);
            double q = 2.0 * ((double)i.d * i.d + (double)i.q * i.q);
            q = q > 2147483647.0 ? 2147483647.0 : q;
            long long mag = (long long)floor(sqrt(floor(q / 2)));
            long long e = mag - z.ith > 0 ? mag - z.ith : 0;
            long long r = S16(z.rv + (long long)floor(z.kr * (double)e / 32768));
            long long x = S16(z.xv + (long long)floor(z.kx * (double)e / 32768));
            long long vd = S16((long long)floor((o.d * 32768.0 - r * i.d + x * i.q) / 32768));
            long long vq = S16((long long)floor((o.q * 32768.0 - r * i.q - x * i.d) / 32768));
            bad += m != mag || v.d != vd || v.q != vq;
        }
#undef PLCG
#undef S16
        double pk[2], fin[2], ipre = 0, exact = 0;
        for (int m = 0; m < 2; m++) {
            mc_vimp_t z = {655, 1638, 4915, 16384, 32767};
            if (!m)
                z.rv = z.xv = z.kr = z.kx = 0;
            double id = 0, iq = 0, lts = 0.5 / (2 * M_PI * 50 / 10000), imax = 0;
            for (int n = 0; n < 8000; n++) {
                double vg = n < 3000 ? 0.85 : 0.3;
                mc_dq_t i = {(frac16)lrint(id * 32767), (frac16)lrint(iq * 32767)}, v = {29491, 0};
                mc_vimp(&z, &i, &v);
                if (m && n == 2999) {
                    ipre = hypot(id, iq);
                    exact = fabs(v.d - floor((29491 * 32768.0 - 655.0 * i.d + 1638.0 * i.q) / 32768)) +
                            fabs(v.q - floor((-655.0 * i.q - 1638.0 * i.d) / 32768));
                }
                double ud = v.d / 32768.0 - vg - 0.02 * id + 0.5 * iq, uq = v.q / 32768.0 - 0.02 * iq - 0.5 * id;
                id += ud / lts, iq += uq / lts;
                if (n >= 3000)
                    imax = fmax(imax, hypot(id, iq));
            }
            pk[m] = imax, fin[m] = hypot(id, iq);
        }
        printf("%-14s %ld mismatches (300k random); grid-forming, dip 0.85 -> 0.3 on X 0.5: current %.3f before; "
               "during the dip peak %.3f, settled %.3f (without: %.3f, %.3f); off the plain formula before the dip by "
               "%.0f\n", "vimp", bad, ipre, pk[1], fin[1], pk[0], fin[0], exact);
        if (bad || fin[1] > 0.6 || pk[1] > 0.5 * pk[0] || exact != 0 || ipre > 0.15)
            fail = 1;
    }
    /* dabeps: every p for 64 voltage ratios against the definition in
     * double; the power of the returned D1, D2 (the closed forms, checked
     * against a waveform simulation) within 10 LSB of |p| (dp / dD2 reaches
     * 4, so each LSB truncated off d2 costs up to 4 in p); then the rms
     * inductor current from a simulated waveform against single phase
     * shift at m 0.5, p 0.1 (must be 30 % lower). */
    {
        long bad = 0;
        double perr = 0;
        for (int mi = 0; mi < 64; mi++) {
            int m = mi == 0 ? 1 : mi == 63 ? 32767 : mi * 512 + 37;
            for (long p = -32768; p <= 32767; p += 3) {
                frac16 d1;
                frac16 y = mc_dabeps(&d1, (frac16)p, (frac16)m);
                long long a = p < 0 ? -p : p;
                a = a > 32767 ? 32767 : a;
                long long e1 = 32768 - m;
                if (2.0 * e1 * e1 + 65536.0 * a > 2147483648.0)
                    e1 = (long long)floor(sqrt((double)(32768 - a) * 32768));
                long long q = 32768 - e1, e = e1 * q >> 15, e2;
                if (a >= 2 * e) {
                    double t = 2147483648.0 - 2.0 * e1 * e1 - 65536.0 * a;
                    t = t > 2147483647.0 ? 2147483647.0 : t < 0 ? 0 : t;
                    e2 = (32768 + e1 - (long long)floor(sqrt(floor(t / 2)))) >> 1;
                } else {
                    e2 = (long long)trunc(((a + 2 * e) >> 2) * 32768.0 / q);
                }
                bad += d1 != e1 || y != (p < 0 ? -e2 : e2);
                double D1 = d1 / 32768.0, D2 = abs(y) / 32768.0;
                double P = D2 >= D1 ? 4 * (D2 * (1 - D2) - D1 * (1 + D1 - 2 * D2) / 2)
                                    : 2 * (2 * D2 - D1 + D1 * D1 - 2 * D1 * D2);
                if (p != -32768)
                    perr = fmax(perr, fabs(P * 32768 - (double)a));
            }
        }
        double rr[2];
        for (int k = 0; k < 2; k++) {
            frac16 d1 = 0, d2 = mc_dab_phase(3277);
            if (k)
                d2 = mc_dabeps(&d1, 3277, 16384);
            double D1 = d1 / 32768.0, D2 = d2 / 32768.0, cur = 0, s1 = 0, s2 = 0;
            for (int n = 0; n < 20000; n++) {
                double t = n / 20000.0, tp = fmod(t, 1.0), ts = fmod(t - D2 / 2 + 1, 1.0);
                double vp = tp < D1 / 2 ? 0 : tp < 0.5 ? 1 : tp < 0.5 + D1 / 2 ? 0 : -1;
                double vs = ts < 0.5 ? 0.5 : -0.5;
                s1 += cur, s2 += cur * cur;
                cur += (vp - vs) / 20000;
            }
            rr[k] = sqrt(s2 / 20000 - (s1 / 20000) * (s1 / 20000));
        }
        printf("%-14s %ld mismatches (64 ratios x 21846 powers); power of D1, D2 within %.1f LSB of |p|; m 0.5, "
               "p 0.1: rms current %.4f single phase shift, %.4f extended (%.0f %% lower)\n", "dabeps", bad, perr,
               rr[0], rr[1], 100 * (1 - rr[1] / rr[0]));
        if (bad || perr > 10 || rr[1] > 0.7 * rr[0])
            fail = 1;
    }
    /* pfcmcm: random inputs against the definition; then the switching
     * cycle of a boost with K = 2 L fs I / V = 0.5 (k 16384, sh 0): where
     * the duty is the DCM one, the true average inductor current (triangle
     * from 0 that returns to 0 within the cycle) must be within 1 % of i
     * (i > 0.01) and the cycle must not run into CCM; where it is the CCM
     * one, i must be at or above the boundary current. Reports the current
     * error that the CCM duty alone would give at those DCM points. */
    {
        long bad = 0;
        uint32_t s = 2026;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_pfcmcm_t c = {(frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() & 15)};
            frac16 vo = (frac16)((PLCG() & 0x7fff) | 1), vin = (frac16)(PLCG() & 0x7fff), i = (frac16)PLCG();
            if (k & 1)
                vin = (frac16)(vin % vo);
            if (k & 2)
                c.sh = 0;
            frac16 y = mc_pfcmcm(&c, vin, vo, i);
            long long r = vin >= vo ? 32767 : (long long)trunc(vin * 32768.0 / vo);
            long long dc = 32767 - r, g = (long long)floor(c.k * (double)i / 32768);
            long long u = g == 0 ? 0 : vin == 0 ? (g > 0 ? 32767 : -32768)
                        : llabs(g) >= vin ? (g < 0 ? -32768 : 32767) : (long long)trunc(g * 32768.0 / vin);
            double x = 2.0 * u * dc * ldexp(1, c.sh);
            x = x < 0 ? 0 : x > 2147483647.0 ? 2147483647.0 : x;
            long long dd = (long long)floor(sqrt(floor(x / 2)));
            bad += y != (dd < dc ? dd : dc);
        }
#undef PLCG
        mc_pfcmcm_t c = {16384, 0};
        double emax = 0, eccm = 0, worstb = 0;
        long ndcm = 0, nccm = 0;
        for (int a = 1; a < 100; a++)
            for (int b = 1; b < 60; b++) {
                double vo = 0.8, vin = vo * a / 100.0, i = b / 400.0, L = 0.25;
                double d = mc_pfcmcm(&c, (frac16)lrint(vin * 32768), (frac16)lrint(vo * 32768),
                                     (frac16)lrint(i * 32768)) / 32768.0;
                double dcc = 1 - vin / vo, pk = vin * d / L, tf = pk * L / (vo - vin);
                if (d < dcc - 2 / 32768.0) {
                    ndcm++;
                    double avg = pk * (d + tf) / 2;
                    if (d + tf > 1.0001)
                        bad++;
                    if (i > 0.01)
                        emax = fmax(emax, fabs(avg / i - 1));
                    double pc = vin * dcc / L;      /* CCM duty from 0: peak, then the cycle doesn't end at 0 */
                    if (i > 0.01)
                        eccm = fmax(eccm, fabs(pc * (dcc + pc * L / (vo - vin)) / 2 / i - 1));
                } else {
                    nccm++;
                    double ib = vin * dcc / L / 2;
                    worstb = fmin(worstb, i / ib - 1);
                }
            }
        printf("%-14s %ld mismatches (300k random); boost K 0.5: %ld DCM points, average current within %.2f %% of i "
               "(CCM duty there: up to %.0f %% off), %ld CCM points at least %.2f %% above the boundary\n", "pfcmcm",
               bad, ndcm, 100 * emax, 100 * eccm, nccm, 100 * worstb);
        if (bad || emax > 0.01 || worstb < -0.01)
            fail = 1;
    }
    /* crm: random inputs against the definition; then a CrM boost PFC
     * over a half line cycle (vo 0.8, vin 0.7 |sin|, ton 2000 ticks, tzvs 0,
     * tmin 400, tmax 16000): the cycle-average current (peak / 2 when the
     * cycle ends at zero current, scaled down when tmax holds it in DCM)
     * gives the power factor, and the switching frequency range. */
    {
        long bad = 0;
        uint32_t s = 4711;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_crm_t c = {(int16_t)(PLCG() & 0x7fff), (int16_t)(PLCG() & ((k & 1) ? 0x7fff : 0x3ff)), 0, 0, 0};
            int a = PLCG() & 0x7fff, b = PLCG() & 0x7fff;
            c.tmin = (int16_t)(a < b ? a : b), c.tmax = (int16_t)(a < b ? b : a);
            frac16 vin = (frac16)(PLCG() & 0x7fff), vo = (frac16)PLCG();
            if (k & 2)
                c.ton >>= 6;
            int16_t p = mc_crm(&c, vin, vo);
            long long dv = (long long)vo - vin, n = (long long)c.ton * vin, q = 32767;
            if (dv > 0 && n < dv * 32768)
                q = n / dv;
            long long toff = q + c.tzvs;
            toff = toff > 32767 ? 32767 : toff;
            long long tt = c.ton + toff;
            tt = tt > c.tmax ? c.tmax : tt < c.tmin ? c.tmin : tt;
            bad += c.toff != toff || p != tt;
        }
#undef PLCG
        mc_crm_t c = {2000, 0, 400, 16000, 0};
        double svi = 0, svv = 0, sii = 0, tmn = 1e9, tmx = 0;
        for (int n = 0; n < 2000; n++) {
            double v = 0.7 * fabs(sin(M_PI * (n + 0.5) / 2000));
            int16_t T = mc_crm(&c, (frac16)lrint(v * 32768), 26214);
            double pk = v * c.ton, nat = c.ton + c.toff;          /* L = 1 tick-volt */
            double i = pk / 2 * (nat < T ? nat / T : 1);
            svi += v * i, svv += v * v, sii += i * i;
            tmn = fmin(tmn, T), tmx = fmax(tmx, T);
        }
        double pf = svi / sqrt(svv * sii);
        printf("%-14s %ld mismatches (300k random); CrM PFC vin 0.7 |sin|, vo 0.8: power factor %.4f, period %.0f .. "
               "%.0f ticks\n", "crm", bad, pf, tmn, tmx);
        if (bad || pf < 0.99)
            fail = 1;
    }
    /* fsbb: random inputs against the definition; then dmax 0.9, dmin 0.05
     * over vin 0.2 .. 1 and vo 0.02 .. 1: the active duty against the exact
     * split (in vo LSB: the duty error over its slope), the duty limits, the duty step at each mode change against
     * the slope 1 / vin (no jump), and the inductor current io / (1 - dboost) against one
     * duty M / (1 + M) on both legs. */
    {
        long bad = 0;
        uint32_t s = 5150;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_fsbb_t c = {(frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & ((k & 1) ? 0x7fff : 0xfff)), 0};
            frac16 vin = (frac16)PLCG(), vo = (frac16)PLCG();
            if (k & 2)
                vin &= 0x7fff;
            if ((k & 63) == 5)
                vo = vin;
            frac16 d = mc_fsbb(&c, vin, vo);
            long a = (long)floor((double)vo * (32767 - c.dmin) / 32768), b = (long)floor((double)c.dmax * vin / 32768);
            long ed, eb;
            if (vin <= 0)
                ed = 0, eb = c.dmin;
            else if (a <= b) {
                ed = (long)trunc(a * 32768.0 / vin);
                ed = ed < 0 ? 0 : ed > 32767 ? 32767 : ed;
                eb = c.dmin;
            } else {
                long q = b >= vo ? 32767 : (long)(b * 32768.0 / vo);
                ed = c.dmax, eb = 32767 - q;
            }
            bad += d != ed || c.dboost != eb;
        }
#undef PLCG
        mc_fsbb_t c = {29491, 1638, 0};
        double emax = 0, jump = 0;
        int lim = 1, nch = 0;
        for (int vi = 6554; vi <= 32767; vi += 1638) {
            int pm = -1;
            frac16 pb = 0, pd = 0;
            for (int vo = 655; vo <= 32767; vo++) {
                frac16 d = mc_fsbb(&c, (frac16)vi, (frac16)vo);
                int mode = d == c.dmax && c.dboost > c.dmin;
                double e = mode ? c.dboost - 32768 * (1 - c.dmax / 32768.0 * vi / vo)
                                : d - (32767 - c.dmin) / 32768.0 * vo / vi * 32768;
                double g = mode ? c.dmax * (double)vi / vo / vo : 32768.0 / vi;  /* LSB per vo LSB */
                emax = fmax(emax, fabs(e) / fmax(1, g));
                lim &= d >= 0 && d <= c.dmax && c.dboost >= c.dmin;
                if (pm >= 0 && mode != pm)
                    nch++, jump = fmax(jump, fmax(abs(d - pd), abs(c.dboost - pb)) / (32768.0 / vi));
                pm = mode, pd = d, pb = c.dboost;
            }
        }
        mc_fsbb(&c, 20000, 20000);
        double il1 = 1 / (1 - c.dboost / 32768.0) / 2;  /* M = 1: one duty needs 1 + M = 2 */
        printf("%-14s %ld mismatches (300k random); dmax 0.9, dmin 0.05: duties within %.2f vo LSB of the exact split, "
               "limits %s, %d mode changes with steps at most %.2f x the slope 1 / vin, inductor current at M = 1 "
               "%.2f of one-duty buck-boost\n", "fsbb", bad, emax, lim ? "kept" : "VIOLATED", nch, jump, il1);
        if (bad || emax > 2.5 || !lim || nch != 17 || jump > 3 || il1 > 0.6)
            fail = 1;
    }
    /* fcbal: random inputs against the definition; then a 3-level flying
     * capacitor boost (cycle-averaged: vx = vo da - (da - db) vfc, cap
     * current -(da - db) iL), vo 1, d 0.4, |iL| 0.5, 0.02 V per cycle per
     * unit current, kb 0.5: from vfc 0.2 with iL > 0 and iL < 0, and with
     * a 0.5 % outer duty error (timing mismatch) that walks an unbalanced
     * capacitor to the rail. */
    {
        long bad = 0;
        uint32_t s = 6260;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_fcbal_t c = {(frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() & 15), (frac16)(PLCG() & 0x7fff), (frac16)PLCG(), 0};
            frac16 d = (frac16)PLCG(), vfc = (frac16)PLCG(), vo = (frac16)PLCG();
            if (k & 1)
                d &= 0x7fff, vfc &= 0x7fff, vo &= 0x7fff;
            frac16 da = mc_fcbal(&c, d, vfc, vo);
            long e = (long)vfc - (long)floor(vo / 2.0);
            e = e > 32767 ? 32767 : e < -32768 ? -32768 : e;
            long p = (long)floor((double)c.kb * e / (1 << c.sh));
            p = p > c.dlim ? c.dlim : p < -c.dlim ? -c.dlim : p;
            if (c.i < 0)
                p = -p;
            long ea = d + p, eb = d - p;
            ea = ea < 0 ? 0 : ea > 32767 ? 32767 : ea;
            eb = eb < 0 ? 0 : eb > 32767 ? 32767 : eb;
            bad += da != ea || c.db != eb;
        }
#undef PLCG
        double fin[3], dev[3];
        for (int r = 0; r < 3; r++) {
            double il = r == 1 ? -0.5 : 0.5, vfc = r == 2 ? 0.5 : 0.2, mis = r == 2 ? 0.005 : 0;
            double vf0 = vfc, dmax = 0;
            for (int on = 0; on < 2; on++) {
                vfc = vf0, dmax = 0;
                mc_fcbal_t c = {on ? 16384 : 0, 15, 3277, (frac16)(il < 0 ? -1 : 1), 0};
                for (int n = 0; n < 20000; n++) {
                    frac16 da = mc_fcbal(&c, 13107, (frac16)lrint(vfc * 32768), 32767);
                    double a = da / 32768.0 + mis, b = c.db / 32768.0;
                    vfc -= (a - b) * il * 0.02;
                    vfc = fmin(fmax(vfc, 0), 1);
                    if (n > 2000)
                        dmax = fmax(dmax, fabs(vfc - 0.5));
                }
                if (on)
                    fin[r] = dmax;
                else
                    dev[r] = dmax;
            }
        }
        printf("%-14s %ld mismatches (300k random); 3-level FC boost, vfc from 0.2: off by at most %.4f after 2000 "
               "cycles (iL > 0), %.4f (iL < 0); 0.5 %% duty error: %.4f balanced, %.2f without\n", "fcbal", bad,
               fin[0], fin[1], fin[2], dev[2]);
        if (bad || fin[0] > 0.001 || fin[1] > 0.001 || fin[2] > 0.01 || dev[2] < 0.4)
            fail = 1;
    }
    /* dtcv: random inputs against the definition (sector from the angle in
     * double away from the boundaries, exact rule otherwise); then a PMSM
     * DTC: rotor flux 0.5 turning 0.002 rad per sample, stator flux moved
     * 0.004 per sample along the chosen vector, torque psi_r x psi_s, flux
     * reference 0.6, torque reference 0.1 then -0.1 (hf, ht 0.005). */
    {
        long bad = 0, secbad = 0;
        uint32_t s = 7134;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_dtcv_t c = {(frac16)(PLCG() & ((k & 1) ? 0x7fff : 0x3ff)), (frac16)(PLCG() & ((k & 2) ? 0x7fff : 0x3ff)),
                           (int16_t)(PLCG() & 1), (int16_t)(PLCG() % 3 - 1), (int16_t)(PLCG() & 7), 0};
            mc_2ph_t p = {(frac16)PLCG(), (frac16)PLCG()};
            frac16 ef = (frac16)PLCG(), et = (frac16)PLCG();
            if (k & 4)
                ef >>= 6, et >>= 6;
            int sf = c.sf, st = c.st, sv = c.sv;
            int16_t r = mc_dtcv(&c, &p, ef, et);
            sf = ef > c.hf ? 1 : ef < -c.hf ? 0 : sf;
            st = et > c.ht ? 1 : et < -c.ht ? -1 : ((st == 1 && et < 0) || (st == -1 && et > 0)) ? 0 : st;
            double ang = atan2(p.beta, p.alpha) * 180 / M_PI, rel = fmod(ang + 390, 60);
            int sec = (int)floor(fmod(ang + 390, 360) / 60);
            if (rel > 0.2 && rel < 59.8 && hypot(p.alpha, p.beta) > 2000)
                secbad += c.sector != sec;
            long m = (long)floor(28378.0 * p.beta / 32768), h = (long)floor(p.alpha / 2.0), g2 = m - h, g3 = -m - h;
            sec = p.alpha >= 0 ? (g2 > 0 ? 1 : g3 > 0 ? 5 : 0) : g3 > 0 ? (g2 > 0 ? 3 : 4) : 2;
            if (st)
                sv = (sec + (st > 0 ? 2 - sf : 4 + sf)) % 6 + 1;
            else if (sv != 0 && sv != 7)
                sv = (sv & 1) ? 0 : 7;
            static const int leg[8] = {0, 1, 3, 2, 6, 4, 5, 7};
            bad += c.sf != sf || c.st != st || c.sector != sec || c.sv != sv || r != leg[sv];
        }
#undef PLCG
        mc_dtcv_t c = {164, 164, 1, 0, 0, 0};
        double sa = 0.5, sb = 0, th = 0, fe2 = 0, temax = 0, tsum[2] = {0, 0};
        long legs = 0, cnt[2] = {0, 0}, mult = 0;
        int prev = 0;
        for (int n = 0; n < 40000; n++) {
            double tref = n < 20000 ? 0.1 : -0.1, ra = 0.5 * cos(th), rb = 0.5 * sin(th);
            double T = ra * sb - rb * sa, f = hypot(sa, sb);
            mc_2ph_t p = {FRAC16(sa), FRAC16(sb)};
            int pat = mc_dtcv(&c, &p, FRAC16(0.6 - f), FRAC16(tref - T));
            int ch = __builtin_popcount((unsigned)(pat ^ prev));
            legs += ch, mult += ch > 1, prev = pat;
            if (c.sv != 0 && c.sv != 7)
                sa += 0.004 * cos((c.sv - 1) * M_PI / 3), sb += 0.004 * sin((c.sv - 1) * M_PI / 3);
            th += 0.002;
            int half = n >= 20000;
            if (n % 20000 >= 2000) {
                fe2 += (f - 0.6) * (f - 0.6), tsum[half] += T - tref, cnt[half]++;
                temax = fmax(temax, fabs(T - tref));
            }
        }
        double frms = sqrt(fe2 / (cnt[0] + cnt[1]));
        printf("%-14s %ld mismatches (300k random), sector vs angle %ld wrong; PMSM DTC psi 0.6, T +-0.1: flux rms error "
               "%.4f, torque mean error %+.4f / %+.4f, peak %.4f, %.3f leg changes per sample, %ld double changes\n",
               "dtcv", bad, secbad, frms, tsum[0] / cnt[0], tsum[1] / cnt[1], temax, legs / 40000.0, mult);
        if (bad || secbad || frms > 0.01 || fabs(tsum[0] / cnt[0]) > 0.01 || fabs(tsum[1] / cnt[1]) > 0.01 || temax > 0.03)
            fail = 1;
    }
    /* srm: random inputs against the definition; then a 3-phase SRM with
     * L = 0.1 + 0.25 (1 - cos theta_k) (aligned at pi), flux linkage
     * driven by +-0.0015 per sample (asymmetric bridge, hard chopping,
     * current >= 0),
     * 800 samples per electrical cycle, iref 0.5, h 0.02, window -0.1 ..
     * 0.75: the mean torque 0.5 i^2 dL/dtheta, the current band while
     * chopping, gates outside the window; and the window moved by pi
     * (generating, negative torque). */
    {
        long bad = 0;
        uint32_t s = 8135;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        static const unsigned sh3[3] = {0, 21845, 43690};
        for (int k = 0; k < 300000; k++) {
            mc_srm_t c = {(frac16)PLCG(), (frac16)PLCG(), (frac16)(PLCG() & ((k & 1) ? 0x7fff : 0x3ff)), (int16_t)(PLCG() & 7)};
            mc_3ph_t i = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG()};
            frac16 th = (frac16)PLCG(), ir = (frac16)PLCG();
            if (k & 2)
                i.a = (frac16)(ir + (PLCG() & 0x7ff) - 1024), i.b = (frac16)(ir + (PLCG() & 0x7ff) - 1024),
                i.c = (frac16)(ir + (PLCG() & 0x7ff) - 1024);
            int old = c.g, g = 0;
            int16_t r = mc_srm(&c, &i, th, ir);
            const frac16 ik[3] = {i.a, i.b, i.c};
            for (int p = 0; p < 3; p++) {
                unsigned d = ((unsigned)(uint16_t)th - sh3[p] - (uint16_t)c.on) & 0xffff;
                unsigned w = ((unsigned)(uint16_t)c.off - (uint16_t)c.on) & 0xffff;
                int on = (old >> p) & 1;
                on = d >= w ? 0 : ik[p] < ir - c.h ? 1 : ik[p] > ir + c.h ? 0 : on;
                g |= on << p;
            }
            bad += r != g || c.g != g;
        }
#undef PLCG
        double tq[2], imax = 0, imin = 1;
        long outside = 0, sw = 0;
        for (int run = 0; run < 2; run++) {
            mc_srm_t c = {(frac16)(run ? 29491 : -3277), (frac16)(run ? -8192 : 24576), 655, 0};
            double psi[3] = {0, 0, 0}, cur[3] = {0, 0, 0}, tsum = 0;
            int prevg = 0;
            for (int n = 0; n < 16000; n++) {
                double th = 2 * M_PI * n / 800;
                mc_3ph_t i = {FRAC16(cur[0]), FRAC16(cur[1]), FRAC16(cur[2])};
                int16_t thq = (int16_t)(uint16_t)lrint(fmod(th, 2 * M_PI) / M_PI * 32768);
                int g = mc_srm(&c, &i, thq, 16384);
                sw += __builtin_popcount((unsigned)(g ^ prevg)), prevg = g;
                for (int p = 0; p < 3; p++) {
                    double tk = th - p * 2 * M_PI / 3;
                    double rel = fmod(fmod(tk, 2 * M_PI) + 2 * M_PI, 2 * M_PI) / M_PI;      /* 0 .. 2 */
                    double lo = c.on / 32768.0, hi = c.off / 32768.0, rr = fmod(rel - lo + 4, 2), ww = fmod(hi - lo + 4, 2);
                    int inwin = rr < ww;
                    if (((g >> p) & 1) && !inwin)
                        outside++;
                    if (run == 0 && inwin && rr > 0.25 && n > 800)
                        imax = fmax(imax, cur[p]), imin = fmin(imin, cur[p]);
                    tsum += 0.5 * cur[p] * cur[p] * 0.25 * sin(tk);
                    double v = ((g >> p) & 1) ? 1 : cur[p] > 0 ? -1 : 0;
                    psi[p] += v * 0.0015;
                    if (psi[p] < 0)
                        psi[p] = 0;
                    double L2 = 0.1 + 0.25 * (1 - cos(tk + 2 * M_PI / 800));
                    cur[p] = psi[p] / L2;
                }
            }
            tq[run] = tsum / 16000;
        }
        printf("%-14s %ld mismatches (300k random); SRM iref 0.5, h 0.02: mean torque %+.4f motoring, %+.4f with the "
               "window moved by pi; chopping current %.3f .. %.3f, %ld gates outside the window, %.3f gate changes per "
               "sample\n", "srm", bad, tq[0], tq[1], imin, imax, outside, sw / 32000.0);
        if (bad || tq[0] < 0.005 || tq[1] > -0.005 || imax > 0.54 || imin < 0.46 || outside)
            fail = 1;
    }
    /* zvd: random inputs against the definition (buffer model); then a
     * step of 0.5 into a resonant load (zeta 0.05, half damped period
     * d = 50 samples): residual vibration after the move unshaped, ZV,
     * ZVD, and with the resonance 20 % off. */
    {
        long bad = 0;
        uint32_t s = 9136;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 300; r++) {
            int d = 1 + (PLCG() & ((r & 1) ? 63 : 3));
            mc_zvd_t c = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (int16_t)d, 0};
            frac16 buf[128] = {0};
            static frac16 hist[1200];
            for (int n = 0; n < 1000; n++) {
                frac16 x = (frac16)PLCG();
                hist[n] = x;
                frac16 y = mc_zvd(&c, buf, x);
                long x1 = n >= d ? hist[n - d] : 0, x2 = n >= 2 * d ? hist[n - 2 * d] : 0;
                long long t = 2 * ((long long)c.a0 * x + (long long)c.a1 * x1 + (long long)c.a2 * x2);
                long e = (long)floor(t / 65536.0);
                e = e > 32767 ? 32767 : e < -32768 ? -32768 : e;
                bad += y != e;
            }
        }
#undef PLCG
        double z = 0.05, K = exp(-z * M_PI / sqrt(1 - z * z)), res[5];
        frac16 cz[2][3] = {{FRAC16(1 / (1 + K)), FRAC16(K / (1 + K)), 0},
                           {FRAC16(1 / ((1 + K) * (1 + K))), FRAC16(2 * K / ((1 + K) * (1 + K))), FRAC16(K * K / ((1 + K) * (1 + K)))}};
        for (int r = 0; r < 5; r++) {   /* unshaped, ZV, ZVD, ZV 20 % off, ZVD 20 % off */
            int sh = r == 0 ? -1 : (r - 1) % 2;
            double wn = M_PI / (50 * sqrt(1 - z * z)) * (r >= 3 ? 1.2 : 1), y = 0, v = 0, rmax = 0;
            mc_zvd_t c = {sh < 0 ? 32767 : cz[sh][0], sh < 0 ? 0 : cz[sh][1], sh < 0 ? 0 : cz[sh][2], 50, 0};
            frac16 buf[100] = {0};
            for (int n = 0; n < 600; n++) {
                double u = mc_zvd(&c, buf, n >= 10 ? 16384 : 0) / 32768.0;
                for (int k = 0; k < 20; k++) {
                    double a = -2 * z * wn * v - wn * wn * (y - u);
                    v += a / 20, y += v / 20;
                }
                if (n >= 120)
                    rmax = fmax(rmax, fabs(y - u));
            }
            res[r] = rmax / 0.5;
        }
        printf("%-14s %ld mismatches (300 x 1000 random); resonance zeta 0.05: residual vibration %.1f %% unshaped, ZV "
               "%.2f %%, ZVD %.2f %%; resonance 20 %% off: ZV %.1f %%, ZVD %.1f %%\n", "zvd", bad, 100 * res[0],
               100 * res[1], 100 * res[2], 100 * res[3], 100 * res[4]);
        if (bad || res[1] > 0.02 || res[2] > 0.02 || res[4] > res[3] || res[0] < 0.3)
            fail = 1;
    }
    /* ustep: random step sequences against the definition (mc_sincos as
     * the reference); then 16 microsteps per full step over one electrical
     * turn and back: the current vector angle (the rotor's equilibrium in
     * a hybrid stepper) against the commanded microstep, its magnitude,
     * position after 64 forward and 64 back, and the hold current after
     * nidle calls without steps. */
    {
        long bad = 0;
        uint32_t s = 10137;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 300; r++) {
            mc_ustep_t c = {(uint16_t)PLCG(), (int16_t)(PLCG() % 15), (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff),
                            (int16_t)(PLCG() & 0x7fff), (int16_t)(PLCG() & 63), 0, 0, {0, 0}};
            unsigned pos = c.pos;
            long idle = c.idle;
            for (int n = 0; n < 1000; n++) {
                int16_t st = (int16_t)(n & 4 ? PLCG() : (PLCG() & 7) == 0 ? (PLCG() & 3) - 1 : 0);
                frac16 ia = mc_ustep(&c, st);
                if (st == 0)
                    idle += idle < 32767;
                else
                    idle = 0, pos = (pos + ((unsigned)(uint16_t)st << (14 - c.msh))) & 0xffff;
                int i = idle >= c.nidle ? c.ihold : c.irun;
                mc_sincos_t sc;
                mc_sincos((frac16)(uint16_t)(pos + 8192), &sc);
                long ea = (long)floor((double)i * sc.cos / 32768), eb = (long)floor((double)i * sc.sin / 32768);
                bad += c.pos != pos || c.idle != idle || c.i != i || ia != ea || c.ib != eb;
            }
        }
#undef PLCG
        mc_ustep_t c = {0, 4, 26214, 13107, 0, 100, 0, 0, {0, 0}};
        double aerr = 0, mmin = 1, mmax = 0;
        for (int n = 0; n < 128; n++) {
            frac16 ia = mc_ustep(&c, n < 64 ? 1 : -1);
            int k = n < 64 ? n + 1 : 127 - n;
            double want = fmod(45 + k * 90.0 / 16, 360), got = atan2(c.ib, ia) * 180 / M_PI;
            double e = fmod(got - want + 540, 360) - 180, m = hypot(ia, c.ib) / 26214;
            aerr = fmax(aerr, fabs(e)), mmin = fmin(mmin, m), mmax = fmax(mmax, m);
        }
        unsigned back = c.pos;
        for (int n = 0; n < 100; n++)
            mc_ustep(&c, 0);
        int hold = c.i == 13107 && c.idle == 100;
        printf("%-14s %ld mismatches (300 x 1000 random); 16 microsteps: angle within %.3f deg electrical of the command, "
               "magnitude %.4f .. %.4f, back at pos %u after 64 + 64, hold current after 100 idle calls %s\n", "ustep",
               bad, aerr, mmin, mmax, back, hold ? "ok" : "WRONG");
        if (bad || aerr > 0.05 || mmin < 0.999 || mmax > 1.0002 || back != 0 || !hold)
            fail = 1;
    }
    /* clllc: random inputs against the definition; then a CLLLC tank
     * (first harmonic: Lr 1, Cr 1, Lm 5, secondary Lr2 0.8, Cr2 1.25,
     * resonance at per 1000 ticks) under an integrating voltage loop, both
     * directions (the reverse sees the tank from the other side), period
     * 500 .. 1100 (above the gain peak), loads Q 0.2 .. 0.8 and targets
     * 0.9 .. 1.0, and light load (Q 0.02) with target 0.5 that frequency
     * alone cannot reach (gain 0.87 at 2 fr). */
    {
        long bad = 0;
        uint32_t s = 11138;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_clllc_t c;
            for (int j = 0; j < 2; j++)
                c.d[j] = (mc_clllc_dir_t){(int16_t)PLCG(), (int16_t)PLCG(), (frac16)PLCG(), (int16_t)PLCG(), (int16_t)PLCG()};
            frac16 u = (frac16)PLCG(), dir = (frac16)PLCG();
            int16_t r = mc_clllc(&c, u, dir);
            const mc_clllc_dir_t *p = &c.d[dir < 0];
            long e = (long)u - p->ups, per, ps;
            if (e >= 0) {
                long ee = e > 32767 ? 32767 : e;
                per = p->pmin + (long)floor((double)ee * p->kf / 32768);
                per = per > 32767 ? 32767 : per < -32768 ? -32768 : per;
                ps = 0;
            } else {
                long ee = -e > 32767 ? 32767 : -e;
                ps = (long)floor((double)ee * p->kps / 32768);
                ps = ps > p->psmax ? p->psmax : ps;
                per = p->pmin;
            }
            bad += r != per || c.per != per || c.ps != ps || c.act != (dir < 0);
        }
#undef PLCG
        mc_clllc_t c = {{{500, 600, 3277, 300, 240}, {500, 600, 3277, 300, 240}}, 0, 0, 0};
        double worst = 0;
        int cases = 0, psused = 0, pslight = 1;
        const double qs[4] = {0.2, 0.5, 0.8, 0.02}, vt[4] = {0.9, 0.95, 1.0, 0.5};
        for (int dir = 0; dir < 2; dir++)
            for (int qi = 0; qi < 4; qi++)
                for (int vi = 0; vi < 4; vi++) {
                    if ((qi == 3) != (vi == 3))
                        continue;
                    double Lr = dir ? 0.8 : 1, Cr = dir ? 1.25 : 1, Lr2 = dir ? 1 : 0.8, Cr2 = dir ? 1 : 1.25, Lm = 5;
                    double Rac = 1 / qs[qi], u = 0, vo = 0, vsum = 0;
                    for (int n = 0; n < 4000; n++) {
                        frac16 uq = (frac16)lrint(fmax(fmin(u, 32767), -32768));
                        int per = mc_clllc(&c, uq, (frac16)(dir ? -1 : 1));
                        double w = 1000.0 / per;
                        double complex z2 = I * w * Lr2 + 1 / (I * w * Cr2) + Rac, zm = I * w * Lm;
                        double complex zp = zm * z2 / (zm + z2), zin = I * w * Lr + 1 / (I * w * Cr) + zp;
                        vo = cabs(zp / zin * Rac / z2) * cos(M_PI * c.ps / per);
                        u += 3000 * (vt[vi] - vo);
                        if (n >= 3000)
                            vsum += vo;
                    }
                    worst = fmax(worst, fabs(vsum / 1000 - vt[vi])), cases++;
                    psused += c.ps > 0;
                    if (qi == 3)
                        pslight &= c.ps > 0;
                }
        printf("%-14s %ld mismatches (300k random); CLLLC tank, both directions, %d operating points: mean output within "
               "%.4f of the target (1-tick dither around it), phase shift in use at %d (all light-load points: %s)\n", "clllc", bad, cases, worst,
               psused, pslight ? "yes" : "NO");
        if (bad || worst > 0.002 || !pslight)
            fail = 1;
    }
    /* abg: random inputs against the definition; then an encoder (4096
     * counts per turn, angle quantized to 16 LSB) on a shaft accelerating
     * at 2e-6 turns per sample^2 through 400 turns: speed error after
     * settling with gamma (alpha 0.2, beta 0.02, gamma 0.00049) and
     * without (alpha-beta, lag under acceleration). */
    {
        long bad = 0;
        uint32_t s = 12139;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 300; r++) {
            mc_abg_t f = {(frac32)((uint32_t)PLCG() << 16 | (uint32_t)PLCG()), (frac32)((uint32_t)PLCG() << 16 | (uint32_t)PLCG()),
                          (frac32)((uint32_t)PLCG() << 16 | (uint32_t)PLCG()), (frac16)(PLCG() & 0x7fff),
                          (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() & 15), (int16_t)(PLCG() & 15)};
            uint32_t th = (uint32_t)f.th, w = (uint32_t)f.w, a = (uint32_t)f.a;
            for (int n = 0; n < 1000; n++) {
                frac16 m = (frac16)PLCG();
                frac16 y = mc_abg(&f, m);
                th += w + (uint32_t)((int32_t)a >> 1), w += a;
                long e = (int16_t)(uint16_t)(m - (th >> 16));
                th += (uint32_t)(2LL * f.ka * e);
                a += (uint32_t)(long long)floor(2.0 * f.kg * e / (1 << f.sg));
                w += (uint32_t)(long long)floor(2.0 * f.kb * e / (1 << f.sb));
                bad += (uint32_t)f.th != th || (uint32_t)f.w != w || (uint32_t)f.a != a || y != (int16_t)(w >> 16);
            }
        }
#undef PLCG
        double rms[2], lag[2];
        for (int g = 0; g < 2; g++) {
            mc_abg_t f = {0, 0, 0, 6554, 655, g ? 16384 : 0, 0, 10};
            double e2 = 0, esum = 0;
            int cnt = 0;
            for (int n = 0; n < 20000; n++) {
                double turns = 1e-6 * n * (double)n, wt = 2e-6 * n * 65536;   /* Q15 angle units per sample */
                long cnts = (long)floor(turns * 4096);
                frac16 m = (frac16)(uint16_t)((cnts & 4095) * 16);
                mc_abg(&f, m);
                double west = f.w / 65536.0, err = west - wt;
                if (n >= 5000)
                    e2 += err * err, esum += err, cnt++;
            }
            rms[g] = sqrt(e2 / cnt), lag[g] = esum / cnt;
        }
        printf("%-14s %ld mismatches (300 x 1000 random); 4096-count encoder, constant acceleration: speed error mean "
               "%+.3f LSB rms %.3f LSB with gamma, mean %+.3f LSB rms %.3f LSB alpha-beta only\n", "abg", bad, lag[1],
               rms[1], lag[0], rms[0]);
        if (bad || fabs(lag[1]) > 0.1 * fabs(lag[0]) || fabs(lag[0]) < 0.5)
            fail = 1;
    }
    /* rzpwm: random inputs against the definition; then mc_svm duties of
     * a vector of 0.6 turning once per 256 periods, 2048 periods of
     * centre-aligned PWM (64 steps per period): line-to-line duties kept,
     * duties in range, and the common-mode voltage lines at fs, 3, 5 and
     * 7 fs, kr 0 against 32767 (with centre-aligned pulses the fs line
     * barely moves; the higher ones spread). */
    {
        long bad = 0;
        uint32_t s = 13140;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_rzpwm_t c = {(uint16_t)PLCG(), (frac16)(PLCG() & 0x7fff), 0};
            mc_3ph_t d = {(frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff)}, d0 = d;
            unsigned x = (25173u * c.x + 13849u) & 0xffff;
            frac16 off = mc_rzpwm(&c, &d);
            int r = (int)(x >> 1);
            long q = 16384 + (long)floor((double)(r - 16384) * c.kr / 32768);
            int mn = d0.a < d0.b ? d0.a : d0.b, mx = d0.a > d0.b ? d0.a : d0.b;
            mn = d0.c < mn ? d0.c : mn, mx = d0.c > mx ? d0.c : mx;
            long m = 32767 - (mx - mn), eo = (long)floor((double)q * m / 32768) - mn;
            bad += c.x != x || c.q != q || off != eo || d.a != d0.a + eo || d.b != d0.b + eo || d.c != d0.c + eo;
        }
#undef PLCG
        double amp[2][8];
        long keep = 0, range = 0;
        for (int run = 0; run < 2; run++) {
            mc_rzpwm_t c = {1, (frac16)(run ? 32767 : 0), 0};
            double re[8] = {0}, im[8] = {0};
            for (int p = 0; p < 2048; p++) {
                mc_sincos_t sc;
                mc_sincos((frac16)(uint16_t)(p * 256), &sc);
                mc_2ph_t ab = {(frac16)(0.6 * sc.cos), (frac16)(0.6 * sc.sin)};
                mc_3ph_t d;
                mc_svm(&ab, &d);
                mc_3ph_t d0 = d;
                mc_rzpwm(&c, &d);
                keep += d.a - d.b != d0.a - d0.b || d.b - d.c != d0.b - d0.c;
                range += d.a < 0 || d.b < 0 || d.c < 0;
                for (int j = 0; j < 64; j++) {
                    double tri = fabs(2.0 * (j + 0.5) / 64 - 1) * 32768;
                    double v = ((d.a > tri) + (d.b > tri) + (d.c > tri)) / 3.0;
                    for (int h = 1; h <= 7; h += 2)
                        re[h] += v * cos(2 * M_PI * h * j / 64), im[h] -= v * sin(2 * M_PI * h * j / 64);
                }
            }
            for (int h = 1; h <= 7; h += 2)
                amp[run][h] = 2 * hypot(re[h], im[h]) / (2048 * 64);
        }
        double db[8];
        for (int h = 1; h <= 7; h += 2)
            db[h] = 20 * log10(amp[1][h] / amp[0][h]);
        printf("%-14s %ld mismatches (300k random); SVPWM 0.6: line-to-line duties changed %ld times, out of range %ld; "
               "common-mode lines random vs centred: fs %.4f -> %.4f (%.1f dB), 3 fs %.1f dB, 5 fs %.1f dB, 7 fs %.1f "
               "dB\n", "rzpwm", bad, keep, range, amp[0][1], amp[1][1], db[1], db[3], db[5], db[7]);
        if (bad || keep || range || db[3] > -6 || db[5] > -6 || db[7] > -6)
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
            mc_capmon_t c = {(frac32)((uint32_t)PLCG() << 16 | (uint32_t)PLCG()), (frac32)((uint32_t)PLCG() << 16 | (uint32_t)PLCG()),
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
                frac16 y = mc_capmon(&c, v, ic);
                bad += y != e || c.a != a || c.b != b;
            }
        }
#undef PLCG
        mc_capmon_t c = {0, 0, 0, 0, 8192, 3};
        double vc = 0.6, ip = 0, est[4];
        uint32_t ns = 99;
        for (int n = 0; n < 40000; n++) {
            double esr = n < 20000 ? 0.05 : 0.1;
            ns = ns * 1103515245u + 12345u;
            double ic = 0.3 * sin(2 * M_PI * n / 20) + 0.2 * ((int)(ns >> 16 & 0xffff) / 32768.0 - 1);
            vc += 0.002 * (ic + ip) / 2, ip = ic;
            ns = ns * 1103515245u + 12345u;
            double v = vc + esr * ic + (((int)(ns >> 16) % 5) - 2) / 32768.0;
            mc_capmon(&c, FRAC16(v), FRAC16(ic));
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
    /* psr: random inputs against the definition; then 400 flyback cycles
     * of an auxiliary winding (n 1): leakage ringing for 3 samples, plateau
     * vo + vf0 + 0.05 i + 0.1 i with the secondary current falling
     * linearly to 0 over 20 .. 60 samples (random phase), then a resonant
     * collapse with a period of 10 samples; vo 0.5, vf0 0.02, +-2 LSB
     * noise, blank 4, dth 0.01: the knee value against vo + vf0, and a
     * fixed sample at half the demagnetization time for comparison. */
    {
        long bad = 0;
        uint32_t s = 15142;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_psr_t c = {(frac16)PLCG(), (int16_t)(PLCG() & 15), (int16_t)((r & 7) == 3 ? 32765 : 0), (frac16)PLCG(), 0,
                          (int16_t)((r & 15) == 5)};
            for (int n = 0; n < 100; n++) {
                frac16 v = (frac16)((r & 1) ? PLCG() : c.vp - (PLCG() & 0x3ff));
                int k = c.k < 32767 ? c.k + 1 : 32767, done = c.done, ret = 0;
                frac16 vp = c.vp, vk = c.vknee;
                if (!done) {
                    if (k > c.blank && (long)vp - v > c.dth)
                        vk = vp, done = 1, ret = 1;
                    else
                        vp = v;
                }
                int16_t y = mc_psr(&c, v);
                bad += y != ret || c.k != k || c.done != done || c.vp != vp || c.vknee != vk;
            }
        }
#undef PLCG
        double ek = 0, emid = 0;
        int miss = 0;
        uint32_t ns = 7;
        for (int cyc = 0; cyc < 400; cyc++) {
            ns = ns * 1103515245u + 12345u;
            double tdem = 20 + 40 * (ns >> 16 & 0xffff) / 65536.0, ph = (ns & 0xffff) / 65536.0, ipk = 0.2 + 0.8 * tdem / 60;
            mc_psr_t c = {328, 4, 0, 0, 0, 0};
            double vmid = 0;
            for (int n = 0; n < 100; n++) {
                double t = n + ph, v;
                if (t < tdem) {
                    double i = ipk * (1 - t / tdem);
                    v = 0.5 + 0.02 + 0.05 * i + 0.1 * i + (t < 3 ? 0.3 * exp(-t) * cos(2 * M_PI * t / 1.5) : 0);
                } else
                    v = 0.52 * cos(2 * M_PI * (t - tdem) / 10);
                ns = ns * 1103515245u + 12345u;
                v += (((int)(ns >> 16) % 5) - 2) / 32768.0;
                mc_psr(&c, FRAC16(v));
                if (n == (int)(tdem / 2))
                    vmid = v;
            }
            if (!c.done)
                miss++;
            else
                ek = fmax(ek, fabs(c.vknee / 32768.0 - 0.52));
            emid = fmax(emid, fabs(vmid - 0.52));
        }
        printf("%-14s %ld mismatches (300k random); flyback aux winding, 400 cycles: knee within %.4f of vo + vf0 (%d "
               "missed), mid-demagnetization sample off by up to %.4f\n", "psr", bad, ek, miss, emid);
        if (bad || miss || ek > 0.012 || ek > emid / 4)
            fail = 1;
    }
    /* pwmin: random inputs against the definition in double; then a
     * fan command at 25 kHz captured with a 32 MHz timer (per 1280): duty
     * swept 0 .. 1 .. 0 with +-1 count capture jitter, every 50th capture
     * lost and a 20-capture dropout in the middle: start at don 0.12,
     * stop at doff 0.08, speed 0.2 .. 1 over doff .. 1, sloss 1. */
    {
        long bad = 0;
        uint32_t s = 27183;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            int pmin = PLCG() & 0x3fff, don = PLCG() & 0x7fff, doff = don - (PLCG() & 0xfff);
            if (doff < 0)
                doff = 0;
            mc_pwmin_t c = {(int16_t)pmin, (int16_t)(pmin + (PLCG() & 0x3fff)), (frac16)don, (frac16)doff, (frac16)PLCG(),
                            (frac16)(PLCG() & 0x7fff), (int16_t)(r & 3), (int16_t)(PLCG() & 7), (frac16)PLCG(),
                            (int16_t)(PLCG() & 7), (int16_t)(PLCG() & 1), (frac16)(PLCG() & 0x7fff)};
            if (c.miss > c.nmiss)
                c.miss = c.nmiss;
            for (int n = 0; n < 100; n++) {
                int per = (r & 1) ? PLCG() : c.pmin + (PLCG() % (c.pmax - c.pmin + 3)) - 1;
                int hi = (n & 7) == 3 ? per + (PLCG() & 3) - 1 : (r & 2) ? PLCG() : (int)((per > 0 ? per : 1) * ((PLCG() & 0xffff) / 65536.0));
                if ((r & 15) == 7 && (n & 3) == 0)
                    per = 0;
                int miss = c.miss, on = c.on, d = c.d;
                double ret;
                if ((int16_t)per < c.pmin || (int16_t)per > c.pmax || (int16_t)hi < 0) {
                    miss = miss < c.nmiss ? miss + 1 : miss;
                    if (miss >= c.nmiss) {
                        int16_t y = mc_pwmin(&c, (int16_t)hi, (int16_t)per);
                        bad += y != c.sloss || c.on != 0 || c.miss != miss;
                        continue;
                    }
                } else {
                    miss = 0;
                    d = (int16_t)hi >= (int16_t)per ? 32767 : (int)floor((int16_t)hi * 32768.0 / (int16_t)per);
                }
                on = d >= (on ? c.doff : c.don);
                if (on)
                    ret = fmin(32767, fmax(-32768, c.smin + floor(c.k * fmin(32767, d - c.doff) * (1 << c.sh) / 32768.0)));
                else
                    ret = 0;
                int16_t y = mc_pwmin(&c, (int16_t)hi, (int16_t)per);
                bad += y != ret || c.on != on || c.miss != miss || c.d != d;
            }
        }
#undef PLCG
        mc_pwmin_t c = {1000, 1600, FRAC16(0.12), FRAC16(0.08), FRAC16(0.2), FRAC16(0.8 / 0.92 / 2), 1, 3, 32767, 0, 0, 0};
        double emap = 0, son = -1, soff = -1, sprev = 0;
        int lostok = 1, n = 0;
        uint32_t ns = 99;
        for (int k = 0; k <= 4000; k++, n++) {
            double dut = k <= 2000 ? k / 2000.0 : (4000 - k) / 2000.0;
            ns = ns * 1103515245u + 12345u;
            int per = 1280 + (int)(ns >> 16) % 3 - 1, hi = (int)lround(dut * 1280) + (int)(ns >> 20) % 3 - 1;
            if (hi < 0)
                hi = 0;
            int lost = n % 50 == 49 || (k >= 1000 && k < 1020);
            frac16 y = mc_pwmin(&c, (int16_t)hi, lost ? 0 : (int16_t)per);
            double sp = y / 32768.0;
            if (k >= 1003 && k < 1020)
                lostok &= y == 32767;
            else if (!lost && c.on && k > 1025 && k != 1020)
                emap = fmax(emap, fabs(sp - (0.2 + 0.8 * (c.d / 32768.0 - 0.08) / 0.92)));
            if (k <= 2000 && son < 0 && sprev == 0 && sp > 0 && k < 1000)
                son = dut;
            if (k > 2000 && soff < 0 && sprev > 0 && sp == 0)
                soff = dut;
            sprev = sp;
        }
        printf("%-14s %ld mismatches (300k random); fan command 25 kHz: starts at duty %.3f, stops at %.3f, speed map "
               "within %.4f, 20-capture dropout -> sloss after 3 misses: %s\n", "pwmin", bad, son, soff, emap,
               lostok ? "yes" : "no");
        if (bad || !lostok || fabs(son - 0.12) > 0.002 || fabs(soff - 0.08) > 0.002 || emap > 0.001)
            fail = 1;
    }
    /* qi: random inputs against the definition in double; then a closed
     * loop: primary coil current 0.9 / (1 + ((f - 0.25) / 0.08)^2) with a
     * first-order lag (0.3 per iteration), operating above resonance from
     * f = 0.7 (opmin 0.3); the receiver's rectified voltage is ia R and it
     * sends ce = 128 (vd - vr) / vr (clamped) every 20 iterations for
     * vd = 0.35; R steps 1.0 -> 0.7 at packet 60 (ia 0.35 -> 0.5). Counts the packets to
     * reach and to recover within 2 %, and the error over the last 20. */
    {
        long bad = 0;
        uint32_t s = 31416;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            int lo = (int16_t)PLCG(), hi = (int16_t)PLCG();
            if (lo > hi) {
                int t = lo;
                lo = hi, hi = t;
            }
            mc_qi_t c = {(frac32)((uint32_t)PLCG() << 16 | (uint16_t)PLCG()), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(),
                         (int16_t)(r & 7), (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff), (frac16)PLCG(), (frac16)lo,
                         (frac16)hi, (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG()};
            if ((r & 3) == 1)
                c.ki >>= 8, c.kp >>= 6, c.kd >>= 6, c.ip >>= 8;
            for (int n = 0; n < 100; n++) {
                frac16 ia = (frac16)((r & 2) ? PLCG() : c.id + (PLCG() >> 6));
                if (n % 25 == 0) {
                    int ce = (PLCG() & 255) - 128;
                    double id = fmin(32767, fmax(-32768, ia + floor(ia * (double)ce / 128)));
                    mc_qi_ce(&c, (int16_t)ce, ia);
                    bad += c.id != id || c.ip != 0 || c.ep != fmin(32767, fmax(-32768, id - ia));
                    continue;
                }
                double e = fmin(32767, fmax(-32768, (double)c.id - ia)), de = fmin(32767, fmax(-32768, e - c.ep));
                double v = fmin(2147483647.0, fmax(-2147483648.0, 2.0 * c.kp * e + 2.0 * c.kd * de));
                for (int k = 0; k < c.sh; k++)
                    v = fmin(2147483647.0, fmax(-2147483648.0, 2 * v));
                double im = c.mi * 65536.0, ip = fmin(im, fmax(-im, c.ip + 2.0 * c.ki * e));
                double pid = fmin(c.mpid, fmax(-c.mpid, floor(v / 65536) + floor(ip / 65536)));
                double op = fmin(c.opmax, fmax(c.opmin, c.op + floor(-c.sv * pid / 32768)));
                frac16 y = mc_qi(&c, ia);
                bad += y != op || c.op != op || c.ip != ip || c.ep != e;
            }
        }
#undef PLCG
        mc_qi_t c = {0, FRAC16(0.5), FRAC16(0.02), 0, 0, FRAC16(0.25), FRAC16(0.5), FRAC16(0.06), FRAC16(0.3), FRAC16(0.7), 0, 0, FRAC16(0.7)};
        double ia = 0, rl = 1.0, vd = 0.35, elast = 0;
        int reach = -1, recover = -1;
        for (int pk = 0; pk < 120; pk++) {
            if (pk == 60)
                rl = 0.7;
            double vr = ia * rl, ce = vr > 0.001 ? 128 * (vd - vr) / vr : 127;
            ce = fmin(127, fmax(-128, lround(ce)));
            mc_qi_ce(&c, (int16_t)ce, FRAC16(ia));
            for (int j = 0; j < 20; j++) {
                double f = mc_qi(&c, FRAC16(ia)) / 32768.0, x = (f - 0.25) / 0.08;
                ia += 0.3 * (0.9 / (1 + x * x) - ia);
            }
            double err = fabs(ia * rl - vd) / vd;
            if (pk < 60 && reach < 0 && err < 0.02)
                reach = pk;
            if (pk >= 60 && recover < 0 && err < 0.02)
                recover = pk - 60;
            if (pk >= 100)
                elast = fmax(elast, err);
        }
        printf("%-14s %ld mismatches (300k random); Qi loop, ce every 20 iterations: within 2 %% of vd after %d packets, "
               "load step 1.0 -> 0.7 recovered in %d, last 20 packets within %.2f %%\n", "qi", bad, reach, recover, 100 * elast);
        if (bad || reach < 0 || reach > 15 || recover < 0 || recover > 10 || elast > 0.005)
            fail = 1;
    }
    /* leddim: random inputs against the definition in double; then a
     * sweep of b over all 32768 codes with g 1, bt 0.3, dmin 0.02
     * (kd 2^sd = 3.333, ki 2^si = 50): the light iref duty against y,
     * monotonicity, the steps at the region edges, and the dimmest light
     * against PWM alone at full current (dmin). */
    {
        long bad = 0;
        uint32_t s = 16180;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int n = 0; n < 300000; n++) {
            mc_leddim_t c = {(frac16)PLCG(), (frac16)PLCG(), (int16_t)(PLCG() & 15), (frac16)PLCG(), (frac16)PLCG(),
                             (int16_t)(PLCG() & 15), (int16_t)(PLCG() & 1)};
            if (n & 1)
                c.bt &= 0x3fff, c.dmin &= 0xfff, c.kd &= 0x7fff, c.ki &= 0x7fff;
            frac16 b = (frac16)PLCG(), d;
            double bb = b < 0 ? 0 : b, y = c.g ? floor(bb * bb / 32768) : bb, rd, ri;
            if (y >= c.bt)
                rd = 32767, ri = y;
            else {
                double v = fmin(2147483647.0, fmax(-2147483648.0, 2.0 * c.kd * y));
                for (int k = 0; k < c.sd; k++)
                    v = fmin(2147483647.0, fmax(-2147483648.0, 2 * v));
                rd = floor(v / 65536), ri = c.bt;
                if (rd < c.dmin) {
                    rd = c.dmin;
                    v = fmin(2147483647.0, fmax(-2147483648.0, 2.0 * c.ki * y));
                    for (int k = 0; k < c.si; k++)
                        v = fmin(2147483647.0, fmax(-2147483648.0, 2 * v));
                    ri = floor(v / 65536);
                }
            }
            frac16 i = mc_leddim(&c, b, &d);
            bad += i != ri || d != rd;
        }
#undef PLCG
        mc_leddim_t c = {FRAC16(0.3), FRAC16(10.0 / 3 / 4), 2, FRAC16(0.02), FRAC16(50.0 / 64), 6, 1};
        double erel = 0, eabs = 0, prev = -1, lmin = 1, jump = 0;
        int mono = 1;
        for (int b = 0; b < 32768; b++) {
            frac16 d, i = mc_leddim(&c, (frac16)b, &d);
            double l = i / 32768.0 * (d / 32768.0), y = floor((double)b * b / 32768) / 32768.0;
            if (prev >= 0 && l < prev)
                mono = 0;
            if (prev >= 0)
                jump = fmax(jump, l - prev);
            if (l > 0)
                lmin = fmin(lmin, l);
            eabs = fmax(eabs, fabs(l - y));
            if (y >= 0.001)
                erel = fmax(erel, fabs(l - y) / y);
            prev = l;
        }
        printf("%-14s %ld mismatches (300k random); b^2 sweep, bt 0.3, dmin 0.02: light within %.4f (%.2f %% above 0.001), "
               "monotonic %s, largest step %.5f, dimmest light %.6f (PWM alone %.3f)\n", "leddim", bad, eabs, 100 * erel,
               mono ? "yes" : "no", jump, lmin, 0.02);
        if (bad || !mono || erel > 0.02 || jump > 0.0003 || lmin > 0.0001)
            fail = 1;
    }
    /* brown: random inputs against the definition; then a 50 Hz line at
     * 20 kHz with +-0.01 noise: amplitude ramp 0 -> 0.8 over 0.1 s, 0.8,
     * sag to 0.5 (must ride), sag to 0.4 (brown-out), back to 0.8, a
     * 10 ms dropout at 0.45 s (dropout flag, must ride), a 100 ms outage
     * at 0.55 s (line lost). von 0.6, voff 0.45, nh 2, vz 0.02, vlow 0.1,
     * tdrop 40, tmax 800. Also the zero crossings counted with vz 0. */
    {
        long bad = 0;
        uint32_t s = 14142;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_brown_t c = {(frac16)PLCG(), (frac16)PLCG(), (int16_t)(PLCG() & 3), (frac16)(PLCG() & 0x7fff), (frac16)PLCG(),
                            (int16_t)(PLCG() & 63), (int16_t)(PLCG() & 255), (frac16)PLCG(), (frac16)PLCG(), (int16_t)(PLCG() & 1),
                            (int16_t)(PLCG() & 255), (int16_t)(PLCG() & 63), (int16_t)(PLCG() & 1), (int16_t)(PLCG() & 1)};
            if (r & 1)
                c.vz &= 0xfff, c.vlow &= 0x1fff, c.cnt = c.low = 0;
            if ((r & 7) == 5)
                c.cnt = c.low = 32766;
            for (int n = 0; n < 100; n++) {
                frac16 v = (frac16)((r & 2) ? PLCG() : (PLCG() >> 4) - 2048);
                int a = v < 0 ? (v == -32768 ? 32767 : -v) : v, cnt = c.cnt < 32767 ? c.cnt + 1 : 32767;
                int pk = a > c.pk ? a : c.pk, sg = c.sgn, s2 = v > c.vz ? 1 : v < -c.vz ? 0 : sg, vpk = c.vpk, hc = c.hc, ok = c.ok;
                if (s2 != sg) {
                    vpk = pk, pk = 0, cnt = 0;
                    if (ok ? vpk < c.voff : vpk >= c.von) {
                        if (++hc >= c.nh)
                            ok = !ok, hc = 0;
                    } else
                        hc = 0;
                }
                int low = a < c.vlow ? (c.low < 32767 ? c.low + 1 : 32767) : 0;
                if (cnt >= c.tmax)
                    ok = 0, hc = 0;
                int ret = ok | (low >= c.tdrop) << 1;
                int16_t y = mc_brown(&c, v);
                bad += y != ret || c.pk != pk || c.vpk != vpk || c.sgn != s2 || c.cnt != cnt || c.low != low || c.hc != hc ||
                       c.ok != ok;
            }
        }
#undef PLCG
        mc_brown_t c = {FRAC16(0.6), FRAC16(0.45), 2, FRAC16(0.02), FRAC16(0.1), 40, 800, 0, 0, 0, 0, 0, 0, 0}, c0 = c;
        c0.vz = 0;
        double tin = -1, tout = -1, tin2 = -1, tdrop1 = -1, tlost = -1;
        int ridesag = 1, ridedrop = 1, nz = 0, nz0 = 0, falsedrop = 0, psg = 0, psg0 = 0;
        uint32_t ns = 3;
        for (int k = 0; k < 14000; k++) {
            double t = k / 20000.0, amp = t < 0.1 ? 8 * t : t < 0.2 ? 0.8 : t < 0.3 ? 0.5 : t < 0.4 ? 0.4 : 0.8;
            if ((t >= 0.45 && t < 0.46) || (t >= 0.55 && t < 0.65))
                amp = 0;
            ns = ns * 1103515245u + 12345u;
            double v = amp * sin(2 * M_PI * 50 * t) + 0.01 * ((int)(ns >> 16) / 32768.0 - 1);
            int y = mc_brown(&c, FRAC16(v));
            mc_brown(&c0, FRAC16(v));
            nz += c.sgn != psg, nz0 += c0.sgn != psg0;
            psg = c.sgn, psg0 = c0.sgn;
            if (tin < 0 && (y & 1))
                tin = t;
            if (t >= 0.2 && t < 0.3 && !(y & 1))
                ridesag = 0;
            if (t >= 0.3 && t < 0.4 && tout < 0 && !(y & 1))
                tout = t - 0.3;
            if (t >= 0.4 && t < 0.45 && tin2 < 0 && (y & 1))
                tin2 = t - 0.4;
            if (t >= 0.45 && t < 0.5 && !(y & 1))
                ridedrop = 0;
            if (t >= 0.45 && t < 0.46 && tdrop1 < 0 && (y & 2))
                tdrop1 = t - 0.45;
            if (((t >= 0.12 && t < 0.3) || (t >= 0.42 && t < 0.45)) && (y & 2))
                falsedrop++;
            if (t >= 0.55 && tlost < 0 && !(y & 1))
                tlost = t - 0.55;
        }
        printf("%-14s %ld mismatches (300k random); 50 Hz line: brown-in at %.1f ms (0.6 reached at 75 ms), sag 0.5 ridden "
               "%s, brown-out %.1f ms into the 0.4 sag, back in %.1f ms, 10 ms dropout flagged after %.2f ms and ridden %s, "
               "line lost %.1f ms into an outage, %d false dropout flags; zero crossings counted %d (%d with vz 0)\n", "brown",
               bad, 1000 * tin, ridesag ? "yes" : "no", 1000 * tout, 1000 * tin2, 1000 * tdrop1, ridedrop ? "yes" : "no",
               1000 * tlost, falsedrop, nz, nz0);
        if (bad || !ridesag || !ridedrop || tin < 0.075 || tin > 0.1 || tout < 0 || tout > 0.035 || tin2 < 0 || tin2 > 0.035 ||
            tdrop1 < 0 || tdrop1 > 0.003 || tlost < 0 || tlost > 0.05 || falsedrop)
            fail = 1;
    }
    /* sync: random inputs against the definition; then phase matching at
     * 10 kHz, frequencies per unit of 100 Hz: grid 50 Hz, the inverter
     * starts 170 degrees behind at 50 Hz plus the trim, its voltage 0.12
     * below the grid's 0.9 and closing with a 0.3 s time constant, +-2 LSB noise on all
     * measurements. dv 0.05, df 0.1 Hz, dth 10 degrees, n 1000 (100 ms),
     * kth 0.018, fmax 0.5 Hz. Permit must only come with the true values
     * inside the windows. */
    {
        long bad = 0;
        uint32_t s = 17320;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 300000; r++) {
            mc_sync_t c = {(frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() & 7),
                           (frac16)PLCG(), (frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() & 15), 0};
            frac16 m[6];
            for (int k = 0; k < 6; k++)
                m[k] = (frac16)PLCG();
            if (r & 1)
                for (int k = 0; k < 3; k++)
                    m[k + 3] = (frac16)(m[k] + (PLCG() >> 6) - 512), c.dv |= 0x400, c.df |= 0x400, c.dth |= 0x400;
            if ((r & 15) == 3)
                c.cnt = 32767;
            frac16 eth = (frac16)(m[2] - m[5]);
            double tr = fmin(c.fmax, fmax(-c.fmax, floor(c.kth * (double)eth / 32768)));
            int in = fmin(32767, fabs((double)m[0] - m[3])) <= c.dv && fmin(32767, fabs((double)m[1] - m[4])) <= c.df &&
                     fmin(32767, fabs((double)eth)) <= c.dth;
            int cnt = in ? (c.cnt < 32767 ? c.cnt + 1 : 32767) : 0;
            int16_t y = mc_sync(&c, m);
            bad += y != (cnt >= c.n) || c.cnt != cnt || c.trim != tr;
        }
#undef PLCG
        mc_sync_t c = {FRAC16(0.05), 33, 1820, 1000, 590, 164, 0, 0};
        double thg = 0, thi = -170.0 / 180 * M_PI, ui = 0.78, tp = -1, eend = 0;
        int wrong = 0;
        uint32_t ns = 5;
        for (int k = 0; k < 40000; k++) {
            double fi = 50 + c.trim / 32768.0 * 100;
            frac16 m[6];
            int nz[6];
            for (int j = 0; j < 6; j++)
                ns = ns * 1103515245u + 12345u, nz[j] = (int)(ns >> 16) % 5 - 2;
            m[0] = (frac16)(FRAC16(0.9) + nz[0]);
            m[1] = (frac16)(16384 + nz[1]);
            m[2] = (frac16)((int32_t)lround(thg / M_PI * 32768) + nz[2]);
            m[3] = (frac16)(FRAC16(ui) + nz[3]);
            m[4] = (frac16)(lround(fi / 100 * 32768) + nz[4]);
            m[5] = (frac16)((int32_t)lround(thi / M_PI * 32768) + nz[5]);
            double eth = remainder(thg - thi, 2 * M_PI);
            int p = mc_sync(&c, m);
            if (p && tp < 0)
                tp = k / 10000.0;
            if (p && (fabs(eth) > 10.5 / 180 * M_PI || fabs(fi - 50) > 0.11 || fabs(0.9 - ui) > 0.051))
                wrong++;
            if (k == 39999)
                eend = fabs(eth) * 180 / M_PI;
            thg = remainder(thg + 2 * M_PI * 50 / 10000, 2 * M_PI);
            thi = remainder(thi + 2 * M_PI * (50 + c.trim / 32768.0 * 100) / 10000, 2 * M_PI);
            ui += (0.9 - ui) / 3000;
        }
        printf("%-14s %ld mismatches (300k random); phase matching from 170 degrees, trim <= 0.5 Hz: close permit after "
               "%.2f s, %d permits outside the windows, phase error %.2f degrees at 4 s\n", "sync", bad, tp, wrong, eend);
        if (bad || wrong || tp < 0 || tp > 3 || eend > 1)
            fail = 1;
    }
    /* posctl: random inputs against the definition; then a servo at
     * 10 kHz, position 2^16 per revolution, speed 1.0 = 50 rev/s with a
     * 5 ms speed loop lag: a 3 revolution trapezoid move (20 rev/s,
     * 200 rev/s^2), Kv 30 /s (esh 4, kp 19661, sh 3), deadband 1, with
     * and without the speed feedforward; then the shaft blocked while
     * the reference moves on: following error fault at emax 0.1 rev. */
    {
        long bad = 0;
        uint32_t s = 22360;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 300000; r++) {
            mc_posctl_t c = {(frac32)((uint32_t)PLCG() << 15 | (uint32_t)PLCG()), (int16_t)(PLCG() % 17), (frac16)PLCG(),
                             (frac16)PLCG(), (int16_t)(PLCG() & 7), (frac16)(PLCG() & 0x7fff), (int16_t)((r & 63) == 9)};
            frac32 p[2];
            p[1] = (frac32)((uint32_t)PLCG() << 16 | (uint32_t)PLCG());
            p[0] = (r & 1) ? (frac32)((uint32_t)PLCG() << 16 | (uint32_t)PLCG())
                           : (frac32)((uint32_t)p[1] + (uint32_t)((PLCG() << 4) - 0x80000) * ((r & 2) ? 1u : 64u));
            if (r & 4)
                c.db &= 0xff;
            frac16 vff = (frac16)PLCG();
            int f = c.fault;
            double ret = 0;
            if (!f) {
                int32_t e = (int32_t)((uint32_t)p[0] - (uint32_t)p[1]);
                if (fabs((double)e) > c.emax)
                    f = 1;
                else {
                    double e16 = fmin(32767, fmax(-32768, floor(e / pow(2, c.esh))));
                    if (fmin(32767, fabs(e16)) <= c.db)
                        e16 = 0;
                    double v = fmin(2147483647.0, fmax(-2147483648.0, 2.0 * c.kp * e16));
                    for (int k = 0; k < c.sh; k++)
                        v = fmin(2147483647.0, fmax(-2147483648.0, 2 * v));
                    ret = fmin(c.wmax, fmax(-c.wmax, vff + floor(v / 65536)));
                }
            }
            frac16 y = mc_posctl(&c, p, vff);
            bad += y != ret || c.fault != f;
        }
#undef PLCG
        double fe[2], fin[2], tf = -1;
        int fz = 1;
        for (int ff = 0; ff < 2; ff++) {
            mc_posctl_t c = {ff ? 6554 : 0x7fffffff, 4, 1, 19661, 3, 32767, 0};   /* no fault check without ff */
            double pos = 0, w = 0, emx = 0, ref = 0, v = 0;
            for (int k = 0; k < 30000; k++) {
                double t = k / 10000.0;
                /* trapezoid: 0.1 s accel, 0.05 s cruise, 0.1 s decel = 3 rev */
                v = t < 0.1 ? 200 * t : t < 0.15 ? 20 : t < 0.25 ? 20 - 200 * (t - 0.15) : 0;
                frac32 p[2] = {(frac32)lround(ref * 65536), (frac32)lround(pos * 65536)};
                frac16 wc = mc_posctl(&c, p, ff ? (frac16)lround(v / 50 * 32768) : 0);
                w += (wc / 32768.0 * 50 - w) / 50;
                pos += w / 10000;
                ref += v / 10000;
                emx = fmax(emx, fabs(ref - pos));
                if (k >= 30000 - 1)
                    fin[ff] = fabs(ref - pos) * 65536;
                if (ff && k == 29999) {
                    /* block the shaft, move the reference on at 5 rev/s */
                    for (int j = 1; j < 2000; j++) {
                        ref += 5.0 / 10000;
                        frac32 q[2] = {(frac32)lround(ref * 65536), (frac32)lround(pos * 65536)};
                        frac16 y = mc_posctl(&c, q, 3277);
                        if (c.fault && tf < 0)
                            tf = j / 10000.0;
                        if (c.fault && y)
                            fz = 0;
                    }
                }
            }
            fe[ff] = emx;
        }
        printf("%-14s %ld mismatches (300k random); 3 rev trapezoid, Kv 30: following error %.4f rev with speed feedforward, "
               "%.4f without; final error %.0f / %.0f counts (deadband 16); blocked shaft: fault after %.1f ms (0.1 rev at 5 "
               "rev/s = 20 ms), output 0: %s\n", "posctl", bad, fe[1], fe[0], fin[1], fin[0], 1000 * tf, fz ? "yes" : "no");
        if (bad || fe[1] > fe[0] / 4 || fin[1] > 40 || fin[0] > 40 || tf < 0.019 || tf > 0.022 || !fz)
            fail = 1;
    }
    /* hrduty: random inputs against the definition; then 100 counts per
     * period (1 % steps): 500 random duties, each run 3000 periods
     * through a second-order output filter (two poles at fs / 50); the
     * filtered average over the last 1000 periods against per duty, and
     * the filtered ripple, for plain rounding, first and second order. */
    {
        long bad = 0;
        uint32_t s = 26457;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            int lo = (int16_t)PLCG(), hi = (int16_t)PLCG();
            if ((r & 3) != 3) {
                if (lo > hi) {
                    int t = lo;
                    lo = hi, hi = t;
                }
                if (r & 1)
                    lo = 0, hi = 32767;
            }
            mc_hrduty_t c = {(int16_t)(PLCG() & 0x7fff), (int16_t)lo, (int16_t)hi, (int16_t)(r & 4), (int16_t)PLCG(),
                             (int16_t)PLCG()};
            if (r & 8)
                c.e1 &= 0x7fff, c.e2 &= 0x7fff, c.per &= 0x3ff;
            for (int n = 0; n < 100; n++) {
                frac16 d = (frac16)PLCG();
                double dd = d < 0 ? 0 : d, y = c.per * dd + c.e1 + (c.ord ? (double)c.e1 - c.e2 : 0), q = floor(y / 32768), ret;
                int e1, e2;
                if (q > c.cmax || q < c.cmin)
                    ret = q > c.cmax ? c.cmax : c.cmin, e1 = e2 = 0;
                else
                    ret = q, e2 = c.e1, e1 = (int)(y - 32768 * q);
                int16_t o = mc_hrduty(&c, d);
                bad += o != ret || c.e1 != e1 || c.e2 != e2;
            }
        }
#undef PLCG
        double eavg[3] = {0, 0, 0}, rip[3] = {0, 0, 0};
        uint32_t ds = 11;
        for (int k = 0; k < 500; k++) {
            ds = ds * 1103515245u + 12345u;
            frac16 d = (frac16)(1000 + (ds >> 16) % 30000);
            for (int m = 0; m < 3; m++) {
                mc_hrduty_t c = {100, 0, 100, m == 2, 0, 0};
                double f1 = 0, f2 = 0, sum = 0, mn = 1e9, mx = -1e9, a = 2 * M_PI / 50;
                for (int n = 0; n < 3000; n++) {
                    int cnt = m == 0 ? (int)lround(100 * d / 32768.0) : mc_hrduty(&c, d);
                    f1 += a * (cnt - f1);
                    f2 += a * (f1 - f2);
                    if (n >= 2000)
                        sum += f2, mn = fmin(mn, f2), mx = fmax(mx, f2);
                }
                eavg[m] = fmax(eavg[m], fabs(sum / 1000 - 100 * d / 32768.0));
                rip[m] = fmax(rip[m], mx - mn);
            }
        }
        printf("%-14s %ld mismatches (300k random); 100 counts per period, filtered: average error %.4f / %.4f / %.4f counts "
               "(rounding / 1st / 2nd order), ripple %.4f / %.4f / %.4f counts\n", "hrduty", bad, eavg[0], eavg[1], eavg[2],
               rip[0], rip[1], rip[2]);
        if (bad || eavg[1] > 0.02 || eavg[2] > 0.02 || eavg[0] < 0.4)
            fail = 1;
    }
    /* rcmu: random inputs against the definition; then per line cycle at
     * 50 Hz (1.0 = 1 A) with a 50 mA capacitive baseline and +-3 mA
     * noise: thresholds 27 / 54 / 135 mA (jump) and 290 mA (continuous)
     * after 10 / 5 / 1 / 10 cycles, ring of 16 cycles. Steps of 35, 70
     * and 160 mA must trip within 0.3, 0.15 and 0.04 s; a 25 mA step and
     * a slow 100 mA drift must not; a slow rise past 300 mA trips the
     * continuous level. */
    {
        long bad = 0;
        uint32_t s = 24494;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_rcmu_t c;
            c.m = (int16_t)((1 << (r & 3) * 4 / 3) - 1);
            if ((r & 7) == 7)
                c.m = 15;
            c.idx = (int16_t)(PLCG() & c.m);
            c.trip = (int16_t)(PLCG() & 15) * ((r & 1) == 0);
            for (int j = 0; j < 4; j++) {
                c.thr[j] = (frac16)((r & 2) ? PLCG() : PLCG() & 0x3ff);
                c.nt[j] = (int16_t)(PLCG() & 7);
                c.cnt[j] = (int16_t)((r & 8) ? 32765 + (PLCG() & 1) : PLCG() & 7);
            }
            for (int k = 0; k < 16; k++)
                c.ring[k] = (frac16)((r & 4) ? PLCG() : PLCG() & 0x7ff);
            for (int n = 0; n < 100; n++) {
                frac16 i = (frac16)((r & 4) ? PLCG() : PLCG() & 0x7ff);
                int ref = 32767, cnt[4], trip = c.trip;
                for (int k = 0; k <= c.m; k++)
                    ref = c.ring[k] < ref ? c.ring[k] : ref;
                int idx = c.idx;
                double jump = fmin(32767, fmax(-32768, (double)i - ref));
                for (int j = 0; j < 4; j++) {
                    double x = j < 3 ? jump : i;
                    cnt[j] = x > c.thr[j] ? (c.cnt[j] < 32767 ? c.cnt[j] + 1 : 32767) : 0;
                    if (cnt[j] >= c.nt[j])
                        trip |= 1 << j;
                }
                int16_t y = mc_rcmu(&c, i);
                bad += y != trip || c.trip != trip || c.ring[idx] != i || c.idx != ((idx + 1) & c.m);
                for (int j = 0; j < 4; j++)
                    bad += c.cnt[j] != cnt[j];
            }
        }
#undef PLCG
        /* scenario: returns the time of the first trip after t0 (or -1) and its bits */
        double tt[6];
        int tb[6];
        for (int sc = 0; sc < 6; sc++) {
            static const double step[6] = {0.035, 0.070, 0.160, 0.025, 0, 0};
            mc_rcmu_t c = {15, 0, 0, {FRAC16(0.027), FRAC16(0.054), FRAC16(0.135), FRAC16(0.290)}, {10, 5, 1, 10}, {0}, {0}};
            for (int k = 0; k < 16; k++)
                c.ring[k] = FRAC16(0.05);
            uint32_t ns = 77 + sc;
            tt[sc] = -1, tb[sc] = 0;
            for (int n = 0; n < 1000; n++) {
                double t = n * 0.02, i = 0.05;
                if (sc < 4 && t >= 2)
                    i += step[sc];
                if (sc == 4)
                    i += 0.1 * fmin(1, t / 10);                /* 100 mA over 10 s */
                if (sc == 5)
                    i += 0.3 * fmin(1, t / 10);                /* to 350 mA over 10 s */
                ns = ns * 1103515245u + 12345u;
                i += 0.003 * ((int)(ns >> 16) / 32768.0 - 1);
                int y = mc_rcmu(&c, FRAC16(i));
                if (y && tt[sc] < 0)
                    tt[sc] = sc < 4 ? t - 2 + 0.02 : t, tb[sc] = y;
            }
        }
        printf("%-14s %ld mismatches (300k random); 50 mA baseline: 35 / 70 / 160 mA steps trip after %.2f / %.2f / %.2f s "
               "(limits 0.3 / 0.15 / 0.04), 25 mA step %s, 100 mA drift over 10 s %s, rise to 350 mA trips at %.0f mA "
               "(level bits %d)\n", "rcmu", bad, tt[0], tt[1], tt[2], tt[3] < 0 ? "no trip" : "TRIPPED",
               tt[4] < 0 ? "no trip" : "TRIPPED", 1000 * (0.05 + 0.3 * tt[5] / 10), tb[5]);
        if (bad || tt[0] < 0 || tt[0] > 0.3 || tt[1] < 0 || tt[1] > 0.15 || tt[2] < 0 || tt[2] > 0.04 || tt[3] >= 0 ||
            tt[4] >= 0 || tt[5] < 0 || tb[5] != 8)
            fail = 1;
    }
    /* riso: random inputs against the definition (exact integers); then
     * the bridge in double: a 600 V string on a 1000 V full scale, Rs
     * 100 k, rsh 3 (full scale 800 k), Rp and Rn swept log-spaced over
     * 10 k .. 800 k, +-2 LSB noise on the four voltages; the relative
     * error of both results, and a 20 k fault on either side against the
     * 33 k (1000 V / 30 mA) limit. */
    {
        long bad = 0;
        uint32_t s = 26180;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int n = 0; n < 300000; n++) {
            frac16 v[4], r[2];
            int sc = (n & 3) == 0 ? 0x7fff : (n & 3) == 1 ? 0x3fff : 0xfff;
            for (int k = 0; k < 4; k++)
                v[k] = (frac16)(PLCG() & sc);
            int16_t rsh = (int16_t)(PLCG() & 3);
            int64_t det2 = 2 * ((int64_t)v[1] * v[2] - (int64_t)v[0] * v[3]);
            int64_t u1 = v[0] + v[1] > 32767 ? 32767 : v[0] + v[1], u2 = v[2] + v[3] > 32767 ? 32767 : v[2] + v[3];
            int64_t d[2] = {2 * v[3] * u1 << rsh, 2 * v[0] * u2 << rsh};
            int ref[2];
            for (int k = 0; k < 2; k++)
                ref[k] = det2 <= 0 ? 0 : det2 >= d[k] ? 32767 : (int)((det2 * 32768) / d[k]);
            frac16 y = mc_riso(v, rsh, r);
            bad += r[0] != ref[0] || r[1] != ref[1] || y != (ref[0] < ref[1] ? ref[0] : ref[1]);
        }
#undef PLCG
        double emax = 0;
        uint32_t ns = 9;
        for (int a = 0; a <= 20; a++)
            for (int b = 0; b <= 20; b++) {
                double rp = 0.1 * pow(80, a / 20.0) * 0.999, rn = 0.1 * pow(80, b / 20.0) * 0.999, U = 0.6, rs = 1;
                double p1 = rp * rs / (rp + rs), n2 = rn * rs / (rn + rs);
                double vv[4] = {U * p1 / (p1 + rn), U * rn / (p1 + rn), U * rp / (rp + n2), U * n2 / (rp + n2)};
                frac16 v[4], r[2];
                for (int k = 0; k < 4; k++)
                    ns = ns * 1103515245u + 12345u, v[k] = (frac16)(FRAC16(vv[k]) + (int)(ns >> 16) % 5 - 2);
                mc_riso(v, 3, r);
                emax = fmax(emax, fabs(r[0] / 4096.0 - rp) / rp);
                emax = fmax(emax, fabs(r[1] / 4096.0 - rn) / rn);
            }
        int det = 1;
        for (int side = 0; side < 2; side++) {
            double rp = side ? 50 : 0.2, rn = side ? 0.2 : 50, U = 0.6, rs = 1;
            double p1 = rp * rs / (rp + rs), n2 = rn * rs / (rn + rs);
            frac16 v[4] = {FRAC16(U * p1 / (p1 + rn)), FRAC16(U * rn / (p1 + rn)), FRAC16(U * rp / (rp + n2)), FRAC16(U * n2 / (rp + n2))},
                   r[2];
            det &= mc_riso(v, 3, r) < FRAC16(0.33 / 8);
        }
        printf("%-14s %ld mismatches (300k random); 600 V string, Rs 100 k: Rp, Rn 10 k .. 800 k within %.2f %%, 20 k fault on "
               "either side (other side 5 M) below the 33 k limit: %s\n", "riso", bad, 100 * emax, det ? "yes" : "no");
        if (bad || emax > 0.03 || !det)
            fail = 1;
    }
    /* hiccup: random inputs against the definition; then a converter at
     * 20 kHz whose current follows the reference (load 1: i = ref, 0.5 at
     * vref 0.5; shorted: i = 10 ref, capped at 1): ilim 0.8, nocp 3, toff
     * 100 ms, soft start 0 -> 0.5 in 25 ms, nretry 5, tok 200 ms.
     * Scenarios: a 300 ms short (hiccup, then recovery), a persistent
     * short (latch after 6 trips), a load step to 0.75 (no trip); and the
     * share of time enabled during the short (the soft start up to the
     * trip current, ~83 of every ~2080 samples). */
    {
        long bad = 0;
        uint32_t s = 30277;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_hiccup_t c = {(frac16)PLCG(), (int16_t)(PLCG() & 7), (int16_t)(PLCG() & 31), (frac16)(PLCG() & 0x7fff),
                             (int16_t)(PLCG() & 7), (int16_t)(PLCG() & 63), (int16_t)(PLCG() % 3), (int16_t)(PLCG() & 15),
                             (int16_t)(PLCG() & 3), (int16_t)(PLCG() & 7), (frac16)PLCG()};
            if ((r & 7) == 3)
                c.cnt = 32766;
            if (r & 1)
                c.step &= 0x3ff;
            for (int n = 0; n < 100; n++) {
                frac16 i = (frac16)PLCG(), vref = (frac16)PLCG();
                mc_hiccup_t e = c;
                int ret = 0;
                if (e.st == 1) {
                    if (++e.cnt >= e.toff)
                        e.st = 0, e.cnt = e.oc = 0;
                    e.ref = 0;
                } else if (e.st == 0) {
                    int trip = 0;
                    if (i > e.ilim) {
                        if (++e.oc >= e.nocp)
                            e.st = ++e.ntry > e.nretry ? 2 : 1, e.cnt = e.oc = 0, e.ref = 0, trip = 1;
                    } else
                        e.oc = 0;
                    if (!trip) {
                        e.cnt = e.cnt < 32767 ? e.cnt + 1 : 32767;
                        if (e.cnt >= e.tok)
                            e.ntry = 0;
                        e.ref = (frac16)((long)e.ref + e.step > vref ? vref : e.ref + e.step);
                        ret = e.ref;
                    }
                }
                int16_t y = mc_hiccup(&c, i, vref);
                bad += y != ret || c.st != e.st || c.cnt != e.cnt || c.oc != e.oc || c.ntry != e.ntry || c.ref != e.ref;
            }
        }
#undef PLCG
        double trec = -1, tlatch = -1, on = 0, nshort = 0;
        int trips[3] = {0, 0, 0}, latched[3];
        for (int sc = 0; sc < 3; sc++) {
            mc_hiccup_t c = {FRAC16(0.8), 3, 2000, 33, 5, 4000, 0, 0, 0, 0, 0};
            frac16 i = 0;
            for (int n = 0; n < 40000; n++) {
                double t = n / 20000.0;
                int sh = (sc == 0 && t >= 0.2 && t < 0.5) || (sc == 1 && t >= 0.2);
                int st0 = c.st;
                frac16 ref = mc_hiccup(&c, i, FRAC16(0.5));
                if (c.st != st0 && c.st != 0)
                    trips[sc]++;
                double load = sc == 2 && t >= 0.2 ? 1.5 : 1;
                i = FRAC16(fmin(1.0 - 1e-6, (sh ? 10 : load) * ref / 32768.0));
                if (sc == 1 && t >= 0.2 && t < 0.7)
                    on += ref > 0, nshort++;
                if (sc == 0 && t >= 0.5 && trec < 0 && ref == FRAC16(0.5))
                    trec = t - 0.5;
                if (sc == 1 && c.st == 2 && tlatch < 0)
                    tlatch = t - 0.2;
            }
            latched[sc] = c.st == 2;
        }
        printf("%-14s %ld mismatches (300k random); 300 ms short: %d trips, back at vref %.0f ms after it clears, not "
               "latched: %s; persistent short: latched after %d trips at %.0f ms, enabled %.2f %% of the time; load step "
               "to 0.75: %d trips\n", "hiccup", bad, trips[0], 1000 * trec, latched[0] ? "no" : "yes", trips[1],
               1000 * tlatch, 100 * on / nshort, trips[2]);
        if (bad || trips[0] < 2 || trec < 0 || trec > 0.15 || latched[0] || !latched[1] || trips[1] != 6 || trips[2] ||
            on / nshort > 0.05)
            fail = 1;
    }
    /* lshare: random inputs against the definition; then three modules
     * at 10 kHz, vref 0.8 + 0.004 / 0 / -0.004, output resistance 0.02,
     * load 0.9: imbalance (max - min) / mean without sharing, with
     * max-share (diode-OR bus, tmin 0) and average share (tmin -tmax);
     * ki 30, db 0.003, tmax 0.02, fault after 1000 samples over 0.1.
     * Then module 2 fails open (no current) on the max-share bus. */
    {
        long bad = 0;
        uint32_t s = 33166;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            int lo = (int16_t)PLCG(), hi = (int16_t)PLCG();
            if (lo > hi) {
                int t = lo;
                lo = hi, hi = t;
            }
            mc_lshare_t c = {(frac32)((uint32_t)PLCG() << 16 | (uint32_t)PLCG()), (frac16)PLCG(), (frac16)(PLCG() & 0x3ff),
                             (frac16)lo, (frac16)hi, (frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() & 7), (int16_t)(PLCG() & 7),
                             (int16_t)(PLCG() & 1)};
            if (r & 1)
                c.ef &= 0x7ff;
            if ((r & 7) == 5)
                c.cnt = 32766;
            for (int n = 0; n < 100; n++) {
                frac16 io = (frac16)PLCG(), ib = (r & 2) ? (frac16)PLCG() : (frac16)(io + (PLCG() >> 4) - 2048);
                double e = fmin(32767, fmax(-32768, (double)ib - io)), a = fmin(32767, fabs(e));
                int cnt = a > c.ef ? (c.cnt < 32767 ? c.cnt + 1 : 32767) : 0, f = c.fault | (cnt >= c.nf);
                if (a <= c.db)
                    e = 0;
                double t = fmax(c.tmin * 65536.0, fmin(c.tmax * 65536.0, (double)c.t + 2.0 * c.ki * e));
                frac16 y = mc_lshare(&c, io, ib);
                bad += y != floor(t / 65536) || c.t != t || c.cnt != cnt || c.fault != f;
            }
        }
#undef PLCG
        double imb[3], tr[3];
        int flt[3] = {0, 0, 0};
        double ifail[3];
        for (int mode = 0; mode < 4; mode++) {
            mc_lshare_t c[3];
            for (int k = 0; k < 3; k++) {
                mc_lshare_t c0 = {0, 30, FRAC16(0.003), mode == 2 ? FRAC16(-0.02) : 0, FRAC16(0.02), FRAC16(0.1), 1000, 0, 0};
                c[k] = c0;
            }
            double vr[3] = {0.804, 0.8, 0.796}, i[3] = {0.3, 0.3, 0.3}, trim[3] = {0, 0, 0};
            for (int n = 0; n < 20000; n++) {
                double v[3], g = 0, sv = 0;
                for (int k = 0; k < 3; k++)
                    v[k] = vr[k] + trim[k], sv += v[k] / 0.02, g += 1 / 0.02;
                int dead = mode == 3 && n >= 10000;
                if (dead)
                    sv -= v[2] / 0.02, g -= 1 / 0.02;
                double vl = (sv - 0.9) / g;
                for (int k = 0; k < 3; k++)
                    i[k] = dead && k == 2 ? 0 : (v[k] - vl) / 0.02;
                if (mode == 0)
                    continue;
                double bus = mode == 2 ? (i[0] + i[1] + i[2]) / 3 : fmax(i[0], fmax(i[1], i[2]));
                for (int k = 0; k < 3; k++)
                    trim[k] = mc_lshare(&c[k], FRAC16(i[k]), FRAC16(bus)) / 32768.0;
            }
            if (mode < 3) {
                double mx = fmax(i[0], fmax(i[1], i[2])), mn = fmin(i[0], fmin(i[1], i[2]));
                imb[mode] = (mx - mn) / 0.3;
                tr[mode] = fmax(fabs(trim[0]), fmax(fabs(trim[1]), fabs(trim[2])));
            } else
                for (int k = 0; k < 3; k++)
                    flt[k] = c[k].fault, ifail[k] = i[k];
        }
        printf("%-14s %ld mismatches (300k random); 3 modules, +-0.5 %% vref mismatch: imbalance %.1f %% unshared, %.2f %% "
               "max-share (trim %.4f), %.2f %% average share (trim %.4f); module 2 fails open: fault flags %d %d %d, others "
               "carry %.3f + %.3f\n", "lshare", bad, 100 * imb[0], 100 * imb[1], tr[1], 100 * imb[2], tr[2], flt[0], flt[1],
               flt[2], ifail[0], ifail[1]);
        if (bad || imb[0] < 1 || imb[1] > 0.06 || imb[2] > 0.06 || flt[0] || flt[1] || !flt[2] || fabs(ifail[0] + ifail[1] - 0.9) > 0.001)
            fail = 1;
    }
    /* lvrt: random inputs against the definition; then a grid-tie
     * inverter in per unit (1 pu = 0.5): un 0.5, deadband 0.1 pu, k 2
     * (0.5 << 2), imax 1.1 pu, rr 2 LSB per call (10 kHz), request
     * d 0.9 pu, q 0: a dip to 0.5 pu for 150 ms must give dq = 0.8 pu,
     * d on the circle, then d back on the ramp; a dip to 0.1 pu gives
     * q = imax and d = 0; a swell to 1.2 pu gives q = -0.2 pu. */
    {
        long bad = 0;
        uint32_t s = 4110;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_lvrt_t c = {(frac16)PLCG(), (frac16)(PLCG() & ((r & 1) ? 0x7fff : 0xfff)), (frac16)PLCG(), (int16_t)(PLCG() % 5 - 1),
                           (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x3ff), 0, (int16_t)(PLCG() & 1)};
            c.ilim = (frac16)(PLCG() & 0x7fff);
            for (int n = 0; n < 100; n++) {
                frac16 u = (frac16)PLCG();
                mc_dq_t i = {(frac16)PLCG(), (frac16)PLCG()};
                double dv = fmin(32767, fmax(-32768, (double)u - c.un)), d = i.d, q = i.q, il = c.ilim, mx = c.imax;
                int f = fmin(32767, fabs(dv)) > c.db;
                if (f) {
                    double v = 2.0 * c.k * (dv > 0 ? dv - c.db : dv + c.db);
                    for (int k = 0; k < c.sh; k++)
                        v = fmin(2147483647.0, fmax(-2147483648.0, 2 * v));
                    q = floor(fmin(2147483647.0, fmax(-2147483648.0, q * 65536 - v)) / 65536);
                    q = fmin(mx, fmax(-mx, q));
                    double l = floor(sqrt(mx * mx - q * q));
                    d = fmin(l, fmax(-l, d));
                    il = fabs(d);
                } else {
                    il = fmin(il + c.rr, mx);
                    d = fmin(il, fmax(-il, d));
                    double l = floor(sqrt(mx * mx - d * d));
                    q = fmin(l, fmax(-l, q));
                }
                int y = mc_lvrt(&c, u, &i);
                bad += y != f || c.fault != f || i.d != d || i.q != q || c.ilim != il;
            }
        }
#undef PLCG
        mc_lvrt_t c = {FRAC16(0.5), FRAC16(0.05), FRAC16(0.5), 2, FRAC16(0.55), 2, FRAC16(0.55), 0};
        mc_dq_t i;
        double qd = 0, dd = 0, qd2 = 0, dd2 = 0, qs = 0;
        int nf = 0, ramp = -1, ok = 1;
        for (int n = 0; n < 8000; n++) {
            double u = n >= 1000 && n < 2500 ? 0.25 : n >= 5000 && n < 5500 ? 0.05 : n >= 6500 && n < 7000 ? 0.6 : 0.5;
            i.d = FRAC16(0.45), i.q = 0;
            nf += mc_lvrt(&c, FRAC16(u), &i);
            if (n == 2499)
                qd = i.q / 32768.0, dd = i.d / 32768.0;
            if (n == 5499)
                qd2 = i.q / 32768.0, dd2 = i.d / 32768.0;
            if (n == 6999)
                qs = i.q / 32768.0;
            if (n > 2500 && n < 5000 && ramp < 0 && i.d == FRAC16(0.45))
                ramp = n - 2500;
            if (n < 1000 && (i.d != FRAC16(0.45) || i.q))
                ok = 0;
        }
        printf("%-14s %ld mismatches (300k random); dip to 0.5 pu: q %.3f d %.3f pu (circle %.3f), d back in %.1f ms; dip to "
               "0.1 pu: q %.3f d %.3f pu; swell to 1.2 pu: q %.3f pu; %d fault samples\n", "lvrt", bad, 2 * qd, 2 * dd,
               2 * sqrt(0.55 * 0.55 - qd * qd), ramp / 10.0, 2 * qd2, 2 * dd2, 2 * qs, nf);
        if (bad || !ok || fabs(qd - 0.4) > 0.0002 || fabs(dd - sqrt(0.55 * 0.55 - qd * qd)) > 0.0001 || fabs(qd2 - 0.55) > 0.0001 ||
            dd2 != 0 || fabs(qs + 0.1) > 0.0002 || nf != 2500 || ramp < 1100 || ramp > 1300)
            fail = 1;
    }
    /* ripcnt: random inputs against the definition; then a brushed DC
     * motor at 20 kHz: DC current with a start-up inrush (0.8 -> 0.3,
     * 30 ms) and a load step, commutation ripple 0.03 with +-0.006
     * noise, pulse rate ramping 0 -> 400 Hz, a 300 Hz plateau, down to 0,
     * then the same in reverse (dir -1); three windows where the ripple
     * drops to 15 % for two pulses. sh 5, h 0.01, tmin 20, tmax 2000
     * (10 Hz), nmax 2. The count must end within one pulse of the true
     * one each way. The hysteresis has to clear the noise: h 0.006
     * (2 h = the noise peak to peak) counts 4 % too many, sh 7 loses
     * pulses after the load step (the sweep that chose these is in the
     * commit message). */
    {
        long bad = 0;
        uint32_t s = 6363;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_ripcnt_t c = {(frac32)((uint32_t)PLCG() << 16 | (uint32_t)PLCG()), (int16_t)(PLCG() & 15), (frac16)(PLCG() & 0xfff),
                             (int16_t)(PLCG() & 63), (int16_t)(PLCG() & 511), (int16_t)(PLCG() & 3), (int16_t)(PLCG() & 1),
                             (int16_t)(PLCG() & 255), (int16_t)(PLCG() & 255), (int16_t)(PLCG() & 3), (int16_t)PLCG(),
                             (int16_t)(PLCG() & 7)};
            if ((r & 7) == 3)
                c.since = 32766, c.nins = 32767, c.tmax = 32767;
            if ((r & 7) == 5)
                c.tlast = (int16_t)PLCG();
            for (int n = 0; n < 100; n++) {
                frac16 i = (frac16)((r & 2) ? PLCG() : (c.m >> 16) + ((n & 7) < 4 ? 300 : -300) + (PLCG() & 255) - 128);
                int16_t dir = (int16_t)((r & 4) ? PLCG() : 1);
                double m = c.m + floor(((double)i * 65536 - c.m) / ldexp(1, c.sh));
                double x = fmin(32767, fmax(-32768, i - floor(m / 65536)));
                int since = c.since < 32767 ? c.since + 1 : 32767, st = c.st, tl = c.tlast, ns = c.nseq, ni = c.nins, step = 0;
                if (!st) {
                    if (x > c.h) {
                        st = 1;
                        if (since >= c.tmin && since >= floor(tl / 4.0))
                            tl = since > c.tmax ? 0 : since, since = 0, ns = 0, step = 1;
                    }
                } else if (x < -c.h)
                    st = 0;
                if (!step && tl > 0 && ns < c.nmax && since > tl + floor(tl / 2.0))
                    since -= tl, ns++, ni = ni < 32767 ? ni + 1 : 32767, step = 1;
                int pos = (int16_t)(uint16_t)(c.pos + (step ? dir : 0));
                int y = mc_ripcnt(&c, i, dir);
                bad += y != pos || c.pos != pos || c.m != m || c.st != st || c.since != since || c.tlast != tl || c.nseq != ns ||
                       c.nins != ni;
            }
        }
        mc_ripcnt_t c = {FRAC32(0.3), 5, FRAC16(0.01), 20, 2000, 2, 0, 32767, 0, 0, 0, 0};
        double ph = 0, err[2] = {0, 0}, maxerr = 0;
        int cnt[2] = {0, 0};
        for (int run = 0; run < 2; run++) {
            int dir = run ? -1 : 1, p0 = c.pos;
            ph = 0;
            for (int n = 0; n < 60000; n++) {
                double t = n / 20000.0, f = t < 0.5 ? 800 * t : t < 1.5 ? 400 - 100 * fmin(1, (t - 0.5) * 10) : fmax(0, 300 - 300 * (t - 1.5) / 1.2);
                ph += f / 20000;
                double a = 0.03, idc = 0.3 + 0.5 * exp(-t / 0.03) + (t > 1 && t < 1.2 ? 0.1 : 0);
                if ((ph > 50.3 && ph < 52.3) || (ph > 300.6 && ph < 302.4) || (ph > 600.2 && ph < 602.2))
                    a *= 0.15;
                double i = idc + a * cos(2 * M_PI * ph) + 0.006 * (PLCG() / 32768.0 - 1);
                int16_t pos = mc_ripcnt(&c, FRAC16(i), (int16_t)dir);
                double e = (pos - p0) * dir - ph;
                if (t > 0.05 && fabs(e) > maxerr)
                    maxerr = fabs(e);
            }
            cnt[run] = (c.pos - p0) * dir;
            err[run] = cnt[run] - ph;
        }
#undef PLCG
        printf("%-14s %ld mismatches (300k random); brushed DC motor, %.1f pulses each way: counted %d forward, %d reverse "
               "(%d inserted), worst running error %.2f pulses\n", "ripcnt", bad, ph, cnt[0], cnt[1], c.nins, maxerr);
        if (bad || fabs(err[0]) > 1.01 || fabs(err[1]) > 1.01 || maxerr > 1.6)
            fail = 1;
    }
    /* apf: random inputs against the definition; then a balanced 50 Hz
     * grid (|v| 0.5) at 10 kHz and a load drawing 0.3 at 30 degrees lag
     * plus a 5th (0.06, negative sequence) and a 7th (0.07, positive)
     * harmonic; sh 9. Over 10 cycles after 0.5 s: grid current THD and
     * displacement before / after, amplitude against p / |v|; then pdc
     * 0.02 must add 0.04 to the grid current amplitude. */
    {
        long bad = 0;
        uint32_t s = 5150;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_apf_t c = {(frac32)((uint32_t)PLCG() << 16 | (uint32_t)PLCG()), (int16_t)(PLCG() & 15), (frac16)PLCG(), 0, 0, 0};
            for (int n = 0; n < 100; n++) {
                frac16 x[4];
                for (int k = 0; k < 4; k++)
                    x[k] = (frac16)PLCG();
                if (r & 1)
                    x[0] >>= PLCG() & 15, x[1] >>= PLCG() & 15;
                if ((r & 7) == 2)
                    x[0] = x[1] = x[2] = x[3] = -32768;
                double va = x[0], vb = x[1], ia = x[2], ib = x[3];
                double p = floor(fmin(2147483647.0, fmax(-2147483648.0, 2 * (va * ia + vb * ib))) / 65536);
                double q = floor(fmin(2147483647.0, fmax(-2147483648.0, 2 * (vb * ia - va * ib))) / 65536);
                double pb = c.pbar + floor((p * 65536 - c.pbar) / ldexp(1, c.sh));
                double pc = fmin(32767, fmax(-32768, c.pdc - p + floor(pb / 65536))), qc = fmin(32767, -q);
                double d = floor(fmin(2147483647.0, 2 * (va * va + vb * vb)) / 65536);
                double ic[2];
                for (int k = 0; k < 2; k++) {
                    double nn = k ? vb * pc - va * qc : va * pc + vb * qc, m = fabs(nn);
                    double qq = nn == 0 ? 0 : d < 2 || m >= d * 32768 ? 32768 : floor(m / d);
                    ic[k] = nn < 0 ? -qq : fmin(qq, 32767);
                }
                mc_2ph_t o;
                mc_apf(&c, x, &o);
                bad += c.p != p || c.q != q || c.pbar != pb || c.d != d || o.alpha != ic[0] || o.beta != ic[1];
            }
        }
#undef PLCG
        mc_apf_t c = {0, 9, 0, 0, 0, 0};
        double re[2][41], im[2][41], amp[2] = {0, 0}, thd[2], ph[2], a2 = 0;
        for (int stage = 0; stage < 2; stage++) {
            memset(re, 0, sizeof re), memset(im, 0, sizeof im);
            c.pdc = stage ? FRAC16(0.02) : 0;
            for (int n = 0; n < 8000; n++) {
                double th = 2 * M_PI * 50 * n / 10000, f30 = M_PI / 6;
                double va = 0.5 * cos(th), vb = 0.5 * sin(th);
                double ia = 0.3 * cos(th - f30) + 0.06 * cos(5 * th) + 0.07 * cos(7 * th);
                double ib = 0.3 * sin(th - f30) - 0.06 * sin(5 * th) + 0.07 * sin(7 * th);
                frac16 x[4] = {FRAC16(va), FRAC16(vb), FRAC16(ia), FRAC16(ib)};
                mc_2ph_t o;
                mc_apf(&c, x, &o);
                double is[2] = {ia, ia + o.alpha / 32768.0};
                if (n >= 6000)
                    for (int w = 0; w < 2; w++)
                        for (int h = 1; h <= 40; h++)
                            re[w][h] += is[w] * cos(h * th), im[w][h] += is[w] * sin(h * th);
            }
            for (int w = 0; w < 2; w++) {
                double hs = 0;
                for (int h = 2; h <= 40; h++)
                    hs += re[w][h] * re[w][h] + im[w][h] * im[w][h];
                double f = hypot(re[w][1], im[w][1]);
                if (stage)
                    a2 = f / 1000;
                else
                    amp[w] = f / 1000, thd[w] = sqrt(hs) / f, ph[w] = atan2(im[w][1], re[w][1]) * 180 / M_PI;
            }
        }
        printf("%-14s %ld mismatches (300k random); grid current THD %.1f %% -> %.2f %%, displacement %.1f -> %.2f deg, "
               "amplitude %.4f (p / |v| %.4f); pdc 0.02: %.4f\n", "apf", bad, 100 * thd[0], 100 * thd[1], ph[0], ph[1], amp[1],
               0.3 * cos(M_PI / 6), a2);
        if (bad || thd[1] > 0.01 || fabs(ph[1]) > 0.2 || fabs(amp[1] - 0.3 * cos(M_PI / 6)) > 0.002 || fabs(a2 - amp[1] - 0.04) > 0.002)
            fail = 1;
    }
    /* triac: random inputs against the definition; then 50 Hz at
     * 10 kHz, v = 0.9 sin + +-0.02 noise, vh 0.05, tg 5, step 655:
     * soft start to cref 0.8, hold, 0.3, then 0. Checks: one crossing
     * per half cycle, thalf 100 +-1, the ramp length, the gate edge at
     * tfire, no gate at c 0, and the power into a resistive load (the
     * triac conducts from the gate to the next true zero) against
     * 1 - a / pi + sin(2 a) / (2 pi), a from the measured firing point. */
    {
        long bad = 0;
        uint32_t s = 2727;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_triac_t t = {(frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() & 63), (int16_t)PLCG(), (frac16)PLCG(), (frac16)PLCG(),
                            (int16_t)(PLCG() & 3), (int16_t)(PLCG() & 255), (int16_t)PLCG(), (int16_t)PLCG(), 0};
            if (r & 1)
                t.vh &= 0x3ff, t.step &= 0x7ff, t.thalf &= 0xff;
            if ((r & 7) == 3)
                t.cnt = 32766, t.tg = (int16_t)PLCG();
            for (int n = 0; n < 100; n++) {
                frac16 v = (frac16)((r & 2) ? PLCG() : (PLCG() & 0x7ff) - 1024);
                int cnt = t.cnt < 32767 ? t.cnt + 1 : 32767, sg = t.sgn, th = t.thalf, c = t.c, tf = t.tfire;
                if (sg ? v < -t.vh : v > t.vh) {
                    sg = !sg, th = cnt, cnt = 0;
                    double d = fmax(-(double)t.step, fmin((double)t.step, (double)t.cref - c));
                    c = (int)fmin(32767, fmax(-32768, c + d));
                    tf = (int)floor(fmin(2147483647.0, fmax(-2147483648.0, 2.0 * th * (32767 - c))) / 65536);
                }
                int g = cnt >= tf && cnt < tf + t.tg && th > tf + t.tg;
                int y = mc_triac(&t, v);
                bad += y != g || t.g != g || t.sgn != sg || t.cnt != cnt || t.thalf != th || t.c != c || t.tfire != tf;
            }
        }
        mc_triac_t t = {FRAC16(0.05), 5, 655, FRAC16(0.8), 0, 0, 0, 0, 0, 0};
        int nf = 0, zc = 0, ramp = -1, half = 0, thmin = 1000, thmax = 0, edgeok = 1, gate0 = 0, on = 0, gprev = 0;
        double e = 0, efull = 0, frac = 0, fexp = 0, off = 0;
        for (int n = 0; n < 20000; n++) {
            double ph = 2 * M_PI * 50 * n / 10000, vt = 0.9 * sin(ph);
            if (n == 8000)
                t.cref = FRAC16(0.3);
            if (n == 15000)
                t.cref = 0;
            int sg = t.sgn;
            double vn = vt + 0.02 * (PLCG() / 32768.0 - 1);
            int g = mc_triac(&t, FRAC16(vn));
            if (t.sgn != sg) {
                zc++, half++;
                if (n > 200)
                    thmin = t.thalf < thmin ? t.thalf : thmin, thmax = t.thalf > thmax ? t.thalf : thmax;
                if (ramp < 0 && t.c == t.cref)
                    ramp = half;
            }
            if (g && !gprev && t.cnt != t.tfire)
                edgeok = 0;
            if (g && !gprev && n >= 12000 && n < 14000)
                off += n % 100, nf++;
            gprev = g;
            if (n >= 18000 && g)
                gate0 = 1;
            /* resistive load: conducts from the gate to the true zero */
            if (n % 100 == 0)
                on = 0;
            if (g)
                on = 1;
            if (n >= 12000 && n < 14000)
                e += on * vt * vt, efull += vt * vt;
        }
        /* firing point at c 0.3: tfire 70 after the detected crossing,
         * which lags the true zero by asin(0.05 / 0.9) (1.8 samples) plus
         * the sampling; the sum counts the gate sample whole (- 0.5) */
        off /= nf;
        double a = M_PI * (off - 0.5) / 100;
        frac = e / efull, fexp = 1 - a / M_PI + sin(2 * a) / (2 * M_PI);
#undef PLCG
        printf("%-14s %ld mismatches (300k random); 50 Hz with noise: %d crossings in 200 half cycles, thalf %d..%d, soft start "
               "to 0.8 in %d half cycles, gate edges at tfire %s, fired %.2f samples after the zero at c 0.3 (tfire 70), power %.3f (expected %.3f), gate at c 0 %s\n", "triac",
               bad, zc, thmin, thmax, ramp, edgeok ? "ok" : "WRONG", off, frac, fexp, gate0 ? "YES" : "none");
        if (bad || zc != 200 || thmin < 99 || thmax > 101 || ramp != 41 || !edgeok || gate0 || off < 71.5 || off > 73.5 || fabs(frac - fexp) > 0.005)
            fail = 1;
    }
    /* cellbal: random inputs against the definition; then a 12-cell
     * pack at rest, v = (3.0 + 1.2 soc) / 5, SOCs spread over 10 %,
     * bleeding 0.02 % SOC per call, thon 10 mV, thoff 3 mV, nmax 4:
     * the spread must fall below thon + one bleed step, never two
     * adjacent cells or more than nmax at once; with the lowest cell
     * under vlow nothing bleeds. */
    {
        long bad = 0;
        uint32_t s = 7696;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_cellbal_t c = {(frac16)(PLCG() & 0x3ff), (frac16)(PLCG() & 0x1ff), (frac16)PLCG(), (int16_t)(PLCG() % 16 + 1),
                              (int16_t)(PLCG() % 10 - 1), (uint16_t)PLCG(), 0, 0};
            if (r & 1)
                c.vlow = (frac16)(PLCG() & 0x0fff);
            if ((r & 7) == 3)
                c.thon = (frac16)PLCG(), c.thoff = (frac16)PLCG();
            for (int n = 0; n < 100; n++) {
                frac16 v[16];
                int base = PLCG() & 0x3fff;
                for (int k = 0; k < 16; k++)
                    v[k] = (frac16)((r & 2) ? PLCG() : base + (PLCG() & 0x7ff));
                int vmin = v[0];
                for (int k = 1; k < c.n; k++)
                    vmin = v[k] < vmin ? v[k] : vmin;
                int want[16], m = 0, ns = 0;
                for (int k = 0; k < c.n; k++)
                    want[k] = vmin >= c.vlow && v[k] - vmin > ((c.mask >> k & 1) ? c.thoff : c.thon);
                for (;;) {
                    int b = -1;
                    for (int k = 0; k < c.n; k++)
                        if (want[k] && (b < 0 || v[k] > v[b]))
                            b = k;
                    if (b < 0 || ns >= c.nmax)
                        break;
                    m |= 1 << b, ns++;
                    for (int k = b - 1; k <= b + 1; k++)
                        if (k >= 0 && k < 16)
                            want[k] = 0;
                }
                uint16_t y = mc_cellbal(&c, v);
                bad += y != m || c.mask != m || c.nsel != ns || c.vmin != vmin;
            }
        }
#undef PLCG
        mc_cellbal_t c = {FRAC16(0.002), FRAC16(0.0006), FRAC16(3.2 / 5), 12, 4, 0, 0, 0};
        double soc[12];
        uint32_t q = 99;
        for (int k = 0; k < 12; k++)
            q = q * 1103515245u + 12345u, soc[k] = 0.5 + 0.1 * (q >> 16) / 65536.0;
        int calls = -1, maxsel = 0, adj = 0, low = 0;
        double spread = 0;
        for (int n = 0; n < 2000; n++) {
            frac16 v[12];
            for (int k = 0; k < 12; k++)
                v[k] = FRAC16((3.0 + 1.2 * soc[k]) / 5);
            uint16_t m = mc_cellbal(&c, v);
            maxsel = c.nsel > maxsel ? c.nsel : maxsel;
            adj |= (m & (m << 1)) != 0;
            for (int k = 0; k < 12; k++)
                if (m >> k & 1)
                    soc[k] -= 0.0002;
            double mx = 0, mn = 1;
            for (int k = 0; k < 12; k++)
                mx = fmax(mx, soc[k]), mn = fmin(mn, soc[k]);
            spread = (mx - mn) * 1.2;           /* volts */
            if (calls < 0 && !m)
                calls = n;
        }
        frac16 vl[12];
        for (int k = 0; k < 12; k++)
            vl[k] = FRAC16(3.5 / 5);
        vl[5] = FRAC16(3.1 / 5);
        vl[2] = FRAC16(3.6 / 5);
        low = mc_cellbal(&c, vl);
        printf("%-14s %ld mismatches (300k random); 12 cells, 10 %% SOC spread: balanced after %d calls, spread %.1f mV, at most %d "
               "cells at once, adjacent pair %s; a cell under vlow: mask %d\n", "cellbal", bad, calls, 1000 * spread, maxsel,
               adj ? "SEEN" : "never", low);
        if (bad || calls < 0 || spread > 0.010 + 0.0002 * 1.2 + 0.0002 || maxsel > 4 || adj || low)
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
            mc_hcc_t c = {(frac16)(PLCG() & 0x7fff), (frac16)lo, (frac16)hi, (frac16)PLCG(), (int16_t)(PLCG() % 40 + 1),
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
                int y = mc_hcc(&c, ir, i);
                bad += y != st || c.s != st || c.cnt != cnt || c.hb != hb || c.n != nn;
            }
        }
#undef PLCG
        double fsw[6], band[6], rip[6];
        for (int pl = 0; pl < 6; pl++) {
            double a = pl % 3 == 1 ? 0.005 : pl % 3 == 2 ? 0.015 : 0.01, i = 0, emax = 0;
            mc_hcc_t c = {FRAC16(0.02), FRAC16(0.002), FRAC16(0.2), pl < 3 ? 32767 : 0, 4000, 200, 0, 0, 0};
            int on = 0;
            for (int n = 0; n < 200000; n++) {
                double t = n / 200000.0, ir = 0.3 * sin(2 * M_PI * 50 * t), bemf = 0.4 * sin(2 * M_PI * 50 * t + 0.2);
                int prev = c.s, sw = mc_hcc(&c, FRAC16(ir), FRAC16(i));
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
    /* vshift: random inputs against the definition; then mc_zcd on a
     * 50 Hz grid at 10 kHz (0.8 amplitude, +-0.01 noise) feeding the
     * relay, thr 8 degrees, sh 3, narm 8: no trip at 50 Hz or on a
     * 1 Hz/s ramp (RoCoF), no trip on a 4 degree jump, a trip on a 12
     * degree jump; the shift seen for 4 and 12 degrees. */
    {
        long bad = 0;
        uint32_t s = 4105;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_vshift_t c = {(frac32)((uint32_t)(PLCG() & 0x7fff) << 16 | (uint32_t)PLCG()), (int16_t)(PLCG() & 15),
                             (frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() & 15), (int16_t)(PLCG() % 4), 0, (int16_t)(PLCG() & 1)};
            if ((r & 7) == 3)
                c.cnt = 32766;
            if ((r & 7) == 5)
                c.pref = (frac32)PLCG();
            for (int n = 0; n < 100; n++) {
                int p = (r & 2) ? (int16_t)PLCG() : (int)(c.pref >> 16) + (PLCG() & 0x3ff) - 512;
                if ((n & 31) == 7)
                    p = (n & 32) ? 32767 : 0;
                p = (int16_t)p;
                double pref = c.pref, dth = c.dth;
                int cnt = c.cnt, trip = c.trip;
                if (p <= 0 || p >= 32767)
                    cnt = 0, dth = 0;
                else if (!cnt)
                    pref = p * 65536.0, cnt = 1, dth = 0;
                else {
                    double pr = floor(pref / 65536), d = (p - pr) * 65536, m = fabs(d);
                    double q = m == 0 ? 0 : pr < 2 || m >= pr * 32768 ? 32768 : floor(m / pr);
                    dth = d < 0 ? -q : fmin(q, 32767);
                    if (cnt >= c.narm && fabs(dth) > c.thr)
                        trip = 1;
                    cnt = cnt < 32767 ? cnt + 1 : 32767;
                    pref += floor((p * 65536.0 - pref) / ldexp(1, c.sh));
                }
                int y = mc_vshift(&c, (int16_t)p);
                bad += y != trip || c.trip != trip || c.cnt != cnt || c.dth != dth || c.pref != pref;
            }
        }
#undef PLCG
        const char *nm[4] = {"50 Hz", "1 Hz/s", "4 deg", "12 deg"};
        int trips[4];
        double worst[4];
        uint32_t q = 7;
        for (int sc = 0; sc < 4; sc++) {
            mc_zcd_t z = {0, FRAC16(0.03), 0, 0, 32767, 0, 0, 0};
            mc_vshift_t c = {0, 3, FRAC16(8.0 / 180), 8, 0, 0, 0};
            double ph = 0, w = 0;
            int tr = 0;
            for (int n = 0; n < 30000; n++) {
                double t = n / 10000.0, f = sc == 1 && t > 1 ? 50 + (t - 1) : 50;
                ph += 2 * M_PI * f / 10000;
                if (n == 20003 && sc >= 2)
                    ph += (sc == 2 ? 4 : 12) * M_PI / 180;
                q = q * 1103515245u + 12345u;
                double x = 0.8 * sin(ph) + 0.01 * ((int)(q >> 16) / 32768.0 - 1);
                if (mc_zcd(&z, FRAC16(x))) {
                    tr = mc_vshift(&c, z.period);
                    if (c.cnt > 8)
                        w = fmax(w, abs(c.dth) * 180 / 32768.0);
                }
            }
            trips[sc] = tr, worst[sc] = w;
        }
        printf("%-14s %ld mismatches (300k random); thr 8 deg, largest shift seen / trip: ", "vshift", bad);
        for (int sc = 0; sc < 4; sc++)
            printf("%s %.2f deg %s%s", nm[sc], worst[sc], trips[sc] ? "TRIP" : "no trip", sc < 3 ? ", " : "\n");
        if (bad || trips[0] || trips[1] || trips[2] || !trips[3] || fabs(worst[2] - 4) > 0.6 || fabs(worst[3] - 12) > 0.6)
            fail = 1;
    }
    /* vsd6: random inputs against the definition (exact coefficients);
     * then six-phase currents of amplitude 0.6 (two windings 30 degrees
     * apart) with harmonics h = 1, 5, 7, 11: where each one lands
     * (largest amplitude in alpha-beta, x-y, z); then forward and
     * inverse: the phases back within a few LSB. */
    {
        long bad = 0;
        static const double cf[6][6] = {{10923, -5461, -5461, 9459, -9459, 0}, {0, 9459, -9459, 5461, 5461, -10923},
                                        {10923, -5461, -5461, -9459, 9459, 0}, {0, -9459, 9459, 5461, 5461, -10923},
                                        {10923, 10923, 10923, 0, 0, 0},       {0, 0, 0, 10923, 10923, 10923}};
        static const double ci[6][6] = {{32768, 0, 32768, 0, 32768, 0},          {-16384, 28378, -16384, -28378, 32768, 0},
                                        {-16384, -28378, -16384, 28378, 32768, 0}, {28378, 16384, -28378, 16384, 0, 32768},
                                        {-28378, 16384, 28378, 16384, 0, 32768},   {0, -32768, 0, -32768, 0, 32768}};
        uint32_t s = 6006;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 300000; r++) {
            frac16 in[6], o1[6], o2[6];
            for (int k = 0; k < 6; k++)
                in[k] = (frac16)((r & 1) ? PLCG() : (int16_t)PLCG() >> 2);
            if (r % 1000 == 7)
                for (int k = 0; k < 6; k++)
                    in[k] = (k & 1) ? 32767 : -32768;
            mc_vsd6(in, o1);
            mc_vsd6_inv(in, o2);
            for (int o = 0; o < 6; o++) {
                double a = 0, b = 0;
                for (int k = 0; k < 6; k++)
                    a += cf[o][k] * in[k], b += ci[o][k] * in[k];
                a = floor(fmin(2147483647.0, fmax(-2147483648.0, 2 * a)) / 65536);
                b = floor(fmin(2147483647.0, fmax(-2147483648.0, 2 * b)) / 65536);
                bad += o1[o] != a || o2[o] != b;
            }
        }
#undef PLCG
        static const int hs[4] = {1, 5, 7, 11};
        static const double sh[6] = {0, -120, 120, -30, -150, 90};
        double ab[4], xy[4], zz[4], rt = 0;
        for (int hi = 0; hi < 4; hi++) {
            ab[hi] = xy[hi] = zz[hi] = 0;
            for (int n = 0; n < 360; n++) {
                frac16 in[6], o[6], back[6];
                for (int k = 0; k < 6; k++)
                    in[k] = FRAC16(0.6 * cos(hs[hi] * (n + sh[k]) * M_PI / 180));
                mc_vsd6(in, o);
                ab[hi] = fmax(ab[hi], hypot(o[0], o[1]) / 32768);
                xy[hi] = fmax(xy[hi], hypot(o[2], o[3]) / 32768);
                zz[hi] = fmax(zz[hi], fmax(abs(o[4]), abs(o[5])) / 32768);
                mc_vsd6_inv(o, back);
                for (int k = 0; k < 6; k++)
                    rt = fmax(rt, abs(back[k] - in[k]));
            }
        }
        printf("%-14s %ld mismatches (300k random, both ways); amplitude 0.6 in alpha-beta / x-y / z: h1 %.4f / %.4f / %.4f, "
               "h5 %.4f / %.4f / %.4f, h7 %.4f / %.4f / %.4f, h11 %.4f / %.4f / %.4f; round trip within %.0f LSB\n", "vsd6", bad,
               ab[0], xy[0], zz[0], ab[1], xy[1], zz[1], ab[2], xy[2], zz[2], ab[3], xy[3], zz[3], rt);
        if (bad || fabs(ab[0] - 0.6) > 0.001 || xy[0] > 0.001 || fabs(xy[1] - 0.6) > 0.001 || ab[1] > 0.001 ||
            fabs(xy[2] - 0.6) > 0.001 || fabs(ab[3] - 0.6) > 0.001 || xy[3] > 0.001 || zz[0] > 0.001 || rt > 4)
            fail = 1;
    }
    /* egear: random inputs against the definition (64-bit floor
     * division); then a master moving back and forth (up to +-3000
     * counts per call, its 16-bit counter wrapping) for 2 million calls
     * with ratios 3/7, -1000/333, 32767/1 and 1/32767: the slave must
     * equal floor(master total * num / den) after every call. */
    {
        long bad = 0, drift = 0;
        uint32_t s = 2718;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_egear_t c = {(int16_t)PLCG(), (int16_t)(PLCG() % 32767 + 1), (uint16_t)PLCG(), 0, (int32_t)((uint32_t)PLCG() << 16 | PLCG())};
            if (r & 1)
                c.den = (int16_t)(PLCG() % 9 + 1);
            if ((r & 7) == 3)
                c.num = (r & 8) ? -32768 : 32767;
            c.rem = (int16_t)(PLCG() % c.den);
            for (int n = 0; n < 100; n++) {
                uint16_t m = (uint16_t)((r & 2) ? PLCG() : c.last + PLCG() % 201 - 100);
                int16_t dm = (int16_t)(uint16_t)(m - c.last);
                int64_t t = (int64_t)dm * c.num + c.rem, q = t >= 0 ? t / c.den : -((-t + c.den - 1) / c.den);
                int32_t pos = (int32_t)((uint32_t)c.pos + (uint32_t)q);
                int rem = (int)(t - q * c.den);
                int y = mc_egear(&c, m);
                bad += y != (int16_t)pos || c.pos != pos || c.rem != rem || c.last != m;
            }
        }
        static const int16_t rn[4] = {3, -1000, 32767, 1}, rd[4] = {7, 333, 1, 32767};
        for (int k = 0; k < 4; k++) {
            mc_egear_t c = {rn[k], rd[k], 0, 0, 0};
            int64_t tot = 0;
            int v = 0;
            uint16_t m = 0;
            for (int n = 0; n < 2000000; n++) {
                if (n % 5000 == 0)
                    v = PLCG() % 6001 - 3000;
                m = (uint16_t)(m + v), tot += v;
                mc_egear(&c, m);
                int64_t x = tot * rn[k], want = x >= 0 ? x / rd[k] : -((-x + rd[k] - 1) / rd[k]);
                drift += c.pos != (int32_t)(uint32_t)(uint64_t)want;
            }
        }
#undef PLCG
        printf("%-14s %ld mismatches (300k random); master back and forth for 2M calls at 3/7, -1000/333, 32767/1, 1/32767: "
               "%ld calls where the slave is off floor(total num / den)\n", "egear", bad, drift);
        if (bad || drift)
            fail = 1;
    }
    /* blash: random inputs against the definition; then a servo axis at
     * 10 kHz commanded 0.3 sin(2 pi t) with a 0.02 play between motor
     * and load (the motor follows its reference exactly, the load only
     * when pushed): load position error with and without compensation
     * (b 0.01, rate 30 LSB per call, vdb 0), RMS and worst over 3 s. */
    {
        long bad = 0;
        uint32_t s = 1213;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_blash_t c = {(frac16)PLCG(), (frac16)(PLCG() & ((r & 1) ? 0x7fff : 0xff)), (frac16)(PLCG() & 0x7ff),
                            (int16_t)(PLCG() % 5 - 2), (frac16)PLCG()};
            for (int n = 0; n < 100; n++) {
                frac16 v = (frac16)((r & 2) ? PLCG() : (PLCG() & 0xfff) - 2048);
                int dir = v > c.vdb ? 1 : v < -c.vdb ? -1 : c.dir;
                double tgt = dir > 0 ? c.b : dir < 0 ? -c.b : 0, d = fmax(-c.rate, fmin(c.rate, tgt - c.off));
                double off = fmax(-32768, fmin(32767, c.off + d));
                int y = mc_blash(&c, v);
                bad += y != off || c.off != off || c.dir != dir;
            }
        }
#undef PLCG
        double rms[2], mx[2];
        for (int comp = 0; comp < 2; comp++) {
            mc_blash_t c = {FRAC16(0.01), 30, 0, 0, 0};
            frac16 prev = 0;
            double pl = -0.01, se = 0, me = 0;
            int ns = 0;
            for (int n = 0; n < 40000; n++) {
                frac16 pc = FRAC16(0.3 * sin(2 * M_PI * n / 10000));
                frac16 off = mc_blash(&c, (frac16)(pc - prev));
                prev = pc;
                double pm = (pc + (comp ? off : 0)) / 32768.0;
                if (pm - pl > 0.01)
                    pl = pm - 0.01;
                if (pm - pl < -0.01)
                    pl = pm + 0.01;
                if (n >= 10000) {
                    double e = pl - pc / 32768.0;
                    se += e * e, ns++, me = fmax(me, fabs(e));
                }
            }
            rms[comp] = sqrt(se / ns), mx[comp] = me;
        }
        printf("%-14s %ld mismatches (300k random); 0.02 play, 0.3 sin(2 pi t): load error RMS %.5f worst %.5f without, "
               "RMS %.5f worst %.5f with compensation\n", "blash", bad, rms[0], mx[0], rms[1], mx[1]);
        if (bad || rms[1] > 0.2 * rms[0] || mx[1] > 0.0105)
            fail = 1;
    }
    /* lmc: random inputs against the definition; then an induction
     * motor at 1 kHz calls with input power 0.2 + 0.05 phi^2 +
     * 0.02 (T / phi)^2 (+-0.002 noise), the flux following its reference
     * with a 50-sample lag: torque 0.1 for 30 s, then 0.3 for 30 s.
     * step 0.01, flux 0.2 .. 0.8, windows of 400 calls (200 settling),
     * tqthr 0.05. Mean flux over the last 10 s of each load against the
     * optimum (b T^2 / a)^(1/4), and the power saved against full flux. */
    {
        long bad = 0;
        uint32_t s = 1292;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            int lo = PLCG() & 0x7fff, hi = PLCG() & 0x7fff;
            if (lo > hi) {
                int t = lo;
                lo = hi, hi = t;
            }
            mc_lmc_t c = {(int32_t)((uint32_t)PLCG() << 16 | PLCG()), (int32_t)((uint32_t)PLCG() << 16 | PLCG()), (frac16)(PLCG() & 0xfff),
                          (frac16)lo, (frac16)hi, (frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() % 8 + 1), (int16_t)(PLCG() % 6), 0,
                          (frac16)PLCG(), (frac16)PLCG(), (int16_t)((PLCG() & 1) ? 1 : -1), (int16_t)(PLCG() & 1)};
            if (r & 1)
                c.tqthr = (frac16)(PLCG() & 0xff);
            c.cnt = (int16_t)(PLCG() % c.nwin);
            for (int n = 0; n < 100; n++) {
                frac16 pw = (frac16)PLCG(), tq = (frac16)((r & 2) ? PLCG() : c.tq0 + (PLCG() & 0x1ff) - 256);
                double pacc = c.pacc, pprev = c.pprev, flux = c.flux, tq0 = c.tq0;
                int cnt = c.cnt, dir = c.dir, have = c.have;
                if (fabs((double)tq - c.tq0) > c.tqthr)
                    tq0 = tq, flux = c.fmax, cnt = 0, pacc = 0, have = 0, dir = -1;
                else {
                    if (cnt >= c.nskip)
                        pacc = (int32_t)(uint32_t)((int64_t)c.pacc + pw);
                    if (++cnt >= c.nwin) {
                        if (have && pacc > pprev)
                            dir = -dir;
                        pprev = pacc, have = 1;
                        flux = fmax(c.fmin, fmin(c.fmax, flux + (dir > 0 ? c.step : -c.step)));
                        pacc = 0, cnt = 0;
                    }
                }
                int y = mc_lmc(&c, pw, tq);
                bad += y != flux || c.flux != flux || c.pacc != pacc || c.pprev != pprev || c.cnt != cnt || c.dir != dir ||
                       c.have != have || c.tq0 != tq0;
            }
        }
#undef PLCG
        mc_lmc_t c = {0, 0, FRAC16(0.01), FRAC16(0.2), FRAC16(0.8), FRAC16(0.05), 400, 200, 0, FRAC16(0.8), 0, -1, 0};
        double phi = 0.8, fm[2] = {0, 0}, pm[2] = {0, 0};
        int nm[2] = {0, 0}, reset = 0;
        uint32_t q = 3;
        for (int n = 0; n < 60000; n++) {
            double T = n < 30000 ? 0.1 : 0.3;
            q = q * 1103515245u + 12345u;
            double pw = 0.2 + 0.05 * phi * phi + 0.02 * (T / phi) * (T / phi) + 0.002 * ((int)(q >> 16) / 32768.0 - 1);
            frac16 f = mc_lmc(&c, FRAC16(pw), FRAC16(T));
            if (n == 30000)
                reset = f == FRAC16(0.8);
            phi += (f / 32768.0 - phi) / 50;
            int k = n < 30000 ? 0 : 1;
            if (n % 30000 >= 20000)
                fm[k] += phi, pm[k] += 0.05 * phi * phi + 0.02 * (T / phi) * (T / phi), nm[k]++;
        }
        double opt[2], lossopt[2], lossfull[2];
        for (int k = 0; k < 2; k++) {
            double T = k ? 0.3 : 0.1;
            fm[k] /= nm[k], pm[k] /= nm[k];
            opt[k] = pow(0.02 * T * T / 0.05, 0.25);
            lossopt[k] = 0.05 * opt[k] * opt[k] + 0.02 * T * T / (opt[k] * opt[k]);
            lossfull[k] = 0.05 * 0.64 + 0.02 * T * T / 0.64;
        }
        printf("%-14s %ld mismatches (300k random); induction motor search: T 0.1 flux %.3f (optimum %.3f), losses %.4f "
               "(optimum %.4f, full flux %.4f); T 0.3 flux %.3f (optimum %.3f), losses %.4f (%.4f, %.4f); load step resets "
               "to full flux %s\n", "lmc", bad, fm[0], opt[0], pm[0], lossopt[0], lossfull[0], fm[1], opt[1], pm[1], lossopt[1],
               lossfull[1], reset ? "yes" : "NO");
        if (bad || !reset || fabs(fm[0] - opt[0]) > 0.03 || fabs(fm[1] - opt[1]) > 0.03 || pm[0] > 1.02 * lossopt[0] ||
            pm[1] > 1.02 * lossopt[1])
            fail = 1;
    }
    /* coil: random inputs against the definition (with mc_div); then a
     * 12 V contactor coil (1 = 24 V, L / R 20 ms) at 10 kHz: pull-in 12 V
     * for 100 ms, hold 4.2 V, the supply ramping 9 -> 16 V while
     * holding, then a dip to 5 V for 20 ms. Hold current spread over the
     * ramp (and what a fixed duty would give), coil power held / pulled,
     * and the pull-in again after the dip. */
    {
        long bad = 0;
        uint32_t s = 1100;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_coil_t c = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (int16_t)(PLCG() % 40), (int16_t)(PLCG() % 4),
                           (int16_t)(PLCG() % 50)};
            if ((r & 7) == 3)
                c.cnt = 32767;
            for (int n = 0; n < 100; n++) {
                int16_t cmd = (int16_t)((n & 31) == 31 ? 0 : (r & 2) ? PLCG() : 1);
                frac16 vs = (frac16)((r & 1) ? PLCG() : 8000 + (PLCG() & 0x3fff));
                int st = c.st, cnt = c.cnt;
                frac16 y;
                if (!cmd)
                    st = 0, cnt = 0, y = 0;
                else if (vs < c.vdip)
                    st = 1, cnt = 0, y = mc_div(c.vpull, vs);
                else if (st == 2)
                    y = mc_div(c.vhold, vs);
                else {
                    st = 1, cnt = cnt < 32767 ? cnt + 1 : 32767;
                    if (cnt >= c.tpull)
                        st = 2;
                    y = mc_div(c.vpull, vs);
                }
                frac16 got = mc_coil(&c, cmd, vs);
                bad += got != y || c.st != st || c.cnt != cnt;
            }
        }
#undef PLCG
        mc_coil_t c = {FRAC16(12.0 / 24), FRAC16(4.2 / 24), FRAC16(7.0 / 24), 1000, 0, 0};
        double i = 0, ipull = 0, imin = 9, imax = 0, pdip = 0;
        int repull = 0;
        for (int n = 0; n < 30000; n++) {
            double v = n < 3000 ? 13.5 : n < 23000 ? 9 + 7 * (n - 3000) / 20000.0 : n < 25000 ? 13.5 : n < 25200 ? 5 : 13.5;
            frac16 d = mc_coil(&c, 1, FRAC16(v / 24));
            i += (d / 32768.0 * v / 12 - i) / 200;      /* 1 = the rated (12 V) current */
            if (n == 999)
                ipull = i;
            if (n >= 5000 && n < 23000)
                imin = fmin(imin, i), imax = fmax(imax, i);
            if (n >= 25200 && c.st == 1)
                repull = 1;
            if (n == 25200 + 998)
                pdip = i;
        }
        printf("%-14s %ld mismatches (300k random); 12 V coil: %.2f of rated current at the end of pull-in, hold %.3f .. %.3f over "
               "a 9 -> 16 V supply (a fixed duty: %.3f .. %.3f), coil power held %.1f %% of pulled; after a 5 V dip pulls in "
               "again %s (%.2f after 100 ms)\n", "coil", bad, ipull, imin, imax, 4.2 / 12 * 9 / 13.5, 4.2 / 12 * 16 / 13.5,
               100 * imax * imax, repull ? "yes" : "NO", pdip);
        if (bad || ipull < 0.98 || imax - imin > 0.01 || !repull || pdip < 0.98)
            fail = 1;
    }
    /* vfcomp: random inputs against the definition; then an induction
     * motor in its linear region at 1 kHz calls: torque 20 slip, active
     * current = torque, magnetising current 0.3, inertia 0.2. (a) fref
     * 0.5, load 0 -> 0.3: speed droop with ks 0 and with ks 0.05; (b) fref
     * ramped 0 -> 0.5 in 0.1 s, no load: peak current without and with
     * the current limit 0.6 (ki 2000; 4000 already rings, 8000 is
     * unstable with the slip gain of 20), and the time to reach 0.49. */
    {
        long bad = 0;
        uint32_t s = 5060;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_vfcomp_t c = {(frac32)((uint32_t)PLCG() << 16 | PLCG()), (frac32)((uint32_t)(PLCG() & 0x7fff) << 16 | PLCG()),
                             (int16_t)(PLCG() & 15), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), 0};
            for (int n = 0; n < 100; n++) {
                frac16 fr = (frac16)(PLCG() & 0x7fff), ia_ = (frac16)PLCG(), im = (frac16)PLCG();
                double ilf = c.ilf + floor(((double)ia_ * 65536 - c.ilf) / ldexp(1, c.sh)), ia = floor(ilf / 65536);
                double e = fmin(32767, fmax(-32768, (double)im - c.ilim));
                double fred = fmin(2147483647.0, fmax(0, c.fred + 2.0 * c.ki * e));
                double f = floor(fmin(2147483647.0, fmax(0, fr * 65536.0 + 2.0 * c.ks * ia - fred)) / 65536);
                double dv = floor(fmin(2147483647.0, 2.0 * c.kir * ia) / 65536);
                int y = mc_vfcomp(&c, fr, ia_, im);
                bad += y != f || c.ilf != ilf || c.fred != fred || c.dv != dv;
            }
        }
#undef PLCG
        double droop[2], peak[2], tup[2], dvl = 0;
        for (int k = 0; k < 4; k++) {
            mc_vfcomp_t c = {0, 0, 4, k == 1 ? FRAC16(0.05) : 0, FRAC16(0.1), k == 3 ? FRAC16(0.6) : 32767, 2000, 0};
            double wr = 0, pk = 0, t49 = -1, ia = 0, im = 0.3;
            for (int n = 0; n < 3000; n++) {
                double fref = k < 2 ? 0.5 : fmin(0.5, n * 0.005), TL = k < 2 && n >= 1500 ? 0.3 : 0;
                /* the currents measured last call set this call's frequency */
                frac16 f = mc_vfcomp(&c, FRAC16(fref), FRAC16(ia), FRAC16(fmin(im, 0.99)));
                double T = 20 * (f / 32768.0 - wr);
                ia = T, im = hypot(0.3, T);
                wr += (T - TL) / 0.2 / 1000, pk = fmax(pk, im);
                if (t49 < 0 && wr >= 0.49)
                    t49 = n;
            }
            if (k < 2)
                droop[k] = 0.5 - wr, dvl = c.dv / 32768.0;
            else
                peak[k - 2] = pk, tup[k - 2] = t49;
        }
        printf("%-14s %ld mismatches (300k random); load 0.3 at 0.5: speed droop %.4f without, %.4f with slip compensation "
               "(IR boost %.3f); 0 -> 0.5 in 0.1 s: peak current %.2f without, %.2f with the 0.6 limit (0.49 reached after "
               "%.0f / %.0f ms)\n", "vfcomp", bad, droop[0], droop[1], dvl, peak[0], peak[1], tup[0], tup[1]);
        if (bad || droop[1] > 0.1 * droop[0] || peak[1] > 0.66 || peak[0] < 0.9)
            fail = 1;
    }
    /* keb: random inputs against the definition; then a fan drive at
     * 1 kHz calls: bus 0.8 held by the mains, capacitor 0.05, auxiliary
     * load 0.01, speed loop T = clamp(20 (w - wr), -1, 1), inertia 1,
     * fan load 0.8 wr^2, running at 0.5; the mains drops for 2 s. von
     * 0.7, vset 0.72, voff 0.78, kp 32767, ki 8000 (kp 300 gives only
     * 172 ms). Without buffering the bus
     * reaches the 0.6 undervoltage trip; with it: the time above the
     * trip, the bus range while the speed lasts, the speed left when the
     * mains returns and whether the normal reference comes back. */
    {
        long bad = 0;
        uint32_t s = 6161;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_keb_t c = {(frac32)((uint32_t)(PLCG() & 0x7fff) << 16 | PLCG()), (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff),
                          (frac16)(PLCG() & 0x7fff), (frac16)PLCG(), (frac16)PLCG(), (int16_t)(PLCG() & 1), (frac16)PLCG()};
            for (int n = 0; n < 100; n++) {
                frac16 wr = (frac16)(PLCG() & 0x7fff), v = (frac16)((r & 2) ? PLCG() : c.vset + (PLCG() & 0xfff) - 2048);
                double integ = c.integ, w = c.w;
                int act = c.act, ret = 0;
                if (!act) {
                    if (v >= c.von)
                        w = wr, ret = 1;
                    else
                        act = 1, integ = 0, w = wr;
                } else if (v > c.voff)
                    act = 0, w = wr, ret = 1;
                if (!ret) {
                    double e = fmin(32767, fmax(-32768, (double)c.vset - v));
                    integ = fmin(2147483647.0, fmax(0, integ + 2.0 * c.ki * e));
                    double dw = floor(fmin(2147483647.0, fmax(0, integ + 2.0 * c.kp * e)) / 65536);
                    w = fmax(0, w - dw);
                }
                int y = mc_keb(&c, wr, v);
                bad += y != w || c.w != w || c.act != act || c.integ != integ;
            }
        }
#undef PLCG
        double tup[2], vmin = 1, vmax = 0, wleft = 0;
        int back = 0;
        for (int k = 0; k < 2; k++) {
            mc_keb_t c = {0, FRAC16(0.7), FRAC16(0.78), FRAC16(0.72), 32767, 8000, 0, 0};
            double v = 0.8, wr = 0.5, t1 = -1;
            for (int n = 0; n < 6000; n++) {
                int mains = n < 1000 || n >= 3000;
                frac16 w = k ? mc_keb(&c, FRAC16(0.5), FRAC16(v)) : FRAC16(0.5);
                double T = fmax(-1, fmin(1, 20 * (w / 32768.0 - wr)));
                for (int sub = 0; sub < 10; sub++) {
                    wr += (T - 0.8 * wr * wr) / 1.0 / 10000;
                    if (mains)
                        v = 0.8;
                    else
                        v += (-T * wr - 0.01) / (0.05 * v) / 10000;
                    v = fmin(0.95, fmax(0.3, v));
                }
                if (t1 < 0 && !mains && v < 0.6)
                    t1 = n - 1000;
                if (k && !mains && wr > 0.05)
                    vmin = fmin(vmin, v), vmax = fmax(vmax, v);
                if (k && n == 2999)
                    wleft = wr;
                if (k && n == 5999)
                    back = !c.act && w == FRAC16(0.5) && wr > 0.45;
            }
            tup[k] = t1 < 0 ? 2000 : t1;
        }
        printf("%-14s %ld mismatches (300k random); 2 s mains loss: bus at the 0.6 trip after %.0f ms without, %.0f ms with "
               "buffering (bus %.3f .. %.3f while the speed lasts, speed %.2f at the return, normal reference back %s)\n", "keb",
               bad, tup[0], tup[1], vmin, vmax, wleft, back ? "yes" : "NO");
        if (bad || tup[0] > 200 || tup[1] < 1000 || vmin < 0.65 || !back)
            fail = 1;
    }
    /* dcir: random inputs against the definition (with mc_div); then a
     * Li-ion cell (v / 5 V, i / 10 A) with R0 50 mOhm, an RC branch of
     * 20 mOhm / 10 s, OCV 3.0 + 1.2 soc, sampled at 10 Hz with +-1 mV and
     * +-5 mA noise, current steps between -5 and 5 A every 2 s; R0
     * becomes 80 mOhm at 300 s. dimin 1 A, rmax 0.5, sh 3: the estimate
     * (in mOhm) at 300 s and at 600 s, and the steps it took to settle. */
    {
        long bad = 0;
        uint32_t s = 3707;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_dcir_t c = {(frac32)((uint32_t)PLCG() << 16 | PLCG()), (frac16)(PLCG() & 0x7fff), (frac16)PLCG(), (int16_t)(PLCG() & 15),
                           (frac16)PLCG(), (frac16)PLCG(), (int16_t)(PLCG() & 7)};
            if ((r & 7) == 3)
                c.n = 32767, c.dimin = (frac16)(PLCG() & 0xff);
            for (int n = 0; n < 100; n++) {
                frac16 v = (frac16)((r & 2) ? PLCG() : c.vp + (PLCG() & 0x3ff) - 512), i = (frac16)PLCG();
                double dv = fmin(32767, fmax(-32768, (double)v - c.vp)), di = fmin(32767, fmax(-32768, (double)i - c.ip));
                double rr = c.r;
                int cnt = c.n;
                if (fabs(di) >= c.dimin) {
                    frac16 r1 = mc_div((frac16)dv, (frac16)di);
                    if (r1 >= 0 && r1 <= c.rmax)
                        rr = c.r + floor((r1 * 65536.0 - c.r) / ldexp(1, c.sh)), cnt = cnt < 32767 ? cnt + 1 : 32767;
                }
                int y = mc_dcir(&c, v, i);
                bad += y != floor(rr / 65536) || c.r != rr || c.n != cnt || c.vp != v || c.ip != i;
            }
        }
#undef PLCG
        uint32_t q = 77;
#define NZ() (q = q * 1103515245u + 12345u, (int)(q >> 16) / 32768.0 - 1)
        double soc = 0.5, u1 = 0, cur = 0, est300 = 0, est600 = 0;
        int settle = -1, steps = 0;
        mc_dcir_t c = {0, FRAC16(0.1), FRAC16(0.5), 3, 0, 0, 0};
        for (int n = 0; n < 6000; n++) {
            double t = n / 10.0, R0 = t < 300 ? 0.05 : 0.08;
            if (n % 20 == 0)
                cur = floor(NZ() * 5.5);
            soc += cur * 0.1 / 3600 / 2.5;
            u1 += (cur * 0.02 - u1) * (1 - exp(-0.1 / 10));
            double V = 3.0 + 1.2 * soc + R0 * cur + u1 + 0.001 * NZ(), Im = cur + 0.005 * NZ();
            if (n == 0)
                c.vp = FRAC16(V / 5), c.ip = FRAC16(Im / 10);
            int n0 = c.n;
            double rm = mc_dcir(&c, FRAC16(V / 5), FRAC16(Im / 10)) / 32768.0 * 5 / 10 * 1000;  /* mOhm */
            if (t >= 300 && c.n != n0)
                steps++;
            if (settle < 0 && t >= 300 && fabs(rm - 80) < 4)
                settle = steps;
            if (n == 2999)
                est300 = rm;
            if (n == 5999)
                est600 = rm;
        }
#undef NZ
        printf("%-14s %ld mismatches (300k random); Li-ion cell with 10 Hz samples: %.1f mOhm at 300 s (R0 50), %.1f at 600 s "
               "(R0 80, within 4 after %d steps)\n", "dcir", bad, est300, est600, settle);
        if (bad || fabs(est300 - 50) > 2.5 || fabs(est600 - 80) > 4 || settle < 0 || settle > 30)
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
            mc_pi2_t c = {(frac16)PLCG(), (frac16)PLCG(), (int16_t)(PLCG() & 3), (frac16)hi, (frac16)lo, (frac16)PLCG(),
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
                int got = mc_pi2(&c, rr, y);
                bad += got != u || c.integ != ii;
            }
        }
#undef PLCG
        static const frac16 bw[3] = {32767, FRAC16(0.6), FRAC16(0.3)};
        double os[3], iae[3];
        for (int k = 0; k < 3; k++) {
            mc_pi2_t c = {FRAC16(0.5), FRAC16(0.04), 1, FRAC16(0.95), FRAC16(-0.95), bw[k], 0};
            double y = 0, mx = 0, ia = 0;
            for (int n = 0; n < 3000; n++) {
                double d = n >= 1500 ? 0.2 : 0;
                frac16 u = mc_pi2(&c, FRAC16(0.5), FRAC16(y));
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
    /* epulse: random inputs against the definition; then a meter at
     * 4 kHz on v = 0.8 sin, i = 0.5 sin(th - phi) with +-0.0005 noise on i,
     * p = v i (instantaneous, Q15), eq = 2^28 (about one pulse per 9.4 s at
     * phi = 0), tw 200, pcreep 8: pulses in 600 s against the energy for
     * phi = 0, 60 and 180 degrees, and with no load (i = noise only). */
    {
        long bad = 0;
        uint32_t s = 6205;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            int32_t eq = (int32_t)(((uint32_t)PLCG() << 8) % 2000000 + 1);
            if (r & 1)
                eq = (int32_t)(PLCG() % 70000 + 1);
            mc_epulse_t c = {eq, (int32_t)(((int64_t)PLCG() * 2 - 65536) * eq / 65536), (frac16)(PLCG() & 0x3ff),
                             (int16_t)(PLCG() % 20 + 1), (int16_t)(PLCG() % 20), (int16_t)(PLCG() % 3 - 1)};
            if ((r & 7) == 3)
                c.eq = 2147483647 - 32768, c.acc = c.eq - 5;
            for (int n = 0; n < 100; n++) {
                frac16 pw = (frac16)PLCG();
                int64_t acc = c.acc;
                int cnt = c.cnt, out = c.out;
                if (abs(pw) > c.pcreep)
                    acc += pw;
                if (acc >= c.eq)
                    acc -= c.eq, out = 1, cnt = c.tw;
                else if (acc <= -(int64_t)c.eq)
                    acc += c.eq, out = -1, cnt = c.tw;
                else if (cnt > 0 && --cnt == 0)
                    out = 0;
                int y = mc_epulse(&c, pw);
                bad += y != out || c.acc != acc || c.cnt != cnt || c.out != out;
            }
        }
#undef PLCG
        static const double phs[4] = {0, 60, 180, -1};
        int imp[4], exp_[4], wid_ok = 1;
        double want[4];
        uint32_t q = 5;
        for (int k = 0; k < 4; k++) {
            mc_epulse_t c = {1 << 28, 0, 8, 200, 0, 0};
            double e = 0;
            int prev = 0, run = 0;
            imp[k] = exp_[k] = 0;
            for (long n = 0; n < 2400000; n++) {
                double th = 2 * M_PI * 50 * n / 4000;
                q = q * 1103515245u + 12345u;
                double nz = 0.0005 * ((int)(q >> 16) / 32768.0 - 1);
                double i = k < 3 ? 0.5 * sin(th - phs[k] * M_PI / 180) + nz : nz;
                frac16 v = FRAC16(0.8 * sin(th)), ii = FRAC16(i);
                frac16 pw = (frac16)((2 * (int32_t)v * ii) >> 16);
                e += pw;
                int o = mc_epulse(&c, pw);
                if (o && !prev)
                    imp[k] += o > 0, exp_[k] += o < 0, run = 0;
                if (o)
                    run++;
                if (!o && prev && run != 200)
                    wid_ok = 0;
                prev = o;
            }
            want[k] = e / (1 << 28);
        }
        printf("%-14s %ld mismatches (300k random); 600 s at 4 kHz: phi 0: %d import pulses (energy %.2f), phi 60: %d (%.2f), "
               "phi 180: %d export (%.2f), no load: %d / %d (creep %.2f); widths %s\n", "epulse", bad, imp[0], want[0], imp[1],
               want[1], exp_[2], want[2], imp[3], exp_[3], want[3], wid_ok ? "200" : "WRONG");
        if (bad || fabs(imp[0] - want[0]) > 1 || fabs(imp[1] - want[1]) > 1 || fabs(exp_[2] + want[2]) > 1 || exp_[0] ||
            exp_[1] || imp[2] || imp[3] || exp_[3] || !wid_ok)
            fail = 1;
    }
    /* gscan: random inputs against the definition; then a string of
     * three modules with bypass diodes (Voc 0.62 each, Vt 0.03), one
     * shaded to 40 % (v / 2.5, i / 1.25), mc_mppt_po (step 0.005) starting
     * at 0.6 settles on the local maximum near Voc; the scan (every 1000
     * calls, 0.72 down to 0.1 in 0.01) moves it to the global one. Power
     * before and after against the true maximum, and the energy given up
     * to the scans. */
    {
        long bad = 0;
        uint32_t s = 6036;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_gscan_t c = {(frac32)((uint32_t)PLCG() << 16 | PLCG()), (frac16)PLCG(), (frac16)PLCG(), (frac16)(PLCG() & 0xfff),
                            (int16_t)(PLCG() % 20 + 1), 0, (int16_t)(PLCG() & 1), (frac16)PLCG(), (frac16)PLCG()};
            c.tcnt = (int16_t)(PLCG() % c.tper);
            for (int n = 0; n < 100; n++) {
                frac16 v = (frac16)PLCG(), i = (frac16)PLCG(), vt = (frac16)PLCG();
                if ((n & 15) == 3)
                    v = i = -32768;
                double pp = fmin(2147483647.0, 2.0 * v * i), pb = c.pbest, y;
                int st = c.st, tc = c.tcnt, vs = c.vs, vb = c.vbest;
                if (!st) {
                    if (++tc < c.tper)
                        y = vt;
                    else
                        st = 1, tc = 0, pb = pp, vb = vt, vs = c.vstart, y = vs;
                } else {
                    if (pp > pb)
                        pb = pp, vb = vs;
                    if (vs - c.vstep < c.vstop)
                        st = 0, tc = 0, y = vb;
                    else
                        vs -= c.vstep, y = vs;
                }
                int got = mc_gscan(&c, v, i, vt);
                bad += got != y || c.st != st || c.tcnt != tc || c.pbest != pb || c.vs != vs || c.vbest != vb;
            }
        }
#undef PLCG
        static const double isc[3] = {1, 1, 0.4};
        double pmax = 0, ploc = 0, pglob = 0, eall = 0, escan = 0;
        for (int k = 0; k <= 2000; k++) {
            double V = 2.5 * k / 2000, lo = 0, hi = 1, P;
            for (int it = 0; it < 60; it++) {
                double cur = (lo + hi) / 2, vv = 0;
                for (int m = 0; m < 3; m++)
                    vv += cur < isc[m] ? 0.03 * log((isc[m] - cur) / (1e-9 * isc[m]) + 1) : -0.02;
                if (vv > V)
                    lo = cur;
                else
                    hi = cur;
            }
            P = V * lo;
            pmax = fmax(pmax, P);
        }
        mc_mppt_t m = {FRAC16(0.6), FRAC16(0.005), FRAC16(0.05), FRAC16(0.8), 0, 0};
        mc_gscan_t g = {0, FRAC16(0.72), FRAC16(0.1), FRAC16(0.01), 1000, 0, 0, 0, 0};
        frac16 vop = m.vref;
        for (int n = 0; n < 5000; n++) {
            double V = 2.5 * vop / 32768.0, lo = 0, hi = 1;
            for (int it = 0; it < 50; it++) {
                double cur = (lo + hi) / 2, vv = 0;
                for (int q = 0; q < 3; q++)
                    vv += cur < isc[q] ? 0.03 * log((isc[q] - cur) / (1e-9 * isc[q]) + 1) : -0.02;
                if (vv > V)
                    lo = cur;
                else
                    hi = cur;
            }
            double P = V * lo;
            if (n == 990)
                ploc = P;
            if (n == 1990)
                pglob = P;
            eall += P, escan += g.st ? pmax - P : 0;
            frac16 v = vop, i = FRAC16(lo / 1.25);
            frac16 vt = mc_mppt_po(&m, v, i);
            int st0 = g.st;
            vop = mc_gscan(&g, v, i, vt);
            if (st0 && !g.st)
                m.vref = vop;
        }
        printf("%-14s %ld mismatches (300k random); shaded string (max %.3f): P&O alone holds %.3f, after the scan %.3f; the "
               "scans cost %.2f %% of the energy\n", "gscan", bad, pmax, ploc, pglob, 100 * escan / eall);
        if (bad || ploc > 0.8 * pmax || pglob < 0.99 * pmax || escan > 0.05 * eall)
            fail = 1;
    }
    /* jeita: random inputs against the definition; then a cell warming
     * from -5 to 65 C and cooling back (t / 100 C) with +-0.4 C noise,
     * zones at 0 / 10 / 45 / 60 C, h 1 C: the zone changes (8 without
     * chatter) and the limits seen in each band. */
    {
        long bad = 0;
        uint32_t s = 4545;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_jeita_t c;
            int base = (int16_t)PLCG() >> 1;
            for (int k = 0; k < 4; k++)
                base += PLCG() & 0xfff, c.th[k] = (frac16)base;
            c.h = (frac16)(PLCG() & ((r & 1) ? 0x7fff : 0x1ff));
            for (int k = 0; k < 5; k++)
                c.i[k] = (frac16)PLCG(), c.v[k] = (frac16)PLCG();
            c.z = (int16_t)(PLCG() % 5), c.vlim = 0;
            for (int n = 0; n < 100; n++) {
                int k3 = PLCG() & 3;
                frac16 t = (frac16)((r & 2) ? PLCG() : c.th[k3] + (PLCG() & 0x7ff) - 1024);
                int z = c.z;
                while (z < 4 && t > c.th[z] + c.h)
                    z++;
                while (z > 0 && t < c.th[z - 1] - c.h)
                    z--;
                int y = mc_jeita(&c, t);
                bad += y != c.i[z] || c.z != z || c.vlim != c.v[z];
            }
        }
#undef PLCG
        mc_jeita_t c = {{FRAC16(0), FRAC16(0.10), FRAC16(0.45), FRAC16(0.60)}, FRAC16(0.01),
                        {0, FRAC16(0.25), FRAC16(0.5), FRAC16(0.5), 0},
                        {0, FRAC16(4.2 / 5), FRAC16(4.2 / 5), FRAC16(4.1 / 5), 0}, 0, 0};
        uint32_t q = 9;
        int changes = 0, zprev = 0, seq[16], ns = 0;
        for (int n = 0; n < 14000; n++) {
            double T = n < 7000 ? -5 + 70.0 * n / 7000 : 65 - 70.0 * (n - 7000) / 7000;
            q = q * 1103515245u + 12345u;
            T += 0.4 * ((int)(q >> 16) / 32768.0 - 1);
            mc_jeita(&c, FRAC16(T / 100));
            if (c.z != zprev) {
                changes++;
                if (ns < 16)
                    seq[ns++] = c.z;
                zprev = c.z;
            }
        }
        printf("%-14s %ld mismatches (300k random); -5 -> 65 -> -5 C with +-0.4 C noise: %d zone changes (", "jeita", bad, changes);
        for (int k = 0; k < ns; k++)
            printf("%d%s", seq[k], k < ns - 1 ? " " : "");
        printf(")\n");
        if (bad || changes != 8 || seq[0] != 1 || seq[3] != 4 || seq[7] != 0)
            fail = 1;
    }
    /* wind: random inputs against the definition; then a turbine with
     * the usual Cp(lambda) curve (max 0.4800 at lambda 8.1), radius 1,
     * aerodynamic torque Cp v^3 / w (torque x 500 in Q15), inertia 0.002,
     * 1 kHz calls: wind 0.10, 0.06, 0.08, then 0.13 (above wmax 0.9); kopt
     * scaled for sh 2 (kw then has 4 times the slope).
     * Cp reached at each wind, and the speed held at 0.13. */
    {
        long bad = 0;
        uint32_t s = 8181;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_wind_t c = {(frac32)((uint32_t)PLCG() << 16 | PLCG()), (int16_t)(PLCG() & 15), (frac16)PLCG(), (frac16)PLCG(),
                           (int16_t)(PLCG() % 3), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG()};
            for (int n = 0; n < 100; n++) {
                frac16 w = (frac16)PLCG();
                double wf = c.wf + floor(((double)w * 65536 - c.wf) / ldexp(1, c.shf)), w1 = floor(wf / 65536), T;
                if (w1 < c.wcut)
                    T = 0;
                else {
                    double w2 = floor(fmin(2147483647.0, 2 * w1 * w1) / 65536);
                    double S2 = 2.0 * c.kopt * w2 + (w1 > c.wmax ? 2.0 * c.kw * fmin(32767, w1 - c.wmax) : 0);
                    T = floor(fmax(0, fmin(c.tmax * 65536.0, S2 * (1 << c.sh))) / 65536);
                }
                int y = mc_wind(&c, w);
                bad += y != T || c.wf != wf;
            }
        }
#undef PLCG
        double cpr[4], wend = 0;
        mc_wind_t c = {0, 4, FRAC16(0.2), 0, 2, FRAC16(0.9), 32767, FRAC16(0.95)};
        double cpm = 0, lopt = 0;
        for (double l = 2; l < 14; l += 0.001) {
            double li = 1 / (1 / l - 0.035), cp = 0.5176 * (116 / li - 5) * exp(-21 / li) + 0.0068 * l;
            if (cp > cpm)
                cpm = cp, lopt = l;
        }
        c.kopt = FRAC16(500 * cpm / (lopt * lopt * lopt) / 4);         /* sh 2 */
        double w = 0.5;
        for (int n = 0; n < 240000; n++) {
            double v = n < 60000 ? 0.10 : n < 120000 ? 0.06 : n < 180000 ? 0.08 : 0.13;
            double l = w / v, li = 1 / (1 / l - 0.035), cp = 0.5176 * (116 / li - 5) * exp(-21 / li) + 0.0068 * l;
            double Ta = cp * v * v * v / w, Tg = mc_wind(&c, FRAC16(w)) / 32768.0 / 500;
            w += (Ta - Tg) / 0.002 / 1000;
            if (n % 60000 == 59999)
                cpr[n / 60000] = cp;
            wend = w;
        }
        printf("%-14s %ld mismatches (300k random); turbine (Cp max %.4f at lambda %.2f): Cp %.4f / %.4f / %.4f at wind 0.10 / "
               "0.06 / 0.08, at 0.13 the speed is held at %.3f (wmax 0.9; free it would be %.3f)\n", "wind", bad, cpm, lopt, cpr[0],
               cpr[1], cpr[2], wend, lopt * 0.13);
        if (bad || cpr[0] < 0.99 * cpm || cpr[1] < 0.99 * cpm || cpr[2] < 0.99 * cpm || wend > 0.95)
            fail = 1;
    }
    /* chg: random inputs against the definition; then a 2.5 Ah cell (v / 5
     * V, i / 5 A) from 1 % charge, OCV 2.6 V + 4 V soc below 10 %, 3.0 V +
     * 1.33 V (soc - 0.1) above, 50 mOhm, the charger's CV at 4.2 V: precharge
     * 0.25 A below 3.0 V, fast 2.5 A, end at 0.125 A for 10 s, recharge
     * below 4.1 V (a 50 mA load after the end), 1 call per second, timer
     * 5 h. The state changes with their times, and a timer fault with a
     * 1 h timer. */
    {
        long bad = 0;
        uint32_t s = 7272;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_chg_t c = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (int16_t)(PLCG() % 8 + 1),
                          (int16_t)(PLCG() % 300), (int16_t)(PLCG() % 4), 0, (int16_t)(PLCG() % 300)};
            c.cnt = (int16_t)(PLCG() % c.nterm);
            if ((r & 7) == 3)
                c.t = 32767, c.tmax = 32767;
            for (int n = 0; n < 100; n++) {
                frac16 v = (frac16)PLCG(), i = (frac16)PLCG();
                int st = c.st, cnt = c.cnt, t = c.t, y = 0, dn = 0;
                if (st == 2) {
                    if (v >= c.vrch)
                        dn = 1;
                    else
                        st = 1, cnt = 0, t = 0;
                }
                if (!dn && st == 3)
                    dn = 1;
                if (!dn) {
                    t = t < 32767 ? t + 1 : 32767;
                    if (t > c.tmax)
                        st = 3, dn = 1;
                }
                if (!dn && st == 0) {
                    if (v < c.vpre)
                        y = c.ipre, dn = 1;
                    else
                        st = 1, cnt = 0;
                }
                if (!dn && v < c.vpre)
                    st = 0, y = c.ipre, dn = 1;
                if (!dn) {
                    if (i < c.iterm) {
                        if (++cnt >= c.nterm)
                            st = 2, dn = 1;
                    } else
                        cnt = 0;
                    if (!dn)
                        y = c.ichg;
                }
                int got = mc_chg(&c, v, i);
                bad += got != y || c.st != st || c.cnt != cnt || c.t != t;
            }
        }
#undef PLCG
        int tch[8], sts[8], nch = 0;
        for (int k = 0; k < 2; k++) {
            mc_chg_t c = {FRAC16(3.0 / 5), FRAC16(0.25 / 5), FRAC16(2.5 / 5), FRAC16(0.125 / 5), FRAC16(4.1 / 5), 10,
                          k ? 3600 : 18000, 0, 0, 0};
            double soc = 0.01, cur = 0;
            int prev = 0;
            for (int n = 0; n < 40000; n++) {
                double ocv = soc < 0.1 ? 2.6 + 4 * soc : 3.0 + 1.33 * (soc - 0.1);
                double v = ocv + 0.05 * cur;
                frac16 lim = mc_chg(&c, FRAC16(v / 5), FRAC16(cur / 5));
                cur = fmin(lim * 5 / 32768.0, fmax(0, (4.2 - ocv) / 0.05));
                if (c.st == 2)
                    cur = -0.05;                    /* standby load after the end */
                soc += cur / 3600 / 2.5;
                if (c.st != prev && nch < 8) {
                    if ((k == 0 && nch < 5) || c.st == 3)
                        tch[nch] = n, sts[nch++] = c.st;
                    prev = c.st;
                }
            }
        }
        printf("%-14s %ld mismatches (300k random); 2.5 Ah cell from 1 %%: state (time s)", "chg", bad);
        for (int k = 0; k < nch; k++)
            printf(" %d (%d)", sts[k], tch[k]);
        printf("\n");
        if (bad || nch < 5 || sts[0] != 1 || sts[1] != 2 || sts[2] != 1 || sts[nch - 1] != 3)
            fail = 1;
    }
    /* pqref: random inputs against the definition; then a grid at
     * |v| 0.8 (vq 0.02 of PLL error): P 0.4, Q 0.15 must come back as
     * vd id + vq iq, vq id - vd iq within 0.1 %; a sag to 0.3 with imax 0.6
     * (needed 1.42): d priority keeps P near imax |v|, q priority keeps Q. */
    {
        long bad = 0;
        uint32_t s = 1547;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 300000; r++) {
            mc_pqref_t c = {(frac16)PLCG(), (frac16)PLCG(), (frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() & 1)};
            mc_dq_t v = {(frac16)PLCG(), (frac16)PLCG()}, o;
            if (r & 1)
                v.d >>= PLCG() & 7, v.q >>= PLCG() & 7;
            if (r % 1000 == 3)
                v.d = v.q = c.p = c.q = -32768;
            double vd = v.d, vq = v.q, d = floor(fmin(2147483647.0, 2 * (vd * vd + vq * vq)) / 65536), ii[2];
            for (int k = 0; k < 2; k++) {
                double nn = k ? vq * c.p - vd * c.q : vd * c.p + vq * c.q, m = fabs(nn);
                double qq = nn == 0 ? 0 : d < 2 || m >= d * 32768 ? 32768 : floor(m / d);
                ii[k] = nn < 0 ? -qq : fmin(qq, 32767);
            }
            double a = c.qprio ? ii[1] : ii[0], b = c.qprio ? ii[0] : ii[1], mx = c.imax;
            a = fmin(mx, fmax(-mx, a));
            double l = floor(sqrt(mx * mx - a * a));
            b = fmin(l, fmax(-l, b));
            mc_pqref(&c, &v, &o);
            bad += o.d != (c.qprio ? b : a) || o.q != (c.qprio ? a : b);
        }
#undef PLCG
        mc_pqref_t c = {FRAC16(0.4), FRAC16(0.15), FRAC16(0.6), 0};
        mc_dq_t v = {FRAC16(0.79975), FRAC16(0.02)}, o;
        mc_pqref(&c, &v, &o);
        double vd = v.d / 32768.0, vq = v.q / 32768.0, id = o.d / 32768.0, iq = o.q / 32768.0;
        double pe = vd * id + vq * iq - 0.4, qe = vq * id - vd * iq - 0.15;
        mc_dq_t vs = {FRAC16(0.3), 0}, od, oq;
        c.p = FRAC16(0.4), c.q = FRAC16(0.15);
        mc_pqref(&c, &vs, &od);
        c.qprio = 1;
        mc_pqref(&c, &vs, &oq);
        printf("%-14s %ld mismatches (300k random); P 0.4 Q 0.15 at |v| 0.8: errors %.5f %.5f; sag to 0.3, imax 0.6: d priority P "
               "%.3f Q %.3f, q priority P %.3f Q %.3f\n", "pqref", bad, pe, qe, 0.3 * od.d / 32768.0, -0.3 * od.q / 32768.0,
               0.3 * oq.d / 32768.0, -0.3 * oq.q / 32768.0);
        if (bad || fabs(pe) > 0.0004 || fabs(qe) > 0.0004 || fabs(0.3 * od.d / 32768.0 - 0.18) > 0.001 ||
            fabs(-0.3 * oq.q / 32768.0 - 0.15) > 0.001)
            fail = 1;
    }
    /* secres: random inputs against the definition; then two droop
     * inverters (f = f0 + df - m P, m 0.02 and 0.04; v the same with Q,
     * n 0.05 and 0.1) sharing a load quasi-statically (common f and v), the
     * restoration offsets broadcast to both, kf = kv = 2000: f and v with
     * the droop alone, after 400 calls, and P1 / P2, Q1 / Q2 (2 by the
     * droops); the load then halves. */
    {
        long bad = 0;
        uint32_t s = 5050;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_secres_t c = {(frac32)((uint32_t)PLCG() << 16 | PLCG()), (frac32)((uint32_t)PLCG() << 16 | PLCG()), (frac16)PLCG(),
                             (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (frac16)(PLCG() & 0x7fff), (int16_t)((r & 3) != 0), 0};
            for (int n = 0; n < 100; n++) {
                frac16 f = (frac16)PLCG(), v = (frac16)PLCG();
                double df = 0, dv = 0, L = c.lim * 65536.0;
                if (c.en) {
                    df = fmax(-L, fmin(L, c.df + 2.0 * c.kf * fmin(32767, fmax(-32768, (double)c.fn - f))));
                    dv = fmax(-L, fmin(L, c.dv + 2.0 * c.kv * fmin(32767, fmax(-32768, (double)c.vn - v))));
                }
                int y = mc_secres(&c, f, v);
                bad += y != floor(df / 65536) || c.df != df || c.dv != dv || c.dvo != floor(dv / 65536);
            }
        }
#undef PLCG
        mc_secres_t c = {0, 0, FRAC16(0.5), FRAC16(0.8), 2000, 2000, FRAC16(0.1), 1, 0};
        double f = 0.5, v = 0.8, f0 = 0, v0 = 0, f1 = 0, v1 = 0, pr = 0, qr = 0, f2 = 0;
        for (int n = 0; n < 1000; n++) {
            double PL = n < 500 ? 0.6 : 0.3, QL = n < 500 ? 0.2 : 0.1;
            double df = (n ? c.df : 0) / 2147483648.0 * 2 * 0, dfo = c.df / 65536 / 32768.0, dvo = c.dvo / 32768.0;
            (void)df;
            /* common f: sum (0.5 + dfo - f) / m = PL */
            f = 0.5 + dfo - PL / (1 / 0.02 + 1 / 0.04);
            v = 0.8 + dvo - QL / (1 / 0.05 + 1 / 0.1);
            double p1 = (0.5 + dfo - f) / 0.02, p2 = (0.5 + dfo - f) / 0.04, q1 = (0.8 + dvo - v) / 0.05, q2 = (0.8 + dvo - v) / 0.1;
            if (n == 0)
                f0 = f, v0 = v;
            if (n == 400)
                f1 = f, v1 = v, pr = p1 / p2, qr = q1 / q2;
            if (n == 999)
                f2 = f;
            mc_secres(&c, FRAC16(f), FRAC16(v));
        }
        printf("%-14s %ld mismatches (300k random); two droop inverters: f %.4f v %.4f with droop alone, %.4f %.4f restored "
               "(P1/P2 %.3f, Q1/Q2 %.3f); f %.4f after the load halves\n", "secres", bad, f0, v0, f1, v1, pr, qr, f2);
        if (bad || fabs(f1 - 0.5) > 0.0002 || fabs(v1 - 0.8) > 0.0002 || fabs(pr - 2) > 1e-9 || fabs(qr - 2) > 1e-9 ||
            fabs(f2 - 0.5) > 0.0002)
            fail = 1;
    }
    /* pibc: random inputs against the definition; then windup: a
     * first-order plant (gain 2, tau 50), output limits +-0.25, kp 0.5 2^1, ki
     * 0.04 2^1; the set point asks for 0.9 (unreachable) for 1000 calls,
     * then 0.3: calls until y stays within 0.006 of 0.3, and the worst
     * undershoot, for kb 0 (no anti-windup), kb 0.5 (back-calculation) and
     * mc_pi's clamped integrator. Also a reachable step (0.45) that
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
            mc_pibc_t c = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (int16_t)(PLCG() & 3), (frac16)hi, (frac16)lo,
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
                int y = mc_pibc(&c, e);
                bad += y != u || c.integ != ni;
            }
        }
#undef PLCG
        double rec[3], und[3], os[3], st[3];
        for (int k = 0; k < 3; k++) {
            /* a reachable step that saturates on the way up: overshoot */
            mc_pibc_t c = {FRAC16(0.2), FRAC16(0.02), k == 1 ? FRAC16(0.3) : 0, 1, FRAC16(0.25), FRAC16(-0.25), 0};
            mc_pi_t pc = {FRAC16(0.2), FRAC16(0.02), 1, FRAC16(0.25), FRAC16(-0.25), 0, 0};
            double y = 0, mx = 0;
            int last = 0;
            for (int n = 0; n < 4000; n++) {
                frac16 e = FRAC16(0.45 - y);
                frac16 u = k == 2 ? mc_pi(&pc, e) : mc_pibc(&c, e);
                y += (2 * u / 32768.0 - y) / 50;
                mx = fmax(mx, y);
                if (fabs(y - 0.45) > 0.009)
                    last = n;
            }
            os[k] = (mx - 0.45) / 0.45 * 100, st[k] = last;
        }
        for (int k = 0; k < 3; k++) {
            mc_pibc_t c = {FRAC16(0.5), FRAC16(0.04), k == 1 ? FRAC16(0.5) : 0, 1, FRAC16(0.25), FRAC16(-0.25), 0};
            mc_pi_t pc = {FRAC16(0.5), FRAC16(0.04), 1, FRAC16(0.25), FRAC16(-0.25), 0, 0};
            double y = 0, mn = 1;
            int last = -1;
            for (int n = 0; n < 6000; n++) {
                double r = n < 1000 ? 0.9 : 0.3;
                frac16 e = FRAC16(r - y);
                frac16 u = k == 2 ? mc_pi(&pc, e) : mc_pibc(&c, e);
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
               "calls, undershoot %.3f / %.3f / %.3f (no anti-windup / back-calculation / mc_pi clamping)\n", "pibc", bad, os[0],
               os[1], os[2], st[0], st[1], st[2], rec[0], rec[1], rec[2], und[0], und[1], und[2]);
        if (bad || os[1] > 0.5 * os[0] || rec[1] > rec[0])
            fail = 1;
    }
    /* vuf: random inputs against the definition (with mc_sqrt and
     * mc_div); then sequences rotating at 50 Hz (10 kHz calls) from phase
     * amplitudes 0.6 / 0.6 / a (a for 1, 2 and 3 % unbalance by Fortescue),
     * sh 8, thr 2 %, n 2000 (0.2 s): the filtered factor against the
     * exact one, and which of the three trip. */
    {
        long bad = 0;
        uint32_t s = 6100;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_vuf_t c = {(frac32)((uint32_t)PLCG() << 16 | PLCG()), (int16_t)(PLCG() & 15), (frac16)PLCG(), (int16_t)(PLCG() % 8),
                          (int16_t)(PLCG() % 8), (int16_t)(PLCG() & 1)};
            if ((r & 7) == 3)
                c.cnt = 32767;
            for (int n = 0; n < 100; n++) {
                mc_2ph_t ps = {(frac16)PLCG(), (frac16)PLCG()}, ng = {(frac16)PLCG(), (frac16)PLCG()};
                if (r & 1)
                    ng.alpha >>= PLCG() & 7, ng.beta >>= PLCG() & 7;
                if ((n & 31) == 5)
                    ps.alpha = ps.beta = ng.alpha = ng.beta = -32768;
                if ((n & 31) == 6)
                    ps.alpha = ps.beta = 0;
                double sp = fmin(2147483647.0, 2.0 * ((double)ps.alpha * ps.alpha + (double)ps.beta * ps.beta));
                double sn = fmin(2147483647.0, 2.0 * ((double)ng.alpha * ng.alpha + (double)ng.beta * ng.beta));
                frac16 u = mc_div(mc_sqrt((frac32)sn), mc_sqrt((frac32)sp));
                double uf = c.uf + floor(((double)u * 65536 - c.uf) / ldexp(1, c.sh)), u16 = floor(uf / 65536);
                int cnt = c.cnt, trip = c.trip;
                if (u16 > c.thr) {
                    cnt = cnt < 32767 ? cnt + 1 : 32767;
                    if (cnt >= c.n)
                        trip = 1;
                } else
                    cnt = 0;
                int y = mc_vuf(&c, &ps, &ng);
                bad += y != u16 || c.uf != uf || c.cnt != cnt || c.trip != trip;
            }
        }
#undef PLCG
        double got[3], want[3];
        int tr[3];
        for (int k = 0; k < 3; k++) {
            /* phase c amplitude for k+1 % unbalance: V2/V1 = (0.6 - a) / (1.2 + a) for a sag on one phase */
            double target = (k + 1) / 100.0, a = (0.6 - 1.2 * target) / (1 + target);
            double v1 = (0.6 + 0.6 + a) / 3, v2 = (0.6 - a) / 3;
            want[k] = v2 / v1;
            mc_vuf_t c = {0, 8, FRAC16(0.02), 2000, 0, 0};
            frac16 y = 0;
            for (int n = 0; n < 6000; n++) {
                double th = 2 * M_PI * 50 * n / 10000;
                mc_2ph_t ps = {FRAC16(v1 * cos(th)), FRAC16(v1 * sin(th))};
                mc_2ph_t ng = {FRAC16(v2 * cos(th)), FRAC16(-v2 * sin(th))};
                y = mc_vuf(&c, &ps, &ng);
            }
            got[k] = y / 32768.0, tr[k] = c.trip;
        }
        printf("%-14s %ld mismatches (300k random); unbalance 1 / 2 / 3 %%: %.3f / %.3f / %.3f %% (exact %.3f / %.3f / %.3f), "
               "trip at 2 %%: %d %d %d\n", "vuf", bad, 100 * got[0], 100 * got[1], 100 * got[2], 100 * want[0], 100 * want[1],
               100 * want[2], tr[0], tr[1], tr[2]);
        if (bad || fabs(got[0] - want[0]) > 0.0005 || fabs(got[1] - want[1]) > 0.0005 || fabs(got[2] - want[2]) > 0.0005 ||
            tr[0] || !tr[2])
            fail = 1;
    }
    /* scap: random inputs against the definition; then a 1 F bank (v / 60
     * V: 48 V full, 12 V usable minimum, i / 50 A, imax 20 A) discharged at
     * 400 W, 1 kHz calls: the gauge against the true usable energy
     * fraction, and when the current limit starts to cut the power (v imax
     * < 400 W, at 20 V). */
    {
        long bad = 0;
        uint32_t s = 4848;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 300000; r++) {
            mc_scap_t c = {(frac16)PLCG(), (frac16)PLCG(), (int16_t)(PLCG() & 3), (frac16)PLCG(), 0};
            frac16 v = (frac16)PLCG();
            if (r % 1000 == 7)
                v = c.imax = -32768;
            double v2 = floor(fmin(2147483647.0, 2.0 * v * v) / 65536), e = fmin(32767, fmax(-32768, v2 - c.vmin2));
            double soe = floor(fmax(0, fmin(2147483647.0, 2.0 * c.k * e * (1 << c.sh))) / 65536);
            double pl = floor(fmin(2147483647.0, fmax(-2147483648.0, 2.0 * v * c.imax)) / 65536);
            int y = mc_scap(&c, v);
            bad += y != soe || c.plim != pl;
        }
#undef PLCG
        double vmx = 48.0 / 60, vmn = 12.0 / 60;
        mc_scap_t c = {FRAC16(vmn * vmn), 0, 1, FRAC16(20.0 / 50), 0};
        c.k = FRAC16(1 / (vmx * vmx - vmn * vmn) / 2);
        double V = 48, werr = 0, vcut = 0;
        for (int n = 0; n < 200000 && V > 12.5; n++) {
            frac16 g = mc_scap(&c, FRAC16(V / 60));
            double truth = (V * V - 144) / (48.0 * 48 - 144);
            werr = fmax(werr, fabs(g / 32768.0 - truth));
            double pav = c.plim / 32768.0 * 60 * 50, P = fmin(400, pav);
            if (vcut == 0 && pav < 400)
                vcut = V;
            V -= P / V / 1.0 / 1000;               /* C dv/dt = -P / v */
        }
        printf("%-14s %ld mismatches (300k random); 1 F bank 48 -> 12 V at 400 W: gauge within %.4f of the usable energy, "
               "power limited from %.2f V on (expected 20 V)\n", "scap", bad, werr, vcut);
        if (bad || werr > 0.002 || fabs(vcut - 20) > 0.1)
            fail = 1;
    }
    /* ilbal: random inputs against the definition in double; then four
     * phases with gains 0.8, 0.9, 1.1, 1.2 (first-order current response
     * to the duty): the spread of the currents must shrink by
     * 1 / (1 + G kb 2^sh) against no balancing. */
    {
        long bad = 0;
        uint32_t s = 4242;
#define BRND() (s = s * 1103515245u + 12345u, (frac16)(s >> 16))
        for (int n = 0; n < 200000; n++) {
            mc_ilbal_t c = {n % 3, BRND(), (n / 3) & 3, (frac16)(BRND() & 0x7fff), BRND(), {BRND(), BRND(), BRND(), BRND()}, {0}, 0};
            mc_ilbal(&c);
            int m = 1 << c.ln;
            long sum = 0;
            for (int k = 0; k < m; k++)
                sum += c.i[k];
            long avg = (long)floor((double)sum / m);
            bad += c.avg != avg;
            for (int k = 0; k < m; k++) {
                long e = avg - c.i[k];
                e = e > 32767 ? 32767 : e < -32768 ? -32768 : e;
                double v = c.d + floor((double)c.kb * e * (1 << c.sh) / 32768);
                v = v > c.dmax ? c.dmax : v < 0 ? 0 : v;
                bad += c.dk[k] != v;
            }
        }
#undef BRND
        const double g[4] = {0.8, 0.9, 1.1, 1.2};
        double spread[2];
        for (int b = 0; b < 2; b++) {
            mc_ilbal_t c = {2, b ? 16384 : 0, 2, 32767, 9830, {0}, {0}, 0};   /* kb 2^sh = 2 */
            double i[4] = {0};
            for (int k = 0; k < 400; k++) {
                for (int p = 0; p < 4; p++)
                    c.i[p] = (frac16)lrint(i[p] * 32768);
                mc_ilbal(&c);
                for (int p = 0; p < 4; p++)
                    i[p] += 0.1 * (g[p] * q(c.dk[p]) - i[p]);
            }
            spread[b] = (fmax(fmax(i[0], i[1]), fmax(i[2], i[3])) - fmin(fmin(i[0], i[1]), fmin(i[2], i[3])));
        }
        double ratio = spread[1] / spread[0];
        printf("%-14s %ld mismatches against the definition; current spread %.4f -> %.4f with "
               "kb 2^sh = 2 (ratio %.3f, 1 / (1 + 2 G) = %.3f)\n", "ilbal", bad, spread[0], spread[1],
               ratio, 1 / 3.0);
        if (bad || fabs(ratio - 1 / 3.0) > 0.03)
            fail = 1;
    }
    /* MTPA: against the closed form in double, and against a brute-force
     * search for the current angle with the most torque per ampere */
    {
        double w = 0, wb = 0;
        for (int n = 0; n < 200000; n++) {
            frac16 k = (frac16)(rand() % 32768), iq = (frac16)(rand() % 65536 - 32768);
            double kk = q(k), qq = q(iq);
            if (kk * kk + qq * qq >= 0.999)
                continue;
            w = fmax(w, fabs(q(mc_mtpa(k, iq)) - (kk - sqrt(kk * kk + qq * qq))) * 32768);
        }
        /* psi 0.5, Ld 0.3, Lq 0.8 (k = 0.5): T ~ psi iq + (Ld - Lq) id iq */
        for (int n = 1; n <= 6; n++) {
            double imag = 0.1 * n, best = -1, bid = 0;
            for (double a = 0; a < M_PI / 2; a += 1e-5) {
                double id = -imag * sin(a), iq2 = imag * cos(a), t = 0.5 * iq2 + (0.3 - 0.8) * id * iq2;
                if (t > best) { best = t; bid = id; }
            }
            double iq2 = sqrt(imag * imag - bid * bid);
            wb = fmax(wb, fabs(q(mc_mtpa(FRAC16(0.5), FRAC16(iq2))) - bid) * 32768);
        }
        printf("%-14s worst error %.2f LSB against the formula; %.2f LSB against a torque search\n", "mtpa", w, wb);
        if (w > 1.5 || wb > 3)
            fail = 1;
    }
    /* fwff: random inputs against the definition (mc_div, mc_sqrt as
     * already tested); then an interior PMSM (psi 0.4, ld 0.4, lq 0.6,
     * vmax 0.3, iq 0.2 .. 0.6) swept over w: with id in (idmin, 0) the
     * steady-state voltage magnitude |w (ld id + psi), w lq iq| must sit on
     * vmax, and below base speed id must be 0. */
    {
        long bad = 0;
        uint32_t s = 4105;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 200000; k++) {
            mc_fwff_t f = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(),
                           PLCG() & 7, (frac16)(-(PLCG() & 0x7fff)), 0, 0};
            frac16 w = (frac16)PLCG(), iq = (frac16)PLCG();
            frac16 id = mc_fwff(&f, w, iq);
            double q = fabs((double)mc_div(f.vmax, w)), r = fmin(q, 32767);
            double lt = floor(2.0 * f.lq * iq / 65536);
            if (lt == 32768)
                lt = -32768;
            double sv = 2 * r * r - 2 * lt * lt;
            double sq = sv > 0 ? floor(sqrt(floor(sv / 2))) : 0;
            double v = 2.0 * f.kd * fmax(fmin(sq - f.psi, 32767), -32768);
            for (int j = 0; j < f.sh; j++)
                v = fmax(fmin(2 * v, 2147483647.0), -2147483648.0);
            double e = fmax(fmin(floor(v / 65536), 0), f.idmin);
            bad += f.r != r || id != e || f.id != e;
        }
#undef PLCG
        double worst = 0, below = 0;
        int onlim = 0;
        for (double iq = 0.2; iq < 0.61; iq += 0.2)
            for (double w = 0.3; w < 1.0; w += 0.01) {
                mc_fwff_t f = {FRAC16(0.3), FRAC16(0.4), FRAC16(0.6), 20480, 2, FRAC16(-0.9), 0, 0};
                double id = q(mc_fwff(&f, FRAC16(w), FRAC16(iq)));
                double vm = w * hypot(0.4 * id + 0.4, 0.6 * iq);
                if (id < 0 && id > q(f.idmin)) {
                    worst = fmax(worst, fabs(vm - 0.3) * 32768);
                    onlim++;
                } else if (id == 0)
                    below = fmax(below, vm - 0.3);
            }
        printf("%-14s %ld mismatches (200k random); %d points on the voltage limit: |v| within %.1f LSB "
               "of vmax; id = 0 points %s the limit\n", "fwff", bad, onlim, worst, below <= 0 ? "inside" : "OUTSIDE");
        if (bad || worst > 4 || below > 0 || onlim < 80)
            fail = 1;
    }
    /* flux observer: a PMSM in alpha-beta (rotor flux 0.5 turning at w,
     * L 0.2, R 0.1, a rotating current); the voltage is what the motor
     * needs. The angle must match the same leaky integrator in double
     * (sh 12), and stay within 1.5 x atan(wc / w) of the rotor flux. */
    {
        double worst = 0, wtrue = 0;
        const double ws[] = {0.01, -0.03};
        for (int n = 0; n < 2; n++) {
            double w = ws[n], psi = 0.5, L = 0.2, R = 0.1, ts = 0.05, th = 0.4, la = 0, lb = 0;
            mc_flux_t o = {FRAC16(R), FRAC16(L), FRAC16(ts), 12, {0, 0}, {0, 0}, 0, 0, {0, 0}};
            double lead = atan((1.0 / 4096) / fabs(w));
            for (int k = 0; k < 60000; k++) {
                double ia = 0.3 * cos(th + 1.2), ib = 0.3 * sin(th + 1.2);
                double th2 = th + w, ia2 = 0.3 * cos(th2 + 1.2), ib2 = 0.3 * sin(th2 + 1.2);
                /* v - R i = (lambda[k+1] - lambda[k]) / ts, lambda = L i + psi e^(j th) */
                double va = R * ia + (L * (ia2 - ia) + psi * (cos(th2) - cos(th))) / ts;
                double vb = R * ib + (L * (ib2 - ib) + psi * (sin(th2) - sin(th))) / ts;
                o.v.alpha = FRAC16(va); o.v.beta = FRAC16(vb);
                o.i.alpha = FRAC16(ia); o.i.beta = FRAC16(ib);
                frac16 r = mc_flux(&o);
                double qa = q(o.i.alpha), qb = q(o.i.beta);
                la += -la / 4096 + q(o.kt) * (q(o.v.alpha) - q(o.r) * qa);
                lb += -lb / 4096 + q(o.kt) * (q(o.v.beta) - q(o.r) * qb);
                if (k > 50000) {
                    double e = q(r) - atan2(lb - q(o.l) * qb, la - q(o.l) * qa) / M_PI;
                    e -= 2 * floor((e + 1) / 2);
                    worst = fmax(worst, fabs(e) * 180);
                    double et = q(r) - th2 / M_PI;               /* lam already holds step k+1 */
                    et -= 2 * floor((et + 1) / 2);
                    wtrue = fmax(wtrue, fabs(et) * M_PI / lead);
                }
                th = th2;
                if (th > M_PI) th -= 2 * M_PI;
                if (th < -M_PI) th += 2 * M_PI;
            }
        }
        printf("%-14s angle within %.3f deg of the double model; off the rotor flux by %.2f x atan(wc / w)\n",
               "flux", worst, wtrue);
        if (worst > 0.2 || wtrue > 1.5)
            fail = 1;
    }
    /* droop: steady state of constant P and Q, and the filter's time
     * constant (63 % after about 2^sh samples) */
    {
        mc_droop_t d = {0, 0, FRAC16(0.5), FRAC16(0.9), FRAC16(0.1), FRAC16(0.2), 6, 0, 0};
        int k63 = -1;
        for (int k = 0; k < 3000; k++) {
            mc_droop(&d, FRAC16(0.6), FRAC16(-0.4));
            if (k63 < 0 && q(d.f) <= 0.5 - 0.1 * 0.6 * 0.632)
                k63 = k + 1;
        }
        double ef = fabs(q(d.f) - (0.5 - 0.1 * 0.6)) * 32768, ev = fabs(q(d.v) - (0.9 + 0.2 * 0.4)) * 32768;
        printf("%-14s steady f, v within %.2f, %.2f LSB; 63 %% after %d samples (2^6 = 64)\n", "droop", ef, ev, k63);
        if (ef > 1.5 || ev > 1.5 || k63 < 60 || k63 > 68)
            fail = 1;
    }
    /* 3-shunt reconstruction: the two phases with the lower duties pass
     * through, the third is minus their sum; consistent currents come back
     * unchanged */
    {
        long bad = 0;
        for (int k = 0; k < 300000; k++) {
            mc_3ph_t m = {(frac16)(rand() % 40000 - 20000), (frac16)(rand() % 40000 - 20000), 0},
                     d = {(frac16)(rand() % 32768), (frac16)(rand() % 32768), (frac16)(rand() % 32768)}, o;
            if (k & 1)
                d.b = d.a;                              /* ties */
            m.c = (frac16)(-m.a - m.b > 32767 ? 32767 : -m.a - m.b < -32768 ? -32768 : -m.a - m.b);
            mc_3ph_t mm = m;
            int hi = 0;
            if (d.b > d.a) hi = 1;
            if (d.c > (hi ? d.b : d.a)) hi = 2;
            frac16 junk = (frac16)(rand() % 65536 - 32768);
            if (hi == 0) mm.a = junk; else if (hi == 1) mm.b = junk; else mm.c = junk;
            mc_cur3sh(&mm, &d, &o);
            if (abs(m.a + m.b + m.c) == 0 && (o.a != m.a || o.b != m.b || o.c != m.c))
                bad++;
        }
        printf("%-14s %ld mismatches (the high-duty phase rebuilt from the other two)\n", "cur3sh", bad);
        if (bad)
            fail = 1;
    }
    /* dead-time compensation: +-vdt outside the linear zone, linear inside,
     * clipped to the duty range */
    {
        mc_dtc_t c = {FRAC16(0.02), FRAC16(0.5), 3};
        long bad = 0;
        for (int i = -32767; i < 32768; i += 7) {         /* -i must fit */
            for (int d0 = 0; d0 < 32768; d0 += 4093) {
                mc_3ph_t cur = {(frac16)i, (frac16)-i, 0}, d = {(frac16)d0, (frac16)d0, (frac16)d0};
                mc_deadtime(&c, &cur, &d);
                double lin = 0.5 * 8 * i, comp = fmin(fmax(floor(lin), -c.vdt), c.vdt);
                double ea = fmin(fmax(d0 + comp, 0), 32767);
                double cb = fmin(fmax(floor(-lin), -c.vdt), c.vdt), eb = fmin(fmax(d0 + cb, 0), 32767);
                if (d.a != ea || d.b != eb || d.c != d0)
                    bad++;
            }
        }
        printf("%-14s %ld mismatches against the clamp definition\n", "deadtime", bad);
        if (bad)
            fail = 1;
    }
    /* CC-CV: a buck charging a battery (i' = (u - v) g, v = ocv + R i, ocv
     * rising with charge). The current must hold iset in the CC phase,
     * the voltage vset in the CV phase, and the current must taper. */
    {
        mc_cccv_t c = {{FRAC16(0.3), FRAC16(0.02), 0, FRAC16(0.95), 0, 0, 0},
                       {FRAC16(0.3), FRAC16(0.02), 0, FRAC16(0.95), 0, 0, 0}};
        double ocv = 0.5, i = 0, v = ocv, iset = 0.4, vset = 0.8, ccerr = 0, cverr = 0, vmax = 0, ilast = 0;
        for (int k = 0; k < 60000; k++) {
            frac16 u = mc_cccv(&c, FRAC16(vset - v), FRAC16(iset - i));
            i += (q(u) - v) * 0.05;
            if (i < 0) i = 0;
            ocv += i * 2e-5;
            v = ocv + 0.2 * i;
            vmax = fmax(vmax, v);
            if (k > 2000 && v < vset - 0.02)
                ccerr = fmax(ccerr, fabs(i - iset));
            if (k > 40000)
                cverr = fmax(cverr, fabs(v - vset));
            ilast = i;
        }
        printf("%-14s CC: i within %.4f of iset; CV: v within %.4f of vset (peak %.4f); final i %.3f\n",
               "cccv", ccerr, cverr, vmax, ilast);
        if (ccerr > 0.002 || cverr > 0.002 || vmax > vset + 0.005 || ilast > 0.2)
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
                if (mc_lut1d(t, (frac16)x, (int16_t)n) != ex)
                    bad++;
            }
        }
        for (int j = 0; j <= 256; j++)
            t[j] = FRAC16(0.9 * sin(M_PI * (j / 128.0 - 1)));
        double w = 0;
        for (int x = -32768; x < 32768; x++)
            w = fmax(w, fabs(q(mc_lut1d(t, (frac16)x, 8)) - 0.9 * sin(M_PI * q(x))) * 32768);
        printf("%-14s %ld mismatches against the definition; 257-point sine within %.2f LSB\n", "lut1d", bad, w);
        if (bad || w > 6)
            fail = 1;
    }
    /* Current model: against the rotor-flux equations in double with the
     * same constants (flux build-up from zero, then torque current steps,
     * motoring and braking): imr, slip per sample; theta is the wrapped sum. */
    {
        mc_curmod_t c = {0, 164, 13362, 8, 0, 0, 0};        /* Ts / Tr = 1/200 */
        double imr = 0, a = 164 / 32768.0, kt = 13362 / 256.0, wimr = 0, wws = 0;
        uint16_t th = 0;
        int thbad = 0;
        for (int k = 0; k < 6000; k++) {
            frac16 id = FRAC16(0.3), iq = k < 1500 ? 0 : k < 4000 ? FRAC16(0.6) : FRAC16(-0.45);
            frac16 wr = (frac16)(k / 3);
            frac16 t = mc_curmod(&c, id, iq, wr);
            imr += a * (id - imr);
            th += (uint16_t)c.we;
            if (t != (frac16)th)
                thbad++;
            wimr = fmax(wimr, fabs(c.imr / 65536.0 - imr));
            if (imr > 2)
                wws = fmax(wws, fabs(c.ws - kt * iq / imr));
        }
        printf("%-14s imr within %.2f LSB, slip within %.2f LSB of the flux model in double "
               "(build-up, motoring, braking)\n", "curmod", wimr, wws);
        if (wimr > 1 || wws > 1.5 || thbad)
            fail = 1;
    }
    /* HFI: a salient PMSM at standstill (Ts/Ld 0.5, Ts/Lq 0.25 per unit,
     * no resistance), the estimated frame off by dtheta, a constant
     * fundamental current; err and dmag against the analytic response,
     * ifund constant. */
    {
        double we = 0, wd = 0, wf = 0, yd = 0.5, yq = 0.25;
        int signbad = 0;
        for (int dg = -85; dg <= 85; dg += 5) {
            double th = 0.7, dl = dg * M_PI / 180, te = th - dl;
            double ia = 0.2 * cos(te) - 0.1 * sin(te), ib = 0.2 * sin(te) + 0.1 * cos(te);
            mc_hfi_t h = {FRAC16(0.05), 1, {0, 0}, {0, 0}, 0, 0};
            double fd0 = 0, fq0 = 0;
            for (int k = 0; k < 40; k++) {
                double id = ia * cos(te) + ib * sin(te), iq = -ia * sin(te) + ib * cos(te);
                mc_dq_t i = {(frac16)lrint(id * 32768), (frac16)lrint(iq * 32768)};
                frac16 vo = mc_hfi(&h, &i);
                if (k >= 4) {
                    double ee = q(h.vh) * (yd - yq) / 2 * sin(2 * dl);
                    double ed = q(h.vh) * (yd * cos(dl) * cos(dl) + yq * sin(dl) * sin(dl));
                    we = fmax(we, fabs(h.err - ee * 32768));
                    wd = fmax(wd, fabs(h.dmag - ed * 32768));
                    if (k == 4)
                        fd0 = h.ifund.d, fq0 = h.ifund.q;
                    wf = fmax(wf, fmax(fabs(h.ifund.d - fd0), fabs(h.ifund.q - fq0)));
                    if (abs(dg) >= 5 && (h.err > 0) != (dg > 0))
                        signbad++;
                }
                /* apply sgn vh on the estimated d axis for one period */
                double vd = q(vo), va = vd * cos(te), vb = vd * sin(te);
                double vdr = va * cos(th) + vb * sin(th), vqr = -va * sin(th) + vb * cos(th);
                double dd = yd * vdr, dq = yq * vqr;
                ia += dd * cos(th) - dq * sin(th);
                ib += dd * sin(th) + dq * cos(th);
            }
        }
        printf("%-14s err within %.2f LSB, dmag within %.2f LSB of the analytic response "
               "(dtheta -85 .. 85 deg); ifund steady within %.0f LSB; %d sign errors\n",
               "hfi", we, wd, wf, signbad);
        if (we > 1.5 || wd > 1.5 || wf > 1 || signbad)
            fail = 1;
    }
    /* mras: an induction motor fed with a current vector (id 0.4 along
     * the rotor flux, iq 0.3), Ts / Tr = 1/500, Lm 1, wb = 2 pi 100 rad/s
     * at Ts = 100 us; the reference flux is the motor's rotor flux in
     * double. The rotor speed steps 0.3 -> 0.6 -> -0.4 (per unit) every
     * 6000 samples: w must settle within 0.1 % (33 LSB) and stay there,
     * measured over the last 2000 samples of each step. Plus random
     * inputs and states against the definition. */
    {
        mc_mras_t m = {FRAC16(0.002), FRAC16(0.002), FRAC16(0.0628), FRAC16(0.9), FRAC16(0.003), 2,
                       {0, 0}, {0, 0}, 0, 0, 0, {0, 0}, 0, 0};
        double pa = 0, pb = 0, wbts = 2 * M_PI * 100 * 1e-4, tr = 500;
        double sp[3] = {0.3, 0.6, -0.4}, wworst = 0;
        int settle[3];
        for (int st = 0; st < 3; st++) {
            settle[st] = -1;
            for (int n = 0; n < 6000; n++) {
                double wr = sp[st];
                double thf = atan2(pb, pa);
                double ia = 0.4 * cos(thf) - 0.3 * sin(thf), ib = 0.4 * sin(thf) + 0.3 * cos(thf);
                m.psi.alpha = (frac16)lrint(pa * 32768);
                m.psi.beta = (frac16)lrint(pb * 32768);
                m.i.alpha = (frac16)lrint(ia * 32768);
                m.i.beta = (frac16)lrint(ib * 32768);
                mc_mras(&m);
                double e = fabs(m.w / 32768.0 - wr);
                if (e > 0.001)
                    settle[st] = -1;
                else if (settle[st] < 0)
                    settle[st] = n;
                if (n >= 4000 && st > 0)
                    wworst = fmax(wworst, e * 32768);
                double dpa = (ia - pa) / tr - wr * wbts * pb, dpb = (ib - pb) / tr + wr * wbts * pa;
                pa += dpa;
                pb += dpb;
            }
        }
        uint32_t s = 2024;
        long bad = 0;
#define MLCG() (s = s * 1103515245u + 12345u, (int16_t)(s >> 16))
        for (long k = 0; k < 100000; k++) {
            mc_mras_t r = {MLCG(), MLCG(), MLCG(), MLCG(), MLCG(), MLCG() & 3,
                           {MLCG(), MLCG()}, {MLCG(), MLCG()},
                           (int32_t)((uint32_t)MLCG() << 16 | (uint16_t)MLCG()),
                           (int32_t)((uint32_t)MLCG() << 16 | (uint16_t)MLCG()),
                           (int32_t)((uint32_t)MLCG() << 16 | (uint16_t)MLCG()), {0, 0}, 0, 0};
            if (r.sh > 2)
                r.sh = 2;
            if ((k & 63) == 7)
                r.psi.alpha = r.psi.beta = r.km = r.kr = r.kw = r.i.alpha = r.i.beta = -32768;
            double a0 = floor(r.lam_alpha / 65536.0), b0 = floor(r.lam_beta / 65536.0);
            double x = 2 * (r.psi.beta * a0 - r.psi.alpha * b0);
            double e = floor(x * (1 << r.sh) / 65536);
            e = e > 32767 ? 32767 : e < -32768 ? -32768 : e;
            double in = r.integ + 2.0 * r.ki * e;
            in = in > 2147483647.0 ? 2147483647.0 : in < -2147483648.0 ? -2147483648.0 : in;
            double w = floor((in + 2.0 * r.kp * e) / 65536);
            w = w > 32767 ? 32767 : w < -32768 ? -32768 : w;
            double wa = fmin(32767, floor(2 * w * a0 / 65536)), wb = fmin(32767, floor(2 * w * b0 / 65536));
            double la = r.lam_alpha + 2 * (r.km * (double)r.i.alpha - r.kr * a0 - r.kw * wb);
            double lb = r.lam_beta + 2 * (r.km * (double)r.i.beta - r.kr * b0 + r.kw * wa);
            la = la > 2147483647.0 ? 2147483647.0 : la < -2147483648.0 ? -2147483648.0 : la;
            lb = lb > 2147483647.0 ? 2147483647.0 : lb < -2147483648.0 ? -2147483648.0 : lb;
            frac16 rw = mc_mras(&r);
            bad += r.err != e || r.integ != in || rw != w || r.w != w || r.lam_alpha != la
                || r.lam_beta != lb || r.p.alpha != floor(la / 65536) || r.p.beta != floor(lb / 65536);
        }
#undef MLCG
        printf("%-14s %ld mismatches (100k random); speed steps 0.3 -> 0.6 -> -0.4: within 0.1 %% after "
               "%d, %d, %d samples, then within %.1f LSB\n", "mras", bad, settle[0], settle[1], settle[2], wworst);
        if (bad || settle[0] < 0 || settle[1] < 0 || settle[2] < 0 || settle[1] > 4000 || settle[2] > 4000
            || wworst > 33)
            fail = 1;
    }
    /* rsv: a resolver with amplitude 0.8 and a sine carrier at 1/8 of the
     * sampling rate. Standstill at 72 angles (with a 25 degree carrier
     * phase shift in the windings): mc_atan2(ys, yc) against the angle
     * (mag is printed at its peak, ripple included); then the sine winding
     * opens: mag
     * must fall below a quarter of its healthy value within 200 samples
     * at angle 90 degrees. Plus random inputs against the definition. */
    {
        double wa = 0, wmag = 0;
        int pass = 1;
        for (int k = 0; k < 72; k++) {
            double th = k * 2 * M_PI / 72;
            mc_rsv_t r = {0, 0, 5, 0, 0, 0};
            for (int n = 0; n < 800; n++) {
                double wt = 2 * M_PI * n / 8;
                frac16 ref = (frac16)lrint(32767 * sin(wt));
                frac16 vs = (frac16)lrint(0.8 * 32767 * sin(th) * sin(wt - 0.436));
                frac16 vc = (frac16)lrint(0.8 * 32767 * cos(th) * sin(wt - 0.436));
                mc_rsv(&r, vs, vc, ref);
                if (n >= 400) {
                    double a = mc_atan2(r.ys, r.yc) * M_PI / 32768;
                    double e = remainder(a - th, 2 * M_PI) * 32768 / M_PI;
                    wa = fmax(wa, fabs(e));
                    wmag = fmax(wmag, r.mag / 32768.0);
                }
            }
        }
        /* open sine winding at 90 degrees */
        mc_rsv_t r = {0, 0, 5, 0, 0, 0};
        int det = -1;
        frac16 healthy = 0;
        for (int n = 0; n < 1200; n++) {
            double wt = 2 * M_PI * n / 8;
            frac16 ref = (frac16)lrint(32767 * sin(wt));
            frac16 vs = n < 800 ? (frac16)lrint(0.8 * 32767 * sin(wt)) : 0;
            mc_rsv(&r, vs, 0, ref);
            if (n == 799)
                healthy = r.mag;
            if (n >= 800 && det < 0 && r.mag < healthy / 4)
                det = n - 800;
        }
        uint32_t s = 99;
        long bad = 0;
#define RLCG() (s = s * 1103515245u + 12345u, (int16_t)(s >> 16))
        mc_rsv_t q2 = {0, 0, 1, 0, 0, 0};
        for (long k = 0; k < 100000; k++) {
            if ((k & 255) == 0)
                q2.sh = 1 + (RLCG() & 15) % 15;
            frac16 vs = RLCG(), vc = RLCG(), ref = RLCG();
            if ((k & 127) == 5)
                vs = vc = ref = -32768;
            double ss = q2.s + floor((2.0 * vs * ref - q2.s) / ldexp(1, q2.sh));
            double cc = q2.c + floor((2.0 * vc * ref - q2.c) / ldexp(1, q2.sh));
            double ys = floor(ss / 65536), yc = floor(cc / 65536);
            double m = floor((2 * ys * ys + 2 * yc * yc) / 65536);
            m = m > 32767 ? 32767 : m;
            frac16 rr = mc_rsv(&q2, vs, vc, ref);
            bad += q2.s != ss || q2.c != cc || q2.ys != ys || q2.yc != yc || rr != m || q2.mag != m;
        }
#undef RLCG
        pass = !bad && wa <= 6 && det >= 0 && det <= 200;
        printf("%-14s %ld mismatches (100k random); standstill angle within %.2f LSB (72 angles, carrier "
               "shifted 25 deg), peak mag %.3f (A^2/4 cos^2 25 = %.3f); open winding found after %d samples\n",
               "rsv", bad, wa, wmag, 0.16 * cos(0.436) * cos(0.436), det);
        if (!pass)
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
            mc_dsogi_t d = {23170, 328, 0, 0, 0, 0, {0, 0}, {0, 0}, {0, 0}, {0, 0}};
            double dw = 328 * M_PI / 32768;
            for (int n = 0; n < 2000; n++) {
                double th = dw * n;
                double va = 0.6 * cos(th) + 0.2 * cos(-th + 0.5) + 0.1 * h5 * cos(-5 * th);
                double vb = 0.6 * sin(th) + 0.2 * sin(-th + 0.5) + 0.1 * h5 * sin(-5 * th);
                mc_dsogi(&d, (frac16)lrint(va * 32768), (frac16)lrint(vb * 32768));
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
            mc_dsogi_t d = {GLCG(), GLCG(), GL32(), GL32(), GL32(), GL32(), {0, 0}, {0, 0}, {0, 0}, {0, 0}};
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
            mc_dsogi(&d, a, b);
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
    /* gprot: IEEE 1547 category II-like settings at 1 kHz, v in units of 2
     * pu, f of 100 Hz (60 Hz nominal): OV2 1.2 pu 160 ms, OV1 1.1 pu 2 s,
     * UV1 0.7 pu 2 s (shortened), UV2 0.45 pu 160 ms, OF2 62 Hz 160 ms,
     * OF1 61.2 Hz 3 s, UF1 58.5 Hz 3 s, UF2 56.5 Hz 160 ms. Scripted events
     * with the expected trip time and bit; plus random inputs against the
     * definition. */
    {
        mc_gprot_t g0 = {{{FRAC16(0.6), 160, 0}, {FRAC16(0.55), 2000, 0}, {FRAC16(0.35), 2000, 0},
                          {FRAC16(0.225), 160, 0}, {FRAC16(0.62), 160, 0}, {FRAC16(0.612), 3000, 0},
                          {FRAC16(0.585), 3000, 0}, {FRAC16(0.565), 160, 0}}, 0};
        struct { double v, f; int dur, bit, at, first; } ev[] = {
            {0.625, 0.6, 159, 0, -1, 0},       /* 1.25 pu for 159 ms: no trip */
            {0.625, 0.6, 400, 1, 160, 1},      /* 160 ms: OV2 */
            {0.575, 0.6, 2500, 2, 2000, 2},    /* 1.15 pu: OV1 at 2 s */
            {0.3, 0.6, 2500, 4, 2000, 4},      /* 0.6 pu: UV1 */
            {0.2, 0.6, 400, 8, 160, 8},     /* 0.4 pu: UV2 at 160 ms (UV1 counts too) */
            {0.5, 0.63, 400, 16, 160, 16},  /* 63 Hz: OF2 at 160 ms (OF1 counts too) */
            {0.5, 0.615, 3500, 32, 3000, 32},   /* 61.5 Hz: OF1 at 3 s */
            {0.5, 0.58, 3500, 64, 3000, 64},    /* 58 Hz: UF1 */
            {0.5, 0.56, 400, 128, 160, 128}, /* 56 Hz: UF2 */
        };
        int wrong = 0;
        for (unsigned e = 0; e < sizeof ev / sizeof ev[0]; e++) {
            mc_gprot_t g = g0;
            int first = -1, firstbits = 0;
            for (int n = 0; n < 1000; n++)
                mc_gprot(&g, FRAC16(0.5), FRAC16(0.6));
            for (int n = 0; n < ev[e].dur; n++) {
                int t = mc_gprot(&g, FRAC16(ev[e].v), FRAC16(ev[e].f));
                if (t && first < 0)
                    first = n + 1, firstbits = t;
            }
            if (ev[e].at < 0 ? first >= 0 : first != ev[e].at || firstbits != ev[e].first || (g.trip & ~ev[e].bit))
                wrong++;
        }
        uint32_t s = 1547;
        long bad = 0;
#define PLCG() (s = s * 1103515245u + 12345u, (int16_t)(s >> 16))
        mc_gprot_t g = g0, ref;
        for (long k = 0; k < 200000; k++) {
            if ((k & 1023) == 0) {
                for (int i = 0; i < 8; i++) {
                    g.l[i].thr = PLCG();
                    g.l[i].time = (int16_t)(PLCG() & 63);
                }
                g.l[k >> 10 & 7].cnt = 32765;
                g.trip = 0;
            }
            frac16 v = (frac16)(PLCG() >> 1), f = (frac16)(PLCG() >> 1);
            ref = g;
            for (int i = 0; i < 8; i++) {
                int x = i < 4 ? v : f;
                if ((i & 2) ? x < ref.l[i].thr : x > ref.l[i].thr) {
                    if (ref.l[i].cnt < 32767)
                        ref.l[i].cnt++;
                    if (ref.l[i].cnt >= ref.l[i].time)
                        ref.trip |= 1 << i;
                } else
                    ref.l[i].cnt = 0;
            }
            int r = mc_gprot(&g, v, f);
            bad += r != ref.trip || memcmp(&g, &ref, sizeof g) != 0;
        }
#undef PLCG
        printf("%-14s %ld mismatches (200k random); %d of %d scripted events wrong (trip time and bit)\n",
               "gprot", bad, wrong, (int)(sizeof ev / sizeof ev[0]));
        if (bad || wrong)
            fail = 1;
    }
    /* rse: random inputs and states against the definition; then a PMSM
     * in steady state (rs 0.06, lq 0.5, w and iq wandering, id a +-0.15
     * square wave, 20 LSB of noise on vd): from r = 0 the estimate must
     * settle within 1 % of rs, then follow a 30 % rise (winding heating)
     * with a small lag. */
    {
        long bad = 0;
        uint32_t s = 2718;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 200000; k++) {
            mc_rse_t e = {(frac16)PLCG(), (frac16)(PLCG() & 0x7fff), (frac16)PLCG(), 0, 0, 0, 0};
            e.rs32 = (int32_t)(((uint32_t)PLCG() << 16) | (uint32_t)(PLCG() & 0xffff));
            if (k & 1)
                e.rs32 &= 0x7fffffff;
            frac16 vd = (frac16)PLCG(), id = (frac16)PLCG(), iq = (frac16)PLCG();
            int32_t rs0 = e.rs32;
            frac16 r = mc_rse(&e, vd, id, iq);
            double wl = floor(2.0 * e.lq * e.w / 65536);
            if (wl == 32768)
                wl = -32768;
            double r0 = floor(rs0 / 65536.0);
            double a = 2.0 * r0 * id - 2.0 * wl * iq;
            double vdh = floor(fmax(fmin(a, 2147483647.0), -2147483648.0) / 65536);
            double er = fmax(fmin(vd - vdh, 32767), -32768);
            double g = floor((2.0 * er * id + 32768) / 65536);
            if (g == 32768)
                g = -32768;
            double v = fmax(fmin((double)rs0 + 2.0 * e.mu * g, 2147483647.0), 0);
            bad += e.vdh != vdh || e.err != er || e.rs32 != v || r != floor(v / 65536);
        }
        mc_rse_t e = {16384, 4000, 0, 0, 0, 0, 0};
        double rs = 1966, w = 0.5, iq = 0.2, lag = 0;
        int settle = -1;
        for (int n = 0; n < 40000; n++) {
            w = fmin(fmax(w + ((PLCG() & 0xff) - 127.5) / 2e5, 0.2), 0.8);
            iq = fmin(fmax(iq + ((PLCG() & 0xff) - 127.5) / 1e5, -0.5), 0.5);
            double id = (n / 1000) & 1 ? -0.15 : 0.15;
            if (n >= 10000)
                rs = 1966 * (1 + 0.3 * fmin((n - 10000) / 20000.0, 1));
            double vd = rs / 32768 * id - w * 0.5 * iq + ((PLCG() % 41) - 20) / 32768.0;
            e.w = (frac16)lround(w * 32768);
            frac16 r = mc_rse(&e, (frac16)lround(vd * 32768), (frac16)lround(id * 32768),
                              (frac16)lround(iq * 32768));
            if (n < 10000) {
                if (fabs(r - rs) > 0.01 * rs)
                    settle = -1;
                else if (settle < 0)
                    settle = n;
            } else if (n >= 12000)
                lag = fmax(lag, fabs(r - rs));
        }
#undef PLCG
        printf("%-14s %ld mismatches (200k random); within 1 %% of rs after %d samples; "
               "heating ramp followed within %.0f LSB (%.1f %%)\n", "rse", bad, settle, lag,
               100 * lag / 1966);
        if (bad || settle < 0 || settle > 5000 || lag > 0.02 * 1966)
            fail = 1;
    }
    /* sms: random inputs against the definition (x exact, dth within the
     * sine's 3.5 LSB scaled by thm, plus 1 for the floor); then an island
     * with a parallel RLC load tuned to fg = 50 Hz (f in units of 100 Hz,
     * thm 10 deg, fm 51.5 Hz): each cycle the frequency moves to where the
     * load's phase equals the offset. Qf 2.5 must run past 50.5 Hz (the OF
     * window); Qf 5 is inside the non-detection zone and must stay at 50. */
    {
        long bad = 0;
        double worst = 0;
        uint32_t s = 1547;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 200000; k++) {
            mc_sms_t m = {(frac16)PLCG(), (frac16)PLCG(), PLCG() & 15, (frac16)(PLCG() & 0x7fff), 0, 0};
            frac16 th = (frac16)PLCG(), f = (frac16)PLCG();
            if (k & 1)
                f = (frac16)(m.fg + ((PLCG() & 0x3ff) - 512)), m.sh = (frac16)(m.sh & 7);
            frac16 r = mc_sms(&m, th, f);
            double v = 2.0 * m.kf * fmax(fmin((double)f - m.fg, 32767), -32768);
            for (int j = 0; j < m.sh; j++)
                v = fmax(fmin(2 * v, 2147483647.0), -2147483648.0);
            double x = fmax(fmin(floor(v / 65536), 16384), -16384);
            double e = fabs(m.dth - m.thm * sin(M_PI * x / 32768));
            worst = fmax(worst, e - 3.5 * m.thm / 32768);
            bad += m.x != x || e > 1 + 3.5 * m.thm / 32768 || r != (frac16)(th + m.dth);
        }
#undef PLCG
        double fend[2];
        int cyc = -1;
        for (int run = 0; run < 2; run++) {
            const double qf = run ? 5 : 2.5;
            mc_sms_t m = {16384, 17067, 6, 1820, 0, 0};
            double f = 50.01;
            for (int n = 0; n < 50; n++) {
                mc_sms(&m, 0, (frac16)lround(f * 32768 / 100));
                double t = tan(m.dth * M_PI / 32768) / qf;
                f = 50 * (t + sqrt(t * t + 4)) / 2;
                if (!run && cyc < 0 && f > 50.5)
                    cyc = n + 1;
            }
            fend[run] = f;
        }
        mc_sms_t g = {16384, 17067, 6, 1820, 0, 0};
        mc_sms(&g, 0, 16384);
        printf("%-14s %ld mismatches (200k random, dth within %.2f LSB of the bound); island Qf 2.5: "
               "past 50.5 Hz after %d cycles, settles at %.2f Hz; Qf 5: %.3f Hz (NDZ); on fg dth %d\n",
               "sms", bad, worst, cyc, fend[0], fend[1], g.dth);
        if (bad || cyc < 0 || cyc > 20 || fabs(fend[1] - 50) > 0.01 || g.dth != 0)
            fail = 1;
    }
    /* vsg: random inputs and states against the definition; then the VSG
     * on a stiff grid through a reactance (p = 0.9 sin delta, 10 kHz,
     * wg = 328 for 50.05 Hz, sh 11, kj 75, kd 25200: swing at about 2 Hz
     * with damping about 0.6 at the operating point): a pref step 0 -> 0.5
     * must settle on 0.5 with less than 15 % overshoot, the first step of
     * dwh must be 2 kj t / 2^16 (the inertia); with the grid 0.1 Hz high p must settle on the droop line
     * pref - kd d 2^sh / 2^15. q = 0: e must sit at e0 + kq qref. */
    {
        long bad = 0;
        uint32_t s = 5150;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 200000; k++) {
            mc_vsg_t g = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(),
                          (frac16)PLCG(), (frac16)PLCG(), PLCG() & 15, 0, 0, 0, 0};
            g.dw32 = (int32_t)(((uint32_t)PLCG() << 16) | (uint32_t)(PLCG() & 0xffff));
            g.th32 = (int32_t)(((uint32_t)PLCG() << 16) | (uint32_t)(PLCG() & 0xffff));
            frac16 p = (frac16)PLCG(), qq = (frac16)PLCG();
            int32_t dw0 = g.dw32;
            uint32_t th0 = (uint32_t)g.th32;
            frac16 th = mc_vsg(&g, p, qq);
            double sq = fmax(fmin((double)g.qref - qq, 32767), -32768);
            double e = floor(fmax(fmin(g.e0 * 65536.0 + 2.0 * g.kq * sq, 2147483647.0), -2147483648.0) / 65536);
            double a = fmax(fmin((double)g.pref - p, 32767), -32768);
            double dwh = floor(dw0 / 65536.0);
            double t = floor(fmax(fmin(a * 65536 - 2.0 * g.kd * dwh, 2147483647.0), -2147483648.0) / 65536);
            double dw = fmax(fmin(dw0 + 2.0 * g.kj * t, 2147483647.0), -2147483648.0);
            uint32_t thn = th0 + ((uint32_t)(uint16_t)g.wg << 16) + (uint32_t)(int32_t)floor(dw / ldexp(1, g.sh));
            bad += g.e != e || g.dw32 != dw || (uint32_t)g.th32 != thn || th != (frac16)(thn >> 16);
        }
#undef PLCG
        double over = 0, perr = 0, slope = 0, droop = 0, droopx = 0;
        for (int run = 0; run < 2; run++) {
            mc_vsg_t g = {0, 1000, 75, 25200, 8000, 26000, 328, 11, 0, 0, 0, 0};
            double thg = 0, wgr = 328 + (run ? 0.1 * 65536 / 10000 : 0), p = 0;
            for (int n = 0; n < 40000; n++) {
                if (n == 2000)
                    g.pref = 16384;
                int32_t dw0 = g.dw32;
                mc_vsg(&g, (frac16)lround(p), 0);
                if (n == 2000)
                    slope = (g.dw32 - dw0) / 65536.0;
                thg += wgr;
                double d = ((uint32_t)g.th32 / 65536.0 - thg) * M_PI / 32768;
                p = 0.9 * 32768 * sin(d);
                if (!run && n > 2000)
                    over = fmax(over, p - 16384);
                if (!run && n > 30000)
                    perr = fmax(perr, fabs(p - 16384));
                if (run && n > 30000) {
                    droop = p;
                    droopx = 16384 - 25200.0 * (0.1 * 65536 / 10000) * 2048 / 32768;
                }
            }
            if (!run && g.e != 26000 + (2 * 8000 * 1000 >> 16))
                bad++;
        }
        printf("%-14s %ld mismatches (200k random); pref step 0.5: overshoot %.1f %%, settled within %.1f LSB, "
               "first dwh step %.2f (2 kj t / 2^16 = 37.5); grid +0.1 Hz: p %.0f, droop line %.0f\n", "vsg", bad,
               100 * over / 16384, perr, slope, droop, droopx);
        if (bad || over > 0.15 * 16384 || perr > 30 || fabs(slope - 37.5) > 0.1 || fabs(droop - droopx) > 30)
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
            mc_rc_t r;
            r.len = 3 + PLCG() % 62;
            r.m = PLCG() % (r.len - 1);
            r.qg = (frac16)PLCG();
            r.kr = (frac16)PLCG();
            r.k = PLCG() % r.len;
            for (int j = 0; j < r.len; j++)
                buf[j] = ref[j] = (frac16)PLCG();
            frac16 e = (frac16)PLCG();
            int k0 = r.k, n = r.len;
            frac16 u = mc_rc(&r, buf, e);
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
            mc_rc_t r = {201, 2, 32767, 19661, 0, 0};
            double y = 0, se = 0;
            for (int n = 0; n < 200 * 120; n++) {
                double ph = 2 * M_PI * (n % 200) / 200;
                double rf = 0.6 * sin(ph);
                double d = 0.1 * (sin(5 * ph) + sin(7 * ph + 1) + sin(11 * ph + 2));
                double e = rf - y;
                frac16 eq = (frac16)lround(e * 32768);
                double u = e + (run ? q(mc_rc(&r, b, eq)) : 0);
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
    /* brake: random inputs and states against the definition; then a DC
     * bus (C dv = (ireg - d v / R) dt) fed by a regenerating drive: the
     * chopper must hold the bus below von + 2 % while the resistor is
     * cool; with a sustained regeneration the thermal image must reach
     * thmax, block the chopper (the bus then rises, as it must) and
     * release it after cooling below thcool. */
    {
        long bad = 0;
        uint32_t s = 7250;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 200000; k++) {
            mc_brake_t b = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), PLCG() & 7, (frac16)(PLCG() & 0x7fff),
                            (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), PLCG() & 1, PLCG() & 1, 0, 0, 0};
            b.heat = (int32_t)(((uint32_t)PLCG() << 16) | (uint32_t)(PLCG() & 0xffff));
            frac16 v = (frac16)PLCG();
            mc_brake_t o = b;
            frac16 d = mc_brake(&b, v);
            int hh = o.heat >> 16, hot = o.hot, on = o.on;
            if (hot && hh < o.thcool)
                hot = 0;
            else if (!hot && hh >= o.thmax)
                hot = 1;
            if (v > o.von)
                on = 1;
            else if (v < o.voff)
                on = 0;
            double de = 0;
            if (on && !hot) {
                double x = 2.0 * o.kp * fmax(fmin((double)v - o.voff, 32767), -32768);
                for (int j = 0; j < o.sh; j++)
                    x = fmax(fmin(2 * x, 2147483647.0), -2147483648.0);
                de = fmax(fmin(floor(x / 65536), o.dmax), 0);
            }
            double v2 = fmin(floor((double)v * v / 32768), 32767), p = fmin(floor(de * v2 / 32768), 32767);
            int16_t df = (int16_t)((int)p - hh);
            uint32_t he = (uint32_t)o.heat + (uint32_t)(int64_t)(2.0 * o.kth * df);
            bad += d != de || b.d != de || b.on != on || b.hot != hot || (uint32_t)b.heat != he;
        }
#undef PLCG
        double vmax_cool = 0, v = 0.8;
        int trip = -1, rel = -1, rise = 0;
        mc_brake_t b = {FRAC16(0.85), FRAC16(0.82), 16384, 4, FRAC16(0.95), 30, FRAC16(0.08), FRAC16(0.05), 0, 0, 0, 0, 0};
        for (int n = 0; n < 400000; n++) {
            double ireg = n < 50000 ? 0.05 : n < 200000 ? 0.25 : 0;
            frac16 d = mc_brake(&b, (frac16)lround(v * 32768));
            v += 0.002 * (ireg - q(d) * v / 0.5);
            if (b.hot && trip < 0)
                trip = n;
            if (trip >= 0 && !b.hot && rel < 0)
                rel = n;
            if (trip < 0)
                vmax_cool = fmax(vmax_cool, v);
            if (b.hot && v > 0.9)
                rise = 1;
        }
        printf("%-14s %ld mismatches (200k random); bus held below %.4f (von 0.85) while cool; "
               "resistor hot after %d calls, bus rises while blocked: %s, released after %d\n",
               "brake", bad, vmax_cool, trip, rise ? "yes" : "no", rel);
        if (bad || vmax_cool > 0.85 * 1.02 || trip < 0 || !rise || rel < 0)
            fail = 1;
    }
    /* prechg: random inputs and states against the definition; then a bus
     * capacitor charged through a resistor from a 0.8 supply (tau 50
     * calls, noise 7 LSB): the relay must close once, with a step under
     * (dvmin + 15 LSB of noise in dv) / 0.02 = 0.047; with a bus load that holds it at 0.6 (below vok)
     * it must end in the fault state after tmax calls with the relay open;
     * a supply dip to 0.4 while running must open the relay and charge
     * again. */
    {
        long bad = 0;
        uint32_t s = 7311;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            mc_prechg_t p = {(frac16)PLCG(), (frac16)(PLCG() >> 4), (frac16)PLCG(), PLCG() & 31, PLCG() & 15,
                             PLCG() & 3, (k & 7) ? PLCG() & 31 : 32767, (frac16)PLCG()};
            mc_prechg_t o = p;
            frac16 v = (k & 3) ? (frac16)PLCG() : (frac16)(o.vlast + (PLCG() >> 6));
            int r = mc_prechg(&p, v);
            long dv = (long)v - o.vlast;
            dv = dv > 32767 ? 32767 : dv < -32768 ? -32768 : dv;
            int cnt = o.cnt < 32767 ? o.cnt + 1 : 32767, st = o.st;
            if (st == 0) {
                if (v >= o.vok && dv < o.dvmin)
                    st = 1, cnt = 0;
                else if (cnt >= o.tmax)
                    st = 3;
            } else if (st == 1) {
                if (cnt >= o.tset)
                    st = 2;
            } else if (st == 2 && v < o.vmin)
                st = 0, cnt = 0;
            bad += r != (st == 1 || st == 2) || p.st != st || p.cnt != cnt || p.vlast != v;
        }
#undef PLCG
        uint32_t s2 = 99;
        double step = 0, sag_step = 0;
        int closes = 0, tclose = -1, fault_st = -1, fault_n = -1, sag_open = 0, sag_closes = 0;
        for (int run = 0; run < 3; run++) {
            mc_prechg_t p = {FRAC16(0.68), 16, FRAC16(0.5), 500, 20, 0, 0, 0};
            double v = 0, load = run == 1 ? 0.02 * 0.8 / 0.6 - 0.02 : 0;
            int relay = 0;
            for (int n = 0; n < 4000; n++) {
                double vs = run == 2 && n >= 2000 && n < 2100 ? 0.4 : 0.8;
                if (relay)
                    v = vs;
                else
                    v += 0.02 * (vs - v) - load * v;
                s2 = s2 * 1103515245u + 12345u;
                double vm = v + ((int)(s2 >> 16 & 15) - 7.5) / 32768;
                int r = mc_prechg(&p, (frac16)lround(vm * 32768));
                if (r && !relay) {
                    if (run == 0) {
                        closes++;
                        step = fmax(step, vs - v);
                        tclose = n;
                    } else if (run == 2) {
                        sag_closes++;
                        if (n > 2000)
                            sag_step = fmax(sag_step, vs - v);
                    }
                }
                if (!r && relay && run == 2 && n >= 2000)
                    sag_open++;
                relay = r;
                if (run == 1 && p.st == 3 && fault_n < 0)
                    fault_n = n;
            }
            if (run == 1)
                fault_st = p.st * 10 + relay;
        }
        printf("%-14s %ld mismatches (300k random); relay closed once (%d) after %d calls, step %.4f of 0.8; "
               "loaded bus: fault after %d calls (st %d); supply dip: opened %d, closed again with step %.4f\n",
               "prechg", bad, closes, tclose, step, fault_n, fault_st / 10, sag_open, sag_step);
        if (bad || closes != 1 || step > 0.047 || fault_st != 30 || fault_n != 499 || sag_open != 1 ||
            sag_closes != 2 || sag_step > 0.047)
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
        mc_zcd_t z = {52428800u, FRAC16(0.03), 0, 0, 32767, 0, 0, 0};
        double ph = 0.3, wf = 0, rsum = 0;
        int cross = 0, ncyc = 0, rn = 0;
        for (int k = 0; k < 40000; k++) {
            double fr = k < 20000 ? 50.3 : 49 + 2.0 * (k - 20000) / 10000;     /* Hz */
            ph += 2 * M_PI * fr / 10000;
            double x = 0.5 * sin(ph) + (k >= 10000 && k < 20000 ? 0.02 * ZRND() : 0);
            int c = mc_zcd(&z, (frac16)lrint(x * 32768));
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
            mc_zcd(&z, 0);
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
    /* BLDC: back EMFs E sin(theta - k 120 deg) on a 0.5 neutral with noise,
     * the motor at a constant speed and then accelerating; after lock every
     * commutation must fall at 30 + 60 k degrees within the angle of one
     * sample (plus the halving of t60), with the right new step. */
    {
        uint32_t s = 31;
#define BRND2() (s = s * 1103515245u + 12345u, (double)((s >> 16) & 0x7fff) / 32768 - 0.5)
        mc_bldc_t b = {0, 0, 0, 0, 100, 3, 400};
        double th = -25 * M_PI / 180, w = 2 * M_PI / 600;       /* 600 samples per turn */
        double worst = 0, wmax = 0;
        int comms = 0, lockerr = 0;
        for (int k = 0; k < 30000; k++) {
            double ww = k < 15000 ? w : w * (1 + 0.5 * (k - 15000) / 15000.0);
            th += ww;
            double E = 0.3 * ww / w;
            mc_3ph_t v = {(frac16)lrint((0.5 + E * sin(th) + 0.002 * BRND2()) * 32768),
                          (frac16)lrint((0.5 + E * sin(th - 2 * M_PI / 3) + 0.002 * BRND2()) * 32768),
                          (frac16)lrint((0.5 + E * sin(th - 4 * M_PI / 3) + 0.002 * BRND2()) * 32768)};
            if (mc_bldc(&b, &v, FRAC16(0.5))) {
                comms++;
                double d = fmod(th * 180 / M_PI - 30, 60);
                d = d > 30 ? d - 60 : d < -30 ? d + 60 : d;
                /* the new step is centred one 60 degree sector after the crossing just passed */
                long want = (long)lrint((th * 180 / M_PI - 30) / 60) + 1;
                if (comms > 12) {
                    worst = fmax(worst, fabs(d));
                    wmax = fmax(wmax, ww * 180 / M_PI);
                    lockerr += ((want % 6) + 6) % 6 != b.step;
                }
            }
        }
        /* blank beyond tmax: the crossing is never looked at, so every
         * commutation is forced */
        int forced = 0;
        mc_3ph_t z = {16384, 16384, 16384};
        b.blank = 1000;
        for (int k = 0; k < 2000; k++)
            forced += mc_bldc(&b, &z, FRAC16(0.5));
#undef BRND2
        printf("%-14s %d commutations, after lock within %.2f deg of 30 + 60 k (one sample is up to "
               "%.2f deg), %d wrong steps; forced only: %d commutations in 2000 samples (tmax 400)\n", "bldc",
               comms, worst, wmax, lockerr, forced);
        if (worst > wmax * 1.5 + 0.1 || lockerr || forced != 5)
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
            mc_lut2d_t l = {t, (int16_t)nx, (int16_t)ny};
            for (int k = 0; k < 200000; k++) {
                frac16 x = R16(), y = R16();
                unsigned ux = (unsigned)(x + 32768), uy = (unsigned)(y + 32768);
                double gx = ux / 65536.0 * (1 << nx), gy = uy / 65536.0 * (1 << ny);
                int ix = (int)gx, iy = (int)gy;
                double fx = gx - ix, fy = gy - iy;
                const frac16 *p = t + iy * w + ix;
                double r0 = p[0] + (p[1] - p[0]) * fx, r1 = p[w] + (p[w + 1] - p[w]) * fx;
                wb = fmax(wb, fabs(mc_lut2d(&l, x, y) - (r0 + (r1 - r0) * fy)));
            }
        }
        for (int j = 0; j <= 16; j++)
            for (int i = 0; i <= 32; i++)
                t[j * 33 + i] = FRAC16(0.8 * sin(M_PI * (i / 16.0 - 1) / 2) * cos(M_PI * (j / 8.0 - 1) / 2));
        mc_lut2d_t l = {t, 5, 4};
        for (int k = 0; k < 200000; k++) {
            frac16 x = R16(), y = R16();
            wf = fmax(wf, fabs(q(mc_lut2d(&l, x, y)) - 0.8 * sin(M_PI * q(x) / 2) * cos(M_PI * q(y) / 2)) * 32768);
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
        mc_integ_t g = {0, 0, FRAC16(0.01)};
        double w = 0, wv = 0.02 * M_PI, ref = 0, xp = 0;
        for (int k = 1; k <= 20000; k++) {
            frac16 xq = FRAC16(0.5 * sin(wv * k));
            frac16 y = mc_integ(&g, xq);
            ref += q(g.k) * (q(xq) + xp) / 2;                  /* same quantized k and x */
            xp = q(xq);
            w = fmax(w, fabs(q(y) - ref) * 32768);
        }
        mc_integ_t a = {0, 0, 32767};
        for (int k = 0; k < 1000; k++)
            mc_integ(&a, 1000);
        /* 1000 * 32767 * 2 per sample minus the first half step: wraps */
        long long ex = ((long long)1000 * 32767 * 2 * 1000 - 1000LL * 32767) & 0xffffffffLL;
        int ok = (uint32_t)a.acc == (uint32_t)ex;
        printf("%-14s sine within %.2f LSB of the trapezoid in double; angle wrap %s\n", "integ", w, ok ? "ok" : "WRONG");
        if (w > 2 || !ok)
            fail = 1;
    }
    /* Hall: a rotor at constant speed (forward, then reverse, then
     * stopped) with the usual 120-degree sensor sequence; between edges the
     * angle must follow, and w must drop to 0 after maxcnt */
    {
        static const int seq[6] = {1, 3, 2, 6, 4, 5};
        mc_hall_t h = {{0}, 0, 0, 0, 0, 0, 2000};
        for (int sct = 0; sct < 6; sct++)
            h.tab[seq[sct]] = (frac16)(uint16_t)(sct * 10923 + 5461);
        double ang = 0.05, worst = 0;
        h.prev = 1;
        h.base = 0;
        int edges = 0, prevcode = 1, stall_ok = 0;
        for (int k = 0; k < 30000; k++) {
            double step = k < 12000 ? 0.0013 : k < 24000 ? -0.0021 : 0;
            ang += step;
            if (ang >= 2) ang -= 2;
            if (ang < 0) ang += 2;
            int code = seq[(int)(ang * 3) % 6];                 /* 6 sectors over 2 */
            if (code != prevcode)
                edges++;
            prevcode = code;
            frac16 th = mc_hall(&h, (frac16)code);
            if (edges > 3 && ((k > 2000 && k < 12000) || (k > 14000 && k < 24000))) {
                double e = q(th) - (ang > 1 ? ang - 2 : ang);
                e -= 2 * floor((e + 1) / 2);
                worst = fmax(worst, fabs(e) * 180);
            }
            if (k == 29999)
                stall_ok = h.w == 0;
        }
        printf("%-14s angle within %.2f deg at constant speed (both ways); stall %s\n", "hall", worst,
               stall_ok ? "ok" : "NOT DETECTED");
        /* the edge is seen up to one sample late (0.38 deg at the reverse
         * speed) and w = 10923 / cnt is truncated (68 for 68.7: 0.6 deg
         * over a sector) */
        if (worst > 1.5 || !stall_ok)
            fail = 1;
    }
    /* moving average: against the exact floor of the window mean */
    {
        for (int sh = 0; sh <= 15; sh += 5) {
            static frac16 buf[1 << 15], hist[1 << 15];
            memset(buf, 0, sizeof buf);
            memset(hist, 0, sizeof hist);
            mc_mavg_t f = {0, buf, (int16_t)sh, 0};
            long bad = 0;
            int n = 1 << sh;
            for (int k = 0; k < 3 * n + 5000; k++) {
                frac16 x = (frac16)(k & 1 ? 32767 - rand() % 9 : rand() % 65536 - 32768);
                hist[k % n] = x;
                long long s = 0;
                if (k < 5000 || k % 97 == 0) {
                    for (int j = 0; j < n; j++)
                        s += hist[j];
                    frac16 y = mc_mavg(&f, x);
                    if (y != (frac16)(s >> sh))      /* arithmetic shift = floor */
                        bad++;
                } else {
                    mc_mavg(&f, x);
                }
            }
            if (bad) {
                printf("mavg sh %d: %ld mismatches\n", sh, bad);
                fail = 1;
            }
        }
        printf("%-14s exact (floor of the window mean), sh 0..15\n", "mavg");
    }
    printf("%s\n", fail ? "FAIL" : "ok");
    return fail;
}
