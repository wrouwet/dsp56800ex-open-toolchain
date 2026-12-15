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

    /* Phase voltages: against (2da - db - dc)/3 udc, (db - dc)/sqrt3 udc in
     * double for random duties and bus voltages; and the round trip
     * through dsp_svm_ovm (inside the hexagon, udc = 1) gives alpha-beta back. */
    {
        uint32_t g = 31337;
#define R16() (g = g * 1664525u + 1013904223u, (int16_t)(g >> 16))
        double w = 0, wr = 0;
        for (int k = 0; k < 300000; k++) {
            dsp_3ph_t d = {(frac16)(R16() & 0x7fff), (frac16)(R16() & 0x7fff), (frac16)(R16() & 0x7fff)};
            frac16 udc = R16();
            dsp_2ph_t o;
            mc_phvolt(&d, udc, &o);
            double ea = (2.0 * d.a - d.b - d.c) / 3 * udc / 32768, eb = (d.b - d.c) / sqrt(3) * udc / 32768;
            w = fmax(w, fmax(fabs(o.alpha - ea), fabs(o.beta - eb)));
            dsp_2ph_t x = {(frac16)(R16() / 2), (frac16)(R16() / 2)}, y;
            if (dsp_svm_ovm(&x, &d) == 32767) {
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
            dsp_3ph_t d = {rnd16() & 0x7fff, rnd16() & 0x7fff, rnd16() & 0x7fff};
            if (k & 1)
                d.b = d.a + (rnd16() & 255) - 128 < 0 ? 0 : d.a;   /* near ties */
            frac16 tmin = 1000 + (rnd16() & 1023), toff = tmin / 2;
            dsp_3ph_t i = {rnd16() / 4, rnd16() / 4, 0};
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
            dsp_3ph_t r;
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

    /* sin/cos encoder: tracks with offset and gain errors (corrected by the
     * calibration), the counter's edges early or late by up to a fifth of a
     * quadrant; interpolated position against the true one (atan2's error,
     * a few LSB of the period), count always consistent, signal loss. */
    {
        double worst = 0;
        int cbad = 0, fbad = 0;
        mc_sinenc_t e = {FRAC16(0.05), FRAC16(-0.03), (frac16)(16384 / 0.8), (frac16)(16384 / 0.9),
                         FRAC16(0.1), 0, 0, 0};
        for (int k = 0; k < 200000; k++) {
            double turns = k * 0.0137 - 300.0;          /* signal periods, both signs of count */
            double ph = 2 * M_PI * turns;
            frac16 s = FRAC16(0.8 * 0.6 * sin(ph) + 0.05), c = FRAC16(0.9 * 0.6 * cos(ph) - 0.03);
            double qpos = turns * 4 + 0.2 * sin(k * 0.7);       /* counter, jittered edges */
            uint16_t cnt = (uint16_t)(int64_t)floor(qpos + 4096);
            if (mc_sinenc(&e, s, c, cnt))
                fbad++;
            double got = (e.cnt >> 2) + (uint16_t)e.phi / 65536.0;
            double want = fmod(turns + 1024, 16384);
            worst = fmax(worst, fabs(remainder(got - want, 16384)) * 65536);
            if (((uint16_t)e.phi >> 14) != (e.cnt & 3))
                cbad++;
        }
        mc_sinenc(&e, FRAC16(0.05), FRAC16(-0.03), 0);          /* both tracks at their offsets */
        int ok = mc_sinenc(&e, FRAC16(0.05), FRAC16(0.5), 0) == 0;    /* amplitude^2 0.35 > 0.1 */
        printf("%-14s position within %.1f LSB of a period (1/65536), count/angle mismatches %d, "
               "false faults %d\n", "sinenc", worst, cbad, fbad);
        if (worst > 8 || cbad || fbad || mc_sinenc(&e, FRAC16(0.05), FRAC16(-0.03), 0) != 1 || !ok)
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

    /* dq decoupling: against the formula in double, away from saturation */
    {
        double w = 0;
        for (int k = 0; k < 200000; k++) {
            mc_decoup_t c = {(frac16)(rand() % 65536 - 32768), (frac16)(rand() % 65536 - 32768),
                             (frac16)(rand() % 65536 - 32768), (frac16)(rand() % 65536 - 32768),
                             {(frac16)(rand() % 16384 - 8192), (frac16)(rand() % 16384 - 8192)}};
            dsp_dq_t u = {(frac16)(rand() % 16384 - 8192), (frac16)(rand() % 16384 - 8192)}, u0 = u;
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

    /* torque: against (psi + dl id) iq 2^sh in double over random currents
     * (every shift, saturation checked); for an interior PMSM, the MTPA
     * point of mc_mtpa gives the most torque on its current circle. */
    {
        double w = 0;
        uint32_t s = 12345;
#define TRND() (s = s * 1103515245u + 12345u, (frac16)(s >> 16))
        for (int n = 0; n < 400000; n++) {
            mc_torque_t k = {TRND(), TRND(), n & 3};
            dsp_dq_t i = {TRND(), TRND()};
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
            dsp_dq_t m = {mc_mtpa(8192, (frac16)iq), (frac16)iq};
            double mag = hypot(m.d, m.q), a0 = atan2(m.q, m.d);
            frac16 tm = mc_torque(&k, &m);
            for (int j = -1; j <= 1; j += 2) {
                double a = a0 + j * 0.05;
                dsp_dq_t o = {(frac16)lrint(mag * cos(a)), (frac16)lrint(mag * sin(a))};
                worse += mc_torque(&k, &o) > tm;
            }
        }
        printf("%-14s MTPA point beats +/-0.05 rad on its current circle: %d of 24 exceptions\n",
               "torque", worse);
        if (worse)
            fail = 1;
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
                    je = da > 0 ? dsp_div(j.tq, (frac16)da) : 32767;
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
                dsp_dq_t u = {FRAC16(0.2), FRAC16(ks * (0.6 + 0.5 * id))};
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
            frac16 th = dsp_atan2(vb, va), dth = (frac16)(uint16_t)(th - o.th);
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

    /* mtpv: random inputs against the definition (built on dsp_div and
     * dsp_sqrt); then an IPM with ld 0.5, lq 1, psi 0.5 (k 0.5) over flux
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
            long q = labs(dsp_div(m.vmax, w));
            long f = q > 32767 ? 32767 : q;
            long kf = (long)floor(2.0 * m.k * f / 65536);
            frac16 h = dsp_sqrt((frac32)((long)floor((double)m.psi * m.psi / 8) + kf * kf));
            long psid = -dsp_div((frac16)floor((double)kf * f / 65536), (frac16)((m.psi >> 2) + h));
            frac16 psiq = dsp_sqrt((frac32)(2 * ((double)f * f - (double)psid * psid)));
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

    /* ipd: random inputs against the definition (the angle through
     * dsp_atan2); then synthetic pulse currents I0 + I2 cos 2(phi - th) +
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
                t[h] = dsp_atan2((frac16)b, (frac16)a);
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
            dsp_3ph_t in = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG()};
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
                dsp_3ph_t in = {(frac16)lround(a * 32768 + PLCG() % 401 - 200), (frac16)lround(b * 32768 + PLCG() % 401 - 200),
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
            dsp_3ph_t in = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG()}, out;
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
        dsp_3ph_t out;
        while (t.st == 0) {
            dsp_3ph_t in = {(frac16)(500 + PLCG() % 201 - 100), (frac16)(-300 + PLCG() % 201 - 100),
                           (frac16)(1200 + PLCG() % 201 - 100)};
            st1 = mc_ofs(&t, &in, &out);
            calls++;
        }
        dsp_3ph_t in = {10500, -300, 1200};
        mc_ofs(&t, &in, &out);
        f = (mc_ofs_t){10, 1000, 0, 0, {0, 0, 0}, 0, {0, 0, 0}};
        for (int n = 0; n < 1024; n++) {
            dsp_3ph_t g = {(frac16)(500 + PLCG() % 201 - 100), (frac16)(-300 + PLCG() % 201 - 100),
                          (frac16)(1200 + PLCG() % 201 - 100)};
            dsp_3ph_t o2;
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
            frac16 th = dsp_atan2((frac16)((ds * amp[1]) >> 15), (frac16)((dc * amp[0]) >> 15));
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
            double d1 = remainder((dsp_atan2(sn, cs) - want) / 32768 * M_PI, 2 * M_PI) * 180 / M_PI;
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
                        w.l = dsp_div(w.cl, (frac16)(avg > 32767 ? 32767 : avg));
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
                        w.r = dsp_div((frac16)SAT16(va - w.va0), (frac16)SAT16(ia - w.ia0));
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
            dsp_dq_t v = {(frac16)PLCG(), (frac16)PLCG()}, i = {(frac16)PLCG(), (frac16)PLCG()};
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
                    frac16 mag = dsp_sqrt((frac32)(m2 > INT32_MAX ? INT32_MAX : m2));
                    x.psi = dsp_div(mag, (frac16)(aw > 32767 ? 32767 : aw));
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
            dsp_dq_t v = {(frac16)lrint(32768 * (c * vd + sn * vq + nz[0])), (frac16)lrint(32768 * (-sn * vd + c * vq + nz[1]))};
            dsp_dq_t i = {(frac16)lrint(32768 * (c * id + sn * iq + nz[2])), (frac16)lrint(32768 * (-sn * id + c * iq + nz[3]))};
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
            dsp_dq_t v = {(frac16)PLCG(), (frac16)PLCG()};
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
            dsp_dq_t v = {(frac16)lrint(-0.3 * w * iref * 32767), (frac16)lrint((0.6 * w + 0.1 * iref) * 32767)};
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
     * dsp_svm duties of a rotating vector m = 0.8 with currents 0.5 lagging
     * by 0 .. 90 degrees: idc must stay within 4 LSB of sqrt3 / 2 m I
     * cos(phi) at every angle (power balance with the AC side). */
    {
        long bad = 0;
        uint32_t s = 2468;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            dsp_3ph_t d = {(frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff)};
            dsp_3ph_t i = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG()};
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
                dsp_2ph_t ab = {(frac16)lrint(0.8 * cos(th) * 32767), (frac16)lrint(0.8 * sin(th) * 32767)};
                dsp_3ph_t d, i = {(frac16)lrint(0.5 * cos(th - ph) * 32767),
                                 (frac16)lrint(0.5 * cos(th - ph - 2 * M_PI / 3) * 32767),
                                 (frac16)lrint(0.5 * cos(th - ph + 2 * M_PI / 3) * 32767)};
                dsp_svm(&ab, &d);
                double e = fabs(mc_idc(&d, &i) - sqrt(3) / 2 * 0.8 * 0.5 * cos(ph) * 32768);
                worst = e > worst ? e : worst;
            }
        printf("%-14s %ld mismatches (300k random); svm duties, m 0.8, I 0.5, phi 0 .. 90 deg: within %.2f LSB of "
               "sqrt3/2 m I cos phi\n", "idc", bad, worst);
        if (bad || worst > 4)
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
            dsp_2ph_t p = {(frac16)PLCG(), (frac16)PLCG()};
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
            dsp_2ph_t p = {FRAC16(sa), FRAC16(sb)};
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
            dsp_3ph_t i = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG()};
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
                dsp_3ph_t i = {FRAC16(cur[0]), FRAC16(cur[1]), FRAC16(cur[2])};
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

    /* ustep: random step sequences against the definition (dsp_sincos as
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
                dsp_sincos_t sc;
                dsp_sincos((frac16)(uint16_t)(pos + 8192), &sc);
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

    /* rzpwm: random inputs against the definition; then dsp_svm duties of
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
            dsp_3ph_t d = {(frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff)}, d0 = d;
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
                dsp_sincos_t sc;
                dsp_sincos((frac16)(uint16_t)(p * 256), &sc);
                dsp_2ph_t ab = {(frac16)(0.6 * sc.cos), (frac16)(0.6 * sc.sin)};
                dsp_3ph_t d;
                dsp_svm(&ab, &d);
                dsp_3ph_t d0 = d;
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

    /* fwff: random inputs against the definition (dsp_div, dsp_sqrt as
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
            double q = fabs((double)dsp_div(f.vmax, w)), r = fmin(q, 32767);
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

    /* 3-shunt reconstruction: the two phases with the lower duties pass
     * through, the third is minus their sum; consistent currents come back
     * unchanged */
    {
        long bad = 0;
        for (int k = 0; k < 300000; k++) {
            dsp_3ph_t m = {(frac16)(rand() % 40000 - 20000), (frac16)(rand() % 40000 - 20000), 0},
                     d = {(frac16)(rand() % 32768), (frac16)(rand() % 32768), (frac16)(rand() % 32768)}, o;
            if (k & 1)
                d.b = d.a;                              /* ties */
            m.c = (frac16)(-m.a - m.b > 32767 ? 32767 : -m.a - m.b < -32768 ? -32768 : -m.a - m.b);
            dsp_3ph_t mm = m;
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
                dsp_3ph_t cur = {(frac16)i, (frac16)-i, 0}, d = {(frac16)d0, (frac16)d0, (frac16)d0};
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
                dsp_dq_t i = {(frac16)lrint(id * 32768), (frac16)lrint(iq * 32768)};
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
     * phase shift in the windings): dsp_atan2(ys, yc) against the angle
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
                    double a = dsp_atan2(r.ys, r.yc) * M_PI / 32768;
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
            dsp_3ph_t v = {(frac16)lrint((0.5 + E * sin(th) + 0.002 * BRND2()) * 32768),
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
        dsp_3ph_t z = {16384, 16384, 16384};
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
    /* angchk: random inputs and states against the definition; then an
     * encoder mounted 5 degrees off against an observer with +-3 degrees
     * of noise at speed 0.2 (200 counts per call), tol 20 degrees, nmax
     * 50, sh 10: no fault in 20000 calls and the offset found within
     * 0.1 degree; the encoder then freezes (broken cable): |d| passes tol
     * after 23 +- 3 calls (noise), fault 50 later; below wmin a random observer
     * angle never faults. */
    {
        long bad = 0;
        uint32_t s = 61800;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_angchk_t c = {(frac32)((uint32_t)PLCG() << 16 | PLCG()), (frac16)PLCG(), (frac16)PLCG(),
                             (int16_t)(PLCG() & 15), (int16_t)(PLCG() % 20 - 3), (int16_t)(PLCG() % 20),
                             (int16_t)(PLCG() & 1), 0};
            if ((r & 7) == 3)
                c.cnt = 32767, c.nmax = 32767;
            if ((r & 7) == 5)
                c.wmin = (frac16)(PLCG() & 0x3fff);
            for (int n = 0; n < 100; n++) {
                uint16_t t1 = (uint16_t)PLCG(), t2 = (uint16_t)PLCG();
                frac16 w = (frac16)PLCG();
                if ((n & 31) == 17)
                    w = -32768;
                if ((n & 15) == 9)
                    t2 = (uint16_t)(t1 + 32768);
                int d = (int16_t)(uint16_t)(t1 - t2), cnt = c.cnt, fault = c.fault;
                double o = c.o;
                if (abs(w) < c.wmin)
                    cnt = 0;
                else {
                    o += floor((d * 65536.0 - o) / ldexp(1, c.sh));
                    if (abs(d) > c.tol)
                        cnt = cnt < 32767 ? cnt + 1 : 32767;
                    else if (cnt > 0)
                        cnt--;
                    if (cnt >= c.nmax)
                        fault = 1;
                }
                int y = mc_angchk(&c, t1, t2, w);
                bad += y != fault || c.fault != fault || c.cnt != cnt || c.o != o || c.d != d;
            }
        }
#undef PLCG
        uint32_t q = 5;
        mc_angchk_t c = {0, 3641, FRAC16(0.05), 10, 50, 0, 0, 0};
        uint16_t th = 0, enc = 0;
        int f0 = 0, when = -1, slow = 0;
        double off = 0;
        for (int n = 0; n < 20200; n++) {
            th = (uint16_t)(th + 200);
            q = q * 1103515245u + 12345u;
            if (n < 20000)
                enc = (uint16_t)(th + 910);
            uint16_t obs = (uint16_t)(th + (int)((q >> 16) % 1093) - 546);
            int f = mc_angchk(&c, enc, obs, FRAC16(0.2));
            if (n == 19999)
                f0 = f, off = (c.o / 65536.0 - 910) * 360 / 65536;
            if (n >= 20000 && f && when < 0)
                when = n - 20000 + 1;
        }
        mc_angchk_t z = {0, 3641, FRAC16(0.05), 10, 50, 0, 0, 0};
        for (int n = 0; n < 20000; n++) {
            q = q * 1103515245u + 12345u;
            slow |= mc_angchk(&z, (uint16_t)(n * 10), (uint16_t)(q >> 16), FRAC16(0.01));
        }
        printf("%-14s %ld mismatches (300k random); 5 deg misalignment: %s, offset error %.3f deg; frozen encoder: "
               "fault after %d calls; below wmin: %s\n", "angchk", bad, f0 ? "FAULT" : "no fault", off, when,
               slow ? "FAULT" : "no fault");
        if (bad || f0 || fabs(off) > 0.1 || when < 70 || when > 76 || slow)
            fail = 1;
    }
    /* ctune: random parameters against the definition (pi's other
     * fields untouched); then R 0.1, L / Ts 4 and 100, wc Ts 0.05: the
     * gains, and a Q15 R-L plant under dsp_pi with them: a current step
     * reaches 63 % in 1 / (wc Ts) = 20 samples (+-2) without overshoot;
     * L / Ts 1000 at wc Ts 0.1 must report saturation. */
    {
        long bad = 0;
        uint32_t s = 2207;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 300000; r++) {
            mc_ctune_t t = {(frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() & 15),
                            (frac16)(PLCG() & 0x7fff)};
            if ((r & 7) == 1)
                t.wc = (frac16)(PLCG() & 0x3ff);
            dsp_pi_t p = {1, 2, 3, 4, 5, 6, 7};
            int y = mc_ctune(&t, &p);
            double kpx = floor(2.0 * t.l * t.wc / ldexp(1, 16 - t.lsh)), kix = floor(2.0 * t.r * t.wc / 65536);
            int sh = 0;
            while (floor(kpx / ldexp(1, sh)) > 32767 && sh < 3)
                sh++;
            double kp = floor(kpx / ldexp(1, sh)), ki = floor(kix / ldexp(1, sh));
            int want = kp > 32767 ? -1 : sh;
            bad += y != want || p.kp != fmin(kp, 32767) || p.ki != ki || p.sh != sh || p.upper != 4 ||
                   p.lower != 5 || p.pad != 6 || p.integ != 7;
        }
#undef PLCG
        int t63[2], over[2], kp[2], ki[2], sh[2];
        for (int sc = 0; sc < 2; sc++) {
            double lpu = sc ? 100 : 4;
            mc_ctune_t t = {FRAC16(0.1), sc ? 25600 : 16384, sc ? 7 : 3, FRAC16(0.05)};
            dsp_pi_t p = {0, 0, 0, 32767, -32768, 0, 0};
            sh[sc] = mc_ctune(&t, &p);
            kp[sc] = p.kp, ki[sc] = p.ki;
            double i = 0, peak = 0;
            t63[sc] = -1;
            for (int k = 0; k < 400; k++) {
                frac16 v = dsp_pi(&p, (frac16)(FRAC16(0.2) - FRAC16(i)));
                i += (v / 32768.0 - 0.1 * i) / lpu;
                peak = fmax(peak, i);
                if (t63[sc] < 0 && i >= 0.2 * (1 - exp(-1)))
                    t63[sc] = k + 1;
            }
            over[sc] = peak > 0.2 * 1.01;
        }
        mc_ctune_t big = {FRAC16(0.1), 31250, 15, FRAC16(0.1)};
        dsp_pi_t pb = {0, 0, 0, 0, 0, 0, 0};
        int sat = mc_ctune(&big, &pb);
        printf("%-14s %ld mismatches (300k random); L/Ts 4: kp %d ki %d sh %d, 63 %% after %d samples%s; L/Ts 100: "
               "kp %d sh %d, 63 %% after %d%s; L/Ts 1000: %s\n", "ctune", bad, kp[0], ki[0], sh[0], t63[0],
               over[0] ? " OVERSHOOT" : "", kp[1], sh[1], t63[1], over[1] ? " OVERSHOOT" : "",
               sat < 0 ? "saturated" : "not flagged");
        if (bad || abs(t63[0] - 20) > 2 || abs(t63[1] - 20) > 2 || over[0] || over[1] || sh[0] != 0 ||
            sh[1] != 3 || sat >= 0 || pb.kp != 32767)
            fail = 1;
    }
    /* fid: random states and inputs against the definition (sums at the
     * saturation limits); then a load needing t = 0.1 sign(w) + 0.3 w
     * with +-0.02 noise in t, speeds +-0.2 .. +-0.8 held 500 samples
     * each, 32 sweeps (128k samples), shc 12, shb 10: tc within 2 % of
     * 0.1, kb within 1 % of 0.3; inside the stiction band nothing
     * changes. */
    {
        long bad = 0;
        uint32_t s = 7741;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_fid_t f = {(int32_t)((uint32_t)PLCG() << 16 ^ (uint32_t)PLCG()),
                          (int32_t)((uint32_t)PLCG() << 16 ^ (uint32_t)PLCG()), (int16_t)(PLCG() & 15),
                          (int16_t)(PLCG() & 15), (frac16)(PLCG() & 0x7fff), 0};
            if ((r & 7) == 3)
                f.tcl = 2147483647 - (PLCG() & 0xffff), f.kbl = -2147483647 + (PLCG() & 0xffff);
            if ((r & 7) == 5)
                f.wmin = (frac16)(PLCG() & 0xff);
            for (int n = 0; n < 100; n++) {
                frac16 w = (frac16)PLCG(), t = (frac16)PLCG();
                if ((n & 15) == 9)
                    w = t = -32768;
                int sg = w > f.wmin ? 1 : w < -f.wmin ? -1 : 0;
                double tc = floor(f.tcl / 65536.0), kb = floor(f.kbl / 65536.0);
                double p = fmin(32767, fmax(-32768, tc * sg + floor(kb * w / 32768)));
                double e = fmin(32767, fmax(-32768, t - p));
                double tcl = f.tcl, kbl = f.kbl;
                if (sg) {
                    tcl = fmin(2147483647.0, fmax(-2147483648.0, tcl + sg * floor(e * 65536 / ldexp(1, f.shc))));
                    kbl = fmin(2147483647.0, fmax(-2147483648.0, kbl + floor(2 * e * w / ldexp(1, f.shb))));
                }
                int y = mc_fid(&f, w, t);
                bad += y != e || f.e != e || f.tcl != tcl || f.kbl != kbl;
            }
        }
        mc_fid_t f = {0, 0, 12, 10, FRAC16(0.05), 0};
        int frozen = 1;
        for (int sw = 0; sw < 32; sw++)
            for (int k = 0; k < 8; k++) {
                static const double sp[8] = {0.2, -0.6, 0.8, -0.4, 0.4, -0.8, 0.6, -0.2};
                double w = sp[(k + sw) & 7];
                for (int n = 0; n < 500; n++) {
                    double t = 0.1 * (w > 0 ? 1 : -1) + 0.3 * w + 0.02 * (PLCG() / 32768.0 - 0.5);
                    mc_fid(&f, FRAC16(w), FRAC16(t));
                }
            }
        mc_fid_t g = f;
        for (int n = 0; n < 1000; n++) {
            frac16 w = (frac16)(PLCG() % 1638);
            mc_fid(&g, w, (frac16)PLCG());
        }
        frozen = g.tcl == f.tcl && g.kbl == f.kbl;
#undef PLCG
        double tc = (f.tcl >> 16) / 32768.0, kb = (f.kbl >> 16) / 32768.0;
        printf("%-14s %ld mismatches (300k random); Coulomb 0.1 + viscous 0.3 with noise, 32 sweeps of +-0.2 .. "
               "+-0.8: tc %.4f kb %.4f; stiction band frozen: %s\n", "fid", bad, tc, kb, frozen ? "yes" : "no");
        if (bad || fabs(tc - 0.1) > 0.002 || fabs(kb - 0.3) > 0.003 || !frozen)
            fail = 1;
    }
    /* gfd: random inputs and states against the definition (counters at
     * 32767, sums that saturate); then balanced 0.8 currents at 50 Hz
     * (fs 10 kHz) with +-0.01 noise per phase: no trip in 1 s; a 0.05
     * leak to earth (sinusoidal, mean |i0| 0.032 > ilo 0.02, nlo 500):
     * slow trip only, within 0.15 s; a 0.5 earth short (ihi 0.3, nhi 3):
     * fast trip within 4 samples of where |i0| first exceeds 0.3. */
    {
        long bad = 0;
        uint32_t s = 3331;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_gfd_t g = {(int32_t)((uint32_t)PLCG() << 15 ^ (uint32_t)PLCG()), (int16_t)(PLCG() & 15),
                          (frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() % 50), (frac16)(PLCG() & 0x7fff),
                          (int16_t)(PLCG() % 20), (int16_t)(PLCG() % 60), (int16_t)(PLCG() % 30),
                          (int16_t)(PLCG() & 3), 0};
            if ((r & 7) == 3)
                g.clo = g.chi = 32767, g.nlo = g.nhi = 32767;
            for (int n = 0; n < 100; n++) {
                dsp_3ph_t i = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG()};
                if ((r & 3) == 1)
                    i.c = (frac16)(-i.a - i.b + PLCG() % 400 - 200);
                double i0 = fmin(32767, fmax(-32768, (double)i.a + i.b + i.c)), a0 = fmin(32767, fabs(i0));
                double m = g.m + floor((a0 * 65536 - g.m) / ldexp(1, g.sh));
                int chi = a0 > g.ihi ? (g.chi < 32767 ? g.chi + 1 : 32767) : 0;
                int clo = floor(m / 65536) > g.ilo ? (g.clo < 32767 ? g.clo + 1 : 32767) : 0;
                int trip = g.trip | (chi >= g.nhi) | (clo >= g.nlo) << 1;
                int y = mc_gfd(&g, &i);
                bad += y != trip || g.trip != trip || g.m != m || g.chi != chi || g.clo != clo || g.i0 != i0;
            }
        }
        int trips[3], when[3];
        for (int sc = 0; sc < 3; sc++) {
            mc_gfd_t g = {0, 6, FRAC16(0.02), 500, FRAC16(0.3), 3, 0, 0, 0, 0};
            double leak = sc == 1 ? 0.05 : sc == 2 ? 0.5 : 0;
            trips[sc] = 0, when[sc] = -1;
            int first = -1;
            for (int k = 0; k < 10000; k++) {
                double t = 2 * M_PI * 50 * k / 10000.0;
                double n1 = 0.01 * (PLCG() / 32768.0 - 1), n2 = 0.01 * (PLCG() / 32768.0 - 1),
                       n3 = 0.01 * (PLCG() / 32768.0 - 1);
                double ia = 0.8 * sin(t) + n1, ib = 0.8 * sin(t - 2 * M_PI / 3) + n2;
                double ic = 0.8 * sin(t + 2 * M_PI / 3) + n3 + leak * sin(t + 0.3);
                dsp_3ph_t i = {FRAC16(ia), FRAC16(ib), FRAC16(ic)};
                if (first < 0 && fabs(leak * sin(t + 0.3)) > 0.3)
                    first = k;
                int y = mc_gfd(&g, &i);
                if (y && when[sc] < 0)
                    when[sc] = k - (sc == 2 ? first : 0);
            }
            trips[sc] = g.trip;
        }
#undef PLCG
        printf("%-14s %ld mismatches (300k random); healthy: trip %d; 5 %% leak: trip %d after %.3f s; 50 %% short: "
               "trip %d, %d samples after |i0| > ihi\n", "gfd", bad, trips[0], trips[1], when[1] / 10000.0, trips[2],
               when[2]);
        if (bad || trips[0] || trips[1] != 2 || when[1] > 1500 || !(trips[2] & 1) || when[2] < 0 || when[2] > 4)
            fail = 1;
    }
    /* spdlim: random inputs and states against the definition; then an
     * inertia (w += 0.002 (out + load) per call), wlim 0.6, kp 1 with
     * sh 4 (16 per unit of margin), wtrip 0.7 for 20 calls: a +0.5 torque
     * command from standstill settles at wlim (within 0.002, overshoot
     * below 0.005), the same for -0.5; an overhauling load of 0.9 is held
     * below wtrip by braking; one of 1.2 (more than full braking) trips. */
    {
        long bad = 0;
        uint32_t s = 4421;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_spdlim_t l = {(frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() & 15),
                             (frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() % 30), (int16_t)(PLCG() % 40),
                             (int16_t)(PLCG() & 1), 0};
            if ((r & 7) == 3)
                l.cnt = 32767, l.n = 32767;
            for (int n = 0; n < 100; n++) {
                frac16 t = (frac16)PLCG(), w = (frac16)PLCG();
                if ((n & 15) == 9)
                    w = -32768;
                if ((n & 15) == 10)
                    t = -32768;
                double aw = fabs((double)w), e = fmin(32767, fmax(-32768, l.wlim - aw));
                double lim = fmin(32767, fmax(-32768, floor(l.kp * e / ldexp(1, 15 - l.sh))));
                double a = w < 0 ? -(double)t : t, out = t;
                if (a > lim)
                    out = w < 0 ? fmin(32767, -lim) : lim;
                int cnt = aw > l.wtrip ? (l.cnt < 32767 ? l.cnt + 1 : 32767) : 0;
                int trip = l.trip | (cnt >= l.n);
                int y = mc_spdlim(&l, t, w);
                bad += y != out || l.lim != lim || l.cnt != cnt || l.trip != trip;
            }
        }
#undef PLCG
        double fin[4], peak[4];
        int trips[4];
        for (int sc = 0; sc < 4; sc++) {
            static const double tref[4] = {0.5, -0.5, 0, 0}, load[4] = {0, 0, 0.9, 1.2};
            mc_spdlim_t l = {FRAC16(0.6), 32767, 4, FRAC16(0.7), 20, 0, 0, 0};
            double w = sc >= 2 ? 0.55 : 0;
            peak[sc] = 0;
            for (int k = 0; k < 4000; k++) {
                int o = mc_spdlim(&l, FRAC16(tref[sc]), FRAC16(fmax(-1, fmin(0.9999, w))));
                w += 0.002 * (o / 32768.0 + load[sc]);
                peak[sc] = fmax(peak[sc], fabs(w));
            }
            fin[sc] = fabs(w);
            trips[sc] = l.trip;
        }
        printf("%-14s %ld mismatches (300k random); +0.5: settles at %.4f (peak %.4f), -0.5: %.4f; overhauling 0.9: "
               "held at %.4f, %s; 1.2: %s\n", "spdlim", bad, fin[0], peak[0], fin[1], fin[2],
               trips[2] ? "TRIP" : "no trip", trips[3] ? "TRIP" : "no trip");
        if (bad || fabs(fin[0] - 0.6) > 0.002 || peak[0] > 0.605 || fabs(fin[1] - 0.6) > 0.002 || trips[0] ||
            trips[1] || trips[2] || fin[2] > 0.7 || !trips[3])
            fail = 1;
    }
    /* dcbrake: random states, commands and speeds against the
     * definition; then a coasting motor (w -= 0.0004 i per call while
     * braking, from 0.5), td 200, idc 0.6 in steps of 0.01, wstop 0.01 for
     * 100 calls, ihold 0.1: zero for exactly 200 calls, at idc after 60
     * more (60 steps of 328 pass 19661: call 259), the motor stops and after 100 calls at or below wstop the
     * current drops to ihold; dropping the command mid-brake gives 0 and
     * a new command starts over with the demagnetising wait. */
    {
        long bad = 0;
        uint32_t s = 8803;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_dcbrake_t b = {(int16_t)(PLCG() % 50), (frac16)(PLCG() & 0x7fff), (frac16)(1 + PLCG() % 3000),
                              (frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() % 50), (frac16)(PLCG() & 0x7fff),
                              (int16_t)(PLCG() % 6), (int16_t)(PLCG() % 40), (frac16)(PLCG() & 0x7fff)};
            for (int n = 0; n < 100; n++) {
                int cmd = (PLCG() & 31) != 7;
                frac16 w = (frac16)((n & 1) ? PLCG() : PLCG() % 2000 - 1000);
                if ((n & 15) == 9)
                    w = -32768;
                mc_dcbrake_t m = b;
                if (!cmd)
                    m.st = m.cnt = m.i = 0;
                else {
                    if (m.st == 0)
                        m.st = 1, m.cnt = 0, m.i = 0;
                    if (m.st == 1) {
                        if (++m.cnt >= m.td)
                            m.st = 2, m.cnt = 0;
                    } else if (m.st == 2) {
                        long i = (long)m.i + m.step;
                        if (i >= m.idc)
                            i = m.idc, m.st = 3;
                        m.i = (frac16)i;
                    } else if (m.st == 3) {
                        if (labs((long)w) <= m.wstop) {
                            if (++m.cnt >= m.tb)
                                m.st = 4, m.i = m.ihold;
                        } else
                            m.cnt = 0;
                    }
                }
                int y = mc_dcbrake(&b, (int16_t)cmd, w);
                bad += y != (cmd ? m.i : 0) || b.st != m.st || b.cnt != m.cnt || b.i != m.i;
            }
        }
#undef PLCG
        mc_dcbrake_t b = {200, FRAC16(0.6), FRAC16(0.01), FRAC16(0.01), 100, FRAC16(0.1), 0, 0, 0};
        double w = 0.5;
        int zero_calls = 0, at_idc = -1, stopped = -1, held = -1, k;
        for (k = 0; k < 3000; k++) {
            int i = mc_dcbrake(&b, 1, FRAC16(w));
            if (k < 200 && i == 0)
                zero_calls++;
            if (at_idc < 0 && i == FRAC16(0.6))
                at_idc = k;
            w = fmax(0, w - 0.0004 * i / 32768.0);
            if (stopped < 0 && w <= 0.01)
                stopped = k;
            if (held < 0 && i == FRAC16(0.1))
                held = k;
        }
        int cancel = mc_dcbrake(&b, 0, 0), restart = mc_dcbrake(&b, 1, FRAC16(0.3));
        printf("%-14s %ld mismatches (300k random); %d calls demagnetising, idc reached at call %d, stopped at %d, "
               "holding current from %d; cancel %d, restart %d (st %d)\n", "dcbrake", bad, zero_calls, at_idc,
               stopped, held, cancel, restart, b.st);
        if (bad || zero_calls != 200 || at_idc != 259 || stopped < 0 || held != stopped + 100 || cancel ||
            restart || b.st != 1)
            fail = 1;
    }
    /* therm: random inputs and states against the definition; then the
     * fixed-point model against the same two-node model in double
     * precision (1.0 = 200 C, ambient 25 C, one call a second): rated
     * current 0.5 at speed 0.5 for 4 hours settles within 0.2 K of it;
     * then 10 minutes of twice the rated current at standstill (no fan)
     * trip at 155 C within 1 % of the double model's time, and cooling down
     * clears the trip below 140 C, again within 1 %. */
    {
        long bad = 0;
        uint32_t s = 9127;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
#define S16(x) fmax(fmin((x), 32767.0), -32768.0)
#define P16(a, b) floor(2.0 * (a) * (b) / 65536)
        for (int k = 0; k < 300000; k++) {
            mc_therm_t t;
            frac16 *f = &t.kcu;
            for (int j = 0; j < 14; j++)
                f[j] = (frac16)((k & 3) == 1 ? (PLCG() & 0x1ff) : PLCG());
            t.trip = PLCG() & 1;
            t.rw = (int32_t)(((uint32_t)PLCG() << 16) | (uint32_t)(PLCG() & 0xffff));
            t.rf = (int32_t)(((uint32_t)PLCG() << 16) | (uint32_t)(PLCG() & 0xffff));
            frac16 id = (frac16)PLCG(), iq = (frac16)PLCG(), w = (frac16)PLCG();
            if ((k & 7) == 3)
                id = iq = w = -32768;
            mc_therm_t o = t;
            int y = mc_therm(&t, id, iq, w);
            double dw = floor(o.rw / 65536.0), df = floor(o.rf / 65536.0);
            double tt = S16(o.ta + dw);
            double isq = S16(floor((2.0 * id * id + 2.0 * iq * iq) / 65536));
            double g = S16(P16(o.kcu, isq)), h = S16(P16(g, o.alpha));
            double pcu = S16(floor((2.0 * h * tt + g * 65536) / 65536));
            double pfe = S16(P16(o.kfe, S16(P16(w, w))));
            double p = S16(pcu + pfe);
            double kc = S16(floor((2.0 * o.kv * S16(fabs((double)w)) + o.kfa * 65536.0) / 65536));
            double d = S16(dw - df);
            double rw = fmax(fmin(o.rw + 2.0 * o.kw * p - 2.0 * o.kwf * d, 2147483647.0), -2147483648.0);
            double rf = fmax(fmin(o.rf + 2.0 * o.kfw * d - 2.0 * kc * df, 2147483647.0), -2147483648.0);
            double tw = S16(o.ta + floor(rw / 65536)), tf = S16(o.ta + floor(rf / 65536));
            int trip = tw >= o.tlim ? 1 : tw < o.thys ? 0 : o.trip;
            bad += y != tw || t.tw != tw || t.tf != tf || t.rw != rw || t.rf != rf || t.trip != trip;
        }
#undef P16
#undef S16
#undef PLCG
        /* the scenario: winding time constant about 300 s, frame 40 min
         * without and 20 min with the fan */
        mc_therm_t t = {8192, FRAC16(0.854), 1000, 224, 110, 14, 14, 28, FRAC16(0.125), FRAC16(0.775),
                        FRAC16(0.7), 0, 0, 0, 0, 0};
        double xw = 0, xf = 0;          /* rises, the same model in double */
        int trip_f = -1, trip_d = -1, clr_f = -1, clr_d = -1, dtrip = 0;
        double ss_err = 0;
        for (int k = 0; k < 4 * 3600 + 30000; k++) {
            int phase = k < 4 * 3600 ? 0 : k < 4 * 3600 + 600 ? 1 : 2;
            double i = phase == 0 ? 0.5 : phase == 1 ? 1.0 : 0, w = phase == 0 ? 0.5 : 0;
            frac16 fi = i >= 1 ? 32767 : FRAC16(i);
            int y = mc_therm(&t, fi, 0, FRAC16(w));
            double ta = t.ta / 32768.0, ii = fi / 32768.0;
            double pd = t.kcu / 32768.0 * ii * ii * (1 + t.alpha / 32768.0 * (ta + xw)) +
                        t.kfe / 32768.0 * w * w;
            double kc = t.kfa + t.kv * w;
            double nw = xw + (t.kw * pd - t.kwf * (xw - xf)) / 32768;
            xf = xf + (t.kfw * (xw - xf) - kc * xf) / 32768;
            xw = nw;
            if (k == 4 * 3600 - 1)
                ss_err = fabs(y / 32768.0 - (ta + xw)) * 200;
            if (phase == 1 && trip_f < 0 && t.trip)
                trip_f = k - 4 * 3600;
            if (phase == 1 && !dtrip && ta + xw >= t.tlim / 32768.0)
                dtrip = 1, trip_d = k - 4 * 3600;
            if (phase == 2 && clr_f < 0 && !t.trip)
                clr_f = k - 4 * 3600 - 600;
            if (phase == 2 && dtrip && ta + xw < t.thys / 32768.0)
                dtrip = 0, clr_d = k - 4 * 3600 - 600;
        }
        printf("%-14s %ld mismatches (300k random); rated load 4 h: %.3f K from the double model; 2x overload "
               "trips after %d s (double %d), clears after %d s cooling (double %d)\n", "therm", bad, ss_err,
               trip_f, trip_d, clr_f, clr_d);
        if (bad || ss_err > 0.2 || trip_f < 0 || trip_d < 0 || clr_f < 0 || clr_d < 0 ||
            fabs(trip_f - trip_d) > 0.01 * trip_d || fabs(clr_f - clr_d) > 0.01 * clr_d)
            fail = 1;
    }
    /* hbrake: random states, inputs and speeds against the definition;
     * then a hoist: the brake opens 30 calls after the release output
     * and closes 20 calls after it drops; tmag 50, topen 40, wstop 0.01
     * for 20 calls, tclose 40, nfb 60. A run (speed ramps to 0.5 and back
     * after the command drops) never leaves the load without torque while
     * the brake is open, nor drives against a closed brake; the release
     * comes exactly tmag calls after the command; a brake that never
     * opens faults nfb calls after the release, the drive then holds
     * tclose calls and stays off; a brake stuck open at idle faults. */
    {
        long bad = 0;
        uint32_t s = 4421;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            mc_hbrake_t b = {(int16_t)(PLCG() % 30), (int16_t)(PLCG() % 30), (frac16)(PLCG() & 0x7fff),
                             (int16_t)(PLCG() % 30), (int16_t)(PLCG() % 30), (int16_t)(PLCG() % 40),
                             (int16_t)(PLCG() % 6), (int16_t)(PLCG() % 40), (int16_t)(PLCG() & 1),
                             (int16_t)((PLCG() & 3) == 1 ? 32767 : PLCG() % 50), (int16_t)((PLCG() & 7) == 1)};
            for (int n = 0; n < 100; n++) {
                int in = PLCG() & 3;
                if ((PLCG() & 7) != 0)
                    in = (in & 2) | 1;
                frac16 w = (frac16)((n & 1) ? PLCG() : PLCG() % 2000 - 1000);
                if ((n & 15) == 9)
                    w = -32768;
                mc_hbrake_t m = b;
                int cmd = in & 1, fb = in >> 1;
                if (fb != m.rel) {
                    if (m.fcnt < 32767)
                        m.fcnt++;
                } else
                    m.fcnt = 0;
                if (m.fcnt >= m.nfb)
                    m.fault = 1;
                if (m.fault && m.st >= 1 && m.st <= 4)
                    m.st = 5, m.rel = 0, m.cnt = 0;
                else if (m.st == 0) {
                    m.rel = 0;
                    if (cmd && !m.fault)
                        m.st = 1, m.cnt = 0;
                } else if (m.st == 1) {
                    if (!cmd)
                        m.st = 0;
                    else if (++m.cnt >= m.tmag)
                        m.rel = 1, m.st = 2, m.cnt = 0;
                } else if (m.st == 2) {
                    if (!cmd)
                        m.rel = 0, m.st = 5, m.cnt = 0;
                    else if (++m.cnt >= m.topen)
                        m.st = 3;
                } else if (m.st == 3) {
                    if (!cmd)
                        m.st = 4, m.cnt = 0;
                } else if (m.st == 4) {
                    if (cmd)
                        m.st = 3;
                    else if (labs((long)w) <= m.wstop) {
                        if (++m.cnt >= m.nstop)
                            m.rel = 0, m.st = 5, m.cnt = 0;
                    } else
                        m.cnt = 0;
                } else if (m.st == 5) {
                    if (++m.cnt >= m.tclose)
                        m.st = 0;
                }
                int want = m.rel | (m.st != 0) << 1 | (m.st == 1 || m.st == 2 || m.st == 5) << 2 | m.fault << 3;
                int y = mc_hbrake(&b, (int16_t)in, w);
                bad += y != want || memcmp(&b, &m, sizeof b) != 0;
            }
        }
#undef PLCG
        /* the hoist */
        mc_hbrake_t b = {50, 40, FRAC16(0.01), 20, 40, 60, 0, 0, 0, 0, 0};
        int open = 0, ocnt = 0, ccnt = 0, unsafe = 0, drag = 0, rel_at = -1, closed_at = -1, off_at = -1, y = 0;
        double w = 0;
        for (int k = 0; k < 3000; k++) {
            int cmd = k >= 100 && k < 1500;
            y = mc_hbrake(&b, (int16_t)(cmd | open << 1), FRAC16(w));
            int rel = y & 1, en = (y >> 1) & 1, hold = (y >> 2) & 1;
            if (rel_at < 0 && rel)
                rel_at = k - 100;
            if (k > 1500 && closed_at < 0 && !rel)
                closed_at = k;
            if (closed_at >= 0 && off_at < 0 && !en)
                off_at = k - closed_at;
            /* the brake's mechanics */
            if (rel) {
                ccnt = 0;
                if (!open && ++ocnt >= 30)
                    open = 1;
            } else {
                ocnt = 0;
                if (open && ++ccnt >= 20)
                    open = 0;
            }
            unsafe += open && !en;
            /* speed reference: 0 when held or stopping, else ramp to 0.5 */
            double wref = (en && !hold && cmd) ? 0.5 : 0;
            if (en && !hold && !open && w != wref)
                drag++;
            if (en && open)
                w += fmax(fmin(wref - w, 0.002), -0.002);
        }
        /* brake that never opens */
        mc_hbrake_t c = {50, 40, FRAC16(0.01), 20, 40, 60, 0, 0, 0, 0, 0};
        int frel = -1, fault_at = -1, foff = -1, restarted = 0;
        for (int k = 0; k < 600; k++) {
            int z = mc_hbrake(&c, 1, 0);
            if (frel < 0 && (z & 1))
                frel = k;
            if (fault_at < 0 && (z & 8))
                fault_at = k;
            if (fault_at >= 0 && foff < 0 && !(z & 2))
                foff = k - fault_at;
            if (foff >= 0 && (z & 2))
                restarted = 1;
        }
        /* brake stuck open at idle */
        mc_hbrake_t d = {50, 40, FRAC16(0.01), 20, 40, 60, 0, 0, 0, 0, 0};
        int z = 0;
        for (int k = 0; k < 61; k++)
            z = mc_hbrake(&d, 2, 0);
        printf("%-14s %ld mismatches (300k random); hoist: release %d calls after the command, %d calls with the "
               "brake open and no torque, %d driving against the brake, closed then off %d calls later; "
               "brake never opens: fault %d calls after the release, off %d calls later%s; stuck open: %s\n",
               "hbrake", bad, rel_at, unsafe, drag, off_at, fault_at - frel, foff, restarted ? ", RESTARTED" : "",
               (z & 8) ? "fault" : "no fault");
        if (bad || rel_at != 50 || unsafe || drag || closed_at < 0 || off_at != 40 || fault_at - frel != 60 ||
            foff != 40 || restarted || !(z & 8) || w > 0.01)
            fail = 1;
    }
    printf("%s\n", fail ? "FAIL" : "ok");
    return fail;
}
