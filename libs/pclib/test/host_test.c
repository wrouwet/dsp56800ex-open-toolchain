/* Host test: every function against a double-precision reference on
 * random and edge-case inputs; prints the worst error in LSB (Q15) and
 * fails if a function exceeds its bound. Build: make host-test */
#define _DEFAULT_SOURCE
#include <complex.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "pclib.h"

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

    /* power: a 50-period sine pair with a phase shift; after settling,
     * Vrms, Irms and P against the exact values (EMA ripple included). */
    {
        pc_pmeas_t m = {0, 0, 0, 12};
        pc_power_t o;
        double va = 0.8, ia = 0.5, ph = 0.6;
        double wv = 0, wi = 0, wp = 0;
        for (int k = 0; k < 100000; k++) {
            double t = 2 * M_PI * k / 200.0;
            pc_pmeas(&m, FRAC16(va * sin(t)), FRAC16(ia * sin(t - ph)));
            if (k > 60000) {
                pc_pmeas_get(&m, &o);
                wv = fmax(wv, fabs(q(o.vrms) - va / sqrt(2)));
                wi = fmax(wi, fabs(q(o.irms) - ia / sqrt(2)));
                wp = fmax(wp, fabs(q(o.p) - va * ia / 2 * cos(ph)));
            }
        }
        printf("%-14s sh 12, 200 samples/period: Vrms %.4f Irms %.4f P %.4f off at most\n", "pmeas",
               wv, wi, wp);
        if (wv > 0.005 || wi > 0.005 || wp > 0.005)
            fail = 1;
        pc_pmeas_t f = {0, 0, 0, 0};                    /* sh 0: last sample, full scale */
        pc_pmeas(&f, -32768, -32768);
        pc_pmeas_get(&f, &o);
        if (o.vrms != 32767 || o.irms != 32767 || o.p != 32767) {
            printf("pmeas full scale: %d %d %d  FAIL\n", o.vrms, o.irms, o.p);
            fail = 1;
        }
    }

    /* THD: 128 samples per period (m 7), synchronised; fundamental 0.5
     * plus harmonics for THD 0 .. 120 %; frms, rms and thd against the
     * exact values (quantisation of the inputs and truncated sums). A
     * full-scale square wave: THD 48.3 %. */
    {
        static const double h[][3] = {{0, 0, 0}, {0.03, 0, 0}, {0.1, 0.05, 0}, {0.2, 0.1, 0.05},
                                      {0.3, 0.2, 0.1}};
        double wf = 0, wr = 0, wt = 0;
        for (int c = 0; c < 6; c++) {
            pc_thd_t t = {7, 0, 0, 0, 0, 0, 0, 0};
            double a1 = c < 5 ? 0.5 : 0.25, want_t = 0, want_r = 0;
            const double *hh = h[c < 5 ? c : 4];
            double scale = c < 5 ? 1.0 : 1.2;          /* > 100 %: harmonics bigger than the fundamental */
            int done = 0;
            for (int k = 0; k < 128 * 3; k++) {
                double ph = 2 * M_PI * k / 128.0 + 0.3;
                double x = a1 * sin(ph) + scale * (hh[0] * sin(3 * ph) + hh[1] * sin(5 * ph + 1) + hh[2] * sin(7 * ph + 2));
                dsp_sincos_t sc = {FRAC16(sin(ph)), FRAC16(cos(ph))};
                done += pc_thd(&t, FRAC16(x), &sc);
            }
            double hr = scale * sqrt(hh[0] * hh[0] + hh[1] * hh[1] + hh[2] * hh[2]) / sqrt(2);
            want_t = hr / (a1 / sqrt(2));
            want_r = sqrt(a1 * a1 / 2 + hr * hr);
            wf = fmax(wf, fabs(q(t.frms) - a1 / sqrt(2)));
            wr = fmax(wr, fabs(q(t.rms) - want_r));
            wt = fmax(wt, fabs(q(t.thd) - fmin(want_t, 32767 / 32768.0)));
            if (done != 3)
                fail = 1;
        }
        pc_thd_t t = {7, 0, 0, 0, 0, 0, 0, 0};
        for (int k = 0; k < 128; k++) {
            double ph = 2 * M_PI * (k + 0.5) / 128.0;
            dsp_sincos_t sc = {FRAC16(sin(ph)), FRAC16(cos(ph))};
            pc_thd(&t, k < 64 ? 32767 : -32768, &sc);
        }
        double sq = sqrt(M_PI * M_PI / 8 - 1);         /* square wave THD */
        printf("%-14s 128 samples/period: frms %.4f, rms %.4f, THD %.4f off at most (0 .. >100 %%); "
               "square wave THD %.4f (%.4f)\n", "thd", wf, wr, wt, q(t.thd), sq);
        if (wf > 0.0005 || wr > 0.0005 || wt > 0.0005 || fabs(q(t.thd) - sq) > 0.001)
            fail = 1;
    }

    /* MPPT P&O on a single-diode PV curve (V, I per unit, Isc 0.9, open
     * circuit near 0.85): Vref must end up oscillating around the maximum
     * power voltage, within a few steps. */
    {
        pc_mppt_t m = {FRAC16(0.3), 64, FRAC16(0.05), FRAC16(0.95), 0, 0};
        double bestv = 0, bestp = 0;
        for (double v = 0; v < 0.9; v += 1e-5) {
            double i = 0.9 - 1e-9 * (exp(v / 0.035) - 1);
            if (i > 0 && v * i > bestp) { bestp = v * i; bestv = v; }
        }
        double lo = 1, hi = 0;
        for (int k = 0; k < 3000; k++) {
            double v = q(m.vref), i = 0.9 - 1e-9 * (exp(v / 0.035) - 1);
            pc_mppt_po(&m, FRAC16(v), FRAC16(i > 0 ? i : 0));
            if (k > 2000) { lo = fmin(lo, q(m.vref)); hi = fmax(hi, q(m.vref)); }
        }
        printf("%-14s MPP at %.4f; Vref settles in [%.4f, %.4f]\n", "mppt_po", bestv, lo, hi);
        if (lo > bestv + 0.01 || hi < bestv - 0.01 || hi - lo > 6 * 64 / 32768.0)
            fail = 1;
    }

    /* MPPT IncCond on the same PV curve. */
    {
        pc_mppt_t m = {FRAC16(0.3), 64, FRAC16(0.05), FRAC16(0.95), 0, 0};
        double lo = 1, hi = 0, bestv = 0.6191;
        for (int k = 0; k < 3000; k++) {
            double v = q(m.vref), i = 0.9 - 1e-9 * (exp(v / 0.035) - 1);
            pc_mppt_ic(&m, FRAC16(v), FRAC16(i > 0 ? i : 0));
            if (k > 2000) { lo = fmin(lo, q(m.vref)); hi = fmax(hi, q(m.vref)); }
        }
        printf("%-14s Vref settles in [%.4f, %.4f] (MPP %.4f)\n", "mppt_ic", lo, hi, bestv);
        if (lo > bestv + 0.01 || hi < bestv - 0.01 || hi - lo > 6 * 64 / 32768.0)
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
            if (pc_pfc_iref(vpi, vin, vr) != ex)
                bad++;
        }
        double worst = 0;
        for (int k = 0; k < 400; k++) {
            double vin = 0.6 * sqrt(2) * sin(2 * M_PI * k / 400);
            frac16 i = pc_pfc_iref(FRAC16(0.25), FRAC16(vin), FRAC16(0.6));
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
        pc_ttpfc_t t = {1000, 512, 0, 0};
        int changes = 0, bad = 0, prev = 0;
        long since = 0, ramp_bad = 0;
        for (long k = 0; k < 4000; k++) {
            g = g * 1664525u + 1013904223u;
            int noise = (int)(g >> 16) % 501 - 250;
            frac16 vac = (frac16)(30000 * sin(2 * M_PI * k / 400) + noise);
            frac16 out = pc_ttpfc(&t, vac, 20000);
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
            frac16 ph = pc_dab_phase((frac16)p);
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
        pc_llc_t c = {2000, 6000, 1000, 2500, 1, 0};
        long bad = 0;
        for (int u = -32768; u < 32768; u++) {
            pc_llc(&c, (frac16)u);
            bad += c.period != 2000 + (u < 0 ? 0 : (long)floor(u * 6000.0 / 32768));
        }
        c.en = 1;
        uint32_t s = 777;
        int offs = 0, ons = 0, wrong = 0, prev = 1;
        for (int k = 0; k < 8000; k++) {
            double base = k < 4000 ? 4000 - k : k - 4000;        /* 4000 -> 0 -> 4000 */
            s = s * 1103515245u + 12345u;
            int u = (int)base + (int)((s >> 16) % 1001) - 500;
            int en = pc_llc(&c, (frac16)u);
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

    /* PSFB: phase and both dead times against the definition for every u
     * and il (negative spans for the dead times); a load current that
     * falls slowly through the rectifier band with noise of 2/3 of the
     * hysteresis must switch the rectifier off once and on once, never on
     * the wrong side. */
    {
        pc_psfb_t p = {200, 1800, 120, -60, 400, -300, 1500, 3000, 1, 0, 0, 0};
        long bad = 0;
        for (int x = -32768; x < 32768; x++) {
            pc_psfb(&p, (frac16)x, (frac16)x);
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
            pc_psfb(&p, 10000, (frac16)il);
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
            pc_pcmc_t c;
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
            frac16 d = pc_pcmc(&c, iref, i0);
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
            pc_pcmc_t c = {1966, 4588, run ? 0 : 16384, 0, 31130, 0, 0, 0};
            const double iref = 16000, ma = floor(2.0 * c.ka * c.m2 / 65536);
            const double dss = c.m2 / (double)(c.m1 + c.m2);
            const double vss = iref - (c.m1 + ma) * dss;          /* steady valley */
            double i = vss + 2000;
            int16_t dprev = 0;
            for (int n = 0; n < 400; n++) {
                frac16 i0 = (frac16)floor(i);
                frac16 d = pc_pcmc(&c, (frac16)iref, i0);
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
            pc_burst_t b = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), PLCG() & 15, PLCG() & 15,
                            PLCG() & 1, (k & 7) ? PLCG() & 31 : 32767, (frac16)PLCG(), 0};
            pc_burst_t o = b;
            frac16 u = (frac16)PLCG();
            frac16 d = pc_burst(&b, u);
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
            pc_burst_t b = {FRAC16(0.10), FRAC16(0.13), FRAC16(0.2), 20, 20, 1, 0, 0, 0};
            double v = 0.5, integ = 0, il = run ? 0.5 : 0.03, err = 0;
            int len = 0, prev = 1;
            for (int n = 0; n < 200000; n++) {
                double e = 0.5 - v, u = 4 * e + integ;
                if (b.en)
                    integ = fmin(fmax(integ + 0.002 * e, 0), 1);
                u = fmin(fmax(u, -0.99), 0.99);
                frac16 d = pc_burst(&b, (frac16)lround(u * 32768));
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
            pc_qrv_t q = {1 + PLCG() % 15, (k & 1) ? PLCG() & 0x7fff : PLCG() & 255, PLCG() % 23 - 2, 0};
            pc_qrv_t o = q;
            int16_t tr = (k & 2) ? PLCG() & 0x7fff : PLCG() & 1023, td = (k & 4) ? PLCG() & 0x7fff : PLCG() & 1023;
            int16_t treq = (k & 8) ? PLCG() & 0x7fff : PLCG() & 8191;
            int16_t t = pc_qrv(&q, treq, td, tr);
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
            pc_qrv_t q = {10, run ? 60 : 0, 1, 0};
            uint32_t s2 = 5;
            int prev = 1;
            changes[run] = 0;
            for (int n = 0; n < 40000; n++) {
                double r = n < 20000 ? n / 20000.0 : (40000 - n) / 20000.0;
                s2 = s2 * 1103515245u + 12345u;
                int treq = (int)lround(200 + 1300 * r) + (int)(s2 >> 16) % 51 - 25;
                int t = pc_qrv(&q, (int16_t)treq, 300, 100);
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
            pc_shed_t t = {nmax, (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & ((k & 1) ? 0x7fff : 0x3ff)),
                           (k & 2) ? PLCG() & 15 : PLCG() & 0x7fff, 1 + PLCG() % nmax,
                           (k & 12) ? PLCG() & 15 : 32767};
            if (k & 16)
                t.ion >>= PLCG() & 7;
            pc_shed_t o = t;
            frac16 i = (frac16)PLCG();
            uint16_t ph[8];
            int r = pc_shed(&t, i, ph);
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
        pc_shed_t t = {4, FRAC16(0.25), FRAC16(0.02), 50, 1, 0};
        uint16_t ph[4];
        int up[4] = {0}, dn[4] = {0}, changes = 0, last = 1, ok3 = 1;
        for (int n = 0; n < 4000; n++) {
            double load = n < 2000 ? n / 2000.0 : (4000 - n) / 2000.0;
            int r = pc_shed(&t, (frac16)lround(fmin(load, 0.99997) * 32768), ph);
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
            pc_srllc_t t = {PLCG() & 63, PLCG() & ((k & 1) ? 0x7fff : 15), PLCG() & ((k & 2) ? 0x7fff : 63),
                            (k & 4) ? (frac16)PLCG() : PLCG() & 255, (k & 8) ? PLCG() & 0x7fff : PLCG() & 63,
                            (frac16)PLCG(), (frac16)PLCG(), PLCG() & 1, (frac16)PLCG()};
            if (t.ioff > t.ion) {
                frac16 x = t.ion;
                t.ion = t.ioff, t.ioff = x;
            }
            pc_srllc_t o = t;
            uint16_t per = (uint16_t)PLCG();
            int16_t tbd = (frac16)PLCG() >> (PLCG() & 15);
            frac16 i = (frac16)PLCG();
            int r = pc_srllc(&t, per, tbd, i);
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
        pc_srllc_t t = {4, 2, 40, 50, 30, FRAC16(0.1), FRAC16(0.05), 0, 0};
        int tc = 900, rev = 0, rev2 = 0, settled = -1, r = 0, off = -1;
        for (int n = 0; n < 3000; n++) {
            int tbd = r == 0 ? 0 : r < tc ? tc - r : -1;
            frac16 i = n < 100 ? FRAC16(0.02) : n < 2500 ? FRAC16(0.3) : FRAC16(0.03);
            if (n == 1500)
                tc = 810;
            r = pc_srllc(&t, 2000, tbd, i);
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
            pc_pffd_t t = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(),
                           (frac16)PLCG()};
            if (k & 1)
                t.dmin = -32768, t.dmax = 32767;
            pc_pffd_t o = t;
            frac16 vac = (frac16)PLCG(), vb = (frac16)PLCG(), ir = (frac16)PLCG();
            if (k & 2)
                vb = (frac16)(PLCG() & 0x7fff);
            if ((k & 63) == 0)
                vac = -32768, ir = 32767, o.iprev = t.iprev = -32768;
            frac16 r = pc_pffd(&t, vac, vb, ir);
            long di = (long)ir - o.iprev;
            di = di > 32767 ? 32767 : di < -32768 ? -32768 : di;
            long vl = ((long)o.kl * di) >> 15, num = labs((long)vac) - vl;
            num = num > 32767 ? 32767 : num < -32768 ? -32768 : num;
            long q = dsp_div((frac16)num, vb), dff = 32767 - q;
            dff = dff > 32767 ? 32767 : dff;
            long d = (((long)o.kff * dff) >> 15) + o.dpi;
            d = d > o.dmax ? o.dmax : d;
            d = d < o.dmin ? o.dmin : d;
            bad += r != d || t.iprev != ir;
        }
#undef PLCG
        double rms[2];
        for (int ff = 0; ff < 2; ff++) {
            pc_pffd_t t = {ff ? 32767 : 0, 16384, 0, 32767, 0, 0};
            double i = 0, e2 = 0;
            for (int n = 0; n < 800; n++) {
                double vac = 0.5 * sin(2 * M_PI * n / 400);
                double ir = 0.4 * fabs(sin(2 * M_PI * n / 400)), irn = 0.4 * fabs(sin(2 * M_PI * (n + 1) / 400));
                if (n >= 400)
                    e2 += (ir - i) * (ir - i);
                t.dpi = (frac16)lround(fmax(fmin(0.3 * (ir - i), 0.99), -1) * 32768);
                frac16 d = pc_pffd(&t, (frac16)lround(vac * 32768), FRAC16(0.8), (frac16)lround(irn * 32768));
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
            pc_lclad_t t = {(frac16)PLCG(), (frac16)PLCG(), PLCG() & 15, (frac16)PLCG(),
                            (frac32)((uint32_t)PLCG() << 16 | (uint32_t)(PLCG() & 0xffff))};
            if (k & 1)
                t.kc >>= 4, t.kd >>= 4;
            pc_lclad_t o = t;
            frac16 ur = (frac16)PLCG(), vc = (frac16)PLCG();
            frac16 r = pc_lclad(&t, ur, vc);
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
            pc_lclad_t t = {(int16_t)lround(5.07 * 4096), damp ? 2048 : 0, 1, 0, 0};
            double i1 = 0, i2 = 0, vc = 0, cap = 5.07, h = 1.0 / 200;
            ring[damp][0] = ring[damp][1] = 0;
            for (int n = 0; n < 200; n++) {
                double dev = fabs(vc - 0.05);
                if (n < 50)
                    ring[damp][0] = fmax(ring[damp][0], dev);
                if (n >= 150)
                    ring[damp][1] = fmax(ring[damp][1], dev);
                double u = pc_lclad(&t, FRAC16(0.1), (frac16)lround(vc * 32768)) / 32768.0;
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
            pc_soc_t t = {(frac16)PLCG(), (frac16)(PLCG() & 0x7fff), PLCG() & 7, (k & 6) ? PLCG() & 7 : 32767,
                          (frac16)PLCG(), 4, ocv,
                          (frac32)((uint32_t)(PLCG() & 0x7fff) << 16 | (uint32_t)(PLCG() & 0xffff))};
            if (k & 1)
                t.k >>= 8, t.kocv >>= 4;
            pc_soc_t o = t;
            frac16 i = (frac16)PLCG(), v = (frac16)PLCG();
            if (k & 8)
                i >>= 10;
            if ((k & 63) == 0)
                i = -32768, o.k = t.k = -32768;
            frac16 r = pc_soc(&t, i, v);
            int64_t q = (int64_t)o.soc + 2 * (int64_t)o.k * i;
            q = q < 0 ? 0 : q > 0x7fffffff ? 0x7fffffff : q;
            int cnt = labs(i) < o.irest ? (o.cnt < 32767 ? o.cnt + 1 : 32767) : 0;
            if (cnt >= o.nrest) {
                long e = (long)dsp_lut1d(ocv, v, 4) - (long)(q >> 16);
                e = e > 32767 ? 32767 : e < -32768 ? -32768 : e;
                q += 2 * (int64_t)o.kocv * e;
                q = q < 0 ? 0 : q > 0x7fffffff ? 0x7fffffff : q;
            }
            bad += r != (frac16)(q >> 16) || t.soc != q || t.cnt != cnt;
        }
#undef PLCG
        pc_soc_t t = {2, 328, 100, 0, 64, 4, ocv, (frac32)(0.6 * 2147483648.0)};
        double cell = 0.9;
        frac32 s0 = t.soc;
        for (int n = 0; n < 10000; n++) {
            cell -= 2.0 * 2 * 16384 / 2147483648.0;
            pc_soc(&t, -16384, (frac16)lround((2 * cell - 1) * 32768));
        }
        long counted = (long)(s0 - t.soc);
        int r = 0, conv = -1;
        for (int n = 0; n < 20000; n++) {
            r = pc_soc(&t, 0, (frac16)lround((2 * cell - 1) * 32768));
            if (conv < 0 && fabs(r - cell * 32768) <= 2)
                conv = n;
        }
        printf("%-14s %ld mismatches (300k random); 10000 calls at -0.5: counted %ld (exact %ld); at rest the "
               "count (0.3 off) reaches the OCV SoC after %d calls, then %.1f LSB off\n", "soc", bad, counted,
               10000L * 2 * 2 * 16384, conv, fabs(r - cell * 32768));
        if (bad || counted != 10000L * 2 * 2 * 16384 || conv < 0 || fabs(r - cell * 32768) > 2)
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
            pc_pfccap_t c = {(frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() & 15), (frac16)PLCG()};
            frac16 vac = (frac16)PLCG(), ir = (frac16)PLCG();
            if (k & 1)
                c.vprev = (frac16)(vac + (PLCG() >> 6));
            if (k & 2)
                ir &= 0x7fff;
            pc_pfccap_t o = c;
            frac16 y = pc_pfccap(&c, vac, ir);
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
                pc_pfccap_t c = {m ? 26050 : 0, 14, 0};
                double vp = 0, svi = 0, svv = 0, sii = 0, amp = a ? 0.2 : 0.05;
                for (int n = 0; n < 8000; n++) {
                    double v = 0.8 * sin(2 * M_PI * n / 400);
                    frac16 vq = (frac16)lrint(v * 32767);
                    double il = pc_pfccap(&c, vq, (frac16)lrint(amp * fabs(v / 0.8) * 32767)) / 32768.0;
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
            dsp_3ph_t v = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG()}, i = {(frac16)PLCG(), (frac16)PLCG(),
                                                                                  (frac16)PLCG()}, d;
            frac16 v0 = (frac16)PLCG();
            if (k & 1)
                v0 >>= 4;
            if (k & 2)
                v.a >>= 1, v.b >>= 1, v.c >>= 1;
            frac16 r = pc_vienna(&v, &i, v0, &d);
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
                dsp_3ph_t v, i, d;
                frac16 *pv = &v.a, *pi = &i.a, *pd = &d.a;
                for (int x = 0; x < 3; x++) {
                    pv[x] = (frac16)lrint(0.9 * cos(th - x * 2 * M_PI / 3) * 32767);
                    pi[x] = (frac16)lrint(0.5 * cos(th - x * 2 * M_PI / 3) * 32767);
                }
                si += pc_vienna(&v, &i, v0, &d);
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
            pc_gcurve_t g;
            int b = PLCG() & 0x3fff;
            for (int j = 0; j < 4; j++) {
                g.x[j] = (frac16)(b - 16384), b += (j == 1 && (k & 4)) ? 0 : PLCG() & 0x1fff;
                g.y[j] = (frac16)((k & 1) ? PLCG() : PLCG() >> 1);
            }
            g.sh = (int16_t)(PLCG() & 15), g.pad = 0;
            g.acc = (frac32)((uint32_t)PLCG() << 16 | (uint32_t)(PLCG() & 0xffff));
            frac16 x = (frac16)((k & 2) ? PLCG() : (PLCG() >> 1));
            pc_gcurve_t o = g;
            frac16 y = pc_gcurve(&g, x);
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
        pc_gcurve_t g = {{-2621, -655, 655, 2621}, {14418, 0, 0, -14418}, 15, 0, 0};
        double worst = 0;
        for (int x = -6000; x <= 6000; x += 7) {
            g.sh = 0;
            frac16 y = pc_gcurve(&g, (frac16)x);
            double v = x <= -2621 ? 14418 : x >= 2621 ? -14418 : x < -655 ? 14418.0 * (-655 - x) / (2621 - 655)
                     : x < 655 ? 0 : -14418.0 * (x - 655) / (2621 - 655);
            worst = fabs(y - v) > worst ? fabs(y - v) : worst;
        }
        g.sh = 6, g.acc = 0;
        int t90 = 0;
        for (int n = 1; n < 1000 && !t90; n++)
            if (pc_gcurve(&g, -6000) >= 0.9 * 14418)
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
            pc_vimp_t z = {(frac16)PLCG(), (frac16)PLCG(), (frac16)(PLCG() & 0x7fff), (frac16)PLCG(), (frac16)PLCG()};
            if (k & 1)
                z.rv >>= 4, z.xv >>= 4, z.kr >>= 2, z.kx >>= 2;
            dsp_dq_t i = {(frac16)PLCG(), (frac16)PLCG()}, v = {(frac16)PLCG(), (frac16)PLCG()}, o = v;
            if (k & 2)
                i.d >>= 2, i.q >>= 2;
            frac16 m = pc_vimp(&z, &i, &v);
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
            pc_vimp_t z = {655, 1638, 4915, 16384, 32767};
            if (!m)
                z.rv = z.xv = z.kr = z.kx = 0;
            double id = 0, iq = 0, lts = 0.5 / (2 * M_PI * 50 / 10000), imax = 0;
            for (int n = 0; n < 8000; n++) {
                double vg = n < 3000 ? 0.85 : 0.3;
                dsp_dq_t i = {(frac16)lrint(id * 32767), (frac16)lrint(iq * 32767)}, v = {29491, 0};
                pc_vimp(&z, &i, &v);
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
                frac16 y = pc_dabeps(&d1, (frac16)p, (frac16)m);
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
            frac16 d1 = 0, d2 = pc_dab_phase(3277);
            if (k)
                d2 = pc_dabeps(&d1, 3277, 16384);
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
            pc_pfcmcm_t c = {(frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() & 15)};
            frac16 vo = (frac16)((PLCG() & 0x7fff) | 1), vin = (frac16)(PLCG() & 0x7fff), i = (frac16)PLCG();
            if (k & 1)
                vin = (frac16)(vin % vo);
            if (k & 2)
                c.sh = 0;
            frac16 y = pc_pfcmcm(&c, vin, vo, i);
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
        pc_pfcmcm_t c = {16384, 0};
        double emax = 0, eccm = 0, worstb = 0;
        long ndcm = 0, nccm = 0;
        for (int a = 1; a < 100; a++)
            for (int b = 1; b < 60; b++) {
                double vo = 0.8, vin = vo * a / 100.0, i = b / 400.0, L = 0.25;
                double d = pc_pfcmcm(&c, (frac16)lrint(vin * 32768), (frac16)lrint(vo * 32768),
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
            pc_crm_t c = {(int16_t)(PLCG() & 0x7fff), (int16_t)(PLCG() & ((k & 1) ? 0x7fff : 0x3ff)), 0, 0, 0};
            int a = PLCG() & 0x7fff, b = PLCG() & 0x7fff;
            c.tmin = (int16_t)(a < b ? a : b), c.tmax = (int16_t)(a < b ? b : a);
            frac16 vin = (frac16)(PLCG() & 0x7fff), vo = (frac16)PLCG();
            if (k & 2)
                c.ton >>= 6;
            int16_t p = pc_crm(&c, vin, vo);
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
        pc_crm_t c = {2000, 0, 400, 16000, 0};
        double svi = 0, svv = 0, sii = 0, tmn = 1e9, tmx = 0;
        for (int n = 0; n < 2000; n++) {
            double v = 0.7 * fabs(sin(M_PI * (n + 0.5) / 2000));
            int16_t T = pc_crm(&c, (frac16)lrint(v * 32768), 26214);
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
            pc_fsbb_t c = {(frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & ((k & 1) ? 0x7fff : 0xfff)), 0};
            frac16 vin = (frac16)PLCG(), vo = (frac16)PLCG();
            if (k & 2)
                vin &= 0x7fff;
            if ((k & 63) == 5)
                vo = vin;
            frac16 d = pc_fsbb(&c, vin, vo);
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
        pc_fsbb_t c = {29491, 1638, 0};
        double emax = 0, jump = 0;
        int lim = 1, nch = 0;
        for (int vi = 6554; vi <= 32767; vi += 1638) {
            int pm = -1;
            frac16 pb = 0, pd = 0;
            for (int vo = 655; vo <= 32767; vo++) {
                frac16 d = pc_fsbb(&c, (frac16)vi, (frac16)vo);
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
        pc_fsbb(&c, 20000, 20000);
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
            pc_fcbal_t c = {(frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() & 15), (frac16)(PLCG() & 0x7fff), (frac16)PLCG(), 0};
            frac16 d = (frac16)PLCG(), vfc = (frac16)PLCG(), vo = (frac16)PLCG();
            if (k & 1)
                d &= 0x7fff, vfc &= 0x7fff, vo &= 0x7fff;
            frac16 da = pc_fcbal(&c, d, vfc, vo);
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
                pc_fcbal_t c = {on ? 16384 : 0, 15, 3277, (frac16)(il < 0 ? -1 : 1), 0};
                for (int n = 0; n < 20000; n++) {
                    frac16 da = pc_fcbal(&c, 13107, (frac16)lrint(vfc * 32768), 32767);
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
            pc_clllc_t c;
            for (int j = 0; j < 2; j++)
                c.d[j] = (pc_clllc_dir_t){(int16_t)PLCG(), (int16_t)PLCG(), (frac16)PLCG(), (int16_t)PLCG(), (int16_t)PLCG()};
            frac16 u = (frac16)PLCG(), dir = (frac16)PLCG();
            int16_t r = pc_clllc(&c, u, dir);
            const pc_clllc_dir_t *p = &c.d[dir < 0];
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
        pc_clllc_t c = {{{500, 600, 3277, 300, 240}, {500, 600, 3277, 300, 240}}, 0, 0, 0};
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
                        int per = pc_clllc(&c, uq, (frac16)(dir ? -1 : 1));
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
            pc_psr_t c = {(frac16)PLCG(), (int16_t)(PLCG() & 15), (int16_t)((r & 7) == 3 ? 32765 : 0), (frac16)PLCG(), 0,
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
                int16_t y = pc_psr(&c, v);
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
            pc_psr_t c = {328, 4, 0, 0, 0, 0};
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
                pc_psr(&c, FRAC16(v));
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
            pc_qi_t c = {(frac32)((uint32_t)PLCG() << 16 | (uint16_t)PLCG()), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(),
                         (int16_t)(r & 7), (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff), (frac16)PLCG(), (frac16)lo,
                         (frac16)hi, (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG()};
            if ((r & 3) == 1)
                c.ki >>= 8, c.kp >>= 6, c.kd >>= 6, c.ip >>= 8;
            for (int n = 0; n < 100; n++) {
                frac16 ia = (frac16)((r & 2) ? PLCG() : c.id + (PLCG() >> 6));
                if (n % 25 == 0) {
                    int ce = (PLCG() & 255) - 128;
                    double id = fmin(32767, fmax(-32768, ia + floor(ia * (double)ce / 128)));
                    pc_qi_ce(&c, (int16_t)ce, ia);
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
                frac16 y = pc_qi(&c, ia);
                bad += y != op || c.op != op || c.ip != ip || c.ep != e;
            }
        }
#undef PLCG
        pc_qi_t c = {0, FRAC16(0.5), FRAC16(0.02), 0, 0, FRAC16(0.25), FRAC16(0.5), FRAC16(0.06), FRAC16(0.3), FRAC16(0.7), 0, 0, FRAC16(0.7)};
        double ia = 0, rl = 1.0, vd = 0.35, elast = 0;
        int reach = -1, recover = -1;
        for (int pk = 0; pk < 120; pk++) {
            if (pk == 60)
                rl = 0.7;
            double vr = ia * rl, ce = vr > 0.001 ? 128 * (vd - vr) / vr : 127;
            ce = fmin(127, fmax(-128, lround(ce)));
            pc_qi_ce(&c, (int16_t)ce, FRAC16(ia));
            for (int j = 0; j < 20; j++) {
                double f = pc_qi(&c, FRAC16(ia)) / 32768.0, x = (f - 0.25) / 0.08;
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
            pc_leddim_t c = {(frac16)PLCG(), (frac16)PLCG(), (int16_t)(PLCG() & 15), (frac16)PLCG(), (frac16)PLCG(),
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
            frac16 i = pc_leddim(&c, b, &d);
            bad += i != ri || d != rd;
        }
#undef PLCG
        pc_leddim_t c = {FRAC16(0.3), FRAC16(10.0 / 3 / 4), 2, FRAC16(0.02), FRAC16(50.0 / 64), 6, 1};
        double erel = 0, eabs = 0, prev = -1, lmin = 1, jump = 0;
        int mono = 1;
        for (int b = 0; b < 32768; b++) {
            frac16 d, i = pc_leddim(&c, (frac16)b, &d);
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
            pc_brown_t c = {(frac16)PLCG(), (frac16)PLCG(), (int16_t)(PLCG() & 3), (frac16)(PLCG() & 0x7fff), (frac16)PLCG(),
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
                int16_t y = pc_brown(&c, v);
                bad += y != ret || c.pk != pk || c.vpk != vpk || c.sgn != s2 || c.cnt != cnt || c.low != low || c.hc != hc ||
                       c.ok != ok;
            }
        }
#undef PLCG
        pc_brown_t c = {FRAC16(0.6), FRAC16(0.45), 2, FRAC16(0.02), FRAC16(0.1), 40, 800, 0, 0, 0, 0, 0, 0, 0}, c0 = c;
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
            int y = pc_brown(&c, FRAC16(v));
            pc_brown(&c0, FRAC16(v));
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
            pc_sync_t c = {(frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() & 7),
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
            int16_t y = pc_sync(&c, m);
            bad += y != (cnt >= c.n) || c.cnt != cnt || c.trim != tr;
        }
#undef PLCG
        pc_sync_t c = {FRAC16(0.05), 33, 1820, 1000, 590, 164, 0, 0};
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
            int p = pc_sync(&c, m);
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
            pc_hrduty_t c = {(int16_t)(PLCG() & 0x7fff), (int16_t)lo, (int16_t)hi, (int16_t)(r & 4), (int16_t)PLCG(),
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
                int16_t o = pc_hrduty(&c, d);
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
                pc_hrduty_t c = {100, 0, 100, m == 2, 0, 0};
                double f1 = 0, f2 = 0, sum = 0, mn = 1e9, mx = -1e9, a = 2 * M_PI / 50;
                for (int n = 0; n < 3000; n++) {
                    int cnt = m == 0 ? (int)lround(100 * d / 32768.0) : pc_hrduty(&c, d);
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
            pc_rcmu_t c;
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
                int16_t y = pc_rcmu(&c, i);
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
            pc_rcmu_t c = {15, 0, 0, {FRAC16(0.027), FRAC16(0.054), FRAC16(0.135), FRAC16(0.290)}, {10, 5, 1, 10}, {0}, {0}};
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
                int y = pc_rcmu(&c, FRAC16(i));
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
            frac16 y = pc_riso(v, rsh, r);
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
                pc_riso(v, 3, r);
                emax = fmax(emax, fabs(r[0] / 4096.0 - rp) / rp);
                emax = fmax(emax, fabs(r[1] / 4096.0 - rn) / rn);
            }
        int det = 1;
        for (int side = 0; side < 2; side++) {
            double rp = side ? 50 : 0.2, rn = side ? 0.2 : 50, U = 0.6, rs = 1;
            double p1 = rp * rs / (rp + rs), n2 = rn * rs / (rn + rs);
            frac16 v[4] = {FRAC16(U * p1 / (p1 + rn)), FRAC16(U * rn / (p1 + rn)), FRAC16(U * rp / (rp + n2)), FRAC16(U * n2 / (rp + n2))},
                   r[2];
            det &= pc_riso(v, 3, r) < FRAC16(0.33 / 8);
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
            pc_hiccup_t c = {(frac16)PLCG(), (int16_t)(PLCG() & 7), (int16_t)(PLCG() & 31), (frac16)(PLCG() & 0x7fff),
                             (int16_t)(PLCG() & 7), (int16_t)(PLCG() & 63), (int16_t)(PLCG() % 3), (int16_t)(PLCG() & 15),
                             (int16_t)(PLCG() & 3), (int16_t)(PLCG() & 7), (frac16)PLCG()};
            if ((r & 7) == 3)
                c.cnt = 32766;
            if (r & 1)
                c.step &= 0x3ff;
            for (int n = 0; n < 100; n++) {
                frac16 i = (frac16)PLCG(), vref = (frac16)PLCG();
                pc_hiccup_t e = c;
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
                int16_t y = pc_hiccup(&c, i, vref);
                bad += y != ret || c.st != e.st || c.cnt != e.cnt || c.oc != e.oc || c.ntry != e.ntry || c.ref != e.ref;
            }
        }
#undef PLCG
        double trec = -1, tlatch = -1, on = 0, nshort = 0;
        int trips[3] = {0, 0, 0}, latched[3];
        for (int sc = 0; sc < 3; sc++) {
            pc_hiccup_t c = {FRAC16(0.8), 3, 2000, 33, 5, 4000, 0, 0, 0, 0, 0};
            frac16 i = 0;
            for (int n = 0; n < 40000; n++) {
                double t = n / 20000.0;
                int sh = (sc == 0 && t >= 0.2 && t < 0.5) || (sc == 1 && t >= 0.2);
                int st0 = c.st;
                frac16 ref = pc_hiccup(&c, i, FRAC16(0.5));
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
            pc_lshare_t c = {(frac32)((uint32_t)PLCG() << 16 | (uint32_t)PLCG()), (frac16)PLCG(), (frac16)(PLCG() & 0x3ff),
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
                frac16 y = pc_lshare(&c, io, ib);
                bad += y != floor(t / 65536) || c.t != t || c.cnt != cnt || c.fault != f;
            }
        }
#undef PLCG
        double imb[3], tr[3];
        int flt[3] = {0, 0, 0};
        double ifail[3];
        for (int mode = 0; mode < 4; mode++) {
            pc_lshare_t c[3];
            for (int k = 0; k < 3; k++) {
                pc_lshare_t c0 = {0, 30, FRAC16(0.003), mode == 2 ? FRAC16(-0.02) : 0, FRAC16(0.02), FRAC16(0.1), 1000, 0, 0};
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
                    trim[k] = pc_lshare(&c[k], FRAC16(i[k]), FRAC16(bus)) / 32768.0;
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
            pc_lvrt_t c = {(frac16)PLCG(), (frac16)(PLCG() & ((r & 1) ? 0x7fff : 0xfff)), (frac16)PLCG(), (int16_t)(PLCG() % 5 - 1),
                           (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x3ff), 0, (int16_t)(PLCG() & 1)};
            c.ilim = (frac16)(PLCG() & 0x7fff);
            for (int n = 0; n < 100; n++) {
                frac16 u = (frac16)PLCG();
                dsp_dq_t i = {(frac16)PLCG(), (frac16)PLCG()};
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
                int y = pc_lvrt(&c, u, &i);
                bad += y != f || c.fault != f || i.d != d || i.q != q || c.ilim != il;
            }
        }
#undef PLCG
        pc_lvrt_t c = {FRAC16(0.5), FRAC16(0.05), FRAC16(0.5), 2, FRAC16(0.55), 2, FRAC16(0.55), 0};
        dsp_dq_t i;
        double qd = 0, dd = 0, qd2 = 0, dd2 = 0, qs = 0;
        int nf = 0, ramp = -1, ok = 1;
        for (int n = 0; n < 8000; n++) {
            double u = n >= 1000 && n < 2500 ? 0.25 : n >= 5000 && n < 5500 ? 0.05 : n >= 6500 && n < 7000 ? 0.6 : 0.5;
            i.d = FRAC16(0.45), i.q = 0;
            nf += pc_lvrt(&c, FRAC16(u), &i);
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
            pc_apf_t c = {(frac32)((uint32_t)PLCG() << 16 | (uint32_t)PLCG()), (int16_t)(PLCG() & 15), (frac16)PLCG(), 0, 0, 0};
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
                dsp_2ph_t o;
                pc_apf(&c, x, &o);
                bad += c.p != p || c.q != q || c.pbar != pb || c.d != d || o.alpha != ic[0] || o.beta != ic[1];
            }
        }
#undef PLCG
        pc_apf_t c = {0, 9, 0, 0, 0, 0};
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
                dsp_2ph_t o;
                pc_apf(&c, x, &o);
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
            pc_triac_t t = {(frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() & 63), (int16_t)PLCG(), (frac16)PLCG(), (frac16)PLCG(),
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
                int y = pc_triac(&t, v);
                bad += y != g || t.g != g || t.sgn != sg || t.cnt != cnt || t.thalf != th || t.c != c || t.tfire != tf;
            }
        }
        pc_triac_t t = {FRAC16(0.05), 5, 655, FRAC16(0.8), 0, 0, 0, 0, 0, 0};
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
            int g = pc_triac(&t, FRAC16(vn));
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
            pc_cellbal_t c = {(frac16)(PLCG() & 0x3ff), (frac16)(PLCG() & 0x1ff), (frac16)PLCG(), (int16_t)(PLCG() % 16 + 1),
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
                uint16_t y = pc_cellbal(&c, v);
                bad += y != m || c.mask != m || c.nsel != ns || c.vmin != vmin;
            }
        }
#undef PLCG
        pc_cellbal_t c = {FRAC16(0.002), FRAC16(0.0006), FRAC16(3.2 / 5), 12, 4, 0, 0, 0};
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
            uint16_t m = pc_cellbal(&c, v);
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
        low = pc_cellbal(&c, vl);
        printf("%-14s %ld mismatches (300k random); 12 cells, 10 %% SOC spread: balanced after %d calls, spread %.1f mV, at most %d "
               "cells at once, adjacent pair %s; a cell under vlow: mask %d\n", "cellbal", bad, calls, 1000 * spread, maxsel,
               adj ? "SEEN" : "never", low);
        if (bad || calls < 0 || spread > 0.010 + 0.0002 * 1.2 + 0.0002 || maxsel > 4 || adj || low)
            fail = 1;
    }

    /* vshift: random inputs against the definition; then dsp_zcd on a
     * 50 Hz grid at 10 kHz (0.8 amplitude, +-0.01 noise) feeding the
     * relay, thr 8 degrees, sh 3, narm 8: no trip at 50 Hz or on a
     * 1 Hz/s ramp (RoCoF), no trip on a 4 degree jump, a trip on a 12
     * degree jump; the shift seen for 4 and 12 degrees. */
    {
        long bad = 0;
        uint32_t s = 4105;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            pc_vshift_t c = {(frac32)((uint32_t)(PLCG() & 0x7fff) << 16 | (uint32_t)PLCG()), (int16_t)(PLCG() & 15),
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
                int y = pc_vshift(&c, (int16_t)p);
                bad += y != trip || c.trip != trip || c.cnt != cnt || c.dth != dth || c.pref != pref;
            }
        }
#undef PLCG
        const char *nm[4] = {"50 Hz", "1 Hz/s", "4 deg", "12 deg"};
        int trips[4];
        double worst[4];
        uint32_t q = 7;
        for (int sc = 0; sc < 4; sc++) {
            dsp_zcd_t z = {0, FRAC16(0.03), 0, 0, 32767, 0, 0, 0};
            pc_vshift_t c = {0, 3, FRAC16(8.0 / 180), 8, 0, 0, 0};
            double ph = 0, w = 0;
            int tr = 0;
            for (int n = 0; n < 30000; n++) {
                double t = n / 10000.0, f = sc == 1 && t > 1 ? 50 + (t - 1) : 50;
                ph += 2 * M_PI * f / 10000;
                if (n == 20003 && sc >= 2)
                    ph += (sc == 2 ? 4 : 12) * M_PI / 180;
                q = q * 1103515245u + 12345u;
                double x = 0.8 * sin(ph) + 0.01 * ((int)(q >> 16) / 32768.0 - 1);
                if (dsp_zcd(&z, FRAC16(x))) {
                    tr = pc_vshift(&c, z.period);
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

    /* coil: random inputs against the definition (with dsp_div); then a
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
            pc_coil_t c = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (int16_t)(PLCG() % 40), (int16_t)(PLCG() % 4),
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
                    st = 1, cnt = 0, y = dsp_div(c.vpull, vs);
                else if (st == 2)
                    y = dsp_div(c.vhold, vs);
                else {
                    st = 1, cnt = cnt < 32767 ? cnt + 1 : 32767;
                    if (cnt >= c.tpull)
                        st = 2;
                    y = dsp_div(c.vpull, vs);
                }
                frac16 got = pc_coil(&c, cmd, vs);
                bad += got != y || c.st != st || c.cnt != cnt;
            }
        }
#undef PLCG
        pc_coil_t c = {FRAC16(12.0 / 24), FRAC16(4.2 / 24), FRAC16(7.0 / 24), 1000, 0, 0};
        double i = 0, ipull = 0, imin = 9, imax = 0, pdip = 0;
        int repull = 0;
        for (int n = 0; n < 30000; n++) {
            double v = n < 3000 ? 13.5 : n < 23000 ? 9 + 7 * (n - 3000) / 20000.0 : n < 25000 ? 13.5 : n < 25200 ? 5 : 13.5;
            frac16 d = pc_coil(&c, 1, FRAC16(v / 24));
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

    /* dcir: random inputs against the definition (with dsp_div); then a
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
            pc_dcir_t c = {(frac32)((uint32_t)PLCG() << 16 | PLCG()), (frac16)(PLCG() & 0x7fff), (frac16)PLCG(), (int16_t)(PLCG() & 15),
                           (frac16)PLCG(), (frac16)PLCG(), (int16_t)(PLCG() & 7)};
            if ((r & 7) == 3)
                c.n = 32767, c.dimin = (frac16)(PLCG() & 0xff);
            for (int n = 0; n < 100; n++) {
                frac16 v = (frac16)((r & 2) ? PLCG() : c.vp + (PLCG() & 0x3ff) - 512), i = (frac16)PLCG();
                double dv = fmin(32767, fmax(-32768, (double)v - c.vp)), di = fmin(32767, fmax(-32768, (double)i - c.ip));
                double rr = c.r;
                int cnt = c.n;
                if (fabs(di) >= c.dimin) {
                    frac16 r1 = dsp_div((frac16)dv, (frac16)di);
                    if (r1 >= 0 && r1 <= c.rmax)
                        rr = c.r + floor((r1 * 65536.0 - c.r) / ldexp(1, c.sh)), cnt = cnt < 32767 ? cnt + 1 : 32767;
                }
                int y = pc_dcir(&c, v, i);
                bad += y != floor(rr / 65536) || c.r != rr || c.n != cnt || c.vp != v || c.ip != i;
            }
        }
#undef PLCG
        uint32_t q = 77;
#define NZ() (q = q * 1103515245u + 12345u, (int)(q >> 16) / 32768.0 - 1)
        double soc = 0.5, u1 = 0, cur = 0, est300 = 0, est600 = 0;
        int settle = -1, steps = 0;
        pc_dcir_t c = {0, FRAC16(0.1), FRAC16(0.5), 3, 0, 0, 0};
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
            double rm = pc_dcir(&c, FRAC16(V / 5), FRAC16(Im / 10)) / 32768.0 * 5 / 10 * 1000;  /* mOhm */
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
            pc_epulse_t c = {eq, (int32_t)(((int64_t)PLCG() * 2 - 65536) * eq / 65536), (frac16)(PLCG() & 0x3ff),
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
                int y = pc_epulse(&c, pw);
                bad += y != out || c.acc != acc || c.cnt != cnt || c.out != out;
            }
        }
#undef PLCG
        static const double phs[4] = {0, 60, 180, -1};
        int imp[4], exp_[4], wid_ok = 1;
        double want[4];
        uint32_t q = 5;
        for (int k = 0; k < 4; k++) {
            pc_epulse_t c = {1 << 28, 0, 8, 200, 0, 0};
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
                int o = pc_epulse(&c, pw);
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
     * shaded to 40 % (v / 2.5, i / 1.25), pc_mppt_po (step 0.005) starting
     * at 0.6 settles on the local maximum near Voc; the scan (every 1000
     * calls, 0.72 down to 0.1 in 0.01) moves it to the global one. Power
     * before and after against the true maximum, and the energy given up
     * to the scans. */
    {
        long bad = 0;
        uint32_t s = 6036;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            pc_gscan_t c = {(frac32)((uint32_t)PLCG() << 16 | PLCG()), (frac16)PLCG(), (frac16)PLCG(), (frac16)(PLCG() & 0xfff),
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
                int got = pc_gscan(&c, v, i, vt);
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
        pc_mppt_t m = {FRAC16(0.6), FRAC16(0.005), FRAC16(0.05), FRAC16(0.8), 0, 0};
        pc_gscan_t g = {0, FRAC16(0.72), FRAC16(0.1), FRAC16(0.01), 1000, 0, 0, 0, 0};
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
            frac16 vt = pc_mppt_po(&m, v, i);
            int st0 = g.st;
            vop = pc_gscan(&g, v, i, vt);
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
            pc_jeita_t c;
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
                int y = pc_jeita(&c, t);
                bad += y != c.i[z] || c.z != z || c.vlim != c.v[z];
            }
        }
#undef PLCG
        pc_jeita_t c = {{FRAC16(0), FRAC16(0.10), FRAC16(0.45), FRAC16(0.60)}, FRAC16(0.01),
                        {0, FRAC16(0.25), FRAC16(0.5), FRAC16(0.5), 0},
                        {0, FRAC16(4.2 / 5), FRAC16(4.2 / 5), FRAC16(4.1 / 5), 0}, 0, 0};
        uint32_t q = 9;
        int changes = 0, zprev = 0, seq[16], ns = 0;
        for (int n = 0; n < 14000; n++) {
            double T = n < 7000 ? -5 + 70.0 * n / 7000 : 65 - 70.0 * (n - 7000) / 7000;
            q = q * 1103515245u + 12345u;
            T += 0.4 * ((int)(q >> 16) / 32768.0 - 1);
            pc_jeita(&c, FRAC16(T / 100));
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
            pc_wind_t c = {(frac32)((uint32_t)PLCG() << 16 | PLCG()), (int16_t)(PLCG() & 15), (frac16)PLCG(), (frac16)PLCG(),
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
                int y = pc_wind(&c, w);
                bad += y != T || c.wf != wf;
            }
        }
#undef PLCG
        double cpr[4], wend = 0;
        pc_wind_t c = {0, 4, FRAC16(0.2), 0, 2, FRAC16(0.9), 32767, FRAC16(0.95)};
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
            double Ta = cp * v * v * v / w, Tg = pc_wind(&c, FRAC16(w)) / 32768.0 / 500;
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
            pc_chg_t c = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (int16_t)(PLCG() % 8 + 1),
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
                int got = pc_chg(&c, v, i);
                bad += got != y || c.st != st || c.cnt != cnt || c.t != t;
            }
        }
#undef PLCG
        int tch[8], sts[8], nch = 0;
        for (int k = 0; k < 2; k++) {
            pc_chg_t c = {FRAC16(3.0 / 5), FRAC16(0.25 / 5), FRAC16(2.5 / 5), FRAC16(0.125 / 5), FRAC16(4.1 / 5), 10,
                          k ? 3600 : 18000, 0, 0, 0};
            double soc = 0.01, cur = 0;
            int prev = 0;
            for (int n = 0; n < 40000; n++) {
                double ocv = soc < 0.1 ? 2.6 + 4 * soc : 3.0 + 1.33 * (soc - 0.1);
                double v = ocv + 0.05 * cur;
                frac16 lim = pc_chg(&c, FRAC16(v / 5), FRAC16(cur / 5));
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
            pc_pqref_t c = {(frac16)PLCG(), (frac16)PLCG(), (frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() & 1)};
            dsp_dq_t v = {(frac16)PLCG(), (frac16)PLCG()}, o;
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
            pc_pqref(&c, &v, &o);
            bad += o.d != (c.qprio ? b : a) || o.q != (c.qprio ? a : b);
        }
#undef PLCG
        pc_pqref_t c = {FRAC16(0.4), FRAC16(0.15), FRAC16(0.6), 0};
        dsp_dq_t v = {FRAC16(0.79975), FRAC16(0.02)}, o;
        pc_pqref(&c, &v, &o);
        double vd = v.d / 32768.0, vq = v.q / 32768.0, id = o.d / 32768.0, iq = o.q / 32768.0;
        double pe = vd * id + vq * iq - 0.4, qe = vq * id - vd * iq - 0.15;
        dsp_dq_t vs = {FRAC16(0.3), 0}, od, oq;
        c.p = FRAC16(0.4), c.q = FRAC16(0.15);
        pc_pqref(&c, &vs, &od);
        c.qprio = 1;
        pc_pqref(&c, &vs, &oq);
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
            pc_secres_t c = {(frac32)((uint32_t)PLCG() << 16 | PLCG()), (frac32)((uint32_t)PLCG() << 16 | PLCG()), (frac16)PLCG(),
                             (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (frac16)(PLCG() & 0x7fff), (int16_t)((r & 3) != 0), 0};
            for (int n = 0; n < 100; n++) {
                frac16 f = (frac16)PLCG(), v = (frac16)PLCG();
                double df = 0, dv = 0, L = c.lim * 65536.0;
                if (c.en) {
                    df = fmax(-L, fmin(L, c.df + 2.0 * c.kf * fmin(32767, fmax(-32768, (double)c.fn - f))));
                    dv = fmax(-L, fmin(L, c.dv + 2.0 * c.kv * fmin(32767, fmax(-32768, (double)c.vn - v))));
                }
                int y = pc_secres(&c, f, v);
                bad += y != floor(df / 65536) || c.df != df || c.dv != dv || c.dvo != floor(dv / 65536);
            }
        }
#undef PLCG
        pc_secres_t c = {0, 0, FRAC16(0.5), FRAC16(0.8), 2000, 2000, FRAC16(0.1), 1, 0};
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
            pc_secres(&c, FRAC16(f), FRAC16(v));
        }
        printf("%-14s %ld mismatches (300k random); two droop inverters: f %.4f v %.4f with droop alone, %.4f %.4f restored "
               "(P1/P2 %.3f, Q1/Q2 %.3f); f %.4f after the load halves\n", "secres", bad, f0, v0, f1, v1, pr, qr, f2);
        if (bad || fabs(f1 - 0.5) > 0.0002 || fabs(v1 - 0.8) > 0.0002 || fabs(pr - 2) > 1e-9 || fabs(qr - 2) > 1e-9 ||
            fabs(f2 - 0.5) > 0.0002)
            fail = 1;
    }

    /* vuf: random inputs against the definition (with dsp_sqrt and
     * dsp_div); then sequences rotating at 50 Hz (10 kHz calls) from phase
     * amplitudes 0.6 / 0.6 / a (a for 1, 2 and 3 % unbalance by Fortescue),
     * sh 8, thr 2 %, n 2000 (0.2 s): the filtered factor against the
     * exact one, and which of the three trip. */
    {
        long bad = 0;
        uint32_t s = 6100;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            pc_vuf_t c = {(frac32)((uint32_t)PLCG() << 16 | PLCG()), (int16_t)(PLCG() & 15), (frac16)PLCG(), (int16_t)(PLCG() % 8),
                          (int16_t)(PLCG() % 8), (int16_t)(PLCG() & 1)};
            if ((r & 7) == 3)
                c.cnt = 32767;
            for (int n = 0; n < 100; n++) {
                dsp_2ph_t ps = {(frac16)PLCG(), (frac16)PLCG()}, ng = {(frac16)PLCG(), (frac16)PLCG()};
                if (r & 1)
                    ng.alpha >>= PLCG() & 7, ng.beta >>= PLCG() & 7;
                if ((n & 31) == 5)
                    ps.alpha = ps.beta = ng.alpha = ng.beta = -32768;
                if ((n & 31) == 6)
                    ps.alpha = ps.beta = 0;
                double sp = fmin(2147483647.0, 2.0 * ((double)ps.alpha * ps.alpha + (double)ps.beta * ps.beta));
                double sn = fmin(2147483647.0, 2.0 * ((double)ng.alpha * ng.alpha + (double)ng.beta * ng.beta));
                frac16 u = dsp_div(dsp_sqrt((frac32)sn), dsp_sqrt((frac32)sp));
                double uf = c.uf + floor(((double)u * 65536 - c.uf) / ldexp(1, c.sh)), u16 = floor(uf / 65536);
                int cnt = c.cnt, trip = c.trip;
                if (u16 > c.thr) {
                    cnt = cnt < 32767 ? cnt + 1 : 32767;
                    if (cnt >= c.n)
                        trip = 1;
                } else
                    cnt = 0;
                int y = pc_vuf(&c, &ps, &ng);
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
            pc_vuf_t c = {0, 8, FRAC16(0.02), 2000, 0, 0};
            frac16 y = 0;
            for (int n = 0; n < 6000; n++) {
                double th = 2 * M_PI * 50 * n / 10000;
                dsp_2ph_t ps = {FRAC16(v1 * cos(th)), FRAC16(v1 * sin(th))};
                dsp_2ph_t ng = {FRAC16(v2 * cos(th)), FRAC16(-v2 * sin(th))};
                y = pc_vuf(&c, &ps, &ng);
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
            pc_scap_t c = {(frac16)PLCG(), (frac16)PLCG(), (int16_t)(PLCG() & 3), (frac16)PLCG(), 0};
            frac16 v = (frac16)PLCG();
            if (r % 1000 == 7)
                v = c.imax = -32768;
            double v2 = floor(fmin(2147483647.0, 2.0 * v * v) / 65536), e = fmin(32767, fmax(-32768, v2 - c.vmin2));
            double soe = floor(fmax(0, fmin(2147483647.0, 2.0 * c.k * e * (1 << c.sh))) / 65536);
            double pl = floor(fmin(2147483647.0, fmax(-2147483648.0, 2.0 * v * c.imax)) / 65536);
            int y = pc_scap(&c, v);
            bad += y != soe || c.plim != pl;
        }
#undef PLCG
        double vmx = 48.0 / 60, vmn = 12.0 / 60;
        pc_scap_t c = {FRAC16(vmn * vmn), 0, 1, FRAC16(20.0 / 50), 0};
        c.k = FRAC16(1 / (vmx * vmx - vmn * vmn) / 2);
        double V = 48, werr = 0, vcut = 0;
        for (int n = 0; n < 200000 && V > 12.5; n++) {
            frac16 g = pc_scap(&c, FRAC16(V / 60));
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
            pc_ilbal_t c = {n % 3, BRND(), (n / 3) & 3, (frac16)(BRND() & 0x7fff), BRND(), {BRND(), BRND(), BRND(), BRND()}, {0}, 0};
            pc_ilbal(&c);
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
            pc_ilbal_t c = {2, b ? 16384 : 0, 2, 32767, 9830, {0}, {0}, 0};   /* kb 2^sh = 2 */
            double i[4] = {0};
            for (int k = 0; k < 400; k++) {
                for (int p = 0; p < 4; p++)
                    c.i[p] = (frac16)lrint(i[p] * 32768);
                pc_ilbal(&c);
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

    /* droop: steady state of constant P and Q, and the filter's time
     * constant (63 % after about 2^sh samples) */
    {
        pc_droop_t d = {0, 0, FRAC16(0.5), FRAC16(0.9), FRAC16(0.1), FRAC16(0.2), 6, 0, 0};
        int k63 = -1;
        for (int k = 0; k < 3000; k++) {
            pc_droop(&d, FRAC16(0.6), FRAC16(-0.4));
            if (k63 < 0 && q(d.f) <= 0.5 - 0.1 * 0.6 * 0.632)
                k63 = k + 1;
        }
        double ef = fabs(q(d.f) - (0.5 - 0.1 * 0.6)) * 32768, ev = fabs(q(d.v) - (0.9 + 0.2 * 0.4)) * 32768;
        printf("%-14s steady f, v within %.2f, %.2f LSB; 63 %% after %d samples (2^6 = 64)\n", "droop", ef, ev, k63);
        if (ef > 1.5 || ev > 1.5 || k63 < 60 || k63 > 68)
            fail = 1;
    }

    /* CC-CV: a buck charging a battery (i' = (u - v) g, v = ocv + R i, ocv
     * rising with charge). The current must hold iset in the CC phase,
     * the voltage vset in the CV phase, and the current must taper. */
    {
        pc_cccv_t c = {{FRAC16(0.3), FRAC16(0.02), 0, FRAC16(0.95), 0, 0, 0},
                       {FRAC16(0.3), FRAC16(0.02), 0, FRAC16(0.95), 0, 0, 0}};
        double ocv = 0.5, i = 0, v = ocv, iset = 0.4, vset = 0.8, ccerr = 0, cverr = 0, vmax = 0, ilast = 0;
        for (int k = 0; k < 60000; k++) {
            frac16 u = pc_cccv(&c, FRAC16(vset - v), FRAC16(iset - i));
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

    /* gprot: IEEE 1547 category II-like settings at 1 kHz, v in units of 2
     * pu, f of 100 Hz (60 Hz nominal): OV2 1.2 pu 160 ms, OV1 1.1 pu 2 s,
     * UV1 0.7 pu 2 s (shortened), UV2 0.45 pu 160 ms, OF2 62 Hz 160 ms,
     * OF1 61.2 Hz 3 s, UF1 58.5 Hz 3 s, UF2 56.5 Hz 160 ms. Scripted events
     * with the expected trip time and bit; plus random inputs against the
     * definition. */
    {
        pc_gprot_t g0 = {{{FRAC16(0.6), 160, 0}, {FRAC16(0.55), 2000, 0}, {FRAC16(0.35), 2000, 0},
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
            pc_gprot_t g = g0;
            int first = -1, firstbits = 0;
            for (int n = 0; n < 1000; n++)
                pc_gprot(&g, FRAC16(0.5), FRAC16(0.6));
            for (int n = 0; n < ev[e].dur; n++) {
                int t = pc_gprot(&g, FRAC16(ev[e].v), FRAC16(ev[e].f));
                if (t && first < 0)
                    first = n + 1, firstbits = t;
            }
            if (ev[e].at < 0 ? first >= 0 : first != ev[e].at || firstbits != ev[e].first || (g.trip & ~ev[e].bit))
                wrong++;
        }
        uint32_t s = 1547;
        long bad = 0;
#define PLCG() (s = s * 1103515245u + 12345u, (int16_t)(s >> 16))
        pc_gprot_t g = g0, ref;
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
            int r = pc_gprot(&g, v, f);
            bad += r != ref.trip || memcmp(&g, &ref, sizeof g) != 0;
        }
#undef PLCG
        printf("%-14s %ld mismatches (200k random); %d of %d scripted events wrong (trip time and bit)\n",
               "gprot", bad, wrong, (int)(sizeof ev / sizeof ev[0]));
        if (bad || wrong)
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
            pc_sms_t m = {(frac16)PLCG(), (frac16)PLCG(), PLCG() & 15, (frac16)(PLCG() & 0x7fff), 0, 0};
            frac16 th = (frac16)PLCG(), f = (frac16)PLCG();
            if (k & 1)
                f = (frac16)(m.fg + ((PLCG() & 0x3ff) - 512)), m.sh = (frac16)(m.sh & 7);
            frac16 r = pc_sms(&m, th, f);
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
            pc_sms_t m = {16384, 17067, 6, 1820, 0, 0};
            double f = 50.01;
            for (int n = 0; n < 50; n++) {
                pc_sms(&m, 0, (frac16)lround(f * 32768 / 100));
                double t = tan(m.dth * M_PI / 32768) / qf;
                f = 50 * (t + sqrt(t * t + 4)) / 2;
                if (!run && cyc < 0 && f > 50.5)
                    cyc = n + 1;
            }
            fend[run] = f;
        }
        pc_sms_t g = {16384, 17067, 6, 1820, 0, 0};
        pc_sms(&g, 0, 16384);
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
            pc_vsg_t g = {(frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(), (frac16)PLCG(),
                          (frac16)PLCG(), (frac16)PLCG(), PLCG() & 15, 0, 0, 0, 0};
            g.dw32 = (int32_t)(((uint32_t)PLCG() << 16) | (uint32_t)(PLCG() & 0xffff));
            g.th32 = (int32_t)(((uint32_t)PLCG() << 16) | (uint32_t)(PLCG() & 0xffff));
            frac16 p = (frac16)PLCG(), qq = (frac16)PLCG();
            int32_t dw0 = g.dw32;
            uint32_t th0 = (uint32_t)g.th32;
            frac16 th = pc_vsg(&g, p, qq);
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
            pc_vsg_t g = {0, 1000, 75, 25200, 8000, 26000, 328, 11, 0, 0, 0, 0};
            double thg = 0, wgr = 328 + (run ? 0.1 * 65536 / 10000 : 0), p = 0;
            for (int n = 0; n < 40000; n++) {
                if (n == 2000)
                    g.pref = 16384;
                int32_t dw0 = g.dw32;
                pc_vsg(&g, (frac16)lround(p), 0);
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
            pc_prechg_t p = {(frac16)PLCG(), (frac16)(PLCG() >> 4), (frac16)PLCG(), PLCG() & 31, PLCG() & 15,
                             PLCG() & 3, (k & 7) ? PLCG() & 31 : 32767, (frac16)PLCG()};
            pc_prechg_t o = p;
            frac16 v = (k & 3) ? (frac16)PLCG() : (frac16)(o.vlast + (PLCG() >> 6));
            int r = pc_prechg(&p, v);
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
            pc_prechg_t p = {FRAC16(0.68), 16, FRAC16(0.5), 500, 20, 0, 0, 0};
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
                int r = pc_prechg(&p, (frac16)lround(vm * 32768));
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
    /* arcdet: random inputs against the definition; then band-passed
     * string current: switching noise (uniform +-0.017), frames of 256
     * samples (sh 8: the mean), threshold 2 x baseline + 0.002, baseline
     * over 16 quiet frames, trip after a net 8 arcing frames. (a) the noise
     * doubles slowly over 400 frames, (b) one frame in 50 has 5 x noise
     * (load steps, MPPT), (c) an arc from frame 1500: 4 x broadband noise.
     * Trips in (a) and (b) must be none, (c) within 10 frames. */
    {
        long bad = 0;
        uint32_t s = 1699;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            pc_arcdet_t c = {(int32_t)(PLCG() & 0x3fff), (frac32)((uint32_t)PLCG() << 16 | PLCG()), (int16_t)(PLCG() % 12 + 1), 0,
                             (int16_t)(PLCG() & 15), (frac16)PLCG(), (int16_t)(PLCG() & 3), (frac16)PLCG(), (int16_t)(PLCG() & 15),
                             (int16_t)(PLCG() % 10), (int16_t)(PLCG() % 20 - 3), (int16_t)(PLCG() & 1), 0};
            c.n = (int16_t)(PLCG() % c.nf);
            if ((r & 7) == 3)
                c.cnt = 32767, c.ntrip = 32767;
            for (int n = 0; n < 100; n++) {
                frac16 x = (frac16)((r & 2) ? PLCG() : (int16_t)PLCG() >> 4);
                if ((n & 31) == 17)
                    x = -32768;
                double acc = (int32_t)(uint32_t)((uint32_t)c.acc + (uint32_t)fmin(32767, fabs((double)x))), base = c.base;
                int nn = c.n + 1, cnt = c.cnt, trip = c.trip, e = c.e;
                if (nn >= c.nf) {
                    nn = 0;
                    e = (int)fmin(32767, fmax(-32768, floor(acc / ldexp(1, c.sh))));
                    acc = 0;
                    double t = fmin(2147483647.0, fmax(-2147483648.0, c.floor * 65536.0 + 2.0 * c.k * floor(base / 65536) * (1 << c.ks)));
                    if (e > floor(t / 65536))
                        cnt = cnt < 32767 ? cnt + 1 : 32767;
                    else {
                        if (cnt > 0)
                            cnt--;
                        base += floor((e * 65536.0 - base) / ldexp(1, c.shb));
                    }
                    if (cnt >= c.ntrip)
                        trip = 1;
                }
                int y = pc_arcdet(&c, x);
                bad += y != trip || c.trip != trip || c.acc != acc || c.n != nn || c.cnt != cnt || c.base != base || c.e != e;
            }
        }
#undef PLCG
        int trips[3] = {0, 0, 0}, when = -1;
        uint32_t q = 41;
        for (int sc = 0; sc < 3; sc++) {
            pc_arcdet_t c = {0, FRAC32(0.0085), 256, 0, 8, FRAC16(0.5), 2, FRAC16(0.002), 4, 8, 0, 0, 0};
            for (int fr = 0; fr < 2000; fr++) {
                double a = 0.017;
                if (sc == 0)
                    a *= 1 + fmin(1, fr / 400.0);
                if (sc == 1 && fr % 50 == 49)
                    a *= 5;
                if (sc == 2 && fr >= 1500)
                    a *= 4;
                for (int k = 0; k < 256; k++) {
                    q = q * 1103515245u + 12345u;
                    double x = a * ((int)(q >> 16) / 32768.0 - 1);
                    int t = pc_arcdet(&c, FRAC16(x));
                    if (sc == 2 && t && when < 0)
                        when = fr - 1500;
                }
            }
            trips[sc] = c.trip;
        }
        printf("%-14s %ld mismatches (300k random); slowly doubling noise: %s, a 5 x frame in 50: %s, arc: trip after %d "
               "frames\n", "arcdet", bad, trips[0] ? "TRIP" : "no trip", trips[1] ? "TRIP" : "no trip", when + 1);
        if (bad || trips[0] || trips[1] || !trips[2] || when < 0 || when >= 10)
            fail = 1;
    }
    /* dcinj: random valid states against the definition; then an
     * inverter whose output has 1 % DC (sensor offset) plus 2 x the
     * correction voltage, 64 samples per period, ki 0.125 (loop gain 0.25
     * per period), limit 0.5 % for 10 periods: the DC must fall below
     * 2 LSB without a trip; with umax too small for the offset, or ki 0,
     * it must trip after exactly 10 periods. */
    {
        long bad = 0;
        uint32_t s = 1547;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            pc_dcinj_t d = {0, 0, (int16_t)((r & 15) == 5 ? 14 : PLCG() % 6), 0, (frac16)(PLCG() & 0x7fff),
                            (frac16)(PLCG() & 0x7fff), (frac16)PLCG(), (int16_t)(PLCG() % 10), (int16_t)(PLCG() % 20),
                            (int16_t)(PLCG() & 1), 0};
            d.k = (int16_t)(PLCG() % (1 << d.m));
            if ((r & 15) == 5)
                d.k = (int16_t)(16383 - PLCG() % 8);
            d.acc = (int32_t)((double)d.k * (int16_t)PLCG());
            d.u = (frac32)(((int64_t)d.umax << 16) * (int16_t)PLCG() / 32768);
            if ((r & 7) == 3)
                d.cnt = 32767, d.ntrip = 32767;
            for (int n = 0; n < 100; n++) {
                frac16 x = (frac16)((r & 2) ? PLCG() : (int16_t)PLCG() >> 4);
                if ((n & 31) == 17)
                    x = -32768;
                double acc = d.acc + (double)x, u = d.u;
                int k = d.k + 1, cnt = d.cnt, trip = d.trip, dc = d.dc;
                if (k >= 1 << d.m) {
                    k = 0;
                    dc = (int)floor(acc / (1 << d.m));
                    acc = 0;
                    u = fmin(d.umax * 65536.0, fmax(-d.umax * 65536.0, u - 2.0 * d.ki * dc));
                    cnt = abs(dc) > d.dclim ? (cnt < 32767 ? cnt + 1 : 32767) : 0;
                    if (cnt >= d.ntrip)
                        trip = 1;
                }
                int y = pc_dcinj(&d, x);
                bad += y != floor(u / 65536) || d.trip != trip || d.acc != acc || d.k != k || d.cnt != cnt ||
                       d.u != u || d.dc != dc;
            }
        }
#undef PLCG
        double fin = 0;
        int when = -1, trips[3], tper[3];
        for (int sc = 0; sc < 3; sc++) {
            pc_dcinj_t d = {0, 0, 6, 0, sc == 2 ? 0 : FRAC16(0.125), sc == 1 ? FRAC16(0.001) : FRAC16(0.1),
                            FRAC16(0.005), 10, 0, 0, 0};
            frac16 v = 0;
            tper[sc] = -1;
            for (int per = 0; per < 200; per++) {
                for (int k = 0; k < 64; k++) {
                    double i = 0.5 * sin(2 * M_PI * k / 64) + 0.01 + 2 * v / 32768.0;
                    v = pc_dcinj(&d, FRAC16(i));
                }
                if (d.trip && tper[sc] < 0)
                    tper[sc] = per + 1;
                if (sc == 0 && when < 0 && abs(d.dc) <= FRAC16(0.0005))
                    when = per + 1;
            }
            trips[sc] = d.trip;
            if (sc == 0)
                fin = fabs((double)d.dc);
        }
        printf("%-14s %ld mismatches (300k random); 1 %% DC: below 0.05 %% after %d periods, %.0f LSB after 200, "
               "%s; umax too small: trip after %d periods; ki 0: after %d\n", "dcinj", bad, when, fin,
               trips[0] ? "TRIP" : "no trip", tper[1], tper[2]);
        if (bad || trips[0] || fin > 2 || when < 0 || tper[1] != 10 || tper[2] != 10)
            fail = 1;
    }
    /* soh: random inputs and states against the definition (dsp_div's
     * own result as the reference for the division); then a cell with
     * 80 % of the nominal capacity, cycled between about 90 and 30 % SoC
     * with rests whose OCV SoC has +-1 % noise: soh within 1 % of 0.8
     * after 20 cycles; windows with too little SoC change keep counting;
     * a reversed current sensor (est <= 0) leaves soh alone. */
    {
        long bad = 0;
        uint32_t s = 6230;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            pc_soh_t h = {(int32_t)((uint32_t)PLCG() << 16 | PLCG()) >> (PLCG() & 15), (int16_t)(PLCG() & 15),
                          (frac16)(PLCG() % 4000 + 1), (int16_t)(PLCG() & 15), (frac16)(PLCG() & 0x7fff),
                          (int16_t)(PLCG() & 1), (frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() % 20), 0};
            if ((r & 7) == 3)
                h.n = 32767;
            for (int n = 0; n < 100; n++) {
                frac16 i = (frac16)((r & 2) ? PLCG() : (int16_t)PLCG() >> 6);
                int rest = (PLCG() & 3) == 0;
                frac16 sv = (frac16)(PLCG() & 0x7fff);
                if ((n & 31) == 17)
                    i = -32768;
                double q = (int32_t)((uint32_t)h.q + (uint32_t)(int32_t)i);
                int s0 = h.s0, valid = h.valid, soh = h.soh, nn = h.n, est = h.est;
                if (rest) {
                    if (!valid)
                        s0 = sv, valid = 1, q = 0;
                    else if (abs(sv - s0) >= h.dsmin) {
                        s0 = sv;
                        double qh = fmin(32767, fmax(-32768, floor(q / ldexp(1, h.sh))));
                        est = dsp_div((frac16)qh, (frac16)(sv - h.s0));
                        if (est > 0) {
                            soh = soh + (int)floor((est - soh) / ldexp(1, h.kf));
                            nn = nn < 32767 ? nn + 1 : 32767;
                        }
                        q = 0;
                    }
                }
                int y = pc_soh(&h, i, (int16_t)rest, sv);
                bad += y != soh || h.soh != soh || h.q != q || h.s0 != s0 || h.valid != valid || h.n != nn ||
                       h.est != est;
            }
        }
#undef PLCG
        /* nominal capacity 2^10 2^15 counts of i; true 0.8 of it */
        double soc = 0.9, cap = 0.8 * 32768.0 * 1024;
        uint32_t q = 77;
        pc_soh_t h = {0, 10, FRAC16(0.2), 2, 0, 0, 32767, 0, 0}, hr = h;
        int small = 0;
        for (int cyc = 0; cyc < 20; cyc++) {
            for (int ph = 0; ph < 2; ph++) {
                frac16 i = ph ? 8192 : -8192;
                double target = ph ? 0.9 : 0.3;
                while (ph ? soc < target : soc > target) {
                    soc += i / cap;
                    pc_soh(&h, i, 0, 0);
                    pc_soh(&hr, (frac16)-i, 0, 0);
                }
                for (int k = 0; k < 3; k++) {
                    q = q * 1103515245u + 12345u;
                    frac16 so = FRAC16(soc + 0.01 * ((int)(q >> 16) / 32768.0 - 1));
                    pc_soh(&h, 0, 1, so);
                    pc_soh(&hr, 0, 1, so);
                }
            }
        }
        /* an 8 % SoC step (below dsmin 0.2) keeps counting */
        pc_soh_t w = {0, 10, FRAC16(0.2), 0, FRAC16(0.5), 1, 32767, 0, 0};
        for (int k = 0; k < 256; k++)
            pc_soh(&w, -8192, 0, 0);
        pc_soh(&w, 0, 1, FRAC16(0.5 - 256 * 8192 / cap));
        small = w.n == 0 && w.q == -256 * 8192;
        double e = h.soh / 32768.0;
        printf("%-14s %ld mismatches (300k random); 80 %% cell, 20 cycles 90 <-> 30 %% with 1 %% OCV noise: soh %.4f "
               "after %d windows; small window kept counting: %s; reversed sensor: soh %d, %d windows\n", "soh", bad, e,
               h.n, small ? "yes" : "no", hr.soh, hr.n);
        if (bad || fabs(e - 0.8) > 0.01 || h.n != 39 || !small || hr.soh != 32767 || hr.n != 0)
            fail = 1;
    }
    /* sfra: random states and inputs against the definition (dsp_sincos,
     * dsp_sqrt and dsp_atan2's own results as references), sums at the
     * saturation limits; then a first-order low-pass plant y = a y + (1 -
     * a) u, a = 0.9, u = injection + 0.05 random, y read with +-0.02
     * noise: x1 = u, x2 = y at 6 frequencies, 4 periods of settling and
     * 8192 samples (whole periods) measured: gain within 1 % and phase
     * within 1 degree of H. */
    {
        long bad = 0;
        uint32_t s = 4441;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
#define R32() ((int32_t)((uint32_t)PLCG() << 16 ^ (uint32_t)PLCG() << 1 ^ (uint32_t)PLCG()))
        for (int r = 0; r < 3000; r++) {
            pc_sfra_t f = {(frac16)PLCG(), (frac16)PLCG(), (frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() % 16),
                           (int16_t)(PLCG() % 20), (int16_t)(PLCG() % 100), 0, (int16_t)((r & 15) == 7), {0, 0},
                           R32(), R32(), R32(), R32()};
            f.cnt = (int16_t)(PLCG() % 30);
            if ((r & 7) == 3)
                f.s1 = 2147483647 - (PLCG() & 0xffff), f.c2 = -2147483647 + (PLCG() & 0xffff);
            for (int n = 0; n < 100; n++) {
                frac16 x1 = (frac16)PLCG(), x2 = (frac16)PLCG();
                if ((n & 15) == 5)
                    x1 = x2 = -32768;
                pc_sfra_t g = f;
                int want = 0;
                if (!g.done) {
                    dsp_sincos(g.th, &g.sc);
                    want = (int)floor((double)g.amp * g.sc.sin / 32768);
                    if (g.cnt >= g.nskip) {
#define ACC(a, x, w) a = (frac32)fmin(2147483647.0, fmax(-2147483648.0, (double)a + floor(2.0 * x * w / ldexp(1, g.sh))))
                        ACC(g.s1, x1, g.sc.sin);
                        ACC(g.c1, x1, g.sc.cos);
                        ACC(g.s2, x2, g.sc.sin);
                        ACC(g.c2, x2, g.sc.cos);
#undef ACC
                    }
                    if (++g.cnt == g.nskip + g.n)
                        g.done = 1;
                    g.th = (frac16)(uint16_t)(g.th + g.dth);
                }
                int y = pc_sfra(&f, x1, x2);
                bad += y != want || memcmp(&f, &g, sizeof f) != 0;
            }
            /* the result */
            pc_sfra_res_t res;
            if ((r & 31) == 9)
                f.s1 = f.c1 = f.s2 = f.c2 = 0;
            if ((r & 31) == 13)
                f.s1 = -2147483647 - 1;
            pc_sfra_get(&f, &res);
            double v[4] = {f.s1, f.c1, f.s2, f.c2}, mx = 0;
            for (int i = 0; i < 4; i++)
                mx = fmax(mx, fabs(v[i]));
            int k = 0;
            if (mx == 0)
                bad += res.m1 || res.m2 || res.ph || res.k;
            else {
                while (mx * ldexp(1, k) >= 1 << 30)
                    k--;
                while (mx * ldexp(1, k) < 1 << 29)
                    k++;
                int h[4];
                for (int i = 0; i < 4; i++)
                    h[i] = (int)floor(v[i] * ldexp(1, k) / 65536);
                int m1 = dsp_sqrt(2 * (h[0] * h[0] + h[1] * h[1])), m2 = dsp_sqrt(2 * (h[2] * h[2] + h[3] * h[3]));
                int ph = (int16_t)(uint16_t)(dsp_atan2((frac16)h[3], (frac16)h[2]) - dsp_atan2((frac16)h[1], (frac16)h[0]));
                bad += res.m1 != m1 || res.m2 != m2 || res.ph != ph || res.k != k;
            }
        }
#undef R32
        double wg = 0, wp = 0;
        for (int fi = 0; fi < 6; fi++) {
            static const int dths[6] = {128, 256, 512, 1024, 2048, 4096};    /* fs / 512 .. fs / 16 */
            int dth = dths[fi], per = 65536 / dth;
            pc_sfra_t f = {0, (frac16)dth, FRAC16(0.2), 0, (int16_t)(4 * per), 8192, 0, 0, {0, 0},
                           0, 0, 0, 0};
            while ((1 << f.sh) < f.n)
                f.sh++;
            double yv = 0;
            frac16 d = 0;
            while (!f.done) {
                double u = d / 32768.0 + 0.05 * (PLCG() / 32768.0 - 0.5);
                yv = 0.9 * yv + 0.1 * u;
                double yn = yv + 0.02 * (PLCG() / 32768.0 - 0.5);
                d = pc_sfra(&f, FRAC16(u), FRAC16(yn));
            }
            pc_sfra_res_t res;
            pc_sfra_get(&f, &res);
            double complex z = cexp(I * M_PI * dth / 32768.0), H = 0.1 * z / (z - 0.9);
            double g = (double)res.m2 / res.m1, ph = res.ph * 180.0 / 32768;
            wg = fmax(wg, fabs(g / cabs(H) - 1));
            wp = fmax(wp, fabs(ph - carg(H) * 180 / M_PI));
        }
#undef PLCG
        printf("%-14s %ld mismatches (300k random, 3000 results); first-order plant, 6 frequencies fs/512 .. fs/16 "
               "with noise: gain within %.3f %%, phase within %.3f deg\n", "sfra", bad, wg * 100, wp);
        if (bad || wg > 0.01 || wp > 1)
            fail = 1;
    }
    /* avp: random valid states and inputs against the definition; then
     * vnom 0.5, rll 0.1, sh 1, slew 0.002 per call, window 0.4 .. 0.6:
     * a load step 0 -> 0.8 settles at 0.42 (= 0.5 - 0.1 * 0.8) within
     * 1 LSB, moving at the slew limit (and never more) in a call; a step
     * to -1 (reverse current) stops at vmax 0.6. */
    {
        long bad = 0;
        uint32_t s = 6151;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            int a1 = (int16_t)PLCG(), a2 = (int16_t)PLCG();
            int lo = a1 < a2 ? a1 : a2, hi = a1 < a2 ? a2 : a1;
            pc_avp_t a = {(frac16)PLCG(), (frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() & 15), (frac16)lo,
                          (frac16)hi, (frac16)(PLCG() & 0x7fff), (frac16)PLCG(), 0,
                          (frac32)((uint32_t)PLCG() << 16 ^ (uint32_t)PLCG())};
            if ((r & 7) == 3)
                a.slew = (frac16)(PLCG() & 0xff);
            for (int n = 0; n < 100; n++) {
                frac16 io = (frac16)PLCG();
                if ((n & 15) == 9)
                    io = -32768;
                double il = a.il + floor(((double)io * 65536 - a.il) / ldexp(1, a.sh));
                double t = a.vnom - floor(a.rll * floor(il / 65536) / 32768);
                t = fmin(a.vmax, fmax(a.vmin, t));
                double d = fmin(a.slew, fmax(-a.slew, t - a.v)), v = a.v + d;
                int y = pc_avp(&a, io);
                bad += y != v || a.v != v || a.il != il;
            }
        }
#undef PLCG
        pc_avp_t a = {FRAC16(0.5), FRAC16(0.1), 1, FRAC16(0.4), FRAC16(0.6), FRAC16(0.002), FRAC16(0.5), 0, 0};
        int prev = a.v, maxstep = 0;
        for (int n = 0; n < 2000; n++) {
            int v = pc_avp(&a, FRAC16(0.8));
            maxstep = abs(v - prev) > maxstep ? abs(v - prev) : maxstep;
            prev = v;
        }
        double settled = a.v / 32768.0;
        for (int n = 0; n < 2000; n++)
            pc_avp(&a, -32768);
        printf("%-14s %ld mismatches (300k random); load step 0 -> 0.8 with rll 0.1: settles at %.5f (0.42), largest "
               "step %d LSB (slew %d); reverse current: %.5f (vmax 0.6)\n", "avp", bad, settled, maxstep,
               FRAC16(0.002), a.v / 32768.0);
        if (bad || fabs(settled - 0.42) > 1.5 / 32768 || maxstep != FRAC16(0.002) || a.v != FRAC16(0.6))
            fail = 1;
    }
    /* sremu: random inputs against the definition (both modes, negative
     * and saturating voltage differences, ton beyond the period); then
     * an ideal inductor over one period, k 0.95: a buck (vin 0.8, vout
     * 0.3, ton 300 of 1000) and a boost (vin 0.3, vout 0.5, ton 200) in
     * DCM open the SR with the current between 0 and 6 % of its peak
     * (never reversed); a buck with ton 600 (vin 0.5, vout 0.3) is CCM:
     * dcm 0, the SR gets the rest of the period. */
    {
        long bad = 0;
        uint32_t s = 5113;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 300000; r++) {
            pc_sremu_t m = {(int16_t)(PLCG() & 1), (int16_t)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff),
                            (int16_t)(PLCG() % 200), 0, 0};
            int16_t ton = (int16_t)(PLCG() & 0x7fff);
            frac16 vin = (frac16)PLCG(), vout = (frac16)PLCG();
            if ((r & 7) == 3)
                vin = (frac16)(PLCG() & 0x7fff), vout = (frac16)(PLCG() & 0x7fff), ton = (int16_t)(PLCG() % 2000),
                m.period = 2000;
            double tmax = fmax(0, (double)m.period - ton - m.tdt);
            double vup = m.mode ? vin : fmin(32767, fmax(-32768, (double)vin - vout));
            double vdn = m.mode ? fmin(32767, fmax(-32768, (double)vout - vin)) : vout, t;
            if (vdn < 2)
                t = tmax;
            else if (vup <= 0 || ton <= 0)
                t = 0;
            else {
                double q = fmin(32767, floor((double)ton * vup / vdn));
                t = floor(m.k * q / 32768);
            }
            int y = pc_sremu(&m, ton, vin, vout);
            bad += y != fmin(t, tmax) || m.tsr != y || m.dcm != (t < tmax);
        }
#undef PLCG
        double rel[2];
        for (int b = 0; b < 2; b++) {
            pc_sremu_t m = {b, 1000, FRAC16(0.95), 20, 0, 0};
            double vin = b ? 0.3 : 0.8, vout = b ? 0.5 : 0.3;
            int ton = b ? 200 : 300;
            int tsr = pc_sremu(&m, (int16_t)ton, FRAC16(vin), FRAC16(vout));
            double up = b ? vin : vin - vout, dn = b ? vout - vin : vout;
            double peak = up * ton, end = peak - dn * tsr;          /* L = 1 */
            rel[b] = m.dcm ? end / peak : -1;
        }
        pc_sremu_t c = {0, 1000, FRAC16(0.95), 20, 0, 0};
        int tc = pc_sremu(&c, 600, FRAC16(0.5), FRAC16(0.3));
        printf("%-14s %ld mismatches (300k random); DCM buck: SR opens at %.2f %% of the peak current, boost "
               "%.2f %%; CCM buck: dcm %d, tsr %d (380)\n", "sremu", bad, rel[0] * 100, rel[1] * 100, c.dcm, tc);
        if (bad || rel[0] < 0 || rel[0] > 0.06 || rel[1] < 0 || rel[1] > 0.06 || c.dcm || tc != 380)
            fail = 1;
    }
    /* rocof: random states and inputs against the definition; then a
     * relay at 100 calls/s with f the deviation from 50 Hz (1.0 = 5 Hz),
     * sh 4 (a ramp of s per call settles at 15 s), thr 0.9 Hz/s, 500 ms
     * (n 50), +-5 mHz measurement noise: a 1.2 Hz/s ramp trips (within
     * 0.8 s), a 0.5 Hz/s ramp doesn't, nor a single 0.5 Hz step (its
     * transient decays before the delay); the steady ramp's d is within
     * 1 % of 15 s. */
    {
        long bad = 0;
        uint32_t s = 2711;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            pc_rocof_t c = {(frac32)((uint32_t)PLCG() << 16 ^ (uint32_t)PLCG()), (int16_t)(PLCG() & 15),
                            (frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() % 60), (int16_t)(PLCG() % 70),
                            (int16_t)(PLCG() & 1), 0};
            if ((r & 7) == 3)
                c.cnt = 32767, c.n = 32767;
            for (int n = 0; n < 100; n++) {
                frac16 f = (frac16)PLCG();
                if ((n & 15) == 9)
                    f = -32768;
                double x = (double)f * 65536, fl = c.fl + floor((x - c.fl) / ldexp(1, c.sh));
                double d = fmin(32767, fmax(-32768, floor((x - fl) / 65536)));
                int cnt = fabs(d) > c.thr ? (c.cnt < 32767 ? c.cnt + 1 : 32767) : 0;
                int trip = c.trip | (cnt >= c.n);
                int y = pc_rocof(&c, f);
                bad += y != d || c.d != d || c.fl != fl || c.cnt != cnt || c.trip != trip;
            }
        }
        int trips[4], when = -1;
        double dss = 0;
        for (int sc = 0; sc < 4; sc++) {
            /* 0: 1.2 Hz/s ramp, 1: 0.5 Hz/s ramp, 2: 0.5 Hz step, 3: noise only */
            double hz = 0;
            pc_rocof_t c = {0, 4, (frac16)(0.9 / 100 / 5 * 32768 * 15), 50, 0, 0, 0};
            for (int k = 0; k < 300; k++) {
                if (k >= 20)
                    hz = sc == 0 ? (k - 20) * 0.012 : sc == 1 ? (k - 20) * 0.005 : sc == 2 ? 0.5 : 0;
                double meas = hz + 0.005 * (PLCG() / 32768.0 - 1);
                pc_rocof(&c, (frac16)lrint(fmin(0.9999, meas / 5) * 32768));
                if (sc == 0 && c.trip && when < 0)
                    when = k - 20;
                if (sc == 0 && k == 100)
                    dss = c.d;
            }
            trips[sc] = c.trip;
        }
#undef PLCG
        double want = 0.012 / 5 * 32768 * 15;
        printf("%-14s %ld mismatches (300k random); 1.2 Hz/s: trip after %.2f s (d %.0f for %.0f); 0.5 Hz/s: %s; "
               "0.5 Hz step: %s; noise: %s\n", "rocof", bad, when / 100.0, dss, want, trips[1] ? "TRIP" : "no trip",
               trips[2] ? "TRIP" : "no trip", trips[3] ? "TRIP" : "no trip");
        if (bad || !trips[0] || when < 0 || when > 80 || trips[1] || trips[2] || trips[3] ||
            fabs(dss / want - 1) > 0.01)
            fail = 1;
    }
    /* sop: random inputs against the definition (r 0 .. 32767, every
     * branch of q, saturating voltage differences); then a Li-ion cell in
     * per unit (1.0 = 5 V and 50 A, so 20 mOhm is r 0.2), 3.0 .. 4.2 V,
     * 40 A discharge, 20 A charge: at 3.7 V discharge is voltage-limited
     * to 35 A (the terminal at 3.0 V, 105 W) and charge current-limited
     * to 20 A (4.1 V); at 3.05 V 2.5 A; below 3.0 V nothing; all within
     * 0.1 % of full scale. */
    {
        long bad = 0;
        uint32_t s = 6779;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 300000; r++) {
            pc_sop_t p = {(frac16)PLCG(), (frac16)PLCG(), (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff),
                          0, 0, 0, 0};
            frac16 ocv = (frac16)PLCG(), rr = (frac16)(PLCG() & 0x7fff);
            if ((r & 7) == 3)
                rr = (frac16)(PLCG() & 3);
            if ((r & 7) == 5)
                rr = (frac16)(PLCG() & 0xfff), ocv = (frac16)(p.vmin + (PLCG() & 0x3ff) - 0x100);
#define Q(dv) ((dv) <= 0 ? 0 : (rr < 2 || (dv) >= rr) ? 32767 : floor((dv) * 32768.0 / rr))
            double dvd = fmin(32767, fmax(-32768, (double)ocv - p.vmin));
            double dvc = fmin(32767, fmax(-32768, (double)p.vmax - ocv));
            double id = fmin(Q(dvd), p.idmax), ic = fmin(Q(dvc), p.icmax);
#undef Q
            double vd = fmin(32767, fmax(-32768, ocv - floor(id * rr / 32768)));
            double vc = fmin(32767, fmax(-32768, ocv + floor(ic * rr / 32768)));
            double pd = floor(id * vd / 32768), pc = floor(ic * vc / 32768);
            int y = pc_sop(&p, ocv, rr);
            bad += y != id || p.idis != id || p.ichg != ic || p.pdis != pd || p.pchg != pc;
        }
#undef PLCG
        pc_sop_t p = {FRAC16(3.0 / 5), FRAC16(4.2 / 5), FRAC16(40.0 / 50), FRAC16(20.0 / 50), 0, 0, 0, 0};
        pc_sop(&p, FRAC16(3.7 / 5), FRAC16(0.2));
        double idis = p.idis / 32768.0 * 50, ichg = p.ichg / 32768.0 * 50, pdis = p.pdis / 32768.0 * 250;
        double vterm = 3.7 - idis * 0.02, vchg = 3.7 + ichg * 0.02;
        pc_sop_t q = p, z = p;
        pc_sop(&q, FRAC16(3.05 / 5), FRAC16(0.2));
        pc_sop(&z, FRAC16(2.9 / 5), FRAC16(0.2));
        printf("%-14s %ld mismatches (300k random); 3.7 V, 20 mOhm: discharge %.2f A (terminal %.3f V, %.1f W), "
               "charge %.2f A (%.3f V); 3.05 V: %.2f A; 2.9 V: %d\n", "sop", bad, idis, vterm, pdis, ichg, vchg,
               q.idis / 32768.0 * 50, z.idis);
        if (bad || fabs(idis - 35) > 0.05 || fabs(vterm - 3.0) > 0.005 || fabs(pdis - 105) > 0.3 ||
            fabs(ichg - 20) > 0.05 || fabs(q.idis / 32768.0 * 50 - 2.5) > 0.05 || z.idis != 0)
            fail = 1;
    }
    /* sagdet: random inputs and states against the definition; then 50 Hz
     * mains of amplitude 0.8 at 10 kHz, vexp the ideal sine, window +-10 %
     * of the RMS, dmax 0.15 for 3 samples, sh 9 (51 ms: the mean square
     * must span cycles, or the 2f ripple of v^2 crosses the window), 50
     * samples for the window: normal mains with +-0.01 noise never trips in
     * 1 s; an outage trips the fast detector within 15 samples; a 15 % sag
     * gives the sag bit only, a 15 % swell the swell bit only, both within
     * 150 ms; a 30 degree phase jump trips the fast detector. */
    {
        long bad = 0;
        uint32_t s = 7121;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            pc_sagdet_t d = {(int32_t)((uint32_t)PLCG() << 15 ^ (uint32_t)PLCG()), (frac16)(PLCG() & 0x7fff),
                             (int16_t)(PLCG() % 10), (int16_t)(PLCG() % 12), (int16_t)(PLCG() & 15),
                             (frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff), (int16_t)(PLCG() % 30),
                             (int16_t)(PLCG() % 40), (int16_t)(PLCG() & 7)};
            if ((r & 7) == 3)
                d.cf = d.cs = 32767, d.nf = d.ns = 32767;
            for (int n = 0; n < 100; n++) {
                frac16 v = (frac16)PLCG(), ve = (frac16)PLCG();
                if ((n & 15) == 9)
                    v = -32768;
                if ((n & 3) == 1)
                    ve = (frac16)(v + PLCG() % 2000 - 1000);
                double dev = fabs((double)v - ve);
                int cf = dev > d.dmax ? (d.cf < 32767 ? d.cf + 1 : 32767) : 0;
                int trip = d.trip | (cf >= d.nf);
                double p = fmin(2147483647.0, 2.0 * v * v);
                double ms = d.ms + floor((p - d.ms) / ldexp(1, d.sh));
                double m = floor(ms / 65536), lq = floor(2.0 * d.lo * d.lo / 65536), hq = floor(2.0 * d.hi * d.hi / 65536);
                int out = m < lq ? 2 : m > hq ? 4 : 0;
                int cs = out ? (d.cs < 32767 ? d.cs + 1 : 32767) : 0;
                if (cs >= d.ns)
                    trip |= out;
                int y = pc_sagdet(&d, v, ve);
                bad += y != trip || d.trip != trip || d.cf != cf || d.cs != cs || d.ms != ms;
            }
        }
        int trips[5], when[5];
        double vr = 0.8 / sqrt(2);
        for (int sc = 0; sc < 5; sc++) {
            /* 0 normal, 1 outage, 2 sag 15 %, 3 swell 15 %, 4 phase jump 30 degrees */
            pc_sagdet_t d = {(int32_t)(vr * vr * 2147483648.0), FRAC16(0.15), 3, 0, 9, FRAC16(0.9 * vr),
                             FRAC16(1.1 * vr), 50, 0, 0};
            when[sc] = -1;
            for (int k = 0; k < 10000; k++) {
                double t = 2 * M_PI * 50 * k / 10000.0, a = 0.8, ph = 0;
                if (k >= 5037) {
                    a = sc == 1 ? 0 : sc == 2 ? 0.68 : sc == 3 ? 0.92 : 0.8;
                    ph = sc == 4 ? M_PI / 6 : 0;
                }
                double v = a * sin(t + ph) + 0.01 * (PLCG() / 32768.0 - 1);
                int y = pc_sagdet(&d, FRAC16(fmax(-1, fmin(0.9999, v))), FRAC16(0.8 * sin(t)));
                if (y && when[sc] < 0)
                    when[sc] = k - 5037;
            }
            trips[sc] = d.trip;
        }
#undef PLCG
        printf("%-14s %ld mismatches (300k random); normal: trip %d; outage: trip %d after %d samples; sag 15 %%: "
               "trip %d after %.1f ms; swell 15 %%: trip %d after %.1f ms; 30 degree jump: trip %d after %d samples\n",
               "sagdet", bad, trips[0], trips[1], when[1], trips[2], when[2] / 10.0, trips[3], when[3] / 10.0, trips[4],
               when[4]);
        if (bad || trips[0] || !(trips[1] & 1) || when[1] < 0 || when[1] > 15 || trips[2] != 2 || when[2] > 1500 ||
            trips[3] != 4 || when[3] > 1500 || !(trips[4] & 1))
            fail = 1;
    }
    /* fan: random inputs and states against the definition; then a
     * heatsink (200 J/K, 0.5 W/K natural, + 4.5 W/K at full fan speed,
     * the fan speed lagging the duty by 0.5 s) at 100 calls/s, 1.0 =
     * 200 C, ambient 25 C, on 45 C, off 35 C, curve 0.3 at 40 C to 1.0 at
     * 70 C: with 30 W the fan stays off until 45 C, kicks at full duty
     * for exactly nkick calls, never moves more than step per call after,
     * and settles within 0.1 C of the equilibrium of the curve; with 0 W
     * it switches off below 35 C; a blocked fan faults nst calls after
     * the kick. */
    {
        long bad = 0;
        uint32_t s = 6151;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int k = 0; k < 300000; k++) {
            pc_fan_t f;
            frac16 *w = &f.ton;
            for (int j = 0; j < 16; j++)
                w[j] = (frac16)PLCG();
            f.sh = PLCG() & 15;
            f.step = (frac16)(PLCG() & 0x7fff);
            f.nkick = (int16_t)(PLCG() & 0x7fff);
            if ((k & 7) == 5)
                f.cnt = 32767, f.kp = f.sh ? (frac16)-32768 : f.kp;
            if ((k & 3) == 2)
                f.kc = (int16_t)(PLCG() % 4), f.nst = (int16_t)(PLCG() % 5);
            frac16 t = (frac16)PLCG(), spd = (frac16)PLCG();
            pc_fan_t o = f;
            int y = pc_fan(&f, t, spd);
            pc_fan_t m = o;
            double r;
            if (!m.on) {
                if (t >= m.ton)
                    m.on = 1, m.kc = m.nkick;
            } else if (t < m.toff)
                m.on = 0, m.kc = 0;
            if (!m.on) {
                m.cnt = 0, m.d = 0, r = 0;
            } else {
                double x = fmax(fmin((double)t - m.tlo, 32767), -32768);
                double v = fmax(fmin(floor((double)m.kp * x * ldexp(1, m.sh) / 32768), 32767), -32768);
                double tgt = fmax(fmax(fmin(m.dmin + v, 32767), -32768), m.dmin);
                if (m.kc > 0) {
                    m.kc--, m.cnt = 0, m.d = m.dkick;
                } else {
                    double e = fmax(fmin(tgt - m.d, m.step), -m.step);
                    m.d = (frac16)fmax(fmin(m.d + e, 32767), -32768);
                    if (spd < m.smin) {
                        if (m.cnt < 32767)
                            m.cnt++;
                    } else
                        m.cnt = 0;
                    if (m.cnt >= m.nst)
                        m.fault = 1;
                }
                r = m.d;
            }
            bad += y != r || memcmp(&f, &m, sizeof f) != 0;
        }
#undef PLCG
        pc_fan_t f = {FRAC16(45 / 200.0), FRAC16(35 / 200.0), FRAC16(40 / 200.0), FRAC16(0.7 / 0.15 / 8), 3,
                      FRAC16(0.3), 32767, 100, 33, FRAC16(0.1), 200, 0, 0, 0, 0, 0};
        double T = 25, sp = 0, P = 30, maxstep = 0;
        int first_on = -1, kick = 0, prev = 0, early = 0, ton_t = 0, toggles = 0, off_at = -1, fault_at = -1, kick_end = -1;
        int k;
        for (k = 0; k < 120000; k++) {
            int d = pc_fan(&f, FRAC16(T / 200), FRAC16(sp));
            if (d && first_on < 0) {
                first_on = k;
                early = FRAC16(T / 200) < f.ton;
                ton_t = (int)(T * 100);
            }
            if (first_on >= 0 && k < first_on + 150) {
                if (d == 32767 && k < first_on + 100)
                    kick++;
            } else if (first_on >= 0 && abs(d - prev) > maxstep)
                maxstep = abs(d - prev);
            if (k > 60000 && (d == 0) != (prev == 0))
                toggles++;
            prev = d;
            sp += (d / 32768.0 - sp) * 0.01 / 0.5;
            T += (P - (T - 25) * (0.5 + 4.5 * sp)) * 0.01 / 200;
        }
        /* equilibrium of the curve: 30 = (T - 25) (0.5 + 4.5 d(T)) */
        double lo = 40, hi = 70;
        for (int n = 0; n < 60; n++) {
            double m = (lo + hi) / 2, dd = 0.3 + 0.7 * (m - 40) / 30;
            if ((m - 25) * (0.5 + 4.5 * dd) < 30)
                lo = m;
            else
                hi = m;
        }
        double teq = lo, tset = T;
        P = 0;
        for (k = 0; k < 200000 && off_at < 0; k++) {
            if (pc_fan(&f, FRAC16(T / 200), FRAC16(sp)) == 0)
                off_at = k;
            else {
                sp += (f.d / 32768.0 - sp) * 0.01 / 0.5;
                T += (P - (T - 25) * (0.5 + 4.5 * sp)) * 0.01 / 200;
            }
        }
        double toff = T;
        for (k = 0; k < 2000 && fault_at < 0; k++) {
            pc_fan(&f, FRAC16(46 / 200.0), 0);
            if (kick_end < 0 && f.kc == 0 && f.on)
                kick_end = k;
            if (f.fault)
                fault_at = k;
        }
        printf("%-14s %ld mismatches (300k random); fan on at %.1f C, kick %d calls, max step %.0f, settles at "
               "%.2f C (curve equilibrium %.2f), off at %.2f C; blocked fan faults %d calls after the kick\n",
               "fan", bad, ton_t / 100.0, kick, maxstep, tset, teq, toff, fault_at - kick_end);
        if (bad || early || first_on < 0 || kick != 100 || maxstep > 33 || fabs(tset - teq) > 0.1 || toggles ||
            off_at < 0 || toff >= 35 || toff < 34.9 || fault_at - kick_end != 200)
            fail = 1;
    }
    /* sstart: random inputs and states against the definition; then an
     * averaged converter (the loop pulls vo 5 % of the way to ref per
     * call; without the synchronous rectifier it can't sink current)
     * with the output pre-charged to 0.3, vref 0.8, step 33 LSB, window
     * 0.02 for 100 calls, OV 0.9, UV 0.7 for 20 calls: the start never
     * pulls the output below the pre-bias (a ramp from 0 with the
     * rectifier on does), the ramp ends exactly (vref - ref0) / step
     * calls in, power good comes on the npg-th call in the window and
     * drops on the first call out of it, a short trips UV after 20 calls,
     * OV trips at once, and a re-enable restarts from the present output. */
    {
        long bad = 0;
        uint32_t s = 7713;
#define PLCG() (s = s * 1103515245u + 12345u, (int)(s >> 16))
        for (int r = 0; r < 3000; r++) {
            pc_sstart_t c = {(frac16)(PLCG() & 0x7fff), (frac16)(PLCG() & 0x7fff), (frac16)PLCG(),
                             (int16_t)(1 + PLCG() % 30), (frac16)PLCG(), (frac16)PLCG(), (int16_t)(PLCG() % 30),
                             (int16_t)(PLCG() & 3), (frac16)PLCG(), (int16_t)(PLCG() % 32),
                             (int16_t)((PLCG() & 3) == 1 ? 32767 : PLCG() % 30), 0, 0, 0};
            for (int n = 0; n < 100; n++) {
                int en = (PLCG() & 31) != 7;
                frac16 vo = (frac16)((n & 1) ? PLCG() : c.vref + PLCG() % 2000 - 1000);
                if ((n & 15) == 9)
                    vo = (n & 16) ? -32768 : 32767;
                pc_sstart_t m = c;
                if (!en)
                    m.st = m.ref = m.cnt = m.pg = m.sr = m.fault = 0;
                else {
                    if (vo > m.vov && m.st != 3)
                        m.st = 3, m.fault = 1;
                    if (m.st == 0) {
                        m.ref = (frac16)(vo < 0 ? 0 : vo > m.vref ? m.vref : vo);
                        m.st = 1, m.cnt = m.ucnt = 0;
                    } else if (m.st == 1) {
                        long rr = (long)m.ref + m.step;
                        if (rr >= m.vref)
                            rr = m.vref, m.st = 2, m.cnt = 0;
                        m.ref = (frac16)rr;
                    } else if (m.st == 2) {
                        if (labs((long)vo - m.vref) <= m.win) {
                            if (m.cnt < m.npg)
                                m.cnt++;
                        } else
                            m.cnt = 0;
                        if (vo < m.vuv) {
                            if (m.ucnt < 32767)
                                m.ucnt++;
                            if (m.ucnt >= m.nuv)
                                m.st = 3, m.fault = 2;
                        } else
                            m.ucnt = 0;
                    }
                    if (m.st == 3)
                        m.ref = m.cnt = 0;
                    m.pg = m.st == 2 && m.cnt >= m.npg;
                    m.sr = m.st == 2 || (m.st == 1 && m.ref > vo);
                }
                int y = pc_sstart(&c, (int16_t)en, vo);
                bad += y != (en ? m.ref : 0) || memcmp(&c, &m, sizeof c) != 0;
            }
        }
#undef PLCG
        pc_sstart_t c = {FRAC16(0.8), 33, FRAC16(0.02), 100, FRAC16(0.9), FRAC16(0.7), 20, 0, 0, 0, 0, 0, 0, 0};
        double vo = 0.3, vmin = 1, vnaive = 0.3, nmin = 1, nref = 0;
        int ramp_end = -1, inwin = -1, pg_at = -1, k, ref0 = 0;
        for (k = 0; k < 3000; k++) {
            int st0 = c.st, ref = pc_sstart(&c, 1, FRAC16(vo));
            if (k == 0)
                ref0 = ref;
            if (ramp_end < 0 && c.st == 2)
                ramp_end = k;
            if (inwin < 0 && st0 == 2 && abs(FRAC16(vo) - c.vref) <= c.win)
                inwin = k;
            if (pg_at < 0 && c.pg)
                pg_at = k;
            double dv = 0.05 * (ref / 32768.0 - vo);
            vo += c.sr || dv > 0 ? dv : 0;
            vo -= 1e-5 * vo;
            vmin = fmin(vmin, vo);
            /* naive: ramp from 0 with the rectifier on */
            nref = fmin(nref + 33 / 32768.0, 0.8);
            vnaive += 0.05 * (nref - vnaive) - 1e-5 * vnaive;
            nmin = fmin(nmin, vnaive);
        }
        int expect_end = (FRAC16(0.8) - ref0 + 32) / 33;
        /* load step out of the window: pg drops at once */
        pc_sstart(&c, 1, FRAC16(0.77));
        int pg_drop = c.pg == 0 && c.st == 2;
        /* short: UV after nuv calls */
        int uv_at = -1;
        for (k = 0; k < 100 && uv_at < 0; k++)
            if (pc_sstart(&c, 1, FRAC16(0.1)), c.fault == 2)
                uv_at = k + 1;
        int latched = pc_sstart(&c, 1, FRAC16(0.8)) == 0 && c.st == 3;
        pc_sstart(&c, 0, FRAC16(0.5));
        int restart = pc_sstart(&c, 1, FRAC16(0.5));
        int ov = (pc_sstart(&c, 1, FRAC16(0.95)), c.fault == 1 && c.st == 3);
        printf("%-14s %ld mismatches (300k random); pre-bias 0.3: lowest output %.4f (a ramp from 0 with the "
               "rectifier on: %.4f), ramp ends at call %d (expected %d), power good %d calls after entering "
               "the window, drops on a step out: %s; short: UV after %d calls, latched: %s; re-enable starts at "
               "%.3f; OV: %s\n", "sstart", bad, vmin, nmin, ramp_end, expect_end, pg_at - inwin + 1,
               pg_drop ? "yes" : "no", uv_at, latched ? "yes" : "no", restart / 32768.0, ov ? "at once" : "no");
        if (bad || vmin < 0.3 - 0.003 || nmin > 0.1 || ramp_end != expect_end || pg_at - inwin + 1 != 100 ||
            !pg_drop || uv_at != 20 || !latched || restart != FRAC16(0.5) || !ov)
            fail = 1;
    }
    printf("%s\n", fail ? "FAIL" : "ok");
    return fail;
}
