/* On the MC56F83789: every function in C and in assembly on the same
 * pseudo-random inputs (stateful ones on a sequence), outputs compared
 * bit for bit, a checksum of the C outputs (the host build prints the
 * same), and cycles per call for both (call included, loop subtracted).
 * Built for the host with -DHOST (C only, for the checksum). */
#include <stdint.h>
#include "dsp.h"
#ifdef HOST
#include <stdio.h>
#define cycles() 0UL
#define board_init()
#else
#include "board.h"
#endif

#define N 256
static __attribute__((unused)) uint32_t lcg = 12345;
static __attribute__((unused)) frac16 rnd(void)
{
    lcg = lcg * 1664525u + 1013904223u;
    return (frac16)(lcg >> 16);
}

static __attribute__((unused)) uint32_t hash = 2166136261u;
static __attribute__((unused)) void h16(frac16 v)
{
    hash = (hash ^ (uint16_t)v) * 16777619u;
}

static __attribute__((unused)) int32_t bad;
static __attribute__((unused)) void cmp16(frac16 a, frac16 b)
{
    if (a != b)
        bad++;
    h16(a);
}

#if defined(HOST) || defined(C_ONLY)
#define ASM(f) f
#else
#define ASM(f) f##_asm
#endif

static __attribute__((unused)) dsp_3ph_t in3[N], o3c, o3a;
static __attribute__((unused)) dsp_2ph_t in2[N], o2c, o2a;
static __attribute__((unused)) dsp_sincos_t sc[N];
static __attribute__((unused)) dsp_dq_t dq[N], odc, oda;
static __attribute__((unused)) frac16 err[N];

/* cycles of n calls of one statement, minus the loop alone */
#define TIME(stmt, out) do { uint32_t t0_ = cycles(); \
        for (int16_t i_ = 0; i_ < N; i_++) { stmt; } \
        out = (cycles() - t0_); } while (0)

static __attribute__((unused)) void row(const char *name, uint32_t cc, uint32_t ca, uint32_t loop, int32_t mism)
{
    printf("%-12s C %4lu  asm %4lu  cycles/call   mismatches %ld\n", name,
           (unsigned long)((cc - loop) / N), (unsigned long)((ca - loop) / N), (long)mism);
}

int main(void)
{
    board_init();
    for (int16_t i = 0; i < N; i++) {
        in3[i].a = rnd();
        in3[i].b = rnd();
        in3[i].c = rnd();
        in2[i].alpha = rnd() / 2;               /* svm: mostly inside the hexagon */
        in2[i].beta = rnd() / 2;
        dsp_sincos(rnd(), &sc[i]);
        dq[i].d = rnd();
        dq[i].q = rnd();
        err[i] = rnd();
    }
    uint32_t loop, cc, ca;
    int32_t b0;
    volatile frac16 sink;
    TIME(sink = in3[i_].a, loop);

    b0 = bad;
    for (int16_t i = 0; i < N; i++) {
        dsp_clarke(&in3[i], &o2c);
        ASM(dsp_clarke)(&in3[i], &o2a);
        cmp16(o2c.alpha, o2a.alpha);
        cmp16(o2c.beta, o2a.beta);
    }
    TIME(dsp_clarke(&in3[i_], &o2c), cc);
    TIME(ASM(dsp_clarke)(&in3[i_], &o2a), ca);
    row("clarke", cc, ca, loop, bad - b0);

    b0 = bad;
    for (int16_t i = 0; i < N; i++) {
        dsp_clarke_inv(&in2[i], &o3c);
        ASM(dsp_clarke_inv)(&in2[i], &o3a);
        cmp16(o3c.a, o3a.a);
        cmp16(o3c.b, o3a.b);
        cmp16(o3c.c, o3a.c);
    }
    TIME(dsp_clarke_inv(&in2[i_], &o3c), cc);
    TIME(ASM(dsp_clarke_inv)(&in2[i_], &o3a), ca);
    row("clarke_inv", cc, ca, loop, bad - b0);

    b0 = bad;
    for (int16_t i = 0; i < N; i++) {
        dsp_park(&in2[i], &sc[i], &odc);
        ASM(dsp_park)(&in2[i], &sc[i], &oda);
        cmp16(odc.d, oda.d);
        cmp16(odc.q, oda.q);
    }
    TIME(dsp_park(&in2[i_], &sc[i_], &odc), cc);
    TIME(ASM(dsp_park)(&in2[i_], &sc[i_], &oda), ca);
    row("park", cc, ca, loop, bad - b0);

    b0 = bad;
    for (int16_t i = 0; i < N; i++) {
        dsp_park_inv(&dq[i], &sc[i], &o2c);
        ASM(dsp_park_inv)(&dq[i], &sc[i], &o2a);
        cmp16(o2c.alpha, o2a.alpha);
        cmp16(o2c.beta, o2a.beta);
    }
    TIME(dsp_park_inv(&dq[i_], &sc[i_], &o2c), cc);
    TIME(ASM(dsp_park_inv)(&dq[i_], &sc[i_], &o2a), ca);
    row("park_inv", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_sincos_t c, a;
        for (int32_t x = -32768; x < 32768; x += 7) {   /* a sweep of all angles */
            dsp_sincos((frac16)x, &c);
            ASM(dsp_sincos)((frac16)x, &a);
            cmp16(c.sin, a.sin);
            cmp16(c.cos, a.cos);
        }
        dsp_sincos(-32768, &c);
        ASM(dsp_sincos)(-32768, &a);
        cmp16(c.sin, a.sin);
        cmp16(c.cos, a.cos);
        TIME(dsp_sincos(err[i_], &c), cc);
        TIME(ASM(dsp_sincos)(err[i_], &a), ca);
    }
    row("sincos", cc, ca, loop, bad - b0);

    b0 = bad;
    for (int16_t i = 0; i < N; i++) {
        dsp_svm(&in2[i], &o3c);
        ASM(dsp_svm)(&in2[i], &o3a);
        cmp16(o3c.a, o3a.a);
        cmp16(o3c.b, o3a.b);
        cmp16(o3c.c, o3a.c);
    }
    TIME(dsp_svm(&in2[i_], &o3c), cc);
    TIME(ASM(dsp_svm)(&in2[i_], &o3a), ca);
    row("svm", cc, ca, loop, bad - b0);

    b0 = bad;
    for (int16_t i = 0; i < N; i++) {
        dsp_2ph_t x = in2[i];
        if (i & 1) {
            x.alpha >>= 1 + (i & 2);                    /* linear and overmodulated */
            x.beta >>= 1 + (i & 2);
        }
        cmp16(dsp_svm_ovm(&x, &o3c), ASM(dsp_svm_ovm)(&x, &o3a));
        cmp16(o3c.a, o3a.a);
        cmp16(o3c.b, o3a.b);
        cmp16(o3c.c, o3a.c);
    }

    {
        dsp_2ph_t ext[4] = {{32767, 0}, {-32768, -32768}, {0, 32767}, {-32768, 32767}};
        for (int16_t i = 0; i < 4; i++) {
            cmp16(dsp_svm_ovm(&ext[i], &o3c), ASM(dsp_svm_ovm)(&ext[i], &o3a));
            cmp16(o3c.a, o3a.a);
            cmp16(o3c.b, o3a.b);
            cmp16(o3c.c, o3a.c);
        }
    }
    TIME(dsp_svm_ovm(&in2[i_], &o3c), cc);
    TIME(ASM(dsp_svm_ovm)(&in2[i_], &o3a), ca);
    row("ovm (out)", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_3ph_t uc, ua;
        for (int16_t i = 0; i < N; i++) {
            dsp_3ph_t v = {in3[i].a, in3[i].b, in3[i].c};
            if (i & 1)
                v.b = (frac16)(v.a + (in3[i].b >> 4)), v.c = (frac16)(v.a - (in3[i].c >> 4));
            frac16 dnp = (i & 2) ? err[i] : (frac16)(err[i] >> 5);
            cmp16(dsp_svm3l(&v, dnp, &uc), ASM(dsp_svm3l)(&v, dnp, &ua));
            cmp16(uc.a, ua.a);
            cmp16(uc.b, ua.b);
            cmp16(uc.c, ua.c);
        }
        TIME(sink = dsp_svm3l(&in3[i_], err[i_], &uc), cc);
        TIME(sink = ASM(dsp_svm3l)(&in3[i_], err[i_], &ua), ca);
    }
    row("svm3l", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        static dsp_2ph_t small[N];
        for (int16_t i = 0; i < N; i++) {
            small[i].alpha = in2[i].alpha >> 3;
            small[i].beta = in2[i].beta >> 3;
        }
        TIME(dsp_svm_ovm(&small[i_], &o3c), cc);
        TIME(ASM(dsp_svm_ovm)(&small[i_], &o3a), ca);
        row("ovm (in)", cc, ca, loop, 0);
    }

    b0 = bad;
    {
        dsp_pi_t pc = {FRAC16(0.6), FRAC16(0.02), 2, FRAC16(0.9), FRAC16(-0.7), 0, 0}, pa = pc;
        for (int16_t i = 0; i < N; i++) {
            frac16 e = (frac16)(err[i] >> (i & 7));     /* small and large errors */
            cmp16(dsp_pi(&pc, e), ASM(dsp_pi)(&pa, e));
            if (pc.integ != pa.integ)
                bad++;
        }
        for (int16_t sh = 0; sh <= 3; sh++) {           /* every shift, saturating errors */
            dsp_pi_t qc = {32767, 32767, sh, 32767, -32768, 0, 0}, qa = qc;
            for (int16_t i = 0; i < 64; i++) {
                frac16 e = i & 8 ? -32768 : 32767;
                cmp16(dsp_pi(&qc, e), ASM(dsp_pi)(&qa, e));
                if (qc.integ != qa.integ)
                    bad++;
            }
        }
        TIME(sink = dsp_pi(&pc, err[i_]), cc);
        TIME(sink = ASM(dsp_pi)(&pa, err[i_]), ca);
    }
    row("pi", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_iir1_t fc = {1638, 1638, 13107, 0, 0}, fa = fc;      /* low-pass, a = 0.8 */
        dsp_iir1_t gc = {16000, -16000, 32000, 0, 0}, ga = gc;   /* near-integrator: saturates */
        for (int16_t i = 0; i < N; i++) {
            cmp16(dsp_iir1(&fc, err[i]), ASM(dsp_iir1)(&fa, err[i]));
            cmp16(dsp_iir1(&gc, err[i]), ASM(dsp_iir1)(&ga, err[i]));
        }
        TIME(sink = dsp_iir1(&fc, err[i_]), cc);
        TIME(sink = ASM(dsp_iir1)(&fa, err[i_]), ca);
    }
    row("iir1", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_ramp_t rc = {0, 700, 300}, ra = rc;
        for (int16_t i = 0; i < N; i++) {
            frac16 t = err[i & ~15];                    /* hold each target 16 steps */
            cmp16(dsp_ramp(&rc, t), ASM(dsp_ramp)(&ra, t));
        }
        dsp_ramp_t ec = {32000, 32767, 32767}, ea = ec;  /* steps past the int16 range */
        for (int16_t i = 0; i < 8; i++) {
            frac16 t = i & 1 ? 32767 : -32768;
            cmp16(dsp_ramp(&ec, t), ASM(dsp_ramp)(&ea, t));
        }
        TIME(sink = dsp_ramp(&rc, err[i_]), cc);
        TIME(sink = ASM(dsp_ramp)(&ra, err[i_]), ca);
    }
    row("ramp", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_framp_t fc = {0, 7, 0, 0, 0x7fffffffL, 0, 0}, fa = fc;
        for (int16_t i = 0; i < N; i++) {
            frac16 tg = (i & 3) == 0 ? in3[i].a : fc.tprev;
            cmp16(dsp_framp(&fc, tg), ASM(dsp_framp)(&fa, tg));
            cmp16(fc.reached, fa.reached);
            cmp16((frac16)fc.incr, (frac16)fa.incr);
            cmp16((frac16)(fc.incr >> 16), (frac16)(fa.incr >> 16));
            cmp16((frac16)fc.state, (frac16)fa.state);
            if ((i & 15) == 15) {
                fc.n = fa.n = (i & 16) ? 1 + (in3[i].b & 0x7ffe) : 1 + (in3[i].b & 7);
                fc.imax = fa.imax = (frac32)((uint32_t)(uint16_t)(err[i] & 0x7fff) << 16 | (uint16_t)in3[i].c) >>
                                    (in3[i].a & 15);
            }
        }
        TIME(sink = dsp_framp(&fc, in3[i_ & 1].a), cc);
        TIME(sink = ASM(dsp_framp)(&fa, in3[i_ & 1].a), ca);
    }
    row("framp", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_scurve_t sc = {40, 0, 300000L, 0, 0, 0}, sa = sc;
        frac16 tg = 0;
        for (int16_t i = 0; i < N; i++) {
            if ((i & 7) == 0)
                tg = in3[i].a;
            if ((i & 63) == 63) {
                sc.nmax = sa.nmax = 1 + (in3[i].b & 63);
                sc.j = sa.j = (frac32)((uint32_t)(uint16_t)(err[i] & 0x3fff) << 4) + 1;
                sc.n = sa.n = 0, sc.a = sa.a = 0, sc.d = sa.d = 0;
            }
            cmp16(dsp_scurve(&sc, tg), ASM(dsp_scurve)(&sa, tg));
            cmp16(sc.n, sa.n);
            cmp16((frac16)sc.a, (frac16)sa.a);
            cmp16((frac16)(sc.a >> 16), (frac16)(sa.a >> 16));
            cmp16((frac16)sc.d, (frac16)sa.d);
            cmp16((frac16)(sc.d >> 16), (frac16)(sa.d >> 16));
            cmp16((frac16)sc.v, (frac16)sa.v);
        }
        TIME(sink = dsp_scurve(&sc, in3[i_ & 1].a), cc);
        TIME(sink = ASM(dsp_scurve)(&sa, in3[i_ & 1].a), ca);
    }
    row("scurve", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_refgen_t gc = {1, 131, 26214, 40, 0, 8192, 0, 0, 0, 0, 0}, ga = gc;
        for (int16_t i = 0; i < N; i++) {
            cmp16(dsp_refgen(&gc), ASM(dsp_refgen)(&ga));
            cmp16(gc.y2, ga.y2);
            cmp16(gc.y3, ga.y3);
            cmp16(gc.amp, ga.amp);
            cmp16((frac16)gc.p, (frac16)ga.p);
            if ((i & 7) == 7) {
                gc.mode = ga.mode = (i >> 3) & 7;
                gc.freq = ga.freq = in3[i].a;
                gc.atgt = ga.atgt = in3[i].b;
                gc.arate = ga.arate = in3[i].c & 0x7fff;
                gc.offset = ga.offset = (i & 64) ? err[i] : (frac16)(err[i] >> 3);
                gc.duty = ga.duty = in3[i].a & 0x7fff;
            }
        }
        gc.mode = ga.mode = 1;
        TIME(sink = dsp_refgen(&gc), cc);
        TIME(sink = ASM(dsp_refgen)(&ga), ca);
    }
    row("refgen", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_foldback_t fc[3] = {{20000, 22369, 12, 32767, 0}, {-32768, 32767, 0, 32767, -32768},
                               {-1000, 32767, 15, -5000, -20000}};
        for (int16_t i = 0; i < N; i++) {
            dsp_foldback_t r = {in3[i].a, in3[i].b & 0x7fff, in3[i].c & 15, 0, 0};
            r.lim = err[i] > r.x0 ? err[i] : r.x0;      /* any omin <= lim */
            r.omin = err[i] > r.x0 ? r.x0 : err[i];
            cmp16(dsp_foldback(&r, in2[i].alpha), ASM(dsp_foldback)(&r, in2[i].alpha));
            for (int16_t n = 0; n < 3; n++)
                cmp16(dsp_foldback(&fc[n], err[i]), ASM(dsp_foldback)(&fc[n], err[i]));
        }
        cmp16(dsp_foldback(&fc[1], 32767), ASM(dsp_foldback)(&fc[1], 32767));
        TIME(sink = dsp_foldback(&fc[0], err[i_] | 0x4000), cc);
        TIME(sink = ASM(dsp_foldback)(&fc[0], err[i_] | 0x4000), ca);
    }
    row("foldback", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t sh = 0; sh <= 15; sh += 3) {
            dsp_ema_t fc = {0, sh}, fa = fc;
            for (int16_t i = 0; i < N; i++) {
                frac16 x = i & 64 ? 32767 : (frac16)-32768;
                if (i & 1)
                    x = err[i];
                cmp16(dsp_ema(&fc, x), ASM(dsp_ema)(&fa, x));
                if (fc.acc != fa.acc)
                    bad++;
            }
        }
        dsp_ema_t fc = {0, 4}, fa = fc;
        TIME(sink = dsp_ema(&fc, err[i_]), cc);
        TIME(sink = ASM(dsp_ema)(&fa, err[i_]), ca);
    }
    row("ema (sh 4)", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_df22_t fc = {2458, -2048, 410, 9830, -2949, 29491, -29491, 0, 0, 0, 0}, fa = fc;
        dsp_df22_t gc = {16000, 16000, 16000, 32000, -16000, 32767, -32768, 0, 0, 0, 0}, ga = gc;
        for (int16_t i = 0; i < N; i++) {
            cmp16(dsp_df22(&fc, err[i]), ASM(dsp_df22)(&fa, err[i]));
            cmp16(dsp_df22(&gc, err[i]), ASM(dsp_df22)(&ga, err[i]));   /* saturates */
            if (fc.y2 != fa.y2 || fc.x2 != fa.x2)
                bad++;
        }
        TIME(sink = dsp_df22(&fc, err[i_]), cc);
        TIME(sink = ASM(dsp_df22)(&fa, err[i_]), ca);
    }
    row("df22", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_df23_t fc = {1638, -819, 328, -82, 12288, -6062, 983, 29491, -29491, 0, 0, 0, 0, 0, 0}, fa = fc;
        dsp_df23_t gc = {16000, 16000, 16000, 16000, 32000, 32000, -32000, 32767, -32768,
                        0, 0, 0, 0, 0, 0}, ga = gc;
        for (int16_t i = 0; i < N; i++) {
            cmp16(dsp_df23(&fc, err[i]), ASM(dsp_df23)(&fa, err[i]));
            cmp16(dsp_df23(&gc, err[i]), ASM(dsp_df23)(&ga, err[i]));
            if (fc.y3 != fa.y3 || fc.x3 != fa.x3)
                bad++;
        }
        TIME(sink = dsp_df23(&fc, err[i_]), cc);
        TIME(sink = ASM(dsp_df23)(&fa, err[i_]), ca);
    }
    row("df23", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        static const frac32 edge[] = {0, 1, 2, 3, 2147483647L, 2147483646L, 1073741824L, -1, -2147483647L - 1};
        for (int16_t i = 0; i < 9; i++)
            cmp16(dsp_sqrt(edge[i]), ASM(dsp_sqrt)(edge[i]));
        for (int16_t i = 0; i < N; i++) {
            frac32 x = (frac32)((uint32_t)(uint16_t)in3[i].a << 16 | (uint16_t)in3[i].b);
            cmp16(dsp_sqrt(x), ASM(dsp_sqrt)(x));
        }
        TIME(sink = dsp_sqrt((frac32)in3[i_].a << 15), cc);
        TIME(sink = ASM(dsp_sqrt)((frac32)in3[i_].a << 15), ca);
    }
    row("sqrt", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            dsp_dq_t vc = dq[i], va = dq[i];
            frac16 max = (frac16)(in3[i].c & 0x7FFF);
            dsp_dqlimit(&vc, max);
            ASM(dsp_dqlimit)(&va, max);
            cmp16(vc.d, va.d);
            cmp16(vc.q, va.q);
        }
        dsp_dq_t v = dq[0];
        TIME((v = dq[i_], dsp_dqlimit(&v, 20000)), cc);
        TIME((v = dq[i_], ASM(dsp_dqlimit)(&v, 20000)), ca);
        sink = v.q;
    }
    row("dqlimit", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        static const frac16 ud[] = {0, 1, 2, 3, 100, 16384, 32767, -5};
        dsp_2ph_t oc, oa;
        for (int16_t i = 0; i < N; i++) {
            frac16 udc = i < 64 ? ud[i & 7] : (frac16)(in3[i].c & 0x7FFF);
            frac16 mod = i & 1 ? (frac16)-32768 : in3[i].b;
            dsp_ripple(&in2[i], mod, udc, &oc);
            ASM(dsp_ripple)(&in2[i], mod, udc, &oa);
            cmp16(oc.alpha, oa.alpha);
            cmp16(oc.beta, oa.beta);
        }
        TIME(dsp_ripple(&in2[i_], 26000, 30000, &oc), cc);
        TIME(ASM(dsp_ripple)(&in2[i_], 26000, 30000, &oa), ca);
    }
    row("ripple", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_pid_t pc = {16384, 1638, 6554, 19661, 1, 26214, -26214, 0, 0, 0, 0}, pa = pc;
        dsp_pid_t sc = {32767, 32767, 32767, 32767, 3, 32767, -32768, 0, 0, 0, 0}, sa = sc;
        for (int16_t i = 0; i < N; i++) {
            cmp16(dsp_pid(&pc, err[i]), ASM(dsp_pid)(&pa, err[i]));
            cmp16(dsp_pid(&sc, err[i]), ASM(dsp_pid)(&sa, err[i]));   /* saturates */
            if (pc.integ != pa.integ || pc.d1 != pa.d1 || sc.integ != sa.integ || sc.d1 != sa.d1)
                bad++;
        }
        TIME(sink = dsp_pid(&pc, err[i_]), cc);
        TIME(sink = ASM(dsp_pid)(&pa, err[i_]), ca);
    }
    row("pid", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_spll3_t pc = {{16384, 655, 0, 4000, -4000, 0, 0}, 0, 328, 0, {0, 0}}, pa = pc;
        dsp_spll3_t sc2 = {{32767, 32767, 3, 32767, -32768, 0, 0}, 1000, 32000, 0, {0, 0}}, sa = sc2;
        for (int16_t i = 0; i < N; i++) {
            cmp16(dsp_spll3(&pc, in2[i].alpha, in2[i].beta), ASM(dsp_spll3)(&pa, in2[i].alpha, in2[i].beta));
            cmp16(dsp_spll3(&sc2, in3[i].a, in3[i].b), ASM(dsp_spll3)(&sa, in3[i].a, in3[i].b));
            if (pc.w != pa.w || pc.pi.integ != pa.pi.integ || sc2.w != sa.w)
                bad++;
        }
        TIME(sink = dsp_spll3(&pc, in2[i_].alpha, in2[i_].beta), cc);
        TIME(sink = ASM(dsp_spll3)(&pa, in2[i_].alpha, in2[i_].beta), ca);
    }
    row("spll3", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_spll1_t pc = {{164, 1, 0, 160, -160, 0, 0}, 0, 328, 328, {0, 0}, 23170, 0, 0}, pa = pc;
        dsp_spll1_t sc2 = {{32767, 32767, 3, 32767, -32768, 0, 0}, 1000, 32000, 0, {0, 0}, 32767, 0, 0},
                   sa = sc2;
        for (int16_t i = 0; i < N; i++) {
            cmp16(dsp_spll1(&pc, in2[i].alpha), ASM(dsp_spll1)(&pa, in2[i].alpha));
            cmp16(dsp_spll1(&sc2, in3[i].a), ASM(dsp_spll1)(&sa, in3[i].a));
            if (pc.w != pa.w || pc.al != pa.al || pc.be != pa.be || pc.pi.integ != pa.pi.integ ||
                sc2.w != sa.w || sc2.al != sa.al || sc2.be != sa.be)
                bad++;
            if (sc2.al == INT32_MAX || sc2.al == INT32_MIN || sc2.be == INT32_MAX || sc2.be == INT32_MIN)
                h16(1);                                 /* saturation reached (in the checksum) */
        }
        TIME(sink = dsp_spll1(&pc, in2[i_].alpha), cc);
        TIME(sink = ASM(dsp_spll1)(&pa, in2[i_].alpha), ca);
    }
    row("spll1", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_dsogi_t dc = {23170, 328, 0, 0, 0, 0, {0, 0}, {0, 0}, {0, 0}, {0, 0}}, da = dc;
        for (int16_t i = 0; i < N; i++) {
            frac16 a = in2[i].alpha, b = in2[i].beta;
            if ((i & 63) == 13)
                a = b = (i & 64) ? 32767 : (frac16)-32768;
            if ((i & 31) == 0) {
                dc.k = da.k = in3[i].a;
                dc.w = da.w = in3[i].b;
            }
            dsp_dsogi(&dc, a, b);
            ASM(dsp_dsogi)(&da, a, b);
            cmp16((int16_t)dc.al_a, (int16_t)da.al_a);
            cmp16((int16_t)(dc.al_a >> 16), (int16_t)(da.al_a >> 16));
            cmp16((int16_t)dc.be_b, (int16_t)da.be_b);
            cmp16((int16_t)(dc.be_b >> 16), (int16_t)(da.be_b >> 16));
            cmp16(dc.pos.alpha, da.pos.alpha);
            cmp16(dc.pos.beta, da.pos.beta);
            cmp16(dc.neg.alpha, da.neg.alpha);
            cmp16(dc.neg.beta, da.neg.beta);
        }
        TIME(dsp_dsogi(&dc, in2[i_].alpha, in2[i_].beta), cc);
        TIME(ASM(dsp_dsogi)(&da, in2[i_].alpha, in2[i_].beta), ca);
    }
    row("dsogi", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_fll_t lc = {23170, 1024, 64, 100, 1000, 328, 328, 0, 0, 8, 0, 0, 0}, la = lc;
        for (int16_t i = 0; i < N; i++) {
            frac16 v = in2[i].alpha;
            if ((i & 63) == 13)
                v = (i & 64) ? 32767 : (frac16)-32768;
            if ((i & 31) == 0) {
                lc.k = la.k = in3[i].a;
                lc.g = la.g = (i & 32) ? in3[i].b : (frac16)-32768;
                lc.sh = la.sh = err[i] & 15;
                lc.amin = la.amin = (frac16)(1 + (in3[i].c & 0x7ffe));
                lc.wmin = la.wmin = (frac16)(err[i] < 0 ? err[i] : -err[i]);
                lc.wmax = la.wmax = (frac16)(in2[i].beta & 0x7fff);
            }
            cmp16(dsp_fll(&lc, v), ASM(dsp_fll)(&la, v));
            cmp16(lc.f, la.f);
            cmp16(lc.q, la.q);
            cmp16((int16_t)lc.wi, (int16_t)la.wi);
            cmp16((int16_t)(lc.wi >> 16), (int16_t)(la.wi >> 16));
            cmp16((int16_t)lc.be, (int16_t)la.be);
            cmp16((int16_t)(lc.be >> 16), (int16_t)(la.be >> 16));
        }
        TIME(sink = dsp_fll(&lc, in2[i_].alpha), cc);
        TIME(sink = ASM(dsp_fll)(&la, in2[i_].alpha), ca);
    }
    row("fll", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        static frac16 bc[16], ba[16], gc[1], ga[1];
        dsp_mavg_t fc = {0, bc, 4, 0}, fa = {0, ba, 4, 0};
        dsp_mavg_t hc = {0, gc, 0, 0}, ha = {0, ga, 0, 0};
        for (int16_t i = 0; i < N; i++) {
            frac16 x = i & 32 ? (frac16)-32768 : err[i];
            cmp16(dsp_mavg(&fc, x), ASM(dsp_mavg)(&fa, x));
            cmp16(dsp_mavg(&hc, x), ASM(dsp_mavg)(&ha, x));
            if (fc.sum != fa.sum || fc.idx != fa.idx)
                bad++;
        }
        TIME(sink = dsp_mavg(&fc, err[i_]), cc);
        TIME(sink = ASM(dsp_mavg)(&fa, err[i_]), ca);
    }
    row("mavg (16)", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        /* random alpha and delta, kd 2^sh = delta^(alpha - 1) roughly (the
         * product stays below 1); every e class, the edges */
        dsp_fal_t fc = {16384, 328, 32767, 5};
        for (int16_t i = 0; i < N; i++) {
            if ((i & 15) == 0) {
                fc.alpha = (err[i] & 0x7fff) | 1;
                fc.delta = in3[i].a & 0x3ff;
                fc.sh = (i >> 4) & 7;
                int32_t k = (1073741823L >> fc.sh) / (fc.delta + 1);
                fc.kd = k > 32767 ? 32767 : (frac16)k;
            }
            frac16 e = err[(i + 5) & (N - 1)] >> (i & 15);
            cmp16(dsp_fal(&fc, e), ASM(dsp_fal)(&fc, e));
        }
        const frac16 edge[] = {0, 1, -1, 32767, -32767, -32768, 16384, -16384, 16383, 2, 3};
        for (int16_t i = 0; i < 11; i++)
            cmp16(dsp_fal(&fc, edge[i]), ASM(dsp_fal)(&fc, edge[i]));
        TIME(sink = dsp_fal(&fc, 5000), cc);
        TIME(sink = ASM(dsp_fal)(&fc, 5000), ca);
    }
    row("fal", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_adrc_t ac = {1638, 5243, 210, 410, 20480, 5, -26214, 26214, 0, 0, 0, 0}, aa = ac;
        for (int16_t i = 0; i < N; i++) {
            frac16 r = err[i], y = in3[i].a;
            if ((i & 63) == 21)
                r = y = (i & 64) ? 32767 : (frac16)-32768;
            if ((i & 31) == 0) {
                ac.cb = aa.cb = in3[i].b;
                ac.c2 = aa.c2 = in3[i].c;
                ac.c3 = aa.c3 = err[i] >> 3;
                ac.kp = aa.kp = in3[i].a;
                ac.kz = aa.kz = in3[i].c;
                ac.sh = aa.sh = (i >> 5) & 15;
                ac.umin = aa.umin = -(in3[i].b & 0x7fff);
                ac.umax = aa.umax = in3[i].c & 0x7fff;
            }
            cmp16(dsp_adrc(&ac, r, y), ASM(dsp_adrc)(&aa, r, y));
            cmp16(ac.e, aa.e);
            cmp16((int16_t)ac.z1, (int16_t)aa.z1);
            cmp16((int16_t)(ac.z1 >> 16), (int16_t)(aa.z1 >> 16));
            cmp16((int16_t)ac.z2, (int16_t)aa.z2);
            cmp16((int16_t)(ac.z2 >> 16), (int16_t)(aa.z2 >> 16));
        }
        TIME(sink = dsp_adrc(&ac, err[i_], in3[i_].a), cc);
        TIME(sink = ASM(dsp_adrc)(&aa, err[i_], in3[i_].a), ca);
    }
    row("adrc", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        /* random parameters and states (saturating everywhere), every
         * shift, and the extreme g d << 3 */
        dsp_dbeat_t dc = {0, 0, 0, 0, 0}, da;
        for (int16_t i = 0; i < N; i++) {
            dc.r = in3[i].c; dc.a = err[(i + 9) & (N - 1)]; dc.g = in2[i].alpha;
            dc.sh = i & 3; dc.up = err[(i + 3) & (N - 1)];
            frac16 ir = in3[i].a, is = in3[i].b, e = err[i];
            if (i & 32)
                ir >>= 3, is >>= 3, e >>= 3, dc.up >>= 3;
            if ((i & 63) == 5)
                dc.g = (frac16)-32768, dc.sh = 3, ir = (frac16)-32768, is = 32767;
            da = dc;
            cmp16(dsp_dbeat(&dc, ir, is, e), ASM(dsp_dbeat)(&da, ir, is, e));
            cmp16(dc.up, da.up);
        }
        TIME(sink = dsp_dbeat(&dc, in3[i_].a, in3[i_].b, err[i_]), cc);
        TIME(sink = ASM(dsp_dbeat)(&da, in3[i_].a, in3[i_].b, err[i_]), ca);
    }
    row("dbeat", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_mpc_t lc = {1638, 33, 32767, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, la = lc;
        for (int16_t i = 0; i < N; i++) {
            frac16 ia = in3[i].a, ib = in3[i].b;
            if (i & 1)
                ia >>= 2, ib >>= 2;
            if ((i & 63) == 7)
                ia = ib = -32768;
            lc.ea = la.ea = err[i];
            lc.eb = la.eb = in3[i].c >> 1;
            lc.ra = la.ra = in3[i ^ 1].a;
            lc.rb = la.rb = (i & 2) ? in3[i ^ 1].b : in3[i ^ 1].b >> 3;
            cmp16(dsp_mpc(&lc, ia, ib), ASM(dsp_mpc)(&la, ia, ib));
            cmp16(lc.i1a, la.i1a);
            cmp16(lc.i1b, la.i1b);
            cmp16((frac16)lc.cost, (frac16)la.cost);
            cmp16((frac16)(lc.cost >> 16), (frac16)(la.cost >> 16));
            if ((i & 15) == 15) {
                lc.kv = la.kv = (i & 16) ? in3[i].c & 0x7fff : in3[i].c & 0xfff;
                lc.kr = la.kr = (i & 32) ? err[i] & 0x7fff : err[i] & 0xff;
                lc.vdc = la.vdc = in3[i].a & 0x7fff;
            }
        }
        TIME(sink = dsp_mpc(&lc, in3[i_].a, in3[i_].b), cc);
        TIME(sink = ASM(dsp_mpc)(&la, in3[i_].a, in3[i_].b), ca);
    }
    row("mpc", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            frac16 y = in2[i].alpha, x = in2[i].beta;
            cmp16(dsp_atan2(y, x), ASM(dsp_atan2)(y, x));
            cmp16(dsp_atan2(err[i], (frac16)-32768), ASM(dsp_atan2)(err[i], (frac16)-32768));
            cmp16(dsp_atan2((frac16)-32768, err[i]), ASM(dsp_atan2)((frac16)-32768, err[i]));
        }
        cmp16(dsp_atan2(0, 0), ASM(dsp_atan2)(0, 0));
        TIME(sink = dsp_atan2(in2[i_].alpha, in2[i_].beta), cc);
        TIME(sink = ASM(dsp_atan2)(in2[i_].alpha, in2[i_].beta), ca);
    }
    row("atan2", cc, ca, loop, bad - b0);

    b0 = bad;
    for (int32_t x = -32768; x <= 32767; x += 7)
        cmp16(dsp_asin((frac16)x), ASM(dsp_asin)((frac16)x));
    cmp16(dsp_asin(32767), ASM(dsp_asin)(32767));
    cmp16(dsp_asin(-32767), ASM(dsp_asin)(-32767));
    cmp16(dsp_asin(0), ASM(dsp_asin)(0));
    TIME(sink = dsp_asin(in3[i_].a), cc);
    TIME(sink = ASM(dsp_asin)(in3[i_].a), ca);
    row("asin", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        static const frac16 e[] = {0, 1, -1, 2, -2, 3, 32767, -32768, 32766, -32767, 16384, -16384};
        for (int16_t i = 0; i < 12; i++)
            for (int16_t j = 0; j < 12; j++)
                cmp16(dsp_div(e[i], e[j]), ASM(dsp_div)(e[i], e[j]));
        for (int16_t i = 0; i < N; i++) {
            cmp16(dsp_div(in3[i].a, in3[i].b), ASM(dsp_div)(in3[i].a, in3[i].b));
            frac16 x = in3[i].a / 8;
            cmp16(dsp_div(x, in3[i].b), ASM(dsp_div)(x, in3[i].b));
        }
        TIME(sink = dsp_div(in3[i_].a / 8, in3[i_].b), cc);
        TIME(sink = ASM(dsp_div)(in3[i_].a / 8, in3[i_].b), ca);
    }
    row("div", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        static frac16 t[(1 << 6) + 1];
        for (int16_t j = 0; j <= 64; j++)
            t[j] = j & 3 ? err[j] : (j & 4 ? 32767 : (frac16)-32768);
        for (int16_t i = 0; i < N; i++)
            for (int16_t n = 0; n <= 6; n += 2)
                cmp16(dsp_lut1d(t, err[i], n), ASM(dsp_lut1d)(t, err[i], n));
        cmp16(dsp_lut1d(t, 32767, 6), ASM(dsp_lut1d)(t, 32767, 6));
        cmp16(dsp_lut1d(t, (frac16)-32768, 6), ASM(dsp_lut1d)(t, (frac16)-32768, 6));
        TIME(sink = dsp_lut1d(t, err[i_], 6), cc);
        TIME(sink = ASM(dsp_lut1d)(t, err[i_], 6), ca);
    }
    row("lut1d (65)", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        static frac16 t[33 * 17];
        for (int16_t j = 0; j < 33 * 17; j++)
            t[j] = j & 3 ? err[j & (N - 1)] : (j & 4 ? 32767 : (frac16)-32768);
        dsp_lut2d_t l[4] = {{t, 0, 0}, {t, 5, 4}, {t, 2, 6}, {t, 4, 1}};
        for (int16_t i = 0; i < N; i++)
            for (int16_t n = 0; n < 4; n++)
                cmp16(dsp_lut2d(&l[n], err[i], in3[i].a), ASM(dsp_lut2d)(&l[n], err[i], in3[i].a));
        cmp16(dsp_lut2d(&l[1], 32767, 32767), ASM(dsp_lut2d)(&l[1], 32767, 32767));
        cmp16(dsp_lut2d(&l[1], (frac16)-32768, (frac16)-32768), ASM(dsp_lut2d)(&l[1], (frac16)-32768, (frac16)-32768));
        TIME(sink = dsp_lut2d(&l[1], err[i_], in3[i_].a), cc);
        TIME(sink = ASM(dsp_lut2d)(&l[1], err[i_], in3[i_].a), ca);
    }
    row("lut2d", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_integ_t gc = {0, 0, 3277}, ga = gc, hc = {0, 0, -32768}, ha = hc;
        for (int16_t i = 0; i < N; i++) {
            cmp16(dsp_integ(&gc, err[i]), ASM(dsp_integ)(&ga, err[i]));
            frac16 x = i & 1 ? (frac16)-32768 : in3[i].a;
            cmp16(dsp_integ(&hc, x), ASM(dsp_integ)(&ha, x));
            if (gc.acc != ga.acc || hc.acc != ha.acc)
                bad++;
        }
        TIME(sink = dsp_integ(&gc, err[i_]), cc);
        TIME(sink = ASM(dsp_integ)(&ga, err[i_]), ca);
    }
    row("integ", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_pr_t pc = {0, 0, 8000, 300, 2000, 30000}, pa = pc;
        dsp_pr_t qc = {0, 0, -32768, 32767, -32768, 32767}, qa = qc;
        dsp_pr_t rc = {0, 0, 16384, 4000, 0, 20000}, ra = rc;
        for (int16_t i = 0; i < N; i++) {
            cmp16(dsp_pr(&pc, err[i] / 8), ASM(dsp_pr)(&pa, err[i] / 8));
            cmp16(dsp_pr(&qc, err[i]), ASM(dsp_pr)(&qa, err[i]));
            rc.wt = ra.wt = in3[i].b;                   /* any frequency */
            cmp16(dsp_pr(&rc, err[i]), ASM(dsp_pr)(&ra, err[i]));
            if (pc.v1 != pa.v1 || pc.v2 != pa.v2 || qc.v1 != qa.v1 || qc.v2 != qa.v2 ||
                rc.v1 != ra.v1 || rc.v2 != ra.v2)
                bad++;
        }
        TIME(sink = dsp_pr(&pc, err[i_] / 8), cc);
        TIME(sink = ASM(dsp_pr)(&pa, err[i_] / 8), ca);
    }
    row("pr", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_speedpr_t sc = {32767UL * 400, 0, 0, 0}, sa = sc;
        dsp_speedpr_t uc = {0x7fffffffUL, 0, 0, 0}, ua = uc;
        uint16_t t = 0;
        for (int16_t i = 0; i < N * 4; i++) {
            int16_t j = i & (N - 1);
            t += (uint16_t)(i & 512 ? 4000 : (in3[j].a & 0x3ff));       /* slow stretches stall */
            int16_t e = (err[j] & 3) == 0;
            cmp16(dsp_speedpr(&sc, t, e), ASM(dsp_speedpr)(&sa, t, e));
            cmp16(dsp_speedpr(&uc, (uint16_t)in3[j].b, e), ASM(dsp_speedpr)(&ua, (uint16_t)in3[j].b, e));
            if (sc.prev != sa.prev || sc.stall != sa.stall || uc.prev != ua.prev || uc.stall != ua.stall)
                bad++;
            h16(sc.stall);
        }
        sc.stall = sa.stall = 0;
        TIME(sink = dsp_speedpr(&sc, (uint16_t)(sc.prev + 1000 + (err[i_] & 255)), i_ & 1), cc);
        TIME(sink = ASM(dsp_speedpr)(&sa, (uint16_t)(sa.prev + 1000 + (err[i_] & 255)), i_ & 1), ca);
    }
    row("speedpr", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        /* full-scale random samples (denominators above 32767), small ones
         * (-1 / 0 steps), a timeout, a k that saturates q */
        dsp_zcd_t zc = {52428800u, 0, 0, 0, 32767, 0, 0, 0}, za = zc;
        for (int16_t r = 0; r < 3; r++) {
            for (int16_t i = 0; i < N; i++) {
                frac16 x = r == 0 ? in3[i].a : r == 1 ? (frac16)(err[i] >> 13) : (frac16)(err[i] >> 4);
                cmp16(dsp_zcd(&zc, x), ASM(dsp_zcd)(&za, x));
                cmp16(zc.f, za.f);
                cmp16(zc.rocof, za.rocof);
                cmp16(zc.period, za.period);
                cmp16(zc.c, za.c);
            }
            zc.hyst = za.hyst = 300;
            zc.k = za.k = r == 0 ? 2000000000u : 600000u;      /* k < 2^31 */
        }
        for (int16_t i = 0; i < 2100; i++)
            cmp16(dsp_zcd(&zc, 100), ASM(dsp_zcd)(&za, 100));
        cmp16(zc.f, za.f);
        cmp16(zc.c, za.c);
        TIME(sink = dsp_zcd(&zc, err[i_]), cc);
        TIME(sink = ASM(dsp_zcd)(&za, err[i_]), ca);
    }
    row("zcd", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 8; r++) {
            dsp_capmon_t mc = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), (frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()),
                              rnd(), rnd(), (frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 15)}, ma = mc;
            for (int16_t n = 0; n < N; n++) {
                frac16 v = rnd(), ic = rnd();
                if (n & 1)
                    v = (frac16)(mc.vp + (rnd() & 0xff) - 128);
                cmp16(dsp_capmon(&mc, v, ic), ASM(dsp_capmon)(&ma, v, ic));
                cmp16((frac16)(mc.a >> 16), (frac16)(ma.a >> 16));
                cmp16((frac16)mc.a, (frac16)ma.a);
                cmp16((frac16)(mc.b >> 16), (frac16)(ma.b >> 16));
                cmp16((frac16)mc.b, (frac16)ma.b);
            }
        }
        dsp_capmon_t m1 = {2000000, 50000000, 19000, 300, 8192, 4}, m2 = m1;
        TIME(sink = dsp_capmon(&m1, 19010, 2000), cc);
        TIME(sink = ASM(dsp_capmon)(&m2, 19010, 2000), ca);
    }
    row("capmon", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_tj_t jc = {8000, 6000, 10000, 8192, {3277, 6554, 9830, 13107}, {6554, 655, 66, 11}, 0, 0, {0, 0, 0, 0}},
                ja = jc;
        for (int16_t i = 0; i < N; i++) {
            frac16 x = (i & 63) == 5 ? (frac16)-32768 : err[i];
            if ((i & 31) == 0) {
                jc.vce0 = ja.vce0 = in3[i].a;
                jc.r = ja.r = in3[i].b;
                jc.ksw = ja.ksw = in3[i].c;
                jc.tc = ja.tc = in2[i].alpha;
                jc.rth[i >> 6] = ja.rth[i >> 6] = (i & 32) ? (frac16)-32768 : in2[i].beta;
                jc.a[i >> 6] = ja.a[i >> 6] = err[i + 1];
            }
            cmp16(dsp_tj(&jc, x), ASM(dsp_tj)(&ja, x));
            cmp16(jc.p, ja.p);
            for (int16_t j = 0; j < 4; j++) {
                cmp16((int16_t)jc.t[j], (int16_t)ja.t[j]);
                cmp16((int16_t)(jc.t[j] >> 16), (int16_t)(ja.t[j] >> 16));
            }
        }
        TIME(sink = dsp_tj(&jc, err[i_]), cc);
        TIME(sink = ASM(dsp_tj)(&ja, err[i_]), ca);
    }
    row("tj", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_dither_t dc = {1000, 40, 20, 3000, 0, 0xACE1, 0, 0}, da = dc;
        for (int16_t i = 0; i < N; i++) {
            cmp16(dsp_dither(&dc, err[i]), ASM(dsp_dither)(&da, err[i]));
            cmp16(dc.cmp, da.cmp);
            cmp16(dc.tri, da.tri);
            cmp16(dc.step, da.step);
            cmp16((int16_t)dc.lfsr, (int16_t)da.lfsr);
            if ((i & 31) == 31) {
                dc.pnom = da.pnom = in3[i].a;
                dc.tspan = da.tspan = in3[i].b;
                dc.rspan = da.rspan = in3[i].c;
                dc.step = da.step = (frac16)(err[i] | 1);
                if (dc.step == -32768)
                    dc.step = da.step = 32767;
            }
        }
        TIME(sink = dsp_dither(&dc, err[i_]), cc);
        TIME(sink = ASM(dsp_dither)(&da, err[i_]), ca);
    }
    row("dither", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            frac16 lo = (frac16)(rnd() & 0x7fff), hi = (frac16)(rnd() & 0x7fff);
            if (lo > hi) {
                frac16 t = lo;
                lo = hi, hi = t;
            }
            dsp_hcc_t hc = {(frac16)(rnd() & 0x7fff), lo, hi, rnd(), (int16_t)((uint16_t)rnd() % 40 + 1), (int16_t)(rnd() & 31), 0,
                           (int16_t)(rnd() & 31), (int16_t)(rnd() & 1)},
                     ha;
            if (r & 1)
                hc.hb &= 0x3ff;
            if ((r & 7) == 3)
                hc.cnt = 32767, hc.ntgt = rnd();
            hc.n = (int16_t)((uint16_t)rnd() % hc.nwin);
            ha = hc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 ir = rnd(), i = (r & 2) ? rnd() : (frac16)(ir + (rnd() & 0x7ff) - 1024);
                cmp16(dsp_hcc(&hc, ir, i), ASM(dsp_hcc)(&ha, ir, i));
                cmp16(hc.hb, ha.hb);
                cmp16(hc.n, ha.n);
                cmp16(hc.cnt, ha.cnt);
            }
        }
        dsp_hcc_t h1 = {655, 66, 6554, 32767, 4000, 200, 3999, 180, 0}, h2 = h1;
        TIME((h1.n = 3999, h1.s = 0, sink = dsp_hcc(&h1, 9830, 8000)), cc);
        TIME((h2.n = 3999, h2.s = 0, sink = ASM(dsp_hcc)(&h2, 9830, 8000)), ca);
    }
    row("hcc", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            frac16 lo = rnd(), hi = rnd();
            if (lo > hi) {
                frac16 t = lo;
                lo = hi, hi = t;
            }
            dsp_pi2_t pc = {rnd(), rnd(), (int16_t)(rnd() & 3), hi, lo, rnd(), (frac32)lo << 16}, pa;
            pa = pc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 rr = rnd(), y = (r & 2) ? rnd() : (frac16)(rr + (rnd() & 0x7ff) - 1024);
                if ((r & 7) == 5)
                    rr = y = -32768, pc.b = pa.b = -32768;
                cmp16(dsp_pi2(&pc, rr, y), ASM(dsp_pi2)(&pa, rr, y));
                cmp16((frac16)(pc.integ >> 16), (frac16)(pa.integ >> 16));
                cmp16((frac16)pc.integ, (frac16)pa.integ);
            }
        }
        dsp_pi2_t q1 = {16384, 1311, 1, 31130, -31130, 19661, 0}, q2 = q1;
        TIME(sink = dsp_pi2(&q1, 16384, 15000), cc);
        TIME(sink = ASM(dsp_pi2)(&q2, 16384, 15000), ca);
    }
    row("pi2", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            frac16 lo = rnd(), hi = rnd();
            if (lo > hi) {
                frac16 t = lo;
                lo = hi, hi = t;
            }
            dsp_pibc_t bc = {rnd(), rnd(), rnd(), (int16_t)(rnd() & 3), hi, lo, (frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd())},
                      ba = bc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 e = rnd();
                if ((n & 15) == 9)
                    e = -32768, bc.kp = bc.ki = bc.kb = ba.kp = ba.ki = ba.kb = -32768;
                cmp16(dsp_pibc(&bc, e), ASM(dsp_pibc)(&ba, e));
                cmp16((frac16)(bc.integ >> 16), (frac16)(ba.integ >> 16));
                cmp16((frac16)bc.integ, (frac16)ba.integ);
            }
        }
        dsp_pibc_t p1 = {6554, 655, 9830, 1, 8192, -8192, 0}, p2 = p1;
        TIME(sink = dsp_pibc(&p1, 12000), cc);
        TIME(sink = ASM(dsp_pibc)(&p2, 12000), ca);
    }
    row("pibc", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        static frac16 bc[40], ba[40];
        dsp_rc_t rc = {40, 2, 32767, 19661, 0, 0}, ra = rc;
        for (int16_t i = 0; i < N; i++) {
            frac16 e = err[i];
            if ((i & 31) == 9)
                e = (i & 32) ? 32767 : (frac16)-32768;
            cmp16(dsp_rc(&rc, bc, e), ASM(dsp_rc)(&ra, ba, e));
            cmp16(rc.k, ra.k);
            if ((i & 63) == 63) {
                for (int16_t j = 0; j < 40; j++)
                    cmp16(bc[j], ba[j]);
                rc.len = ra.len = 3 + (in3[i].a & 0x7fff) % 38;
                rc.m = ra.m = (in3[i].b & 0x7fff) % (rc.len - 1);
                rc.k = ra.k = (in3[i].c & 0x7fff) % rc.len;
                rc.qg = ra.qg = in3[i].a;
                rc.kr = ra.kr = (i & 64) ? (frac16)-32768 : in3[i].b;
            }
        }
        TIME(sink = dsp_rc(&rc, bc, err[i_]), cc);
        TIME(sink = ASM(dsp_rc)(&ra, ba, err[i_]), ca);
    }
    row("rc", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_df22_t fc, fa;
        for (int16_t i = 0; i < N; i++) {
            frac16 r = (frac16)(in3[i].a & 0x7fff);
            if (i == 0)
                r = 32767;
            dsp_notch(err[i], r, &fc);
            ASM(dsp_notch)(err[i], r, &fa);
            cmp16(fc.b0, fa.b0);
            cmp16(fc.b1, fa.b1);
            cmp16(fc.b2, fa.b2);
            cmp16(fc.a1, fa.a1);
            cmp16(fc.a2, fa.a2);
        }
        dsp_notch((frac16)-32768, 32767, &fc);
        ASM(dsp_notch)((frac16)-32768, 32767, &fa);
        cmp16(fc.b1, fa.b1);
        cmp16(fc.a1, fa.a1);
        TIME(dsp_notch(err[i_], 31000, &fc), cc);
        TIME(ASM(dsp_notch)(err[i_], 31000, &fa), ca);
    }
    row("notch", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_anf_t fc = {31130, 29573, 2000, 0, 0, 0, 0, 0, 0}, fa = fc;
        for (int16_t i = 0; i < N; i++) {
            if ((i & 63) == 0) {
                fc.rho = fa.rho = (frac16)(in3[i].a & 0x7fff);
                fc.rho2 = fa.rho2 = (frac16)(in3[i].b & 0x7fff);
                fc.mu = fa.mu = (frac16)(in3[i].c & ((i & 64) ? 0x7fff : 0xfff));
            }
            frac16 x = (i & 128) ? in3[i].c : err[i];
            cmp16(dsp_anf(&fc, x), ASM(dsp_anf)(&fa, x));
            cmp16((frac16)fc.a, (frac16)fa.a);
            cmp16((frac16)(fc.a >> 16), (frac16)(fa.a >> 16));
            cmp16(fc.y2, fa.y2);
        }
        TIME(sink = dsp_anf(&fc, in3[i_].a), cc);
        TIME(sink = ASM(dsp_anf)(&fa, in3[i_].a), ca);
    }
    row("anf", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        static frac16 fco[16], fbc[32], fba[32];
        for (int16_t k = 0; k < 16; k++)
            fco[k] = (frac16)(in3[k].a >> 1);
        dsp_fir_t fc = {fco, fbc, 16, 0}, fa = {fco, fba, 16, 0};
        for (int16_t i = 0; i < N; i++) {
            frac16 x = (i & 64) ? (frac16)(in3[i].b >> 3) : in3[i].b;
            cmp16(dsp_fir(&fc, x), ASM(dsp_fir)(&fa, x));
            cmp16(fc.idx, fa.idx);
            if ((i & 127) == 127) {
                fc.n = fa.n = 1 + (err[i] & 15);
                fc.idx = fa.idx = 0;
                for (int16_t k = 0; k < 32; k++)
                    fbc[k] = fba[k] = 0;
            }
        }
        fc.n = fa.n = 16;
        TIME(sink = dsp_fir(&fc, in3[i_].a), cc);
        TIME(sink = ASM(dsp_fir)(&fa, in3[i_].a), ca);
    }
    row("fir16", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_goertzel_t gc = {0, 0, 2045222520L, 654032292L, 11}, ga = gc;     /* w = 2 pi 0.05 */
        dsp_goertzel_t hc = {0, 0, -2147418112L, 16777216L, 0}, ha = hc;    /* w near pi, saturates */
        for (int16_t i = 0; i < N * 2; i++) {
            frac16 x = err[i & (N - 1)];
            dsp_goertzel(&gc, x);
            ASM(dsp_goertzel)(&ga, x);
            dsp_goertzel(&hc, i & 1 ? 32767 : (frac16)-32768);
            ASM(dsp_goertzel)(&ha, i & 1 ? 32767 : (frac16)-32768);
            if (gc.s1 != ga.s1 || gc.s2 != ga.s2 || hc.s1 != ha.s1 || hc.s2 != ha.s2)
                bad++;
            if ((i & 15) == 15) {
                dsp_goertzel_get(&gc, &o2c);
                ASM(dsp_goertzel_get)(&ga, &o2a);
                cmp16(o2c.alpha, o2a.alpha);
                cmp16(o2c.beta, o2a.beta);
                dsp_goertzel_get(&hc, &o2c);
                ASM(dsp_goertzel_get)(&ha, &o2a);
                cmp16(o2c.alpha, o2a.alpha);
                cmp16(o2c.beta, o2a.beta);
            }
            if (i == N) {                               /* restart at another frequency */
                gc.s1 = gc.s2 = ga.s1 = ga.s2 = 0;
                gc.c = ga.c = ((frac32)in3[i & (N - 1)].a << 16) | (uint16_t)err[3];
                gc.sn = ga.sn = ((frac32)(in3[i & (N - 1)].b & 0x7fff) << 16) | (uint16_t)err[5];
                gc.sh = ga.sh = 4;
            }
        }
        TIME(dsp_goertzel(&gc, err[i_]), cc);
        TIME(ASM(dsp_goertzel)(&ga, err[i_]), ca);
    }
    row("goertzel", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_sinc_t fc, fa;
        for (int16_t i = 0; i < N; i++) {
            if ((i & 63) == 0) {
                static const int16_t nd[4] = {1, 3, 5, 8}, sh[4] = {4, 9, 11, 13};
                int16_t m = i >> 6;
                dsp_sinc_t z = {nd[m], sh[m], 0, 0, 2048UL * nd[m] * nd[m] * nd[m], 0, 0, 0, 0, 0, 0};
                fc = fa = z;
            }
            uint16_t w = (uint16_t)err[i];
            if ((i >> 6) == 1)
                w &= (uint16_t)(in3[i].a & in3[i].b);      /* sparse: toward -1 */
            else if ((i >> 6) == 3)
                w = (i & 32) ? 0xffff : w | (uint16_t)in3[i].a;
            cmp16(dsp_sinc(&fc, w), ASM(dsp_sinc)(&fa, w));
            cmp16(fc.cnt, fa.cnt);
            cmp16((frac16)fc.i3, (frac16)fa.i3);
            cmp16((frac16)(fc.i3 >> 16), (frac16)(fa.i3 >> 16));
            cmp16((frac16)fc.d3, (frac16)fa.d3);
            cmp16((frac16)(fc.d3 >> 16), (frac16)(fa.d3 >> 16));
        }
        dsp_sinc_t z = {1, 4, 0, 0, 2048, 0, 0, 0, 0, 0, 0};
        fc = fa = z;
        TIME(sink = dsp_sinc(&fc, (uint16_t)err[i_]), cc);
        TIME(sink = ASM(dsp_sinc)(&fa, (uint16_t)err[i_]), ca);
    }
    row("sinc (ndec 1)", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_npbal_t c1 = {16384, 3, 655, 32767}, c2 = {32767, 4, 0, 32767}, c3 = {8000, 0, 32767, 20000};
        for (int16_t i = 0; i < N; i++) {
            const dsp_npbal_t *c = i & 1 ? &c1 : i & 2 ? &c2 : &c3;
            const dsp_3ph_t *r = &in3[(i + 3) & (N - 1)];
            dsp_3ph_t dc, da;
            dc.a = (frac16)(((int32_t)r->a * c->dmax) >> 15);
            dc.b = (frac16)(((int32_t)r->b * c->dmax) >> 15);
            dc.c = (frac16)(((int32_t)r->c * c->dmax) >> 15);
            da = dc;
            cmp16(dsp_npbal(c, &dc, &in3[i], err[i]), ASM(dsp_npbal)(c, &da, &in3[i], err[i]));
            cmp16(dc.a, da.a);
            cmp16(dc.b, da.b);
            cmp16(dc.c, da.c);
        }
        dsp_3ph_t dc = {16384, -8192, -8192}, da = dc;
        TIME(sink = dsp_npbal(&c1, &dc, &in3[i_], 0), cc);
        TIME(sink = ASM(dsp_npbal)(&c1, &da, &in3[i_], 0), ca);
    }
    row("npbal", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        dsp_minp_t mc = {1000, {0, 0, 0}}, ma = mc;
        for (int16_t i = 0; i < N; i++) {
            if ((i & 63) == 0) {
                mc.dmin = ma.dmin = (frac16)(in3[i].c & 0x3fff) >> (i & 64 ? 0 : 4);
                mc.e[0] = ma.e[0] = mc.e[1] = ma.e[1] = mc.e[2] = ma.e[2] = 0;
            }
            dsp_3ph_t dc = in3[(i + 5) & (N - 1)], da;
            dc.a &= 0x7fff, dc.b &= 0x7fff, dc.c &= 0x7fff;
            if (i & 1)
                dc.a >>= 6, dc.c = (frac16)(32767 - (dc.c >> 6));
            da = dc;
            cmp16(dsp_minpulse(&mc, &dc), ASM(dsp_minpulse)(&ma, &da));
            cmp16(dc.a, da.a);
            cmp16(dc.b, da.b);
            cmp16(dc.c, da.c);
            cmp16(mc.e[0], ma.e[0]);
            cmp16(mc.e[2], ma.e[2]);
        }
        dsp_3ph_t dc = {300, 16384, 32600}, da = dc;
        TIME(sink = dsp_minpulse(&mc, &dc), cc);
        TIME(sink = ASM(dsp_minpulse)(&ma, &da), ca);
    }
    row("minpulse", cc, ca, loop, bad - b0);

    for (int16_t m = 0; m < 4; m++) {
        static const char *const names[] = {"dpwm_min", "dpwm_max", "dpwm_60", "spwm"};
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            dsp_svm_dpwm(&in2[i], m, &o3c);
            ASM(dsp_svm_dpwm)(&in2[i], m, &o3a);
            cmp16(o3c.a, o3a.a);
            cmp16(o3c.b, o3a.b);
            cmp16(o3c.c, o3a.c);
        }
        TIME(dsp_svm_dpwm(&in2[i_], m, &o3c), cc);
        TIME(ASM(dsp_svm_dpwm)(&in2[i_], m, &o3a), ca);
        row(names[m], cc, ca, loop, bad - b0);
    }

    b0 = bad;
    {
        static frac16 bc[15], sc_[15], ba[15], sa[15];
        for (int16_t r = 0; r < 24; r++) {
            int16_t n = (int16_t)(1 + (uint16_t)rnd() % 15);
            frac16 v0 = rnd();
            for (int16_t k = 0; k < n; k++)
                bc[k] = sc_[k] = ba[k] = sa[k] = v0;
            int16_t idx = (int16_t)((uint16_t)rnd() % (uint16_t)n);
            dsp_median_t mc = {bc, sc_, n, idx}, ma = {ba, sa, n, idx};
            for (int16_t k = 0; k < 64; k++) {
                frac16 q = rnd(), x = (r & 3) == 1 ? (frac16)((uint16_t)q % 5 - 2)
                                     : (q & 31) == 3 ? -32768 : (q & 31) == 4 ? 32767 : rnd();
                cmp16(dsp_median(&mc, x), ASM(dsp_median)(&ma, x));
                cmp16(mc.idx, ma.idx);
            }
            for (int16_t k = 0; k < n; k++) {
                cmp16(sc_[k], sa[k]);
                cmp16(bc[k], ba[k]);
            }
        }
        for (int16_t k = 0; k < 5; k++)
            bc[k] = sc_[k] = ba[k] = sa[k] = 0;
        dsp_median_t mc = {bc, sc_, 5, 0}, ma = {ba, sa, 5, 0};
        TIME(sink = dsp_median(&mc, in3[i_].a), cc);
        TIME(sink = ASM(dsp_median)(&ma, in3[i_].a), ca);
        row("median (5)", cc, ca, loop, bad - b0);
        for (int16_t k = 0; k < 15; k++)
            bc[k] = sc_[k] = ba[k] = sa[k] = 0;
        dsp_median_t mc2 = {bc, sc_, 15, 0}, ma2 = {ba, sa, 15, 0};
        TIME(sink = dsp_median(&mc2, in3[i_].a), cc);
        TIME(sink = ASM(dsp_median)(&ma2, in3[i_].a), ca);
    }
    row("median (15)", cc, ca, loop, bad - b0);
    (void)sink;

    printf("total mismatches %ld\n", (long)bad);
    printf("checksum %08lx\n", (unsigned long)hash);
    return 0;
}
