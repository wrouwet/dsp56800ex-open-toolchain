/* On the MC56F83789: every function in C and in assembly on the same
 * pseudo-random inputs (stateful ones on a sequence), outputs compared
 * bit for bit, a checksum of the C outputs (the host build prints the
 * same), and cycles per call for both (call included, loop subtracted).
 * Built for the host with -DHOST (C only, for the checksum). */
#include <stdint.h>
#include "mclib.h"
#ifdef HOST
#include <stdio.h>
#define cycles() 0UL
#define board_init()
#else
#include "board.h"
#endif

#define N 256
static uint32_t lcg = 12345;
static frac16 rnd(void)
{
    lcg = lcg * 1664525u + 1013904223u;
    return (frac16)(lcg >> 16);
}

static uint32_t hash = 2166136261u;
static void h16(frac16 v)
{
    hash = (hash ^ (uint16_t)v) * 16777619u;
}

static int32_t bad;
static void cmp16(frac16 a, frac16 b)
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

static mc_3ph_t in3[N], o3c, o3a;
static mc_2ph_t in2[N], o2c, o2a;
static mc_sincos_t sc[N];
static mc_dq_t dq[N], odc, oda;
static frac16 err[N];

/* cycles of n calls of one statement, minus the loop alone */
#define TIME(stmt, out) do { uint32_t t0_ = cycles(); \
        for (int16_t i_ = 0; i_ < N; i_++) { stmt; } \
        out = (cycles() - t0_); } while (0)

static void row(const char *name, uint32_t cc, uint32_t ca, uint32_t loop, int32_t mism)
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
        mc_sincos(rnd(), &sc[i]);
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
        mc_clarke(&in3[i], &o2c);
        ASM(mc_clarke)(&in3[i], &o2a);
        cmp16(o2c.alpha, o2a.alpha);
        cmp16(o2c.beta, o2a.beta);
    }
    TIME(mc_clarke(&in3[i_], &o2c), cc);
    TIME(ASM(mc_clarke)(&in3[i_], &o2a), ca);
    row("clarke", cc, ca, loop, bad - b0);

    b0 = bad;
    for (int16_t i = 0; i < N; i++) {
        mc_clarke_inv(&in2[i], &o3c);
        ASM(mc_clarke_inv)(&in2[i], &o3a);
        cmp16(o3c.a, o3a.a);
        cmp16(o3c.b, o3a.b);
        cmp16(o3c.c, o3a.c);
    }
    TIME(mc_clarke_inv(&in2[i_], &o3c), cc);
    TIME(ASM(mc_clarke_inv)(&in2[i_], &o3a), ca);
    row("clarke_inv", cc, ca, loop, bad - b0);

    b0 = bad;
    for (int16_t i = 0; i < N; i++) {
        mc_park(&in2[i], &sc[i], &odc);
        ASM(mc_park)(&in2[i], &sc[i], &oda);
        cmp16(odc.d, oda.d);
        cmp16(odc.q, oda.q);
    }
    TIME(mc_park(&in2[i_], &sc[i_], &odc), cc);
    TIME(ASM(mc_park)(&in2[i_], &sc[i_], &oda), ca);
    row("park", cc, ca, loop, bad - b0);

    b0 = bad;
    for (int16_t i = 0; i < N; i++) {
        mc_park_inv(&dq[i], &sc[i], &o2c);
        ASM(mc_park_inv)(&dq[i], &sc[i], &o2a);
        cmp16(o2c.alpha, o2a.alpha);
        cmp16(o2c.beta, o2a.beta);
    }
    TIME(mc_park_inv(&dq[i_], &sc[i_], &o2c), cc);
    TIME(ASM(mc_park_inv)(&dq[i_], &sc[i_], &o2a), ca);
    row("park_inv", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        mc_sincos_t c, a;
        for (int32_t x = -32768; x < 32768; x += 7) {   /* a sweep of all angles */
            mc_sincos((frac16)x, &c);
            ASM(mc_sincos)((frac16)x, &a);
            cmp16(c.sin, a.sin);
            cmp16(c.cos, a.cos);
        }
        mc_sincos(-32768, &c);
        ASM(mc_sincos)(-32768, &a);
        cmp16(c.sin, a.sin);
        cmp16(c.cos, a.cos);
        TIME(mc_sincos(err[i_], &c), cc);
        TIME(ASM(mc_sincos)(err[i_], &a), ca);
    }
    row("sincos", cc, ca, loop, bad - b0);

    b0 = bad;
    for (int16_t i = 0; i < N; i++) {
        mc_svm(&in2[i], &o3c);
        ASM(mc_svm)(&in2[i], &o3a);
        cmp16(o3c.a, o3a.a);
        cmp16(o3c.b, o3a.b);
        cmp16(o3c.c, o3a.c);
    }
    TIME(mc_svm(&in2[i_], &o3c), cc);
    TIME(ASM(mc_svm)(&in2[i_], &o3a), ca);
    row("svm", cc, ca, loop, bad - b0);
    b0 = bad;
    for (int16_t i = 0; i < N; i++) {
        mc_2ph_t x = in2[i];
        if (i & 1) {
            x.alpha >>= 1 + (i & 2);                    /* linear and overmodulated */
            x.beta >>= 1 + (i & 2);
        }
        cmp16(mc_svm_ovm(&x, &o3c), ASM(mc_svm_ovm)(&x, &o3a));
        cmp16(o3c.a, o3a.a);
        cmp16(o3c.b, o3a.b);
        cmp16(o3c.c, o3a.c);
    }
    {
        mc_2ph_t ext[4] = {{32767, 0}, {-32768, -32768}, {0, 32767}, {-32768, 32767}};
        for (int16_t i = 0; i < 4; i++) {
            cmp16(mc_svm_ovm(&ext[i], &o3c), ASM(mc_svm_ovm)(&ext[i], &o3a));
            cmp16(o3c.a, o3a.a);
            cmp16(o3c.b, o3a.b);
            cmp16(o3c.c, o3a.c);
        }
    }
    TIME(mc_svm_ovm(&in2[i_], &o3c), cc);
    TIME(ASM(mc_svm_ovm)(&in2[i_], &o3a), ca);
    row("ovm (out)", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        static mc_3ph_t dt[N];
        for (int16_t i = 0; i < N; i++) {
            dt[i].a = in3[i].a & 0x7fff;
            dt[i].b = i & 8 ? 0 : in3[i].b & 0x7fff;
            dt[i].c = i & 16 ? 32767 : in3[i].c & 0x7fff;
            mc_phvolt(&dt[i], err[i], &o2c);
            ASM(mc_phvolt)(&dt[i], err[i], &o2a);
            cmp16(o2c.alpha, o2a.alpha);
            cmp16(o2c.beta, o2a.beta);
            mc_phvolt(&dt[i], (frac16)-32768, &o2c);
            ASM(mc_phvolt)(&dt[i], (frac16)-32768, &o2a);
            cmp16(o2c.alpha, o2a.alpha);
            cmp16(o2c.beta, o2a.beta);
        }
        TIME(mc_phvolt(&dt[i_], 30000, &o2c), cc);
        TIME(ASM(mc_phvolt)(&dt[i_], 30000, &o2a), ca);
    }
    row("phvolt", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            mc_3ph_t d = {(frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff)};
            mc_3ph_t c = {rnd(), rnd(), rnd()};
            if ((i & 63) == 9)
                d.a = d.b = d.c = 32767, c.a = c.b = c.c = (frac16)-32768;
            if ((i & 63) == 10)
                d.a = d.b = d.c = 32767, c.a = c.b = c.c = 32767;
            if (i & 1)
                d.a = rnd();
            cmp16(mc_idc(&d, &c), ASM(mc_idc)(&d, &c));
        }
        TIME(sink = mc_idc(&in3[i_], &in3[(i_ + 1) & (N - 1)]), cc);
        TIME(sink = ASM(mc_idc)(&in3[i_], &in3[(i_ + 1) & (N - 1)]), ca);
    }
    row("idc", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_3ph_t uc, ua;
        for (int16_t i = 0; i < N; i++) {
            mc_3ph_t v = {in3[i].a, in3[i].b, in3[i].c};
            if (i & 1)
                v.b = (frac16)(v.a + (in3[i].b >> 4)), v.c = (frac16)(v.a - (in3[i].c >> 4));
            frac16 dnp = (i & 2) ? err[i] : (frac16)(err[i] >> 5);
            cmp16(mc_svm3l(&v, dnp, &uc), ASM(mc_svm3l)(&v, dnp, &ua));
            cmp16(uc.a, ua.a);
            cmp16(uc.b, ua.b);
            cmp16(uc.c, ua.c);
        }
        TIME(sink = mc_svm3l(&in3[i_], err[i_], &uc), cc);
        TIME(sink = ASM(mc_svm3l)(&in3[i_], err[i_], &ua), ca);
    }
    row("svm3l", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        static mc_2ph_t small[N];
        for (int16_t i = 0; i < N; i++) {
            small[i].alpha = in2[i].alpha >> 3;
            small[i].beta = in2[i].beta >> 3;
        }
        TIME(mc_svm_ovm(&small[i_], &o3c), cc);
        TIME(ASM(mc_svm_ovm)(&small[i_], &o3a), ca);
        row("ovm (in)", cc, ca, loop, 0);
    }

    b0 = bad;
    {
        mc_pi_t pc = {FRAC16(0.6), FRAC16(0.02), 2, FRAC16(0.9), FRAC16(-0.7), 0, 0}, pa = pc;
        for (int16_t i = 0; i < N; i++) {
            frac16 e = (frac16)(err[i] >> (i & 7));     /* small and large errors */
            cmp16(mc_pi(&pc, e), ASM(mc_pi)(&pa, e));
            if (pc.integ != pa.integ)
                bad++;
        }
        for (int16_t sh = 0; sh <= 3; sh++) {           /* every shift, saturating errors */
            mc_pi_t qc = {32767, 32767, sh, 32767, -32768, 0, 0}, qa = qc;
            for (int16_t i = 0; i < 64; i++) {
                frac16 e = i & 8 ? -32768 : 32767;
                cmp16(mc_pi(&qc, e), ASM(mc_pi)(&qa, e));
                if (qc.integ != qa.integ)
                    bad++;
            }
        }
        TIME(sink = mc_pi(&pc, err[i_]), cc);
        TIME(sink = ASM(mc_pi)(&pa, err[i_]), ca);
    }
    row("pi", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        mc_iir1_t fc = {1638, 1638, 13107, 0, 0}, fa = fc;      /* low-pass, a = 0.8 */
        mc_iir1_t gc = {16000, -16000, 32000, 0, 0}, ga = gc;   /* near-integrator: saturates */
        for (int16_t i = 0; i < N; i++) {
            cmp16(mc_iir1(&fc, err[i]), ASM(mc_iir1)(&fa, err[i]));
            cmp16(mc_iir1(&gc, err[i]), ASM(mc_iir1)(&ga, err[i]));
        }
        TIME(sink = mc_iir1(&fc, err[i_]), cc);
        TIME(sink = ASM(mc_iir1)(&fa, err[i_]), ca);
    }
    row("iir1", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_ramp_t rc = {0, 700, 300}, ra = rc;
        for (int16_t i = 0; i < N; i++) {
            frac16 t = err[i & ~15];                    /* hold each target 16 steps */
            cmp16(mc_ramp(&rc, t), ASM(mc_ramp)(&ra, t));
        }
        mc_ramp_t ec = {32000, 32767, 32767}, ea = ec;  /* steps past the int16 range */
        for (int16_t i = 0; i < 8; i++) {
            frac16 t = i & 1 ? 32767 : -32768;
            cmp16(mc_ramp(&ec, t), ASM(mc_ramp)(&ea, t));
        }
        TIME(sink = mc_ramp(&rc, err[i_]), cc);
        TIME(sink = ASM(mc_ramp)(&ra, err[i_]), ca);
    }
    row("ramp", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_framp_t fc = {0, 7, 0, 0, 0x7fffffffL, 0, 0}, fa = fc;
        for (int16_t i = 0; i < N; i++) {
            frac16 tg = (i & 3) == 0 ? in3[i].a : fc.tprev;
            cmp16(mc_framp(&fc, tg), ASM(mc_framp)(&fa, tg));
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
        TIME(sink = mc_framp(&fc, in3[i_ & 1].a), cc);
        TIME(sink = ASM(mc_framp)(&fa, in3[i_ & 1].a), ca);
    }
    row("framp", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_scurve_t sc = {40, 0, 300000L, 0, 0, 0}, sa = sc;
        frac16 tg = 0;
        for (int16_t i = 0; i < N; i++) {
            if ((i & 7) == 0)
                tg = in3[i].a;
            if ((i & 63) == 63) {
                sc.nmax = sa.nmax = 1 + (in3[i].b & 63);
                sc.j = sa.j = (frac32)((uint32_t)(uint16_t)(err[i] & 0x3fff) << 4) + 1;
                sc.n = sa.n = 0, sc.a = sa.a = 0, sc.d = sa.d = 0;
            }
            cmp16(mc_scurve(&sc, tg), ASM(mc_scurve)(&sa, tg));
            cmp16(sc.n, sa.n);
            cmp16((frac16)sc.a, (frac16)sa.a);
            cmp16((frac16)(sc.a >> 16), (frac16)(sa.a >> 16));
            cmp16((frac16)sc.d, (frac16)sa.d);
            cmp16((frac16)(sc.d >> 16), (frac16)(sa.d >> 16));
            cmp16((frac16)sc.v, (frac16)sa.v);
        }
        TIME(sink = mc_scurve(&sc, in3[i_ & 1].a), cc);
        TIME(sink = ASM(mc_scurve)(&sa, in3[i_ & 1].a), ca);
    }
    row("scurve", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        static frac16 bc[64], ba[64];
        for (int16_t r = 0; r < 8; r++) {
            int16_t d = 1 + (rnd() & ((r & 1) ? 31 : 3));
            mc_zvd_t cc1 = {rnd(), rnd(), rnd(), d, 0}, ca1 = cc1;
            for (int16_t k = 0; k < 64; k++)
                bc[k] = ba[k] = 0;
            for (int16_t n = 0; n < N; n++) {
                frac16 x = rnd();
                cmp16(mc_zvd(&cc1, bc, x), ASM(mc_zvd)(&ca1, ba, x));
            }
            cmp16(cc1.idx, ca1.idx);
        }
        mc_zvd_t c1 = {10000, 15000, 7000, 32, 5}, c2 = c1;
        TIME(sink = mc_zvd(&c1, bc, 16384), cc);
        TIME(sink = ASM(mc_zvd)(&c2, ba, 16384), ca);
    }
    row("zvd", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_refgen_t gc = {1, 131, 26214, 40, 0, 8192, 0, 0, 0, 0, 0}, ga = gc;
        for (int16_t i = 0; i < N; i++) {
            cmp16(mc_refgen(&gc), ASM(mc_refgen)(&ga));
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
        TIME(sink = mc_refgen(&gc), cc);
        TIME(sink = ASM(mc_refgen)(&ga), ca);
    }
    row("refgen", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_foldback_t fc[3] = {{20000, 22369, 12, 32767, 0}, {-32768, 32767, 0, 32767, -32768},
                               {-1000, 32767, 15, -5000, -20000}};
        for (int16_t i = 0; i < N; i++) {
            mc_foldback_t r = {in3[i].a, in3[i].b & 0x7fff, in3[i].c & 15, 0, 0};
            r.lim = err[i] > r.x0 ? err[i] : r.x0;      /* any omin <= lim */
            r.omin = err[i] > r.x0 ? r.x0 : err[i];
            cmp16(mc_foldback(&r, in2[i].alpha), ASM(mc_foldback)(&r, in2[i].alpha));
            for (int16_t n = 0; n < 3; n++)
                cmp16(mc_foldback(&fc[n], err[i]), ASM(mc_foldback)(&fc[n], err[i]));
        }
        cmp16(mc_foldback(&fc[1], 32767), ASM(mc_foldback)(&fc[1], 32767));
        TIME(sink = mc_foldback(&fc[0], err[i_] | 0x4000), cc);
        TIME(sink = ASM(mc_foldback)(&fc[0], err[i_] | 0x4000), ca);
    }
    row("foldback", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        /* random profiles (flo < fhi, both >= 0), every shift */
        mc_vhz_t vc = {0, 0, 0, 0, 0, 0, 0, 0}, va = vc;
        for (int16_t i = 0; i < N; i++) {
            frac16 p = err[i] & 0x7fff, q = in3[i].c & 0x7fff;
            vc.flo = va.flo = p < q ? p : q;
            vc.fhi = va.fhi = p < q ? q : p + 1 > 32767 ? 32767 : p + 1;
            if (vc.flo == vc.fhi)
                vc.flo = va.flo = vc.fhi - 1;
            vc.vmin = va.vmin = in3[i].a;
            vc.vmax = va.vmax = in3[i].b;
            vc.slope = va.slope = in2[i].alpha;
            vc.sh = va.sh = i & 3;
            vc.kth = va.kth = err[(i + 11) & (N - 1)];
            for (int16_t j = 0; j < 4; j++) {
                frac16 f = j == 3 ? (frac16)-32768 : err[(i + 37 * j) & (N - 1)];
                cmp16(mc_vhz(&vc, f), ASM(mc_vhz)(&va, f));
            }
            cmp16(vc.theta, va.theta);
        }
        vc.flo = va.flo = 3277; vc.fhi = va.fhi = 16384;
        TIME(sink = mc_vhz(&vc, 9830), cc);
        TIME(sink = ASM(mc_vhz)(&va, 9830), ca);
    }
    row("vhz", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_revup_t rc = {0, 0, 300000, 3000}, ra = rc;
        mc_revup_t ec = {2147483647, -5, 2147483647, -32768}, ea = ec;      /* extremes */
        for (int16_t i = 0; i < N; i++) {
            if ((i & 63) == 0)
                rc.wtarget = ra.wtarget = err[i];
            cmp16(mc_revup(&rc), ASM(mc_revup)(&ra));
            if ((i & 7) == 0)
                ec.wtarget = ea.wtarget = i & 8 ? 32767 : -32768;
            cmp16(mc_revup(&ec), ASM(mc_revup)(&ea));
            if (rc.w != ra.w || rc.theta != ra.theta || ec.w != ea.w || ec.theta != ea.theta)
                bad++;
        }
        TIME(sink = mc_revup(&rc), cc);
        TIME(sink = ASM(mc_revup)(&ra), ca);
    }
    row("revup", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            frac16 lam = in3[i].c & 0x7fff;
            cmp16(mc_amerge(in3[i].a, in3[i].b, lam), ASM(mc_amerge)(in3[i].a, in3[i].b, lam));
            cmp16(mc_amerge(in3[i].a, in3[i].b, 32767), ASM(mc_amerge)(in3[i].a, in3[i].b, 32767));
        }
        cmp16(mc_amerge(-32768, 32767, 32767), ASM(mc_amerge)(-32768, 32767, 32767));
        cmp16(mc_amerge(32767, -32768, 16384), ASM(mc_amerge)(32767, -32768, 16384));
        TIME(sink = mc_amerge(in3[i_].a, in3[i_].b, 16384), cc);
        TIME(sink = ASM(mc_amerge)(in3[i_].a, in3[i_].b, 16384), ca);
    }
    row("amerge", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t sh = 0; sh <= 15; sh += 3) {
            mc_ema_t fc = {0, sh}, fa = fc;
            for (int16_t i = 0; i < N; i++) {
                frac16 x = i & 64 ? 32767 : (frac16)-32768;
                if (i & 1)
                    x = err[i];
                cmp16(mc_ema(&fc, x), ASM(mc_ema)(&fa, x));
                if (fc.acc != fa.acc)
                    bad++;
            }
        }
        mc_ema_t fc = {0, 4}, fa = fc;
        TIME(sink = mc_ema(&fc, err[i_]), cc);
        TIME(sink = ASM(mc_ema)(&fa, err[i_]), ca);
    }
    row("ema (sh 4)", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_df22_t fc = {2458, -2048, 410, 9830, -2949, 29491, -29491, 0, 0, 0, 0}, fa = fc;
        mc_df22_t gc = {16000, 16000, 16000, 32000, -16000, 32767, -32768, 0, 0, 0, 0}, ga = gc;
        for (int16_t i = 0; i < N; i++) {
            cmp16(mc_df22(&fc, err[i]), ASM(mc_df22)(&fa, err[i]));
            cmp16(mc_df22(&gc, err[i]), ASM(mc_df22)(&ga, err[i]));   /* saturates */
            if (fc.y2 != fa.y2 || fc.x2 != fa.x2)
                bad++;
        }
        TIME(sink = mc_df22(&fc, err[i_]), cc);
        TIME(sink = ASM(mc_df22)(&fa, err[i_]), ca);
    }
    row("df22", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        mc_df23_t fc = {1638, -819, 328, -82, 12288, -6062, 983, 29491, -29491, 0, 0, 0, 0, 0, 0}, fa = fc;
        mc_df23_t gc = {16000, 16000, 16000, 16000, 32000, 32000, -32000, 32767, -32768,
                        0, 0, 0, 0, 0, 0}, ga = gc;
        for (int16_t i = 0; i < N; i++) {
            cmp16(mc_df23(&fc, err[i]), ASM(mc_df23)(&fa, err[i]));
            cmp16(mc_df23(&gc, err[i]), ASM(mc_df23)(&ga, err[i]));
            if (fc.y3 != fa.y3 || fc.x3 != fa.x3)
                bad++;
        }
        TIME(sink = mc_df23(&fc, err[i_]), cc);
        TIME(sink = ASM(mc_df23)(&fa, err[i_]), ca);
    }
    row("df23", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        static const frac32 edge[] = {0, 1, 2, 3, 2147483647L, 2147483646L, 1073741824L, -1, -2147483647L - 1};
        for (int16_t i = 0; i < 9; i++)
            cmp16(mc_sqrt(edge[i]), ASM(mc_sqrt)(edge[i]));
        for (int16_t i = 0; i < N; i++) {
            frac32 x = (frac32)((uint32_t)(uint16_t)in3[i].a << 16 | (uint16_t)in3[i].b);
            cmp16(mc_sqrt(x), ASM(mc_sqrt)(x));
        }
        TIME(sink = mc_sqrt((frac32)in3[i_].a << 15), cc);
        TIME(sink = ASM(mc_sqrt)((frac32)in3[i_].a << 15), ca);
    }
    row("sqrt", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            mc_dq_t vc = dq[i], va = dq[i];
            frac16 max = (frac16)(in3[i].c & 0x7FFF);
            mc_dqlimit(&vc, max);
            ASM(mc_dqlimit)(&va, max);
            cmp16(vc.d, va.d);
            cmp16(vc.q, va.q);
        }
        mc_dq_t v = dq[0];
        TIME((v = dq[i_], mc_dqlimit(&v, 20000)), cc);
        TIME((v = dq[i_], ASM(mc_dqlimit)(&v, 20000)), ca);
        sink = v.q;
    }
    row("dqlimit", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        static const frac16 ud[] = {0, 1, 2, 3, 100, 16384, 32767, -5};
        mc_2ph_t oc, oa;
        for (int16_t i = 0; i < N; i++) {
            frac16 udc = i < 64 ? ud[i & 7] : (frac16)(in3[i].c & 0x7FFF);
            frac16 mod = i & 1 ? (frac16)-32768 : in3[i].b;
            mc_ripple(&in2[i], mod, udc, &oc);
            ASM(mc_ripple)(&in2[i], mod, udc, &oa);
            cmp16(oc.alpha, oa.alpha);
            cmp16(oc.beta, oa.beta);
        }
        TIME(mc_ripple(&in2[i_], 26000, 30000, &oc), cc);
        TIME(ASM(mc_ripple)(&in2[i_], 26000, 30000, &oa), ca);
    }
    row("ripple", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_pid_t pc = {16384, 1638, 6554, 19661, 1, 26214, -26214, 0, 0, 0, 0}, pa = pc;
        mc_pid_t sc = {32767, 32767, 32767, 32767, 3, 32767, -32768, 0, 0, 0, 0}, sa = sc;
        for (int16_t i = 0; i < N; i++) {
            cmp16(mc_pid(&pc, err[i]), ASM(mc_pid)(&pa, err[i]));
            cmp16(mc_pid(&sc, err[i]), ASM(mc_pid)(&sa, err[i]));   /* saturates */
            if (pc.integ != pa.integ || pc.d1 != pa.d1 || sc.integ != sa.integ || sc.d1 != sa.d1)
                bad++;
        }
        TIME(sink = mc_pid(&pc, err[i_]), cc);
        TIME(sink = ASM(mc_pid)(&pa, err[i_]), ca);
    }
    row("pid", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_pmeas_t mc = {0, 0, 0, 5}, ma = mc;
        mc_pmeas_t fc = {0, 0, 0, 0}, fa = fc;
        mc_power_t oc, oa;
        for (int16_t i = 0; i < N; i++) {
            mc_pmeas(&mc, in3[i].a, in3[i].b);
            ASM(mc_pmeas)(&ma, in3[i].a, in3[i].b);
            frac16 v = i & 1 ? (frac16)-32768 : in3[i].c;
            mc_pmeas(&fc, v, (frac16)-32768);
            ASM(mc_pmeas)(&fa, v, (frac16)-32768);
            mc_pmeas_get(&mc, &oc);
            ASM(mc_pmeas_get)(&ma, &oa);
            cmp16(oc.vrms, oa.vrms);
            cmp16(oc.irms, oa.irms);
            cmp16(oc.p, oa.p);
            mc_pmeas_get(&fc, &oc);
            ASM(mc_pmeas_get)(&fa, &oa);
            cmp16(oc.vrms, oa.vrms);
            cmp16(oc.p, oa.p);
            if (mc.vv != ma.vv || mc.ii != ma.ii || mc.vi != ma.vi || fc.vi != fa.vi)
                bad++;
        }
        TIME(mc_pmeas(&mc, in3[i_].a, in3[i_].b), cc);
        TIME(ASM(mc_pmeas)(&ma, in3[i_].a, in3[i_].b), ca);
        row("pmeas (sh 5)", cc, ca, loop, bad - b0);
        b0 = bad;
        TIME(mc_pmeas_get(&mc, &oc), cc);
        TIME(ASM(mc_pmeas_get)(&ma, &oa), ca);
        cmp16(oc.vrms, oa.vrms);
    }
    row("pmeas_get", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_mppt_t mc = {0, 300, -20000, 30000, 0, 0}, ma = mc;
        mc_mppt_t ec = {32700, 32767, -32768, 32767, 0, 0}, ea = ec;     /* steps past int16 */
        for (int16_t i = 0; i < N; i++) {
            frac16 v = in3[i].a, c = i & 3 ? in3[i].b : (frac16)-32768;
            cmp16(mc_mppt_po(&mc, v, c), ASM(mc_mppt_po)(&ma, v, c));
            cmp16(mc_mppt_po(&ec, v, v), ASM(mc_mppt_po)(&ea, v, v));
            if (mc.pprev != ma.pprev || mc.vprev != ma.vprev)
                bad++;
        }
        TIME(sink = mc_mppt_po(&mc, in3[i_].a, in3[i_].b), cc);
        TIME(sink = ASM(mc_mppt_po)(&ma, in3[i_].a, in3[i_].b), ca);
    }
    row("mppt_po", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_mppt_t mc = {0, 300, -20000, 30000, 0, 0}, ma = mc;
        mc_mppt_t ec = {32700, 32767, -32768, 32767, 0, 0}, ea = ec;
        for (int16_t i = 0; i < N; i++) {
            frac16 v = i & 7 ? in3[i].a : in3[i > 0 ? i - 1 : 0].a;      /* some dV = 0 */
            frac16 c = i & 3 ? in3[i].b : (frac16)-32768;
            cmp16(mc_mppt_ic(&mc, v, c), ASM(mc_mppt_ic)(&ma, v, c));
            cmp16(mc_mppt_ic(&ec, (frac16)-32768, c), ASM(mc_mppt_ic)(&ea, (frac16)-32768, c));
            if (mc.pprev != ma.pprev || mc.vprev != ma.vprev)
                bad++;
        }
        TIME(sink = mc_mppt_ic(&mc, in3[i_].a, in3[i_].b), cc);
        TIME(sink = ASM(mc_mppt_ic)(&ma, in3[i_].a, in3[i_].b), ca);
    }
    row("mppt_ic", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_spll3_t pc = {{16384, 655, 0, 4000, -4000, 0, 0}, 0, 328, 0, {0, 0}}, pa = pc;
        mc_spll3_t sc2 = {{32767, 32767, 3, 32767, -32768, 0, 0}, 1000, 32000, 0, {0, 0}}, sa = sc2;
        for (int16_t i = 0; i < N; i++) {
            cmp16(mc_spll3(&pc, in2[i].alpha, in2[i].beta), ASM(mc_spll3)(&pa, in2[i].alpha, in2[i].beta));
            cmp16(mc_spll3(&sc2, in3[i].a, in3[i].b), ASM(mc_spll3)(&sa, in3[i].a, in3[i].b));
            if (pc.w != pa.w || pc.pi.integ != pa.pi.integ || sc2.w != sa.w)
                bad++;
        }
        TIME(sink = mc_spll3(&pc, in2[i_].alpha, in2[i_].beta), cc);
        TIME(sink = ASM(mc_spll3)(&pa, in2[i_].alpha, in2[i_].beta), ca);
    }
    row("spll3", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_spll1_t pc = {{164, 1, 0, 160, -160, 0, 0}, 0, 328, 328, {0, 0}, 23170, 0, 0}, pa = pc;
        mc_spll1_t sc2 = {{32767, 32767, 3, 32767, -32768, 0, 0}, 1000, 32000, 0, {0, 0}, 32767, 0, 0},
                   sa = sc2;
        for (int16_t i = 0; i < N; i++) {
            cmp16(mc_spll1(&pc, in2[i].alpha), ASM(mc_spll1)(&pa, in2[i].alpha));
            cmp16(mc_spll1(&sc2, in3[i].a), ASM(mc_spll1)(&sa, in3[i].a));
            if (pc.w != pa.w || pc.al != pa.al || pc.be != pa.be || pc.pi.integ != pa.pi.integ ||
                sc2.w != sa.w || sc2.al != sa.al || sc2.be != sa.be)
                bad++;
            if (sc2.al == INT32_MAX || sc2.al == INT32_MIN || sc2.be == INT32_MAX || sc2.be == INT32_MIN)
                h16(1);                                 /* saturation reached (in the checksum) */
        }
        TIME(sink = mc_spll1(&pc, in2[i_].alpha), cc);
        TIME(sink = ASM(mc_spll1)(&pa, in2[i_].alpha), ca);
    }
    row("spll1", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_dsogi_t dc = {23170, 328, 0, 0, 0, 0, {0, 0}, {0, 0}, {0, 0}, {0, 0}}, da = dc;
        for (int16_t i = 0; i < N; i++) {
            frac16 a = in2[i].alpha, b = in2[i].beta;
            if ((i & 63) == 13)
                a = b = (i & 64) ? 32767 : (frac16)-32768;
            if ((i & 31) == 0) {
                dc.k = da.k = in3[i].a;
                dc.w = da.w = in3[i].b;
            }
            mc_dsogi(&dc, a, b);
            ASM(mc_dsogi)(&da, a, b);
            cmp16((int16_t)dc.al_a, (int16_t)da.al_a);
            cmp16((int16_t)(dc.al_a >> 16), (int16_t)(da.al_a >> 16));
            cmp16((int16_t)dc.be_b, (int16_t)da.be_b);
            cmp16((int16_t)(dc.be_b >> 16), (int16_t)(da.be_b >> 16));
            cmp16(dc.pos.alpha, da.pos.alpha);
            cmp16(dc.pos.beta, da.pos.beta);
            cmp16(dc.neg.alpha, da.neg.alpha);
            cmp16(dc.neg.beta, da.neg.beta);
        }
        TIME(mc_dsogi(&dc, in2[i_].alpha, in2[i_].beta), cc);
        TIME(ASM(mc_dsogi)(&da, in2[i_].alpha, in2[i_].beta), ca);
    }
    row("dsogi", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_fll_t lc = {23170, 1024, 64, 100, 1000, 328, 328, 0, 0, 8, 0, 0, 0}, la = lc;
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
            cmp16(mc_fll(&lc, v), ASM(mc_fll)(&la, v));
            cmp16(lc.f, la.f);
            cmp16(lc.q, la.q);
            cmp16((int16_t)lc.wi, (int16_t)la.wi);
            cmp16((int16_t)(lc.wi >> 16), (int16_t)(la.wi >> 16));
            cmp16((int16_t)lc.be, (int16_t)la.be);
            cmp16((int16_t)(lc.be >> 16), (int16_t)(la.be >> 16));
        }
        TIME(sink = mc_fll(&lc, in2[i_].alpha), cc);
        TIME(sink = ASM(mc_fll)(&la, in2[i_].alpha), ca);
    }
    row("fll", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        static frac16 bc[16], ba[16], gc[1], ga[1];
        mc_mavg_t fc = {0, bc, 4, 0}, fa = {0, ba, 4, 0};
        mc_mavg_t hc = {0, gc, 0, 0}, ha = {0, ga, 0, 0};
        for (int16_t i = 0; i < N; i++) {
            frac16 x = i & 32 ? (frac16)-32768 : err[i];
            cmp16(mc_mavg(&fc, x), ASM(mc_mavg)(&fa, x));
            cmp16(mc_mavg(&hc, x), ASM(mc_mavg)(&ha, x));
            if (fc.sum != fa.sum || fc.idx != fa.idx)
                bad++;
        }
        TIME(sink = mc_mavg(&fc, err[i_]), cc);
        TIME(sink = ASM(mc_mavg)(&fa, err[i_]), ca);
    }
    row("mavg (16)", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_decoup_t kc = {0, 0, 0, 0, {0, 0}};
        mc_dq_t uc = {0, 0}, ua = uc;
        for (int16_t i = 0; i < N; i++) {
            kc.ld = err[i]; kc.lq = in2[i].alpha; kc.psi = in3[i].a; kc.w = in2[i].beta;
            kc.i.d = in3[i].b; kc.i.q = err[(i + 7) & (N - 1)];
            if (i & 16)
                kc.w = kc.lq = (frac16)-32768;
            uc.d = ua.d = in2[(i + 3) & (N - 1)].alpha;
            uc.q = ua.q = err[(i + 5) & (N - 1)];
            mc_decouple(&kc, &uc);
            ASM(mc_decouple)(&kc, &ua);
            cmp16(uc.d, ua.d);
            cmp16(uc.q, ua.q);
        }
        TIME(mc_decouple(&kc, &uc), cc);
        TIME(ASM(mc_decouple)(&kc, &ua), ca);
    }
    row("decouple", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            mc_vimp_t z = {rnd(), rnd(), (frac16)(rnd() & 0x7fff), rnd(), rnd()};
            if (i & 1)
                z.rv >>= 4, z.xv >>= 4, z.kr >>= 2, z.kx >>= 2;
            mc_dq_t c = {rnd(), rnd()}, vc = {rnd(), rnd()}, va = vc;
            if (i & 2)
                c.d >>= 2, c.q >>= 2;
            if ((i & 63) == 9)
                c.d = c.q = (frac16)-32768, z.ith = 0, z.kr = z.kx = (frac16)-32768;
            cmp16(mc_vimp(&z, &c, &vc), ASM(mc_vimp)(&z, &c, &va));
            cmp16(vc.d, va.d);
            cmp16(vc.q, va.q);
        }
        mc_vimp_t z = {655, 1638, 4915, 16384, 32767};
        mc_dq_t c = {16384, -8192}, vc = {29491, 0};
        TIME(sink = mc_vimp(&z, &c, &vc), cc);
        TIME(sink = ASM(mc_vimp)(&z, &c, &vc), ca);
    }
    row("vimp", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        /* random alpha and delta, kd 2^sh = delta^(alpha - 1) roughly (the
         * product stays below 1); every e class, the edges */
        mc_fal_t fc = {16384, 328, 32767, 5};
        for (int16_t i = 0; i < N; i++) {
            if ((i & 15) == 0) {
                fc.alpha = (err[i] & 0x7fff) | 1;
                fc.delta = in3[i].a & 0x3ff;
                fc.sh = (i >> 4) & 7;
                int32_t k = (1073741823L >> fc.sh) / (fc.delta + 1);
                fc.kd = k > 32767 ? 32767 : (frac16)k;
            }
            frac16 e = err[(i + 5) & (N - 1)] >> (i & 15);
            cmp16(mc_fal(&fc, e), ASM(mc_fal)(&fc, e));
        }
        const frac16 edge[] = {0, 1, -1, 32767, -32767, -32768, 16384, -16384, 16383, 2, 3};
        for (int16_t i = 0; i < 11; i++)
            cmp16(mc_fal(&fc, edge[i]), ASM(mc_fal)(&fc, edge[i]));
        TIME(sink = mc_fal(&fc, 5000), cc);
        TIME(sink = ASM(mc_fal)(&fc, 5000), ca);
    }
    row("fal", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_adrc_t ac = {1638, 5243, 210, 410, 20480, 5, -26214, 26214, 0, 0, 0, 0}, aa = ac;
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
            cmp16(mc_adrc(&ac, r, y), ASM(mc_adrc)(&aa, r, y));
            cmp16(ac.e, aa.e);
            cmp16((int16_t)ac.z1, (int16_t)aa.z1);
            cmp16((int16_t)(ac.z1 >> 16), (int16_t)(aa.z1 >> 16));
            cmp16((int16_t)ac.z2, (int16_t)aa.z2);
            cmp16((int16_t)(ac.z2 >> 16), (int16_t)(aa.z2 >> 16));
        }
        TIME(sink = mc_adrc(&ac, err[i_], in3[i_].a), cc);
        TIME(sink = ASM(mc_adrc)(&aa, err[i_], in3[i_].a), ca);
    }
    row("adrc", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_torque_t tk = {0, 0, 0};
        for (int16_t i = 0; i < N; i++) {
            tk.psi = err[i]; tk.dl = in3[i].c; tk.sh = i & 3;
            if ((i & 63) == 9)
                tk.psi = 32767, tk.dl = (frac16)-32768;
            mc_dq_t id = {in2[i].alpha, err[(i + 13) & (N - 1)]};
            if ((i & 63) == 9)
                id.d = (frac16)-32768, id.q = (frac16)-32768;
            cmp16(mc_torque(&tk, &id), ASM(mc_torque)(&tk, &id));
        }
        mc_dq_t id = {in2[0].alpha, err[1]};
        TIME(sink = mc_torque(&tk, &id), cc);
        TIME(sink = ASM(mc_torque)(&tk, &id), ca);
    }
    row("torque", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_plim_t lc = {0, 0, 0}, la;
        for (int16_t i = 0; i < N; i++) {
            lc.pmot = rnd() & 0x7fff; lc.pgen = rnd() & 0x7fff;
            if (i & 1)
                lc.pmot >>= 3, lc.pgen >>= 3;
            mc_dq_t v = {rnd(), rnd()};
            frac16 id = rnd(), iq = rnd();
            if (i & 2)
                v.d >>= 2, id >>= 2;
            if ((i & 63) == 5)
                v.q = 0;
            if ((i & 63) == 9)
                v.d = v.q = id = iq = (frac16)-32768;
            la = lc;
            cmp16(mc_plim(&lc, &v, id, iq), ASM(mc_plim)(&la, &v, id, iq));
            cmp16(lc.p, la.p);
        }
        mc_dq_t v = {1000, 20000};
        lc.pmot = 1000; la = lc;
        TIME(sink = mc_plim(&lc, &v, 0, 20000), cc);
        TIME(sink = ASM(mc_plim)(&la, &v, 0, 20000), ca);
    }
    row("plim", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_dtq_t lc = {16384, 328, 164, 0, 0, 0, 0}, la = lc;
        for (int16_t i = 0; i < N; i++) {
            frac16 pa = in3[i].a, pb = in3[i].b, et = (i & 1) ? in3[i].c : in3[i].c >> 6;
            if (i & 2)
                pa >>= 1, pb >>= 1;
            if ((i & 63) == 5)
                pa = pb = -32768;
            cmp16(mc_dtq(&lc, pa, pb, et), ASM(mc_dtq)(&la, pa, pb, et));
            cmp16(lc.cf, la.cf);
            cmp16(lc.ct, la.ct);
            cmp16(lc.sw, la.sw);
            if ((i & 15) == 15) {
                lc.psir = la.psir = in3[i].c & 0x7fff;
                lc.hf = la.hf = (i & 16) ? err[i] & 0x7fff : err[i] & 0x3ff;
                lc.ht = la.ht = (i & 32) ? in3[i].a & 0x7fff : in3[i].a & 0x3ff;
            }
        }
        TIME(sink = mc_dtq(&lc, in3[i_].a, in3[i_].b, in3[i_].c), cc);
        TIME(sink = ASM(mc_dtq)(&la, in3[i_].a, in3[i_].b, in3[i_].c), ca);
    }
    row("dtq", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        /* random parameters and states (saturating everywhere), every
         * shift, and the extreme g d << 3 */
        mc_dbeat_t dc = {0, 0, 0, 0, 0}, da;
        for (int16_t i = 0; i < N; i++) {
            dc.r = in3[i].c; dc.a = err[(i + 9) & (N - 1)]; dc.g = in2[i].alpha;
            dc.sh = i & 3; dc.up = err[(i + 3) & (N - 1)];
            frac16 ir = in3[i].a, is = in3[i].b, e = err[i];
            if (i & 32)
                ir >>= 3, is >>= 3, e >>= 3, dc.up >>= 3;
            if ((i & 63) == 5)
                dc.g = (frac16)-32768, dc.sh = 3, ir = (frac16)-32768, is = 32767;
            da = dc;
            cmp16(mc_dbeat(&dc, ir, is, e), ASM(mc_dbeat)(&da, ir, is, e));
            cmp16(dc.up, da.up);
        }
        TIME(sink = mc_dbeat(&dc, in3[i_].a, in3[i_].b, err[i_]), cc);
        TIME(sink = ASM(mc_dbeat)(&da, in3[i_].a, in3[i_].b, err[i_]), ca);
    }
    row("dbeat", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_mpc_t lc = {1638, 33, 32767, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, la = lc;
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
            cmp16(mc_mpc(&lc, ia, ib), ASM(mc_mpc)(&la, ia, ib));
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
        TIME(sink = mc_mpc(&lc, in3[i_].a, in3[i_].b), cc);
        TIME(sink = ASM(mc_mpc)(&la, in3[i_].a, in3[i_].b), ca);
    }
    row("mpc", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            frac16 y = in2[i].alpha, x = in2[i].beta;
            cmp16(mc_atan2(y, x), ASM(mc_atan2)(y, x));
            cmp16(mc_atan2(err[i], (frac16)-32768), ASM(mc_atan2)(err[i], (frac16)-32768));
            cmp16(mc_atan2((frac16)-32768, err[i]), ASM(mc_atan2)((frac16)-32768, err[i]));
        }
        cmp16(mc_atan2(0, 0), ASM(mc_atan2)(0, 0));
        TIME(sink = mc_atan2(in2[i_].alpha, in2[i_].beta), cc);
        TIME(sink = ASM(mc_atan2)(in2[i_].alpha, in2[i_].beta), ca);
    }
    row("atan2", cc, ca, loop, bad - b0);
    b0 = bad;
    for (int32_t x = -32768; x <= 32767; x += 7)
        cmp16(mc_asin((frac16)x), ASM(mc_asin)((frac16)x));
    cmp16(mc_asin(32767), ASM(mc_asin)(32767));
    cmp16(mc_asin(-32767), ASM(mc_asin)(-32767));
    cmp16(mc_asin(0), ASM(mc_asin)(0));
    TIME(sink = mc_asin(in3[i_].a), cc);
    TIME(sink = ASM(mc_asin)(in3[i_].a), ca);
    row("asin", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        static const frac16 e[] = {0, 1, -1, 2, -2, 3, 32767, -32768, 32766, -32767, 16384, -16384};
        for (int16_t i = 0; i < 12; i++)
            for (int16_t j = 0; j < 12; j++)
                cmp16(mc_div(e[i], e[j]), ASM(mc_div)(e[i], e[j]));
        for (int16_t i = 0; i < N; i++) {
            cmp16(mc_div(in3[i].a, in3[i].b), ASM(mc_div)(in3[i].a, in3[i].b));
            frac16 x = in3[i].a / 8;
            cmp16(mc_div(x, in3[i].b), ASM(mc_div)(x, in3[i].b));
        }
        TIME(sink = mc_div(in3[i_].a / 8, in3[i_].b), cc);
        TIME(sink = ASM(mc_div)(in3[i_].a / 8, in3[i_].b), ca);
    }
    row("div", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        static frac16 t[(1 << 6) + 1];
        for (int16_t j = 0; j <= 64; j++)
            t[j] = j & 3 ? err[j] : (j & 4 ? 32767 : (frac16)-32768);
        for (int16_t i = 0; i < N; i++)
            for (int16_t n = 0; n <= 6; n += 2)
                cmp16(mc_lut1d(t, err[i], n), ASM(mc_lut1d)(t, err[i], n));
        cmp16(mc_lut1d(t, 32767, 6), ASM(mc_lut1d)(t, 32767, 6));
        cmp16(mc_lut1d(t, (frac16)-32768, 6), ASM(mc_lut1d)(t, (frac16)-32768, 6));
        TIME(sink = mc_lut1d(t, err[i_], 6), cc);
        TIME(sink = ASM(mc_lut1d)(t, err[i_], 6), ca);
    }
    row("lut1d (65)", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        static frac16 t[33 * 17];
        for (int16_t j = 0; j < 33 * 17; j++)
            t[j] = j & 3 ? err[j & (N - 1)] : (j & 4 ? 32767 : (frac16)-32768);
        mc_lut2d_t l[4] = {{t, 0, 0}, {t, 5, 4}, {t, 2, 6}, {t, 4, 1}};
        for (int16_t i = 0; i < N; i++)
            for (int16_t n = 0; n < 4; n++)
                cmp16(mc_lut2d(&l[n], err[i], in3[i].a), ASM(mc_lut2d)(&l[n], err[i], in3[i].a));
        cmp16(mc_lut2d(&l[1], 32767, 32767), ASM(mc_lut2d)(&l[1], 32767, 32767));
        cmp16(mc_lut2d(&l[1], (frac16)-32768, (frac16)-32768), ASM(mc_lut2d)(&l[1], (frac16)-32768, (frac16)-32768));
        TIME(sink = mc_lut2d(&l[1], err[i_], in3[i_].a), cc);
        TIME(sink = ASM(mc_lut2d)(&l[1], err[i_], in3[i_].a), ca);
    }
    row("lut2d", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_integ_t gc = {0, 0, 3277}, ga = gc, hc = {0, 0, -32768}, ha = hc;
        for (int16_t i = 0; i < N; i++) {
            cmp16(mc_integ(&gc, err[i]), ASM(mc_integ)(&ga, err[i]));
            frac16 x = i & 1 ? (frac16)-32768 : in3[i].a;
            cmp16(mc_integ(&hc, x), ASM(mc_integ)(&ha, x));
            if (gc.acc != ga.acc || hc.acc != ha.acc)
                bad++;
        }
        TIME(sink = mc_integ(&gc, err[i_]), cc);
        TIME(sink = ASM(mc_integ)(&ga, err[i_]), ca);
    }
    row("integ", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_pr_t pc = {0, 0, 8000, 300, 2000, 30000}, pa = pc;
        mc_pr_t qc = {0, 0, -32768, 32767, -32768, 32767}, qa = qc;
        mc_pr_t rc = {0, 0, 16384, 4000, 0, 20000}, ra = rc;
        for (int16_t i = 0; i < N; i++) {
            cmp16(mc_pr(&pc, err[i] / 8), ASM(mc_pr)(&pa, err[i] / 8));
            cmp16(mc_pr(&qc, err[i]), ASM(mc_pr)(&qa, err[i]));
            rc.wt = ra.wt = in3[i].b;                   /* any frequency */
            cmp16(mc_pr(&rc, err[i]), ASM(mc_pr)(&ra, err[i]));
            if (pc.v1 != pa.v1 || pc.v2 != pa.v2 || qc.v1 != qa.v1 || qc.v2 != qa.v2 ||
                rc.v1 != ra.v1 || rc.v2 != ra.v2)
                bad++;
        }
        TIME(sink = mc_pr(&pc, err[i_] / 8), cc);
        TIME(sink = ASM(mc_pr)(&pa, err[i_] / 8), ca);
    }
    row("pr", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_bemfdq_t oc = {{16384, 1638, 0, 32767, -32768, 0, 0}, {16384, 1638, 0, 32767, -32768, 0, 0},
                          32113, 6554, 3277, 16384, {0, 0}, {0, 0}, {0, 0}, {0, 0}}, oa = oc;
        mc_bemfdq_t gc = {{32767, 32767, 3, 32767, -32768, 0, 0}, {32767, 32767, 3, 20000, -20000, 0, 0},
                          32767, 32767, 32767, -32768, {0, 0}, {0, 0}, {0, 0}, {0, 0}}, ga = gc;
        for (int16_t i = 0; i < N; i++) {
            oc.i.d = oa.i.d = gc.i.d = ga.i.d = in3[i].a;
            oc.i.q = oa.i.q = gc.i.q = ga.i.q = in3[i].b;
            oc.u.d = oa.u.d = gc.u.d = ga.u.d = in2[i].alpha;
            oc.u.q = oa.u.q = gc.u.q = ga.u.q = in2[i].beta;
            oc.w = oa.w = err[i];
            cmp16(mc_bemfdq(&oc), ASM(mc_bemfdq)(&oa));
            cmp16(mc_bemfdq(&gc), ASM(mc_bemfdq)(&ga));      /* saturates */
            if (oc.iest.d != oa.iest.d || oc.iest.q != oa.iest.q || gc.iest.q != ga.iest.q ||
                gc.e.d != ga.e.d || oc.piq.integ != oa.piq.integ)
                bad++;
        }
        TIME(sink = mc_bemfdq(&oc), cc);
        TIME(sink = ASM(mc_bemfdq)(&oa), ca);
    }
    row("bemfdq", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_smo_t oc = {32113, 6554, 16384, 4, 16384, 3277, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}}, oa = oc;
        mc_smo_t gc = {32767, 32767, 32767, 4, 32767, 32767, {0, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}}, ga = gc;
        for (int16_t i = 0; i < N; i++) {
            oc.i = oa.i = gc.i = ga.i = in2[i];
            oc.v.alpha = oa.v.alpha = gc.v.alpha = ga.v.alpha = in3[i].a;
            oc.v.beta = oa.v.beta = gc.v.beta = ga.v.beta = i & 8 ? (frac16)-32768 : in3[i].b;
            gc.zsh = ga.zsh = i & 3;
            cmp16(mc_smo(&oc), ASM(mc_smo)(&oa));
            cmp16(mc_smo(&gc), ASM(mc_smo)(&ga));
            if (oc.iest.alpha != oa.iest.alpha || oc.z.beta != oa.z.beta || gc.e.beta != ga.e.beta ||
                gc.iest.beta != ga.iest.beta || gc.z.alpha != ga.z.alpha)
                bad++;
        }
        TIME(sink = mc_smo(&oc), cc);
        TIME(sink = ASM(mc_smo)(&oa), ca);
    }
    row("smo", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_flux_t oc = {3277, 6554, 1638, 12, {0, 0}, {0, 0}, 0, 0, {0, 0}}, oa = oc;
        mc_flux_t gc = {32767, -32768, 32767, 0, {0, 0}, {0, 0}, 0, 0, {0, 0}}, ga = gc;
        for (int16_t i = 0; i < N; i++) {
            oc.v = oa.v = gc.v = ga.v = in2[i];
            oc.i.alpha = oa.i.alpha = gc.i.alpha = ga.i.alpha = in3[i].a;
            oc.i.beta = oa.i.beta = gc.i.beta = ga.i.beta = i & 8 ? (frac16)-32768 : in3[i].b;
            gc.sh = ga.sh = i & 7;
            cmp16(mc_flux(&oc), ASM(mc_flux)(&oa));
            cmp16(mc_flux(&gc), ASM(mc_flux)(&ga));             /* wraps, saturates */
            if (oc.lam_alpha != oa.lam_alpha || oc.psi.beta != oa.psi.beta ||
                gc.lam_beta != ga.lam_beta || gc.psi.alpha != ga.psi.alpha)
                bad++;
        }
        TIME(sink = mc_flux(&oc), cc);
        TIME(sink = ASM(mc_flux)(&oa), ca);
    }
    row("flux", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_ato_t oc = {{16384, 655, 0, 32767, -32768, 0, 0}, 0, 0, 32767, {0, 0}}, oa = oc;
        mc_ato_t gc = {{32767, 32767, 3, 32767, -32768, 0, 0}, 1000, 0, -32768, {0, 0}}, ga = gc;
        for (int16_t i = 0; i < N; i++) {
            cmp16(mc_ato(&oc, in2[i].alpha, in2[i].beta), ASM(mc_ato)(&oa, in2[i].alpha, in2[i].beta));
            frac16 s = i & 8 ? (frac16)-32768 : in3[i].a, c = i & 4 ? (frac16)-32768 : in3[i].b;
            cmp16(mc_ato(&gc, s, c), ASM(mc_ato)(&ga, s, c));
            if (oc.w != oa.w || oc.pi.integ != oa.pi.integ || gc.w != ga.w)
                bad++;
        }
        TIME(sink = mc_ato(&oc, in2[i_].alpha, in2[i_].beta), cc);
        TIME(sink = ASM(mc_ato)(&oa, in2[i_].alpha, in2[i_].beta), ca);
    }
    row("ato", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 8; r++) {
            mc_abg_t fc = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), (frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()),
                           (frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), (frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff),
                           (frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 15), (int16_t)(rnd() & 15)}, fa = fc;
            for (int16_t n = 0; n < N; n++) {
                frac16 m = rnd();
                cmp16(mc_abg(&fc, m), ASM(mc_abg)(&fa, m));
                cmp16((frac16)(fc.th >> 16), (frac16)(fa.th >> 16));
                cmp16((frac16)fc.th, (frac16)fa.th);
                cmp16((frac16)(fc.a >> 16), (frac16)(fa.a >> 16));
                cmp16((frac16)fc.a, (frac16)fa.a);
            }
        }
        mc_abg_t f1 = {0, 0, 0, 6554, 655, 16384, 0, 10}, f2 = f1;
        TIME(sink = mc_abg(&f1, 1234), cc);
        TIME(sink = ASM(mc_abg)(&f2, 1234), ca);
    }
    row("abg", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_sccal_t ec = {2000, 0, 0, 0, 0, 0, 0, 0, 0, 0}, ea = ec;
        for (int16_t i = 0; i < N; i++) {
            frac16 sn = in2[i].alpha, cs = in2[i].beta;
            if ((i & 63) == 11)
                sn = (frac16)-32768, cs = 32767;
            if ((i & 31) == 0) {
                ec.dec = ea.dec = (i & 32) ? (frac16)(in3[i].a & 0x7fff) : 2000;
                if ((i & 127) == 64) {
                    ec.mxs = ea.mxs = (frac32)0x80000000UL;
                    ec.mnc = ea.mnc = 0x7fffffffL;
                }
            }
            if (i & 2)
                sn >>= 3, cs >>= 2;
            cmp16(mc_sccal(&ec, sn, cs), ASM(mc_sccal)(&ea, sn, cs));
            cmp16(ec.os, ea.os);
            cmp16(ec.oc, ea.oc);
            cmp16(ec.as, ea.as);
            cmp16(ec.ac, ea.ac);
            cmp16((int16_t)ec.mns, (int16_t)ea.mns);
            cmp16((int16_t)ec.mxc, (int16_t)ea.mxc);
        }
        TIME(sink = mc_sccal(&ec, in2[i_].alpha, in2[i_].beta), cc);
        TIME(sink = ASM(mc_sccal)(&ea, in2[i_].alpha, in2[i_].beta), ca);
    }
    row("sccal", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_hall_t hc = {{5461, 5461, 27307, 16384, -10923, -32768, -21845, 0}, 0, 0, 0, 1, 0, 300}, ha = hc;
        for (int16_t i = 0; i < N * 4; i++) {
            int16_t code = (int16_t)((err[i & (N - 1)] >> 4) & 7);
            if ((i & 7) != 0)
                code = hc.prev;                                 /* mostly no edge */
            if (i == 500)
                hc.cnt = ha.cnt = 32766;                        /* cap */
            cmp16(mc_hall(&hc, code), ASM(mc_hall)(&ha, code));
            if (hc.w != ha.w || hc.cnt != ha.cnt || hc.base != ha.base)
                bad++;
        }
        TIME(sink = mc_hall(&hc, hc.prev), cc);
        TIME(sink = ASM(mc_hall)(&ha, ha.prev), ca);
    }
    row("hall (no edge)", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_enc_t ec = {4294967296ULL * 4 / 4000, 4000, 0, 0, 0}, ea = ec;
        mc_enc_t fc = {(4294967296ULL * 2 + 16383) / 32767, 32767, 0, 0, 0}, fa = fc;
        uint16_t c1 = 0, c2 = 0;
        for (int16_t i = 0; i < N; i++) {
            c1 += (uint16_t)(err[i] / 16);              /* |d| < 2048 */
            cmp16(mc_enc(&ec, c1), ASM(mc_enc)(&ea, c1));
            c2 += (uint16_t)(i & 4 ? 32766 : in3[i].a); /* any step < cpr */
            cmp16(mc_enc(&fc, c2), ASM(mc_enc)(&fa, c2));
            cmp16(ec.w, ea.w);
            cmp16(fc.w, fa.w);
            if (ec.pos != ea.pos || fc.pos != fa.pos || ec.prev != ea.prev)
                bad++;
        }
        TIME(sink = mc_enc(&ec, (uint16_t)err[i_]), cc);
        TIME(sink = ASM(mc_enc)(&ea, (uint16_t)err[i_]), ca);
    }
    row("enc", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_speedpr_t sc = {32767UL * 400, 0, 0, 0}, sa = sc;
        mc_speedpr_t uc = {0x7fffffffUL, 0, 0, 0}, ua = uc;
        uint16_t t = 0;
        for (int16_t i = 0; i < N * 4; i++) {
            int16_t j = i & (N - 1);
            t += (uint16_t)(i & 512 ? 4000 : (in3[j].a & 0x3ff));       /* slow stretches stall */
            int16_t e = (err[j] & 3) == 0;
            cmp16(mc_speedpr(&sc, t, e), ASM(mc_speedpr)(&sa, t, e));
            cmp16(mc_speedpr(&uc, (uint16_t)in3[j].b, e), ASM(mc_speedpr)(&ua, (uint16_t)in3[j].b, e));
            if (sc.prev != sa.prev || sc.stall != sa.stall || uc.prev != ua.prev || uc.stall != ua.stall)
                bad++;
            h16(sc.stall);
        }
        sc.stall = sa.stall = 0;
        TIME(sink = mc_speedpr(&sc, (uint16_t)(sc.prev + 1000 + (err[i_] & 255)), i_ & 1), cc);
        TIME(sink = ASM(mc_speedpr)(&sa, (uint16_t)(sa.prev + 1000 + (err[i_] & 255)), i_ & 1), ca);
    }
    row("speedpr", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        /* full-scale random samples (denominators above 32767), small ones
         * (-1 / 0 steps), a timeout, a k that saturates q */
        mc_zcd_t zc = {52428800u, 0, 0, 0, 32767, 0, 0, 0}, za = zc;
        for (int16_t r = 0; r < 3; r++) {
            for (int16_t i = 0; i < N; i++) {
                frac16 x = r == 0 ? in3[i].a : r == 1 ? (frac16)(err[i] >> 13) : (frac16)(err[i] >> 4);
                cmp16(mc_zcd(&zc, x), ASM(mc_zcd)(&za, x));
                cmp16(zc.f, za.f);
                cmp16(zc.rocof, za.rocof);
                cmp16(zc.period, za.period);
                cmp16(zc.c, za.c);
            }
            zc.hyst = za.hyst = 300;
            zc.k = za.k = r == 0 ? 2000000000u : 600000u;      /* k < 2^31 */
        }
        for (int16_t i = 0; i < 2100; i++)
            cmp16(mc_zcd(&zc, 100), ASM(mc_zcd)(&za, 100));
        cmp16(zc.f, za.f);
        cmp16(zc.c, za.c);
        TIME(sink = mc_zcd(&zc, err[i_]), cc);
        TIME(sink = ASM(mc_zcd)(&za, err[i_]), ca);
    }
    row("zcd", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_gprot_t gc, ga;
        for (int16_t k = 0; k < 8; k++) {
            gc.l[k].thr = in3[k].a;
            gc.l[k].time = (int16_t)(in3[k].b & 15);
            gc.l[k].cnt = k == 3 ? 32766 : 0;
        }
        gc.trip = 0;
        ga = gc;
        for (int16_t i = 0; i < N; i++) {
            frac16 v = err[i] >> 1, f = in3[i].c >> 1;
            if ((i & 63) == 0) {
                gc.trip = ga.trip = 0;
                gc.l[i >> 6 & 7].thr = ga.l[i >> 6 & 7].thr = in3[i].a;
            }
            cmp16(mc_gprot(&gc, v, f), ASM(mc_gprot)(&ga, v, f));
            for (int16_t k = 0; k < 8; k++)
                cmp16(gc.l[k].cnt, ga.l[k].cnt);
        }
        TIME(sink = mc_gprot(&gc, err[i_], in3[i_].c), cc);
        TIME(sink = ASM(mc_gprot)(&ga, err[i_], in3[i_].c), ca);
    }
    row("gprot", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_gcurve_t gc, ga;
        for (int16_t i = 0; i < N; i++) {
            int16_t base = (rnd() & 0x3fff) - 16384;
            for (int16_t j = 0; j < 4; j++) {
                gc.x[j] = base, base += (j == 1 && (i & 4)) ? 0 : rnd() & 0x1fff;
                gc.y[j] = (i & 1) ? rnd() : (frac16)(rnd() >> 1);
            }
            gc.sh = rnd() & 15, gc.pad = 0;
            gc.acc = (frac32)((uint32_t)rnd() << 16 | (uint16_t)rnd());
            frac16 x = (i & 2) ? rnd() : (frac16)(rnd() >> 1);
            if ((i & 63) == 9)
                x = gc.x[1];
            ga = gc;
            cmp16(mc_gcurve(&gc, x), ASM(mc_gcurve)(&ga, x));
            cmp16((frac16)gc.acc, (frac16)ga.acc);
            cmp16((frac16)(gc.acc >> 16), (frac16)(ga.acc >> 16));
        }
        mc_gcurve_t g0 = {{-2621, -655, 655, 2621}, {14418, 0, 0, -14418}, 6, 0, 0};
        gc = ga = g0;
        TIME(sink = mc_gcurve(&gc, 2000), cc);
        TIME(sink = ASM(mc_gcurve)(&ga, 2000), ca);
    }
    row("gcurve", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        /* random phases around random neutrals, several blank / tmax, then
         * 33000 samples without crossings (saturating counters) */
        mc_bldc_t lc = {0, 0, 0, 0, 40, 2, 9}, la = lc;
        for (int16_t r = 0; r < 4; r++) {
            for (int16_t i = 0; i < N; i++) {
                frac16 vn = err[(i + 7 * r) & (N - 1)] >> 2;
                cmp16(mc_bldc(&lc, &in3[i], vn), ASM(mc_bldc)(&la, &in3[i], vn));
                cmp16(lc.step, la.step); cmp16(lc.cnt, la.cnt); cmp16(lc.since, la.since);
                cmp16(lc.zc, la.zc); cmp16(lc.t60, la.t60);
            }
            lc.blank = la.blank = r;
            lc.tmax = la.tmax = 3 + 5 * r;
        }
        lc.blank = la.blank = 32767; lc.tmax = la.tmax = 32767;
        for (uint16_t i = 0; i < 33000; i++)
            cmp16(mc_bldc(&lc, &in3[0], 0), ASM(mc_bldc)(&la, &in3[0], 0));
        cmp16(lc.cnt, la.cnt); cmp16(lc.since, la.since); cmp16(lc.step, la.step);
        lc.blank = la.blank = 0; lc.tmax = la.tmax = 32767; lc.cnt = la.cnt = 5;
        TIME(sink = mc_bldc(&lc, &in3[i_], 0), cc);
        TIME(sink = ASM(mc_bldc)(&la, &in3[i_], 0), ca);
    }
    row("bldc", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_curmod_t cc_ = {0, 164, 13362, 8, 0, 0, 0}, ca_ = cc_;
        mc_curmod_t dc = {0, 32767, 32767, 0, 0, 0, 0}, da = dc;
        for (int16_t i = 0; i < N * 2; i++) {
            frac16 id = (i & 256) ? in3[i & (N - 1)].a : 9830, iq = err[i & (N - 1)];
            cmp16(mc_curmod(&cc_, id, iq, in3[i & (N - 1)].c), ASM(mc_curmod)(&ca_, id, iq, in3[i & (N - 1)].c));
            cmp16(mc_curmod(&dc, in3[i & (N - 1)].b, iq, err[(i + 7) & (N - 1)]),
                  ASM(mc_curmod)(&da, in3[i & (N - 1)].b, iq, err[(i + 7) & (N - 1)]));
            if (cc_.imr != ca_.imr || cc_.ws != ca_.ws || cc_.we != ca_.we || dc.imr != da.imr || dc.ws != da.ws)
                bad++;
            if ((i & 63) == 0)
                dc.sh = da.sh = in3[i & (N - 1)].c & 15;
        }
        cc_.imr = ca_.imr = 9830L << 16;
        TIME(sink = mc_curmod(&cc_, 9830, err[i_], 100), cc);
        TIME(sink = ASM(mc_curmod)(&ca_, 9830, err[i_], 100), ca);
    }
    row("curmod", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_hfi_t hc = {3000, 1, {0, 0}, {0, 0}, 0, 0}, ha = hc;
        for (int16_t i = 0; i < N; i++) {
            mc_dq_t id = {err[i], in3[i].a};
            if ((i & 63) == 17)
                id.d = id.q = (i & 64) ? 32767 : (frac16)-32768;   /* full-scale steps */
            if ((i & 31) == 0)
                hc.vh = ha.vh = in3[i].b & 0x7fff;
            cmp16(mc_hfi(&hc, &id), ASM(mc_hfi)(&ha, &id));
            cmp16(hc.err, ha.err);
            cmp16(hc.dmag, ha.dmag);
            cmp16(hc.ifund.d, ha.ifund.d);
            cmp16(hc.ifund.q, ha.ifund.q);
            cmp16(hc.sgn, ha.sgn);
        }
        mc_dq_t id = {err[3], in3[3].a};
        TIME(sink = mc_hfi(&hc, &id), cc);
        TIME(sink = ASM(mc_hfi)(&ha, &id), ca);
    }
    row("hfi", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_rsv_t rc = {0, 0, 4, 0, 0, 0}, ra = rc;
        for (int16_t i = 0; i < N; i++) {
            frac16 vs = err[i], vc = in3[i].a, ref = in3[i].b;
            if ((i & 63) == 17)
                vs = vc = ref = (frac16)-32768;
            if ((i & 31) == 0)
                rc.sh = ra.sh = 1 + (in3[i].c & 15) % 15;
            cmp16(mc_rsv(&rc, vs, vc, ref), ASM(mc_rsv)(&ra, vs, vc, ref));
            cmp16((int16_t)rc.s, (int16_t)ra.s);
            cmp16((int16_t)(rc.s >> 16), (int16_t)(ra.s >> 16));
            cmp16((int16_t)rc.c, (int16_t)ra.c);
            cmp16(rc.ys, ra.ys);
            cmp16(rc.yc, ra.yc);
        }
        TIME(sink = mc_rsv(&rc, err[i_], in3[i_].a, in3[i_].b), cc);
        TIME(sink = ASM(mc_rsv)(&ra, err[i_], in3[i_].a, in3[i_].b), ca);
    }
    row("rsv", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_mras_t mc_ = {66, 66, 2058, 29491, 98, 2, {0, 0}, {0, 0}, 0, 0, 0, {0, 0}, 0, 0}, ma = mc_;
        for (int16_t i = 0; i < N; i++) {
            mc_.psi.alpha = ma.psi.alpha = err[i];
            mc_.psi.beta = ma.psi.beta = in3[i].a;
            mc_.i.alpha = ma.i.alpha = in3[i].b;
            mc_.i.beta = ma.i.beta = in3[i].c;
            if ((i & 31) == 0) {
                mc_.km = ma.km = in3[i].a;
                mc_.kr = ma.kr = in3[i].b;
                mc_.kw = ma.kw = in3[i].c;
                mc_.kp = ma.kp = err[i];
                mc_.ki = ma.ki = err[i] >> 4;
                mc_.sh = ma.sh = (i >> 5) % 3;
            }
            if ((i & 63) == 17)
                mc_.psi.alpha = ma.psi.alpha = mc_.psi.beta = ma.psi.beta = mc_.km = ma.km =
                    mc_.i.alpha = ma.i.alpha = (frac16)-32768;
            cmp16(mc_mras(&mc_), ASM(mc_mras)(&ma));
            cmp16(mc_.err, ma.err);
            cmp16((int16_t)mc_.integ, (int16_t)ma.integ);
            cmp16((int16_t)(mc_.integ >> 16), (int16_t)(ma.integ >> 16));
            cmp16((int16_t)mc_.lam_alpha, (int16_t)ma.lam_alpha);
            cmp16((int16_t)mc_.lam_beta, (int16_t)ma.lam_beta);
            cmp16(mc_.p.alpha, ma.p.alpha);
            cmp16(mc_.p.beta, ma.p.beta);
        }
        TIME(sink = mc_mras(&mc_), cc);
        TIME(sink = ASM(mc_mras)(&ma), ca);
    }
    row("mras", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_ltob_t lc = {33, 1311, 13, 11, 0, 0, 0, 0}, la = lc;
        for (int16_t i = 0; i < N; i++) {
            frac16 w = in2[i].alpha, iq = in2[i].beta;
            if ((i & 63) == 9)
                w = (i & 64) ? 32767 : (frac16)-32768, iq = w;
            if ((i & 31) == 0) {
                lc.kt = la.kt = in3[i].a;
                lc.l1 = la.l1 = in3[i].b;
                lc.l2 = la.l2 = (i & 32) ? (frac16)-32768 : in3[i].c;
                lc.sh = la.sh = err[i] & 15;
            }
            cmp16(mc_ltob(&lc, w, iq), ASM(mc_ltob)(&la, w, iq));
            cmp16(lc.wh, la.wh);
            cmp16((int16_t)lc.W, (int16_t)la.W);
            cmp16((int16_t)lc.T, (int16_t)la.T);
            cmp16((int16_t)(lc.T >> 16), (int16_t)(la.T >> 16));
        }
        TIME(sink = mc_ltob(&lc, in2[i_].alpha, in2[i_].beta), cc);
        TIME(sink = ASM(mc_ltob)(&la, in2[i_].alpha, in2[i_].beta), ca);
    }
    row("ltob", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_rse_t rc = {16384, 4000, 12000, 0, 0, 0, 0}, ra = rc;
        for (int16_t i = 0; i < N; i++) {
            frac16 vd = in3[i].a, id = in3[i].b, iq = in3[i].c;
            if ((i & 31) == 7)
                vd = id = iq = (frac16)-32768;
            rc.w = ra.w = err[i];
            cmp16(mc_rse(&rc, vd, id, iq), ASM(mc_rse)(&ra, vd, id, iq));
            cmp16(rc.vdh, ra.vdh);
            cmp16(rc.err, ra.err);
            cmp16((int16_t)rc.rs32, (int16_t)ra.rs32);
            if ((i & 15) == 15) {
                rc.lq = ra.lq = (i & 32) ? (frac16)-32768 : in3[i].c;
                rc.mu = ra.mu = in3[i].a & 0x7fff;
                rc.rs32 = ra.rs32 = (i & 64) ? 0x7fff0000L : (int32_t)err[i] << 8;
            }
        }
        TIME(sink = mc_rse(&rc, in3[i_].a, in3[i_].b, in3[i_].c), cc);
        TIME(sink = ASM(mc_rse)(&ra, in3[i_].a, in3[i_].b, in3[i_].c), ca);
    }
    row("rse", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 8; r++) {
            mc_capmon_t mc = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), (frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()),
                              rnd(), rnd(), (frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 15)}, ma = mc;
            for (int16_t n = 0; n < N; n++) {
                frac16 v = rnd(), ic = rnd();
                if (n & 1)
                    v = (frac16)(mc.vp + (rnd() & 0xff) - 128);
                cmp16(mc_capmon(&mc, v, ic), ASM(mc_capmon)(&ma, v, ic));
                cmp16((frac16)(mc.a >> 16), (frac16)(ma.a >> 16));
                cmp16((frac16)mc.a, (frac16)ma.a);
                cmp16((frac16)(mc.b >> 16), (frac16)(ma.b >> 16));
                cmp16((frac16)mc.b, (frac16)ma.b);
            }
        }
        mc_capmon_t m1 = {2000000, 50000000, 19000, 300, 8192, 4}, m2 = m1;
        TIME(sink = mc_capmon(&m1, 19010, 2000), cc);
        TIME(sink = ASM(mc_capmon)(&m2, 19010, 2000), ca);
    }
    row("capmon", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_lid_t lc = {8192, 3, 2, 2, 1638, 0, 0, 0, 0, 0, 0, 0, 0}, la = lc;
        int16_t runs = 0;
        for (int16_t i = 0; i < N; i++) {
            if (lc.done && la.done) {
                cmp16(lc.l, la.l);
                runs++;
                lc.u = (frac16)(in3[i].a & 0x7fff);
                lc.nh = (int16_t)(1 + (in3[i].b & 3));
                lc.nskip = (int16_t)(in3[i].c & 3);
                lc.sh = (int16_t)(err[i] & 3);
                lc.cl = in3[(i + 1) & (N - 1)].a;
                lc.cnt = lc.k = lc.neg = lc.iprev = lc.done = 0;
                lc.sum = 0;
                la = lc;
            }
            cmp16(mc_lid(&lc, in3[i].b), ASM(mc_lid)(&la, in3[i].b));
            cmp16(lc.k, la.k);
            cmp16(lc.neg, la.neg);
            cmp16((frac16)lc.sum, (frac16)la.sum);
            cmp16((frac16)(lc.sum >> 16), (frac16)(la.sum >> 16));
        }
        cmp16(runs > 8, 1);
        mc_lid_t tc = {8192, 1, 0, 14, 1638, 0, 0, 0, 0, 0, 0, 0, 0}, ta = tc;
        TIME(sink = mc_lid(&tc, in3[i_].b), cc);
        TIME(sink = ASM(mc_lid)(&ta, in3[i_].b), ca);
    }
    row("lid", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_rid_t rc = {6554, 13107, 3277, 16384, 3, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0}, ra = rc;
        int16_t runs = 0;
        for (int16_t i = 0; i < N; i++) {
            if (rc.st == 2 && ra.st == 2) {
                cmp16(rc.r, ra.r);
                runs++;
                rc.i1 = in3[i].a, rc.i2 = in3[i].b;
                rc.ki = (frac16)(in3[i].c & 0x7fff);
                rc.vmax = (frac16)(err[i] & 0x7fff);
                rc.nskip = (int16_t)(in3[(i + 1) & (N - 1)].a & 3);
                rc.sh = (int16_t)(in3[(i + 1) & (N - 1)].b & 3);
                rc.st = rc.cnt = 0;
                rc.v = rc.sv = rc.si = 0;
                ra = rc;
            }
            cmp16(mc_rid(&rc, in3[i].c), ASM(mc_rid)(&ra, in3[i].c));
            cmp16(rc.cnt, ra.cnt);
            cmp16((frac16)rc.v, (frac16)ra.v);
            cmp16((frac16)(rc.v >> 16), (frac16)(ra.v >> 16));
            cmp16((frac16)rc.sv, (frac16)ra.sv);
            cmp16((frac16)(rc.si >> 16), (frac16)(ra.si >> 16));
            cmp16(rc.va0, ra.va0);
            cmp16(rc.ia0, ra.ia0);
        }
        cmp16(runs > 4, 1);
        mc_rid_t tc = {6554, 13107, 3277, 16384, 0, 14, 0, 0, 0, 0, 0, 0, 0, 0, 0}, ta = tc;
        TIME(sink = mc_rid(&tc, in3[i_].c), cc);
        TIME(sink = ASM(mc_rid)(&ta, in3[i_].c), ca);
    }
    row("rid", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_keid_t kc = {3277, 6554, 6554, 2, 2, 0, 0, 0, 0, 0, 0}, ka = kc;
        int16_t runs = 0;
        for (int16_t i = 0; i < N; i++) {
            if (kc.done && ka.done) {
                runs++;
                kc.rs = (frac16)(in3[i].a & 0x7fff);
                kc.ld = (frac16)(in3[i].b & 0x7fff);
                kc.lq = (frac16)(in3[i].c & 0x7fff);
                kc.nskip = (int16_t)(err[i] & 3);
                kc.sh = (int16_t)((err[i] >> 2) & 3);
                kc.cnt = kc.done = kc.psi = 0;
                kc.sd = kc.sq = kc.sw = 0;
                ka = kc;
            }
            const mc_dq_t *v = (const mc_dq_t *)&in3[i], *c = (const mc_dq_t *)&in3[(i + 7) & (N - 1)].b;
            frac16 w = err[(i + 3) & (N - 1)];
            cmp16(mc_keid(&kc, v, c, w), ASM(mc_keid)(&ka, v, c, w));
            cmp16(kc.cnt, ka.cnt);
            cmp16((frac16)kc.sd, (frac16)ka.sd);
            cmp16((frac16)(kc.sq >> 16), (frac16)(ka.sq >> 16));
            cmp16((frac16)kc.sq, (frac16)ka.sq);
            cmp16((frac16)kc.sw, (frac16)ka.sw);
        }
        cmp16(runs > 8, 1);
        mc_keid_t tc = {3277, 6554, 6554, 0, 14, 0, 0, 0, 0, 0, 0}, ta = tc;
        mc_dq_t tv = {1000, 19000}, ti = {-3000, 9000};
        TIME(sink = mc_keid(&tc, &tv, &ti, 19661), cc);
        TIME(sink = ASM(mc_keid)(&ta, &tv, &ti, 19661), ca);
    }
    row("keid", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        static frac16 tbc[9], tba[9];
        mc_dtid_t dc = {13107, 3276, 3277, 16384, 1, 1, 9, 0, 0, 0, 6554, 0, -13107, 0, 0, 0, tbc}, da = dc;
        da.tab = tba;
        int16_t runs = 0;
        for (int16_t i = 0; i < N; i++) {
            if (dc.done && da.done) {
                cmp16(dc.vdt, da.vdt);
                for (int16_t p = 0; p < dc.np; p++)
                    cmp16(tbc[p], tba[p]);
                runs++;
                dc.imax = (frac16)(in3[i].a & 0x3fff);
                dc.step = (frac16)((in3[i].b & 0x3fff) >> 2);
                dc.ki = (frac16)(in3[i].c & 0x7fff);
                dc.vmax = (frac16)(err[i] & 0x7fff);
                dc.nskip = (int16_t)(in3[(i + 1) & (N - 1)].a & 3);
                dc.sh = (int16_t)(in3[(i + 1) & (N - 1)].b & 1);
                dc.np = (int16_t)(2 + (in3[(i + 1) & (N - 1)].c & 7));
                dc.rs = (frac16)(err[(i + 1) & (N - 1)] & 0x7fff);
                dc.p = dc.cnt = dc.done = 0;
                dc.ir = (frac16)-dc.imax;
                dc.v = dc.sv = 0;
                da = dc;
                da.tab = tba;
            }
            cmp16(mc_dtid(&dc, in3[i].b), ASM(mc_dtid)(&da, in3[i].b));
            cmp16(dc.p, da.p);
            cmp16(dc.ir, da.ir);
            cmp16((frac16)(dc.v >> 16), (frac16)(da.v >> 16));
            cmp16((frac16)dc.sv, (frac16)da.sv);
        }
        cmp16(runs > 3, 1);
        static frac16 ttc[4], tta[4];
        mc_dtid_t tc = {13107, 3276, 3277, 16384, 0, 14, 4, 0, 0, 0, 6554, 0, -13107, 0, 0, 0, ttc}, ta = tc;
        ta.tab = tta;
        TIME(sink = mc_dtid(&tc, in3[i_].b), cc);
        TIME(sink = ASM(mc_dtid)(&ta, in3[i_].b), ca);
    }
    row("dtid", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_i2t_t pc = {0, 3277, 9000, 6000, 0}, pa = pc;
        mc_i2t_t qc = {0, 32767, 32767, 30000, 0}, qa = qc;
        for (int16_t i = 0; i < N * 2; i++) {
            frac16 x = (i & 128) ? err[i & (N - 1)] : in3[i & (N - 1)].a / 4;
            cmp16(mc_i2t(&pc, x), ASM(mc_i2t)(&pa, x));
            frac16 y = (i & 32) ? (frac16)-32768 : in3[i & (N - 1)].b;
            cmp16(mc_i2t(&qc, y), ASM(mc_i2t)(&qa, y));
            if (pc.t != pa.t || qc.t != qa.t)
                bad++;
            h16((frac16)(pc.t >> 16));
        }
        TIME(sink = mc_i2t(&pc, err[i_]), cc);
        TIME(sink = ASM(mc_i2t)(&pa, err[i_]), ca);
    }
    row("i2t", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_tj_t jc = {8000, 6000, 10000, 8192, {3277, 6554, 9830, 13107}, {6554, 655, 66, 11}, 0, 0, {0, 0, 0, 0}},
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
            cmp16(mc_tj(&jc, x), ASM(mc_tj)(&ja, x));
            cmp16(jc.p, ja.p);
            for (int16_t j = 0; j < 4; j++) {
                cmp16((int16_t)jc.t[j], (int16_t)ja.t[j]);
                cmp16((int16_t)(jc.t[j] >> 16), (int16_t)(ja.t[j] >> 16));
            }
        }
        TIME(sink = mc_tj(&jc, err[i_]), cc);
        TIME(sink = ASM(mc_tj)(&ja, err[i_]), ca);
    }
    row("tj", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_brake_t kc = {27853, 26870, 16384, 4, 31130, 30, 2621, 1638, 0, 0, 0, 0, 0}, ka = kc;
        for (int16_t i = 0; i < N; i++) {
            frac16 v = (i & 1) ? err[i] : (frac16)(26870 + (in3[i].a >> 4));
            if ((i & 31) == 11)
                v = (i & 32) ? 32767 : (frac16)-32768;
            cmp16(mc_brake(&kc, v), ASM(mc_brake)(&ka, v));
            cmp16(kc.on, ka.on);
            cmp16(kc.hot, ka.hot);
            cmp16((int16_t)kc.heat, (int16_t)ka.heat);
            cmp16((int16_t)(kc.heat >> 16), (int16_t)(ka.heat >> 16));
            if ((i & 15) == 15) {
                kc.von = ka.von = in3[i].a;
                kc.voff = ka.voff = in3[i].b;
                kc.kp = ka.kp = in3[i].c;
                kc.sh = ka.sh = err[i] & 7;
                kc.dmax = ka.dmax = in3[i].a & 0x7fff;
                kc.kth = ka.kth = (i & 64) ? (frac16)-32768 : in3[i].b;
                kc.thmax = ka.thmax = in3[i].c >> 2;
                kc.thcool = ka.thcool = err[i] >> 2;
            }
        }
        TIME(sink = mc_brake(&kc, in3[i_].a), cc);
        TIME(sink = ASM(mc_brake)(&ka, in3[i_].a), ca);
    }
    row("brake", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_prechg_t pc = {16384, 64, 8192, 12, 5, 0, 0, 0}, pa = pc;
        for (int16_t i = 0; i < N; i++) {
            frac16 v = (i & 1) ? in3[i].a : (frac16)(pc.vlast + (err[i] >> 6));
            cmp16(mc_prechg(&pc, v), ASM(mc_prechg)(&pa, v));
            cmp16(pc.st, pa.st);
            cmp16(pc.cnt, pa.cnt);
            cmp16(pc.vlast, pa.vlast);
            if ((i & 15) == 15) {
                pc.vok = pa.vok = in3[i].b;
                pc.dvmin = pa.dvmin = in3[i].c >> 4;
                pc.vmin = pa.vmin = err[i];
                pc.tmax = pa.tmax = in3[i].a & 31;
                pc.tset = pa.tset = in3[i].b & 7;
                pc.st = pa.st = (in3[i].c >> 3) & 3;
                if ((i & 127) == 127)
                    pc.cnt = pa.cnt = 32767;
            }
        }
        TIME(sink = mc_prechg(&pc, in3[i_].a), cc);
        TIME(sink = ASM(mc_prechg)(&pa, in3[i_].a), ca);
    }
    row("prechg", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_jid_t jc = {0, 3277, 16, 3, 0, 0, 0, 0, 0, 0, 0, 0}, ja = jc;
        for (int16_t i = 0; i < N; i++) {
            frac16 w = err[i];
            if ((i & 127) == 0) {
                jc.tb = ja.tb = in3[i].a;
                jc.tq = ja.tq = in3[i].b & 0x7fff;
                jc.n = ja.n = 1 + (in3[i].c & 31);
                jc.sh = ja.sh = (i >> 7) & 15;
                jc.k = ja.k = 0;
            }
            if ((i & 63) == 33)
                w = (i & 64) ? 32767 : (frac16)-32768;
            cmp16(mc_jid(&jc, w), ASM(mc_jid)(&ja, w));
            cmp16(jc.k, ja.k);
            cmp16(jc.ph, ja.ph);
            cmp16((int16_t)jc.s0, (int16_t)ja.s0);
            cmp16((int16_t)(jc.s0 >> 16), (int16_t)(ja.s0 >> 16));
            cmp16((int16_t)jc.s1, (int16_t)ja.s1);
            cmp16((int16_t)(jc.s1 >> 16), (int16_t)(ja.s1 >> 16));
            cmp16(jc.da, ja.da);
            cmp16(jc.jest, ja.jest);
            cmp16(jc.cnt, ja.cnt);
        }
        TIME(sink = mc_jid(&jc, err[i_]), cc);
        TIME(sink = ASM(mc_jid)(&ja, err[i_]), ca);
    }
    row("jid", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_speed_t sc = {0, 0, 4, 2}, sa = sc, gc = {0, 0, 0, 4}, ga = gc, hc = {0, 0, 15, 0}, ha = hc;
        for (int16_t i = 0; i < N; i++) {
            cmp16(mc_speed(&sc, err[i]), ASM(mc_speed)(&sa, err[i]));
            frac16 t = i & 1 ? (frac16)-32768 : 32767;
            cmp16(mc_speed(&gc, t), ASM(mc_speed)(&ga, t));
            cmp16(mc_speed(&hc, in2[i].alpha), ASM(mc_speed)(&ha, in2[i].alpha));
            if (sc.acc != sa.acc || gc.acc != ga.acc || hc.acc != ha.acc)
                bad++;
        }
        TIME(sink = mc_speed(&sc, err[i_]), cc);
        TIME(sink = ASM(mc_speed)(&sa, err[i_]), ca);
    }
    row("speed (sh 4)", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_fw_t fc = {{6554, 655, 0, 0, -16384, 0, 0}, 27853}, fa = fc;
        mc_fw_t gc = {{32767, 32767, 3, 32767, -32768, 0, 0}, -32768}, ga = gc;
        for (int16_t i = 0; i < N; i++) {
            mc_dq_t u = {in2[i].alpha, in2[i].beta};
            if (i & 16)
                u.d = u.q = (frac16)-32768;
            cmp16(mc_fw(&fc, &u), ASM(mc_fw)(&fa, &u));
            cmp16(mc_fw(&gc, &u), ASM(mc_fw)(&ga, &u));
            if (fc.pi.integ != fa.pi.integ || gc.pi.integ != ga.pi.integ)
                bad++;
        }
        TIME(sink = mc_fw(&fc, (const mc_dq_t *)&in2[i_]), cc);
        TIME(sink = ASM(mc_fw)(&fa, (const mc_dq_t *)&in2[i_]), ca);
    }
    row("fw", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            frac16 vr = i & 4 ? (frac16)(in3[i].c & 0xff) : in3[i].c;
            if (i == 5)
                vr = (frac16)-32768;
            cmp16(mc_pfc_iref(in3[i].a, in3[i].b, vr), ASM(mc_pfc_iref)(in3[i].a, in3[i].b, vr));
            cmp16(mc_pfc_iref((frac16)-32768, err[i], vr), ASM(mc_pfc_iref)((frac16)-32768, err[i], vr));
        }
        TIME(sink = mc_pfc_iref(in3[i_].a, in3[i_].b, 20000), cc);
        TIME(sink = ASM(mc_pfc_iref)(in3[i_].a, in3[i_].b, 20000), ca);
    }
    row("pfc_iref", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_pffd_t lc = {32767, 16384, 0, 31130, 0, 0}, la = lc;
        for (int16_t i = 0; i < N; i++) {
            frac16 vac = in3[i].a, vb = (i & 1) ? in3[i].b : (frac16)(in3[i].b & 0x7fff);
            frac16 ir = (i & 2) ? in3[i].c : (frac16)(lc.iprev + (in3[i].c >> 6));
            if ((i & 63) == 9)
                vac = -32768, ir = 32767, lc.iprev = la.iprev = -32768;
            lc.dpi = la.dpi = (i & 4) ? err[i] : err[i] >> 4;
            cmp16(mc_pffd(&lc, vac, vb, ir), ASM(mc_pffd)(&la, vac, vb, ir));
            cmp16(lc.iprev, la.iprev);
            if ((i & 15) == 15) {
                lc.kff = la.kff = in3[i].a;
                lc.kl = la.kl = in3[i].b;
                lc.dmin = la.dmin = (i & 16) ? -32768 : err[i] >> 2;
                lc.dmax = la.dmax = (i & 32) ? 32767 : in3[i].c;
            }
        }
        lc.dmin = la.dmin = 0, lc.dmax = la.dmax = 31130;
        TIME(sink = mc_pffd(&lc, in3[i_].a, 26214, in3[i_].c), cc);
        TIME(sink = ASM(mc_pffd)(&la, in3[i_].a, 26214, in3[i_].c), ca);
    }
    row("pffd", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_pfccap_t pc = {0, 0, 0}, pa;
        for (int16_t i = 0; i < N; i++) {
            pc.kc = rnd() & 0x7fff; pc.sh = rnd() & 15;
            frac16 vac = rnd(), ir = rnd();
            pc.vprev = (i & 1) ? (frac16)(vac + (rnd() >> 6)) : rnd();
            if (i & 2)
                ir &= 0x7fff;
            if ((i & 63) == 9)
                vac = 32767, pc.vprev = (frac16)-32768, pc.kc = 32767, pc.sh = 0;
            pa = pc;
            cmp16(mc_pfccap(&pc, vac, ir), ASM(mc_pfccap)(&pa, vac, ir));
            cmp16(pc.vprev, pa.vprev);
        }
        pc.kc = pa.kc = 26050, pc.sh = pa.sh = 14;
        TIME(sink = mc_pfccap(&pc, in3[i_].a, 1000), cc);
        TIME(sink = ASM(mc_pfccap)(&pa, in3[i_].a, 1000), ca);
    }
    row("pfccap", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            mc_pfcmcm_t c = {(frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 15)};
            frac16 vo = (frac16)((rnd() & 0x7fff) | 1), vin = (frac16)(rnd() & 0x7fff), ic = rnd();
            if (i & 1)
                vin = (frac16)(vin % vo);
            if (i & 2)
                c.sh = 0;
            if ((i & 63) == 9)
                vin = 0;
            cmp16(mc_pfcmcm(&c, vin, vo, ic), ASM(mc_pfcmcm)(&c, vin, vo, ic));
        }
        mc_pfcmcm_t c = {16384, 0};
        TIME(sink = mc_pfcmcm(&c, 20000, 26214, 600), cc);
        TIME(sink = ASM(mc_pfcmcm)(&c, 20000, 26214, 600), ca);
    }
    row("pfcmcm", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            mc_crm_t cc1 = {(int16_t)(rnd() & 0x7fff), (int16_t)(rnd() & ((i & 1) ? 0x7fff : 0x3ff)), 0, 0, 0}, ca1;
            int16_t a = rnd() & 0x7fff, b = rnd() & 0x7fff;
            cc1.tmin = a < b ? a : b, cc1.tmax = a < b ? b : a;
            frac16 vin = (frac16)(rnd() & 0x7fff), vo = rnd();
            if (i & 2)
                cc1.ton >>= 6;
            if ((i & 63) == 9)
                vo = vin;
            ca1 = cc1;
            cmp16(mc_crm(&cc1, vin, vo), ASM(mc_crm)(&ca1, vin, vo));
            cmp16(cc1.toff, ca1.toff);
        }
        mc_crm_t c1 = {2000, 100, 400, 16000, 0}, c2 = c1;
        TIME(sink = mc_crm(&c1, 18000, 26214), cc);
        TIME(sink = ASM(mc_crm)(&c2, 18000, 26214), ca);
    }
    row("crm", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            mc_fsbb_t cc1 = {(frac16)(rnd() & 0x7fff), (frac16)(rnd() & ((i & 1) ? 0x7fff : 0xfff)), 0}, ca1;
            frac16 vin = rnd(), vo = rnd();
            if (i & 2)
                vin &= 0x7fff;
            if ((i & 63) == 5)
                vo = vin;
            ca1 = cc1;
            cmp16(mc_fsbb(&cc1, vin, vo), ASM(mc_fsbb)(&ca1, vin, vo));
            cmp16(cc1.dboost, ca1.dboost);
        }
        mc_fsbb_t c1 = {29491, 1638, 0}, c2 = c1;
        TIME(sink = mc_fsbb(&c1, 20000, 26214), cc);
        TIME(sink = ASM(mc_fsbb)(&c2, 20000, 26214), ca);
    }
    row("fsbb", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            mc_fcbal_t cc1 = {(frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 15), (frac16)(rnd() & 0x7fff), rnd(), 0}, ca1;
            frac16 d = rnd(), vfc = rnd(), vo = rnd();
            if (i & 1)
                d &= 0x7fff, vfc &= 0x7fff, vo &= 0x7fff;
            ca1 = cc1;
            cmp16(mc_fcbal(&cc1, d, vfc, vo), ASM(mc_fcbal)(&ca1, d, vfc, vo));
            cmp16(cc1.db, ca1.db);
        }
        mc_fcbal_t c1 = {16384, 15, 3277, 1000, 0}, c2 = c1;
        TIME(sink = mc_fcbal(&c1, 13107, 9000, 32767), cc);
        TIME(sink = ASM(mc_fcbal)(&c2, 13107, 9000, 32767), ca);
    }
    row("fcbal", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            mc_clllc_t cc1, ca1;
            for (int16_t j = 0; j < 2; j++)
                cc1.d[j].pmin = rnd(), cc1.d[j].kf = rnd(), cc1.d[j].ups = rnd(), cc1.d[j].kps = rnd(), cc1.d[j].psmax = rnd();
            cc1.per = cc1.ps = cc1.act = 0;
            ca1 = cc1;
            frac16 u = rnd(), dir = rnd();
            cmp16(mc_clllc(&cc1, u, dir), ASM(mc_clllc)(&ca1, u, dir));
            cmp16(cc1.ps, ca1.ps);
            cmp16(cc1.act, ca1.act);
        }
        mc_clllc_t c1 = {{{500, 1000, 3277, 300, 240}, {500, 1000, 3277, 300, 240}}, 0, 0, 0}, c2 = c1;
        TIME(sink = mc_clllc(&c1, 1000, -1), cc);
        TIME(sink = ASM(mc_clllc)(&c2, 1000, -1), ca);
    }
    row("clllc", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            mc_dtcv_t cc1 = {(frac16)(rnd() & ((i & 1) ? 0x7fff : 0x3ff)), (frac16)(rnd() & ((i & 2) ? 0x7fff : 0x3ff)),
                             (int16_t)(rnd() & 1), (int16_t)((rnd() & 0x7fff) % 3 - 1), (int16_t)(rnd() & 7), 0}, ca1;
            mc_2ph_t p = {rnd(), rnd()};
            frac16 ef = rnd(), et = rnd();
            if (i & 4)
                ef >>= 6, et >>= 6;
            ca1 = cc1;
            cmp16(mc_dtcv(&cc1, &p, ef, et), ASM(mc_dtcv)(&ca1, &p, ef, et));
            cmp16(cc1.sf, ca1.sf);
            cmp16(cc1.st, ca1.st);
            cmp16(cc1.sv, ca1.sv);
            cmp16(cc1.sector, ca1.sector);
        }
        mc_dtcv_t c1 = {164, 164, 1, 0, 2, 0}, c2 = c1;
        mc_2ph_t p = {-9000, 12000};
        TIME(sink = mc_dtcv(&c1, &p, 30, 200), cc);
        TIME(sink = ASM(mc_dtcv)(&c2, &p, 30, 200), ca);
    }
    row("dtcv", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            mc_rzpwm_t cc1 = {(uint16_t)rnd(), (frac16)(rnd() & 0x7fff), 0}, ca1 = cc1;
            mc_3ph_t dc = {(frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff)}, da = dc;
            cmp16(mc_rzpwm(&cc1, &dc), ASM(mc_rzpwm)(&ca1, &da));
            cmp16(dc.a, da.a);
            cmp16(dc.b, da.b);
            cmp16(dc.c, da.c);
            cmp16((int16_t)cc1.x, (int16_t)ca1.x);
            cmp16(cc1.q, ca1.q);
        }
        mc_rzpwm_t c1 = {1, 32767, 0}, c2 = c1;
        mc_3ph_t d1 = {20000, 12000, 15000}, d2 = d1;
        TIME(sink = mc_rzpwm(&c1, &d1), cc);
        TIME(sink = ASM(mc_rzpwm)(&c2, &d2), ca);
    }
    row("rzpwm", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            mc_srm_t cc1 = {rnd(), rnd(), (frac16)(rnd() & ((i & 1) ? 0x7fff : 0x3ff)), (int16_t)(rnd() & 7)}, ca1;
            mc_3ph_t ip = {rnd(), rnd(), rnd()};
            frac16 th = rnd(), ir = rnd();
            if (i & 2)
                ip.a = (frac16)(ir + (rnd() & 0x7ff) - 1024), ip.b = (frac16)(ir + (rnd() & 0x7ff) - 1024),
                ip.c = (frac16)(ir + (rnd() & 0x7ff) - 1024);
            ca1 = cc1;
            cmp16(mc_srm(&cc1, &ip, th, ir), ASM(mc_srm)(&ca1, &ip, th, ir));
            cmp16(cc1.g, ca1.g);
        }
        mc_srm_t c1 = {-3277, 24576, 655, 1}, c2 = c1;
        mc_3ph_t ip = {16000, 300, 9000};
        TIME(sink = mc_srm(&c1, &ip, 5000, 16384), cc);
        TIME(sink = ASM(mc_srm)(&c2, &ip, 5000, 16384), ca);
    }
    row("srm", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 8; r++) {
            mc_ustep_t cc1 = {(uint16_t)rnd(), (int16_t)((rnd() & 0x7fff) % 15), (frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff),
                              (int16_t)(rnd() & 0x7fff), (int16_t)(rnd() & 63), 0, 0, {0, 0}}, ca1 = cc1;
            for (int16_t n = 0; n < N; n++) {
                int16_t st = (n & 4) ? rnd() : (rnd() & 7) == 0 ? (int16_t)((rnd() & 3) - 1) : 0;
                cmp16(mc_ustep(&cc1, st), ASM(mc_ustep)(&ca1, st));
                cmp16(cc1.ib, ca1.ib);
                cmp16((int16_t)cc1.pos, (int16_t)ca1.pos);
                cmp16(cc1.idle, ca1.idle);
            }
        }
        mc_ustep_t c1 = {1000, 4, 26214, 13107, 0, 100, 0, 0, {0, 0}}, c2 = c1;
        TIME(sink = mc_ustep(&c1, 1), cc);
        TIME(sink = ASM(mc_ustep)(&c2, 1), ca);
    }
    row("ustep", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_ttpfc_t tc = {1000, 300, 0, 0}, ta = tc;
        mc_ttpfc_t uc = {32767, 32767, 1, -5}, ua = uc;
        for (int16_t i = 0; i < N * 4; i++) {
            frac16 v = (i & 64) ? (frac16)(err[i & (N - 1)] >> 4) : in3[i & (N - 1)].a;
            frac16 d = in3[i & (N - 1)].b;
            cmp16(mc_ttpfc(&tc, v, d), ASM(mc_ttpfc)(&ta, v, d));
            cmp16(mc_ttpfc(&uc, err[i & (N - 1)], d), ASM(mc_ttpfc)(&ua, err[i & (N - 1)], d));
            if (tc.pol != ta.pol || tc.lim != ta.lim || uc.pol != ua.pol || uc.lim != ua.lim)
                bad++;
            if ((i & 255) == 0)
                uc.vth = ua.vth = in3[i & (N - 1)].c & 0x7fff;
        }
        TIME(sink = mc_ttpfc(&tc, 20000, err[i_]), cc);
        TIME(sink = ASM(mc_ttpfc)(&ta, 20000, err[i_]), ca);
    }
    row("ttpfc", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_droop_t dc = {0, 0, 16384, 29491, 3277, 6554, 4, 0, 0}, da = dc;
        mc_droop_t gc = {0, 0, -32768, 32767, 32767, -32768, 0, 0, 0}, ga = gc;
        for (int16_t i = 0; i < N; i++) {
            mc_droop(&dc, in3[i].a, in3[i].b);
            ASM(mc_droop)(&da, in3[i].a, in3[i].b);
            gc.sh = ga.sh = i & 15;
            mc_droop(&gc, err[i], i & 2 ? (frac16)-32768 : 32767);
            ASM(mc_droop)(&ga, err[i], i & 2 ? (frac16)-32768 : 32767);
            cmp16(dc.f, da.f);
            cmp16(dc.v, da.v);
            cmp16(gc.f, ga.f);
            cmp16(gc.v, ga.v);
            if (dc.pf != da.pf || gc.qf != ga.qf)
                bad++;
        }
        TIME(mc_droop(&dc, in3[i_].a, in3[i_].b), cc);
        TIME(ASM(mc_droop)(&da, in3[i_].a, in3[i_].b), ca);
    }
    row("droop (sh 4)", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_lclad_t lc = {20767, 2048, 1, 0, 0}, la = lc;
        for (int16_t i = 0; i < N; i++) {
            frac16 ur = in3[i].a, vc = (i & 1) ? in3[i].b : (frac16)(lc.vprev + (in3[i].b >> 5));
            cmp16(mc_lclad(&lc, ur, vc), ASM(mc_lclad)(&la, ur, vc));
            cmp16((frac16)(lc.icf >> 16), (frac16)(la.icf >> 16));
            cmp16((frac16)lc.icf, (frac16)la.icf);
            if ((i & 15) == 15) {
                lc.kc = la.kc = (i & 16) ? in3[i].c : in3[i].c >> 4;
                lc.kd = la.kd = (i & 32) ? err[i] : err[i] >> 4;
                lc.sh = la.sh = err[i] & 15;
                lc.icf = la.icf = (frac32)((uint32_t)(uint16_t)err[i] << 16 | (uint16_t)in3[i].c);
            }
        }
        lc.sh = la.sh = 1;
        TIME(sink = mc_lclad(&lc, in3[i_].a, in3[i_].b), cc);
        TIME(sink = ASM(mc_lclad)(&la, in3[i_].a, in3[i_].b), ca);
    }
    row("lclad", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_cccv_t cc1 = {{9830, 655, 0, 31130, 0, 0, 0}, {9830, 655, 0, 31130, 0, 0, 0}}, ca1 = cc1;
        mc_cccv_t cc2 = {{32767, 32767, 3, 32767, -32768, 0, 0}, {16384, 32767, 2, 20000, -20000, 0, 0}}, ca2 = cc2;
        for (int16_t i = 0; i < N; i++) {
            cmp16(mc_cccv(&cc1, in2[i].alpha, in2[i].beta), ASM(mc_cccv)(&ca1, in2[i].alpha, in2[i].beta));
            cmp16(mc_cccv(&cc2, err[i], in3[i].c), ASM(mc_cccv)(&ca2, err[i], in3[i].c));
            if (cc1.piv.integ != ca1.piv.integ || cc1.pii.integ != ca1.pii.integ ||
                cc2.piv.integ != ca2.piv.integ || cc2.pii.integ != ca2.pii.integ)
                bad++;
        }
        TIME(sink = mc_cccv(&cc1, in2[i_].alpha, in2[i_].beta), cc);
        TIME(sink = ASM(mc_cccv)(&ca1, in2[i_].alpha, in2[i_].beta), ca);
    }
    row("cccv", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        static frac16 ocv[17];
        for (int16_t j = 0; j < 17; j++)
            ocv[j] = (frac16)(j == 16 ? 32767 : j * 2048);
        mc_soc_t lc = {2, 328, 3, 0, 64, 4, ocv, 1288490189L}, la = lc;
        for (int16_t i = 0; i < N; i++) {
            frac16 x = (i & 1) ? in3[i].a : in3[i].a >> 10, v = in3[i].b;
            if ((i & 63) == 3)
                x = -32768;
            cmp16(mc_soc(&lc, x, v), ASM(mc_soc)(&la, x, v));
            cmp16((frac16)lc.soc, (frac16)la.soc);
            cmp16(lc.cnt, la.cnt);
            if ((i & 15) == 15) {
                lc.k = la.k = (i & 16) ? err[i] : err[i] >> 8;
                lc.irest = la.irest = in3[i].c & 0x7fff;
                lc.nrest = la.nrest = err[i] & 7;
                lc.kocv = la.kocv = (i & 32) ? in3[i].c : in3[i].c >> 4;
                lc.soc = la.soc = (frac32)((uint32_t)(in3[i].a & 0x7fff) << 16 | (uint16_t)err[i]);
            }
        }
        TIME(sink = mc_soc(&lc, 0, in3[i_].b), cc);
        TIME(sink = ASM(mc_soc)(&la, 0, in3[i_].b), ca);
    }
    row("soc (rest)", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++)
            cmp16(mc_dab_phase(err[i]), ASM(mc_dab_phase)(err[i]));
        const frac16 edge[] = {0, 1, -1, 32767, -32767, -32768, 16384, -16384};
        for (int16_t i = 0; i < 8; i++)
            cmp16(mc_dab_phase(edge[i]), ASM(mc_dab_phase)(edge[i]));
        TIME(sink = mc_dab_phase(err[i_]), cc);
        TIME(sink = ASM(mc_dab_phase)(err[i_]), ca);
    }
    row("dab_phase", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            frac16 m = (frac16)(rnd() & 0x7fff), p = rnd(), dc, da;
            if (m == 0)
                m = 1;
            if (i & 1)
                p >>= 3;
            if ((i & 63) == 9)
                p = (frac16)-32768, m = 1;
            if ((i & 63) == 10)
                p = 0, m = 32767;
            cmp16(mc_dabeps(&dc, p, m), ASM(mc_dabeps)(&da, p, m));
            cmp16(dc, da);
        }
        frac16 dc, da;
        TIME(sink = mc_dabeps(&dc, 16384, 16384), cc);
        TIME(sink = ASM(mc_dabeps)(&da, 16384, 16384), ca);
    }
    row("dabeps", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_llc_t lc = {1500, 20000, -3000, 4000, 0, 0}, la = lc;
        for (int16_t i = 0; i < N; i++) {
            frac16 u = err[i] >> (i & 7);
            cmp16(mc_llc(&lc, u), ASM(mc_llc)(&la, u));
            cmp16(lc.period, la.period);
            if ((i & 63) == 63) {
                lc.pmin = la.pmin = in3[i].a & 0x3fff;
                lc.pspan = la.pspan = in3[i].b & 0x3fff;
                lc.uoff = la.uoff = in3[i].c >> 2;
                lc.uon = la.uon = lc.uoff + (err[i] & 0x1fff);
            }
        }
        cmp16(mc_llc(&lc, (frac16)-32768), ASM(mc_llc)(&la, (frac16)-32768));
        cmp16(mc_llc(&lc, 32767), ASM(mc_llc)(&la, 32767));
        cmp16(lc.period, la.period);
        TIME(sink = mc_llc(&lc, err[i_]), cc);
        TIME(sink = ASM(mc_llc)(&la, err[i_]), ca);
    }
    row("llc", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_srllc_t lc = {4, 2, 40, 50, 30, 3277, 1638, 0, 0}, la = lc;
        for (int16_t i = 0; i < N; i++) {
            uint16_t per = (i & 1) ? (uint16_t)in3[i].a : 2000 + (in3[i].a & 255);
            int16_t tbd = (i & 2) ? err[i] : err[i] >> 8;
            frac16 x = (i & 4) ? in3[i].b : in3[i].b >> 2;
            cmp16(mc_srllc(&lc, per, tbd, x), ASM(mc_srllc)(&la, per, tbd, x));
            cmp16(lc.en, la.en);
            cmp16(lc.ton, la.ton);
            if ((i & 15) == 15) {
                lc.tgt = la.tgt = in3[i].c & 63;
                lc.kup = la.kup = (i & 16) ? in3[i].c & 0x7fff : in3[i].c & 15;
                lc.kdn = la.kdn = err[i] & 0x7fff;
                lc.tmin = la.tmin = (i & 32) ? in3[i].a : in3[i].a & 255;
                lc.tdead = la.tdead = (i & 64) ? in3[i].b & 0x7fff : in3[i].b & 63;
                lc.ton = la.ton = err[i];
            }
        }
        TIME(sink = mc_srllc(&lc, 2000, err[i_], in3[i_].b), cc);
        TIME(sink = ASM(mc_srllc)(&la, 2000, err[i_], in3[i_].b), ca);
    }
    row("srllc", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_psfb_t pc = {200, 1800, 120, -60, 400, -300, 1500, 3000, 0, 0, 0, 0}, pa = pc;
        for (int16_t i = 0; i < N; i++) {
            frac16 u = err[i], il = in3[i].a >> (i & 3);
            if ((i & 63) == 9)
                u = il = (i & 64) ? 32767 : (frac16)-32768;
            cmp16(mc_psfb(&pc, u, il), ASM(mc_psfb)(&pa, u, il));
            cmp16(pc.dta, pa.dta);
            cmp16(pc.dtb, pa.dtb);
            cmp16(pc.sren, pa.sren);
            if ((i & 63) == 63) {
                pc.phmin = pa.phmin = in3[i].a & 0x3fff;
                pc.phspan = pa.phspan = in3[i].b & 0x3fff;
                pc.dal = pa.dal = in3[i].c >> 2;
                pc.das = pa.das = err[i] >> 2;
                pc.dbl = pa.dbl = in3[i].b >> 2;
                pc.dbs = pa.dbs = in3[i].a >> 2;
                pc.sroff = pa.sroff = in3[i].c & 0x3fff;
                pc.sron = pa.sron = pc.sroff + (err[i] & 0x1fff);
            }
        }
        TIME(sink = mc_psfb(&pc, err[i_], in3[i_].a), cc);
        TIME(sink = ASM(mc_psfb)(&pa, err[i_], in3[i_].a), ca);
    }
    row("psfb", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_dither_t dc = {1000, 40, 20, 3000, 0, 0xACE1, 0, 0}, da = dc;
        for (int16_t i = 0; i < N; i++) {
            cmp16(mc_dither(&dc, err[i]), ASM(mc_dither)(&da, err[i]));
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
        TIME(sink = mc_dither(&dc, err[i_]), cc);
        TIME(sink = ASM(mc_dither)(&da, err[i_]), ca);
    }
    row("dither", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_pcmc_t pc = {1966, 4588, 16384, 0, 31130, 0, 0, 0}, pa = pc;
        for (int16_t i = 0; i < N; i++) {
            frac16 iref = err[i], i0 = in3[i].a;
            if ((i & 7) == 3)
                i0 = (frac16)(iref - (in3[i].b & 0xff));
            cmp16(mc_pcmc(&pc, iref, i0), ASM(mc_pcmc)(&pa, iref, i0));
            cmp16(pc.ipk, pa.ipk);
            cmp16(pc.inext, pa.inext);
            if ((i & 15) == 15) {
                pc.m1 = pa.m1 = (i & 64) ? 0 : in3[i].a & 0x7fff;
                pc.m2 = pa.m2 = in3[i].b & 0x7fff;
                pc.ka = pa.ka = in3[i].c & 0x7fff;
                pc.dmin = pa.dmin = err[i] & 0x1fff;
                pc.dmax = pa.dmax = pc.dmin + (in3[i].c & 0x5fff);
            }
        }
        TIME(sink = mc_pcmc(&pc, err[i_], in3[i_].a), cc);
        TIME(sink = ASM(mc_pcmc)(&pa, err[i_], in3[i_].a), ca);
    }
    row("pcmc", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_burst_t uc = {3277, 4260, 6554, 3, 5, 1, 0, 0, 0}, ua = uc;
        for (int16_t i = 0; i < N; i++) {
            frac16 u = (i & 1) ? err[i] : (frac16)(in3[i].a >> 2);
            cmp16(mc_burst(&uc, u), ASM(mc_burst)(&ua, u));
            cmp16(uc.en, ua.en);
            cmp16(uc.cnt, ua.cnt);
            cmp16(uc.nb, ua.nb);
            if ((i & 15) == 15) {
                uc.uoff = ua.uoff = in3[i].a;
                uc.uon = ua.uon = in3[i].b;
                uc.umin = ua.umin = in3[i].c;
                uc.minon = ua.minon = err[i] & 7;
                uc.minoff = ua.minoff = in3[i].a & 7;
                if ((i & 127) == 127)
                    uc.cnt = ua.cnt = 32767;
            }
        }
        TIME(sink = mc_burst(&uc, err[i_]), cc);
        TIME(sink = ASM(mc_burst)(&ua, err[i_]), ca);
    }
    row("burst", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_qrv_t qc = {10, 60, 1, 0}, qa = qc;
        for (int16_t i = 0; i < N; i++) {
            int16_t treq = (i & 1) ? in3[i].a & 0x7fff : (int16_t)(300 + ((uint16_t)in3[i].a >> 6));
            int16_t td = (i & 2) ? in3[i].b & 0x7fff : (in3[i].b & 511), tr = (i & 4) ? in3[i].c & 0x7fff : (in3[i].c & 255);
            cmp16(mc_qrv(&qc, treq, td, tr), ASM(mc_qrv)(&qa, treq, td, tr));
            cmp16(qc.n, qa.n);
            if ((i & 15) == 15) {
                qc.nmax = qa.nmax = 1 + (err[i] & 15) % 15;
                qc.h = qa.h = in3[i].a & 255;
                qc.n = qa.n = (in3[i].b & 31) - 8;
            }
        }
        TIME(sink = mc_qrv(&qc, 900, 300, 100), cc);
        TIME(sink = ASM(mc_qrv)(&qa, 900, 300, 100), ca);
    }
    row("qrv", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_psr_t pc = {rnd(), (int16_t)(rnd() & 15), (int16_t)((r & 7) == 3 ? 32765 : 0), rnd(), 0, (int16_t)((r & 15) == 5)}, pa = pc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 v = (r & 1) ? rnd() : (frac16)(pc.vp - (rnd() & 0x3ff));
                cmp16(mc_psr(&pc, v), ASM(mc_psr)(&pa, v));
                cmp16(pc.k, pa.k);
                cmp16(pc.vp, pa.vp);
                cmp16(pc.vknee, pa.vknee);
                cmp16(pc.done, pa.done);
            }
        }
        mc_psr_t p1 = {328, 4, 10, 17000, 0, 0}, p2 = p1;
        TIME(sink = mc_psr(&p1, 16990), cc);
        TIME(sink = ASM(mc_psr)(&p2, 16990), ca);
    }
    row("psr", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            int16_t pmin = (int16_t)(rnd() & 0x3fff), don = (int16_t)(rnd() & 0x7fff), doff = (int16_t)(don - (rnd() & 0xfff));
            if (doff < 0)
                doff = 0;
            mc_pwmin_t pc = {pmin, (int16_t)(pmin + (rnd() & 0x3fff)), don, doff, rnd(), (frac16)(rnd() & 0x7fff),
                             (int16_t)(r & 3), (int16_t)(rnd() & 7), rnd(), 0, (int16_t)(rnd() & 1), (frac16)(rnd() & 0x7fff)},
                       pa;
            pc.miss = (int16_t)(rnd() & 7) > pc.nmiss ? pc.nmiss : (int16_t)(rnd() & 7);
            pa = pc;
            for (int16_t n = 0; n < 32; n++) {
                int16_t per = (r & 1) ? rnd() : (int16_t)(pc.pmin + (int16_t)((uint16_t)rnd() % (uint16_t)(pc.pmax - pc.pmin + 3)) - 1);
                int16_t hi = (n & 7) == 3 ? (int16_t)(per + (rnd() & 3) - 1) : (r & 2) ? rnd() : (int16_t)(((int32_t)(per > 0 ? per : 1) * (uint16_t)rnd()) >> 16);
                if ((r & 15) == 7 && (n & 3) == 0)
                    per = 0;
                cmp16(mc_pwmin(&pc, hi, per), ASM(mc_pwmin)(&pa, hi, per));
                cmp16(pc.miss, pa.miss);
                cmp16(pc.on, pa.on);
                cmp16(pc.d, pa.d);
            }
        }
        mc_pwmin_t p1 = {1000, 1600, 3932, 2621, 6554, 14247, 1, 3, 32767, 0, 1, 0}, p2 = p1;
        TIME(sink = mc_pwmin(&p1, 640, 1280), cc);
        TIME(sink = ASM(mc_pwmin)(&p2, 640, 1280), ca);
    }
    row("pwmin", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            frac16 lo = rnd(), hi = rnd();
            if (lo > hi) {
                frac16 t = lo;
                lo = hi, hi = t;
            }
            mc_qi_t qc = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), rnd(), rnd(), rnd(), (int16_t)(r & 7),
                          (frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff), rnd(), lo, hi, rnd(), rnd(), rnd()},
                    qa;
            if ((r & 3) == 1)
                qc.ki >>= 8, qc.kp >>= 6, qc.kd >>= 6, qc.ip >>= 8;
            qa = qc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 ia = (r & 2) ? rnd() : (frac16)(qc.id + (rnd() >> 6));
                if ((n & 15) == 0) {
                    int16_t ce = (int16_t)((rnd() & 255) - 128);
                    mc_qi_ce(&qc, ce, ia);
                    ASM(mc_qi_ce)(&qa, ce, ia);
                } else
                    cmp16(mc_qi(&qc, ia), ASM(mc_qi)(&qa, ia));
                cmp16(qc.id, qa.id);
                cmp16(qc.ep, qa.ep);
                cmp16(qc.op, qa.op);
                cmp16((frac16)(qc.ip >> 16), (frac16)(qa.ip >> 16));
                cmp16((frac16)qc.ip, (frac16)qa.ip);
            }
        }
        mc_qi_t q1 = {0, 16384, 655, 0, 0, 8192, 16384, 1966, 9830, 22938, 11469, 0, 22938}, q2 = q1;
        TIME(sink = mc_qi(&q1, 11000), cc);
        TIME(sink = ASM(mc_qi)(&q2, 11000), ca);
    }
    row("qi", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t n = 0; n < N; n++) {
            mc_leddim_t lc = {rnd(), rnd(), (int16_t)(rnd() & 15), rnd(), rnd(), (int16_t)(rnd() & 15), (int16_t)(n & 1)};
            if (n & 2)
                lc.bt &= 0x3fff, lc.dmin &= 0xfff, lc.kd &= 0x7fff, lc.ki &= 0x7fff;
            frac16 b = in3[n].a, dc, da;
            cmp16(mc_leddim(&lc, b, &dc), ASM(mc_leddim)(&lc, b, &da));
            cmp16(dc, da);
        }
        mc_leddim_t l1 = {9830, 27307, 2, 655, 25600, 6, 1};
        frac16 dd;
        TIME(sink = mc_leddim(&l1, 3000, &dd), cc);
        TIME(sink = ASM(mc_leddim)(&l1, 3000, &dd), ca);
    }
    row("leddim", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_brown_t bc = {rnd(), rnd(), (int16_t)(rnd() & 3), (frac16)(rnd() & 0x7fff), rnd(), (int16_t)(rnd() & 63),
                             (int16_t)(rnd() & 255), rnd(), rnd(), (int16_t)(rnd() & 1), (int16_t)(rnd() & 255),
                             (int16_t)(rnd() & 63), (int16_t)(rnd() & 1), (int16_t)(rnd() & 1)},
                       ba;
            if (r & 1)
                bc.vz &= 0xfff, bc.vlow &= 0x1fff, bc.cnt = bc.low = 0;
            if ((r & 7) == 5)
                bc.cnt = bc.low = 32766;
            ba = bc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 v = (r & 2) ? rnd() : (frac16)((rnd() >> 4) - 2048);
                cmp16(mc_brown(&bc, v), ASM(mc_brown)(&ba, v));
                cmp16(bc.pk, ba.pk);
                cmp16(bc.vpk, ba.vpk);
                cmp16(bc.sgn, ba.sgn);
                cmp16(bc.cnt, ba.cnt);
                cmp16(bc.low, ba.low);
                cmp16(bc.hc, ba.hc);
                cmp16(bc.ok, ba.ok);
            }
        }
        mc_brown_t b1 = {19661, 14746, 2, 655, 3277, 40, 800, 20000, 26000, 0, 199, 0, 1, 1}, b2 = b1;
        TIME(sink = mc_brown(&b1, 900), cc);
        TIME(sink = ASM(mc_brown)(&b2, 900), ca);
    }
    row("brown", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < N; r++) {
            mc_sync_t sc = {(frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 7), rnd(),
                            (frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 15), 0},
                      sa;
            frac16 m[6];
            for (int16_t k = 0; k < 6; k++)
                m[k] = rnd();
            if (r & 1)
                for (int16_t k = 0; k < 3; k++)
                    m[k + 3] = (frac16)(m[k] + (rnd() >> 6) - 512), sc.dv |= 0x400, sc.df |= 0x400, sc.dth |= 0x400;
            if ((r & 15) == 3)
                sc.cnt = 32767;
            sa = sc;
            cmp16(mc_sync(&sc, m), ASM(mc_sync)(&sa, m));
            cmp16(sc.cnt, sa.cnt);
            cmp16(sc.trim, sa.trim);
        }
        mc_sync_t s1 = {1638, 33, 1820, 1000, 590, 164, 10, 0}, s2 = s1;
        static frac16 sm[6] = {29491, 16384, 1200, 29400, 16390, 1000};
        TIME(sink = mc_sync(&s1, sm), cc);
        TIME(sink = ASM(mc_sync)(&s2, sm), ca);
    }
    row("sync", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < N; r++) {
            mc_posctl_t pc = {(frac32)((uint32_t)(uint16_t)rnd() << 15 | (uint16_t)rnd()), (int16_t)((uint16_t)rnd() % 17), rnd(), rnd(),
                              (int16_t)(rnd() & 7), (frac16)(rnd() & 0x7fff), (int16_t)((r & 63) == 9)},
                        pa;
            static frac32 pp[2];
            pp[1] = (frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd());
            pp[0] = (r & 1) ? (frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd())
                            : (frac32)((uint32_t)pp[1] + (uint32_t)(((int32_t)(uint16_t)rnd() << 4) - 0x80000) * ((r & 2) ? 1u : 64u));
            if (r & 4)
                pc.db &= 0xff;
            pa = pc;
            frac16 vff = rnd();
            cmp16(mc_posctl(&pc, pp, vff), ASM(mc_posctl)(&pa, pp, vff));
            cmp16(pc.fault, pa.fault);
        }
        mc_posctl_t q1 = {6554, 4, 1, 19661, 3, 32767, 0}, q2 = q1;
        static frac32 qp[2] = {200000, 199000};
        TIME(sink = mc_posctl(&q1, qp, 3000), cc);
        TIME(sink = ASM(mc_posctl)(&q2, qp, 3000), ca);
    }
    row("posctl", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            int16_t lo = rnd(), hi = rnd();
            if ((r & 3) != 3) {
                if (lo > hi) {
                    int16_t t = lo;
                    lo = hi, hi = t;
                }
                if (r & 1)
                    lo = 0, hi = 32767;
            }
            mc_hrduty_t hc = {(int16_t)(rnd() & 0x7fff), lo, hi, (int16_t)(r & 4), rnd(), rnd()}, ha;
            if (r & 8)
                hc.e1 &= 0x7fff, hc.e2 &= 0x7fff, hc.per &= 0x3ff;
            ha = hc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 d = rnd();
                cmp16(mc_hrduty(&hc, d), ASM(mc_hrduty)(&ha, d));
                cmp16(hc.e1, ha.e1);
                cmp16(hc.e2, ha.e2);
            }
        }
        mc_hrduty_t h1 = {100, 0, 100, 1, 1234, 20000}, h2 = h1;
        TIME(sink = mc_hrduty(&h1, 12345), cc);
        TIME(sink = ASM(mc_hrduty)(&h2, 12345), ca);
    }
    row("hrduty", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        static mc_rcmu_t rc, ra;
        for (int16_t r = 0; r < 32; r++) {
            static const int16_t ms[4] = {0, 1, 3, 15};
            rc.m = ms[r & 3];
            rc.idx = (int16_t)(rnd() & rc.m);
            rc.trip = (int16_t)((rnd() & 15) * ((r & 1) == 0));
            for (int16_t j = 0; j < 4; j++) {
                rc.thr[j] = (r & 2) ? rnd() : (frac16)(rnd() & 0x3ff);
                rc.nt[j] = (int16_t)(rnd() & 7);
                rc.cnt[j] = (int16_t)((r & 8) ? 32765 + (rnd() & 1) : rnd() & 7);
            }
            for (int16_t k = 0; k < 16; k++)
                rc.ring[k] = (r & 4) ? rnd() : (frac16)(rnd() & 0x7ff);
            ra = rc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 i = (r & 4) ? rnd() : (frac16)(rnd() & 0x7ff);
                cmp16(mc_rcmu(&rc, i), ASM(mc_rcmu)(&ra, i));
                cmp16(rc.idx, ra.idx);
                for (int16_t j = 0; j < 4; j++)
                    cmp16(rc.cnt[j], ra.cnt[j]);
                for (int16_t k = 0; k < 16; k++)
                    cmp16(rc.ring[k], ra.ring[k]);
            }
        }
        static mc_rcmu_t r1 = {15, 0, 0, {885, 1769, 4424, 9503}, {10, 5, 1, 10}, {0}, {0}};
        for (int16_t k = 0; k < 16; k++)
            r1.ring[k] = 1638;
        ra = r1;
        TIME(sink = mc_rcmu(&r1, 1700), cc);
        TIME(sink = ASM(mc_rcmu)(&ra, 1700), ca);
    }
    row("rcmu", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t n = 0; n < N; n++) {
            static frac16 v[4], rc2[2], ra2[2];
            int16_t sc = (n & 3) == 0 ? 0x7fff : (n & 3) == 1 ? 0x3fff : 0xfff;
            for (int16_t k = 0; k < 4; k++)
                v[k] = (frac16)(rnd() & sc);
            int16_t rsh = (int16_t)(rnd() & 3);
            cmp16(mc_riso(v, rsh, rc2), ASM(mc_riso)(v, rsh, ra2));
            cmp16(rc2[0], ra2[0]);
            cmp16(rc2[1], ra2[1]);
        }
        static frac16 v1[4] = {9000, 10661, 14000, 5661}, o1[2];
        TIME(sink = mc_riso(v1, 3, o1), cc);
        TIME(sink = ASM(mc_riso)(v1, 3, o1), ca);
    }
    row("riso", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_hiccup_t hc = {rnd(), (int16_t)(rnd() & 7), (int16_t)(rnd() & 31), (frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 7),
                              (int16_t)(rnd() & 63), (int16_t)((uint16_t)rnd() % 3), (int16_t)(rnd() & 15), (int16_t)(rnd() & 3),
                              (int16_t)(rnd() & 7), rnd()},
                        ha;
            if ((r & 7) == 3)
                hc.cnt = 32766;
            if (r & 1)
                hc.step &= 0x3ff;
            ha = hc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 i = rnd(), vref = rnd();
                cmp16(mc_hiccup(&hc, i, vref), ASM(mc_hiccup)(&ha, i, vref));
                cmp16(hc.st, ha.st);
                cmp16(hc.cnt, ha.cnt);
                cmp16(hc.oc, ha.oc);
                cmp16(hc.ntry, ha.ntry);
                cmp16(hc.ref, ha.ref);
            }
        }
        mc_hiccup_t h1 = {26214, 3, 2000, 33, 5, 4000, 0, 100, 0, 1, 10000}, h2 = h1;
        TIME(sink = mc_hiccup(&h1, 9000, 16384), cc);
        TIME(sink = ASM(mc_hiccup)(&h2, 9000, 16384), ca);
    }
    row("hiccup", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            frac16 lo = rnd(), hi = rnd();
            if (lo > hi) {
                frac16 t = lo;
                lo = hi, hi = t;
            }
            mc_lshare_t lc = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), rnd(), (frac16)(rnd() & 0x3ff), lo, hi,
                              (frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 7), (int16_t)(rnd() & 7), (int16_t)(rnd() & 1)},
                        la;
            if (r & 1)
                lc.ef &= 0x7ff;
            if ((r & 7) == 5)
                lc.cnt = 32766;
            la = lc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 io = rnd(), ib = (r & 2) ? rnd() : (frac16)(io + (rnd() >> 4) - 2048);
                cmp16(mc_lshare(&lc, io, ib), ASM(mc_lshare)(&la, io, ib));
                cmp16((frac16)(lc.t >> 16), (frac16)(la.t >> 16));
                cmp16((frac16)lc.t, (frac16)la.t);
                cmp16(lc.cnt, la.cnt);
                cmp16(lc.fault, la.fault);
            }
        }
        mc_lshare_t l1 = {0, 30, 98, 0, 655, 3277, 1000, 0, 0}, l2 = l1;
        TIME(sink = mc_lshare(&l1, 9000, 9900), cc);
        TIME(sink = ASM(mc_lshare)(&l2, 9000, 9900), ca);
    }
    row("lshare", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_lvrt_t lc = {rnd(), (frac16)(rnd() & ((r & 1) ? 0x7fff : 0xfff)), rnd(), (int16_t)((uint16_t)rnd() % 5 - 1),
                            (frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x3ff), (frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 1)},
                      la = lc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 u = rnd();
                mc_dq_t ic = {rnd(), rnd()}, ia = ic;
                cmp16(mc_lvrt(&lc, u, &ic), ASM(mc_lvrt)(&la, u, &ia));
                cmp16(ic.d, ia.d);
                cmp16(ic.q, ia.q);
                cmp16(lc.ilim, la.ilim);
                cmp16(lc.fault, la.fault);
            }
        }
        mc_lvrt_t l1 = {16384, 1638, 16384, 2, 18022, 2, 18022, 0}, l2 = l1;
        mc_dq_t v1 = {14746, 0}, v2 = v1;
        TIME((v1.d = 14746, v1.q = 0, sink = mc_lvrt(&l1, 8192, &v1)), cc);
        TIME((v2.d = 14746, v2.q = 0, sink = ASM(mc_lvrt)(&l2, 8192, &v2)), ca);
    }
    row("lvrt", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_ripcnt_t rc = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), (int16_t)(rnd() & 15), (frac16)(rnd() & 0xfff),
                              (int16_t)(rnd() & 63), (int16_t)(rnd() & 511), (int16_t)(rnd() & 3), (int16_t)(rnd() & 1),
                              (int16_t)(rnd() & 255), (int16_t)(rnd() & 255), (int16_t)(rnd() & 3), rnd(), (int16_t)(rnd() & 7)},
                        ra;
            if ((r & 7) == 3)
                rc.since = 32766, rc.nins = 32767, rc.tmax = 32767;
            if ((r & 7) == 5)
                rc.tlast = rnd();
            ra = rc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 i = (r & 2) ? rnd() : (frac16)((rc.m >> 16) + ((n & 7) < 4 ? 300 : -300) + (rnd() & 255) - 128);
                int16_t dir = (r & 4) ? rnd() : 1;
                cmp16(mc_ripcnt(&rc, i, dir), ASM(mc_ripcnt)(&ra, i, dir));
                cmp16((frac16)(rc.m >> 16), (frac16)(ra.m >> 16));
                cmp16((frac16)rc.m, (frac16)ra.m);
                cmp16(rc.st, ra.st);
                cmp16(rc.since, ra.since);
                cmp16(rc.tlast, ra.tlast);
                cmp16(rc.nseq, ra.nseq);
                cmp16(rc.nins, ra.nins);
            }
        }
        mc_ripcnt_t r1 = {9830L << 16, 5, 328, 20, 2000, 2, 0, 30, 60, 0, 0, 0}, r2 = r1;
        TIME(sink = mc_ripcnt(&r1, 10500, 1), cc);
        TIME(sink = ASM(mc_ripcnt)(&r2, 10500, 1), ca);
    }
    row("ripcnt", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_apf_t pc = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), (int16_t)(rnd() & 15), rnd(), 0, 0, 0}, pa = pc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 x[4];
                for (int16_t k = 0; k < 4; k++)
                    x[k] = rnd();
                if (r & 1)
                    x[0] >>= rnd() & 15, x[1] >>= rnd() & 15;
                if ((r & 7) == 2)
                    x[0] = x[1] = x[2] = x[3] = -32768;
                mc_2ph_t oc, oa;
                mc_apf(&pc, x, &oc);
                ASM(mc_apf)(&pa, x, &oa);
                cmp16(oc.alpha, oa.alpha);
                cmp16(oc.beta, oa.beta);
                cmp16((frac16)(pc.pbar >> 16), (frac16)(pa.pbar >> 16));
                cmp16((frac16)pc.pbar, (frac16)pa.pbar);
                cmp16(pc.p, pa.p);
                cmp16(pc.q, pa.q);
                cmp16(pc.d, pa.d);
            }
        }
        static const frac16 xa[4] = {14189, 8192, 9830, -2000};
        mc_apf_t p1 = {0, 9, 0, 0, 0, 0}, p2 = p1;
        mc_2ph_t o1, o2;
        TIME(mc_apf(&p1, xa, &o1), cc);
        TIME(ASM(mc_apf)(&p2, xa, &o2), ca);
    }
    row("apf", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_triac_t tc = {(frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 63), rnd(), rnd(), rnd(), (int16_t)(rnd() & 3),
                             (int16_t)(rnd() & 255), rnd(), rnd(), 0},
                       ta;
            if (r & 1)
                tc.vh &= 0x3ff, tc.step &= 0x7ff, tc.thalf &= 0xff;
            if ((r & 7) == 3)
                tc.cnt = 32766, tc.tg = rnd();
            ta = tc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 v = (r & 2) ? rnd() : (frac16)((rnd() & 0x7ff) - 1024);
                cmp16(mc_triac(&tc, v), ASM(mc_triac)(&ta, v));
                cmp16(tc.sgn, ta.sgn);
                cmp16(tc.cnt, ta.cnt);
                cmp16(tc.thalf, ta.thalf);
                cmp16(tc.c, ta.c);
                cmp16(tc.tfire, ta.tfire);
            }
        }
        mc_triac_t t1 = {1638, 5, 655, 26214, 9830, 0, 99, 100, 70, 0}, t2 = t1;
        TIME((t1.sgn = 0, t1.cnt = 99, sink = mc_triac(&t1, 3000)), cc);
        TIME((t2.sgn = 0, t2.cnt = 99, sink = ASM(mc_triac)(&t2, 3000)), ca);
    }
    row("triac", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_cellbal_t bc = {(frac16)(rnd() & 0x3ff), (frac16)(rnd() & 0x1ff), rnd(), (int16_t)((uint16_t)rnd() % 16 + 1),
                               (int16_t)((uint16_t)rnd() % 10 - 1), (uint16_t)rnd(), 0, 0},
                         ba;
            if (r & 1)
                bc.vlow = (frac16)(rnd() & 0x0fff);
            if ((r & 7) == 3)
                bc.thon = rnd(), bc.thoff = rnd();
            ba = bc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 v[16], base = (frac16)(rnd() & 0x3fff);
                for (int16_t k = 0; k < 16; k++)
                    v[k] = (r & 2) ? rnd() : (frac16)(base + (rnd() & 0x7ff));
                cmp16((frac16)mc_cellbal(&bc, v), (frac16)ASM(mc_cellbal)(&ba, v));
                cmp16(bc.nsel, ba.nsel);
                cmp16(bc.vmin, ba.vmin);
            }
        }
        static const frac16 vb[12] = {22500, 22610, 22480, 22700, 22520, 22650, 22490, 22800, 22505, 22600, 22470, 22550};
        mc_cellbal_t b1 = {66, 20, 20971, 12, 4, 0, 0, 0}, b2 = b1;
        TIME((b1.mask = 0, sink = (frac16)mc_cellbal(&b1, vb)), cc);
        TIME((b2.mask = 0, sink = (frac16)ASM(mc_cellbal)(&b2, vb)), ca);
    }
    row("cellbal", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            frac16 lo = (frac16)(rnd() & 0x7fff), hi = (frac16)(rnd() & 0x7fff);
            if (lo > hi) {
                frac16 t = lo;
                lo = hi, hi = t;
            }
            mc_hcc_t hc = {(frac16)(rnd() & 0x7fff), lo, hi, rnd(), (int16_t)((uint16_t)rnd() % 40 + 1), (int16_t)(rnd() & 31), 0,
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
                cmp16(mc_hcc(&hc, ir, i), ASM(mc_hcc)(&ha, ir, i));
                cmp16(hc.hb, ha.hb);
                cmp16(hc.n, ha.n);
                cmp16(hc.cnt, ha.cnt);
            }
        }
        mc_hcc_t h1 = {655, 66, 6554, 32767, 4000, 200, 3999, 180, 0}, h2 = h1;
        TIME((h1.n = 3999, h1.s = 0, sink = mc_hcc(&h1, 9830, 8000)), cc);
        TIME((h2.n = 3999, h2.s = 0, sink = ASM(mc_hcc)(&h2, 9830, 8000)), ca);
    }
    row("hcc", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_vshift_t vc = {(frac32)((uint32_t)(rnd() & 0x7fff) << 16 | (uint16_t)rnd()), (int16_t)(rnd() & 15), (frac16)(rnd() & 0x7fff),
                              (int16_t)(rnd() & 15), (int16_t)((uint16_t)rnd() % 4), 0, (int16_t)(rnd() & 1)},
                        va;
            if ((r & 7) == 3)
                vc.cnt = 32766;
            if ((r & 7) == 5)
                vc.pref = (frac32)rnd();
            va = vc;
            for (int16_t n = 0; n < 32; n++) {
                int16_t p = (r & 2) ? rnd() : (int16_t)((vc.pref >> 16) + (rnd() & 0x3ff) - 512);
                if ((n & 15) == 7)
                    p = (n & 16) ? 32767 : 0;
                cmp16(mc_vshift(&vc, p), ASM(mc_vshift)(&va, p));
                cmp16(vc.cnt, va.cnt);
                cmp16(vc.dth, va.dth);
                cmp16((frac16)(vc.pref >> 16), (frac16)(va.pref >> 16));
                cmp16((frac16)vc.pref, (frac16)va.pref);
            }
        }
        mc_vshift_t v1 = {3200L << 16, 3, 1456, 8, 100, 0, 0}, v2 = v1;
        TIME(sink = mc_vshift(&v1, 3215), cc);
        TIME(sink = ASM(mc_vshift)(&v2, 3215), ca);
    }
    row("vshift", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 512; r++) {
            frac16 in[6], oc[6], oa[6];
            for (int16_t k = 0; k < 6; k++)
                in[k] = (r & 1) ? rnd() : (frac16)(rnd() >> 2);
            if (r == 7)
                for (int16_t k = 0; k < 6; k++)
                    in[k] = (k & 1) ? 32767 : -32768;
            mc_vsd6(in, oc);
            ASM(mc_vsd6)(in, oa);
            for (int16_t k = 0; k < 6; k++)
                cmp16(oc[k], oa[k]);
        }
        static const frac16 v6[6] = {19661, -9830, -9830, 17027, -17027, 0};
        static frac16 o6[6];
        TIME(mc_vsd6(v6, o6), cc);
        TIME(ASM(mc_vsd6)(v6, o6), ca);
    }
    row("vsd6", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 512; r++) {
            frac16 in[6], oc[6], oa[6];
            for (int16_t k = 0; k < 6; k++)
                in[k] = (r & 1) ? rnd() : (frac16)(rnd() >> 2);
            if (r == 7)
                for (int16_t k = 0; k < 6; k++)
                    in[k] = (k & 1) ? 32767 : -32768;
            mc_vsd6_inv(in, oc);
            ASM(mc_vsd6_inv)(in, oa);
            for (int16_t k = 0; k < 6; k++)
                cmp16(oc[k], oa[k]);
        }
        static const frac16 w6[6] = {19661, 0, 300, -200, 10, -5};
        static frac16 p6[6];
        TIME(mc_vsd6_inv(w6, p6), cc);
        TIME(ASM(mc_vsd6_inv)(w6, p6), ca);
    }
    row("vsd6_inv", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_egear_t gc = {rnd(), (int16_t)((uint16_t)rnd() % 32767 + 1), (uint16_t)rnd(), 0, (int32_t)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd())},
                       ga;
            if (r & 1)
                gc.den = (int16_t)((uint16_t)rnd() % 9 + 1);
            if ((r & 7) == 3)
                gc.num = (r & 8) ? -32768 : 32767;
            gc.rem = (int16_t)((uint16_t)rnd() % (uint16_t)gc.den);
            ga = gc;
            for (int16_t n = 0; n < 32; n++) {
                uint16_t m = (r & 2) ? (uint16_t)rnd() : (uint16_t)(gc.last + (uint16_t)rnd() % 201 - 100);
                cmp16(mc_egear(&gc, m), ASM(mc_egear)(&ga, m));
                cmp16(gc.rem, ga.rem);
                cmp16((frac16)(gc.pos >> 16), (frac16)(ga.pos >> 16));
                cmp16((frac16)gc.pos, (frac16)ga.pos);
            }
        }
        mc_egear_t g1 = {-1000, 333, 0, 0, 0}, g2 = g1;
        TIME((g1.last = 0, sink = mc_egear(&g1, 2500)), cc);
        TIME((g2.last = 0, sink = ASM(mc_egear)(&g2, 2500)), ca);
    }
    row("egear", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_blash_t kc = {rnd(), (frac16)(rnd() & ((r & 1) ? 0x7fff : 0xff)), (frac16)(rnd() & 0x7ff), (int16_t)((uint16_t)rnd() % 5 - 2),
                             rnd()},
                       ka = kc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 v = (r & 2) ? rnd() : (frac16)((rnd() & 0xfff) - 2048);
                cmp16(mc_blash(&kc, v), ASM(mc_blash)(&ka, v));
                cmp16(kc.dir, ka.dir);
            }
        }
        mc_blash_t k1 = {328, 30, 0, 1, 100}, k2 = k1;
        TIME((k1.off = 100, sink = mc_blash(&k1, -3)), cc);
        TIME((k2.off = 100, sink = ASM(mc_blash)(&k2, -3)), ca);
    }
    row("blash", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            frac16 lo = (frac16)(rnd() & 0x7fff), hi = (frac16)(rnd() & 0x7fff);
            if (lo > hi) {
                frac16 t = lo;
                lo = hi, hi = t;
            }
            mc_lmc_t mc = {(int32_t)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), (int32_t)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()),
                           (frac16)(rnd() & 0xfff), lo, hi, (frac16)(rnd() & 0x7fff), (int16_t)((uint16_t)rnd() % 8 + 1),
                           (int16_t)((uint16_t)rnd() % 6), 0, rnd(), rnd(), (int16_t)((rnd() & 1) ? 1 : -1), (int16_t)(rnd() & 1)},
                     ma;
            if (r & 1)
                mc.tqthr = (frac16)(rnd() & 0xff);
            mc.cnt = (int16_t)((uint16_t)rnd() % (uint16_t)mc.nwin);
            ma = mc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 pw = rnd(), tq = (r & 2) ? rnd() : (frac16)(mc.tq0 + (rnd() & 0x1ff) - 256);
                cmp16(mc_lmc(&mc, pw, tq), ASM(mc_lmc)(&ma, pw, tq));
                cmp16((frac16)(mc.pacc >> 16), (frac16)(ma.pacc >> 16));
                cmp16((frac16)mc.pacc, (frac16)ma.pacc);
                cmp16((frac16)mc.pprev, (frac16)ma.pprev);
                cmp16(mc.cnt, ma.cnt);
                cmp16(mc.dir, ma.dir);
                cmp16(mc.have, ma.have);
            }
        }
        mc_lmc_t m1 = {1000, 2000, 328, 6554, 26214, 1638, 400, 200, 399, 20000, 3277, -1, 1}, m2 = m1;
        TIME((m1.cnt = 399, sink = mc_lmc(&m1, 7000, 3277)), cc);
        TIME((m2.cnt = 399, sink = ASM(mc_lmc)(&m2, 7000, 3277)), ca);
    }
    row("lmc", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_coil_t oc = {rnd(), rnd(), rnd(), (int16_t)((uint16_t)rnd() % 40), (int16_t)((uint16_t)rnd() % 4),
                            (int16_t)((uint16_t)rnd() % 50)},
                      oa;
            if ((r & 7) == 3)
                oc.cnt = 32767;
            oa = oc;
            for (int16_t n = 0; n < 32; n++) {
                int16_t cmd = (n & 15) == 15 ? 0 : (r & 2) ? rnd() : 1;
                frac16 vs = (r & 1) ? rnd() : (frac16)(8000 + (rnd() & 0x3fff));
                cmp16(mc_coil(&oc, cmd, vs), ASM(mc_coil)(&oa, cmd, vs));
                cmp16(oc.st, oa.st);
                cmp16(oc.cnt, oa.cnt);
            }
        }
        mc_coil_t o1 = {16384, 5734, 9557, 1000, 2, 1000}, o2 = o1;
        TIME(sink = mc_coil(&o1, 1, 18000), cc);
        TIME(sink = ASM(mc_coil)(&o2, 1, 18000), ca);
    }
    row("coil", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_vfcomp_t fc = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), (frac32)((uint32_t)(rnd() & 0x7fff) << 16 | (uint16_t)rnd()),
                              (int16_t)(rnd() & 15), rnd(), rnd(), rnd(), rnd(), 0},
                        fa = fc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 fr = (frac16)(rnd() & 0x7fff), ia = rnd(), im = rnd();
                cmp16(mc_vfcomp(&fc, fr, ia, im), ASM(mc_vfcomp)(&fa, fr, ia, im));
                cmp16((frac16)(fc.ilf >> 16), (frac16)(fa.ilf >> 16));
                cmp16((frac16)fc.ilf, (frac16)fa.ilf);
                cmp16((frac16)(fc.fred >> 16), (frac16)(fa.fred >> 16));
                cmp16((frac16)fc.fred, (frac16)fa.fred);
                cmp16(fc.dv, fa.dv);
            }
        }
        mc_vfcomp_t f1 = {0, 0, 4, 1638, 3277, 19661, 2000, 0}, f2 = f1;
        TIME(sink = mc_vfcomp(&f1, 16384, 9830, 21000), cc);
        TIME(sink = ASM(mc_vfcomp)(&f2, 16384, 9830, 21000), ca);
    }
    row("vfcomp", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_keb_t kc = {(frac32)((uint32_t)(rnd() & 0x7fff) << 16 | (uint16_t)rnd()), (frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff),
                           (frac16)(rnd() & 0x7fff), rnd(), rnd(), (int16_t)(rnd() & 1), rnd()},
                     ka = kc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 wr = (frac16)(rnd() & 0x7fff), v = (r & 2) ? rnd() : (frac16)(kc.vset + (rnd() & 0xfff) - 2048);
                cmp16(mc_keb(&kc, wr, v), ASM(mc_keb)(&ka, wr, v));
                cmp16(kc.act, ka.act);
                cmp16((frac16)(kc.integ >> 16), (frac16)(ka.integ >> 16));
                cmp16((frac16)kc.integ, (frac16)ka.integ);
            }
        }
        mc_keb_t e1 = {100000, 22938, 25559, 23593, 32767, 8000, 1, 16000}, e2 = e1;
        TIME((e1.w = 16000, sink = mc_keb(&e1, 16384, 23000)), cc);
        TIME((e2.w = 16000, sink = ASM(mc_keb)(&e2, 16384, 23000)), ca);
    }
    row("keb", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_dcir_t dc = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), (frac16)(rnd() & 0x7fff), rnd(), (int16_t)(rnd() & 15),
                            rnd(), rnd(), (int16_t)(rnd() & 7)},
                      da;
            if ((r & 7) == 3)
                dc.n = 32767, dc.dimin = (frac16)(rnd() & 0xff);
            da = dc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 v = (r & 2) ? rnd() : (frac16)(dc.vp + (rnd() & 0x3ff) - 512), i = rnd();
                cmp16(mc_dcir(&dc, v, i), ASM(mc_dcir)(&da, v, i));
                cmp16((frac16)dc.r, (frac16)da.r);
                cmp16(dc.n, da.n);
            }
        }
        mc_dcir_t d1 = {3277L << 16, 3277, 16384, 3, 22000, 0, 0}, d2 = d1;
        TIME((d1.vp = 22000, d1.ip = 0, sink = mc_dcir(&d1, 22300, 6000)), cc);
        TIME((d2.vp = 22000, d2.ip = 0, sink = ASM(mc_dcir)(&d2, 22300, 6000)), ca);
    }
    row("dcir", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            frac16 lo = rnd(), hi = rnd();
            if (lo > hi) {
                frac16 t = lo;
                lo = hi, hi = t;
            }
            mc_pi2_t pc = {rnd(), rnd(), (int16_t)(rnd() & 3), hi, lo, rnd(), (frac32)lo << 16}, pa;
            pa = pc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 rr = rnd(), y = (r & 2) ? rnd() : (frac16)(rr + (rnd() & 0x7ff) - 1024);
                if ((r & 7) == 5)
                    rr = y = -32768, pc.b = pa.b = -32768;
                cmp16(mc_pi2(&pc, rr, y), ASM(mc_pi2)(&pa, rr, y));
                cmp16((frac16)(pc.integ >> 16), (frac16)(pa.integ >> 16));
                cmp16((frac16)pc.integ, (frac16)pa.integ);
            }
        }
        mc_pi2_t q1 = {16384, 1311, 1, 31130, -31130, 19661, 0}, q2 = q1;
        TIME(sink = mc_pi2(&q1, 16384, 15000), cc);
        TIME(sink = ASM(mc_pi2)(&q2, 16384, 15000), ca);
    }
    row("pi2", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            int32_t eq = (int32_t)((((uint32_t)(uint16_t)rnd() << 8) % 2000000UL) + 1);
            if (r & 1)
                eq = (int32_t)((uint16_t)rnd() % 30000 + 1);
            mc_epulse_t uc = {eq, (int32_t)(((int32_t)rnd() * 2) % eq), (frac16)(rnd() & 0x3ff), (int16_t)((uint16_t)rnd() % 20 + 1),
                              (int16_t)((uint16_t)rnd() % 20), (int16_t)((uint16_t)rnd() % 3 - 1)},
                        ua;
            if ((r & 7) == 3)
                uc.eq = 2147483647L - 32768, uc.acc = uc.eq - 5;
            ua = uc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 pw = rnd();
                cmp16(mc_epulse(&uc, pw), ASM(mc_epulse)(&ua, pw));
                cmp16((frac16)(uc.acc >> 16), (frac16)(ua.acc >> 16));
                cmp16((frac16)uc.acc, (frac16)ua.acc);
                cmp16(uc.cnt, ua.cnt);
            }
        }
        mc_epulse_t u1 = {1L << 28, 1000, 8, 200, 5, 1}, u2 = u1;
        TIME(sink = mc_epulse(&u1, 4000), cc);
        TIME(sink = ASM(mc_epulse)(&u2, 4000), ca);
    }
    row("epulse", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_gscan_t gc = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), rnd(), rnd(), (frac16)(rnd() & 0xfff),
                             (int16_t)((uint16_t)rnd() % 20 + 1), 0, (int16_t)(rnd() & 1), rnd(), rnd()},
                       ga;
            gc.tcnt = (int16_t)((uint16_t)rnd() % (uint16_t)gc.tper);
            ga = gc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 v = rnd(), i = rnd(), vt = rnd();
                if ((n & 15) == 3)
                    v = i = -32768;
                cmp16(mc_gscan(&gc, v, i, vt), ASM(mc_gscan)(&ga, v, i, vt));
                cmp16(gc.st, ga.st);
                cmp16(gc.tcnt, ga.tcnt);
                cmp16(gc.vs, ga.vs);
                cmp16(gc.vbest, ga.vbest);
                cmp16((frac16)(gc.pbest >> 16), (frac16)(ga.pbest >> 16));
                cmp16((frac16)gc.pbest, (frac16)ga.pbest);
            }
        }
        mc_gscan_t h1 = {100000000L, 23593, 3277, 328, 1000, 0, 1, 15000, 20000}, h2 = h1;
        TIME((h1.vs = 15000, sink = mc_gscan(&h1, 15000, 20000, 19000)), cc);
        TIME((h2.vs = 15000, sink = ASM(mc_gscan)(&h2, 15000, 20000, 19000)), ca);
    }
    row("gscan", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_jeita_t jc, ja;
            int16_t base = rnd() >> 1;
            for (int16_t k = 0; k < 4; k++)
                base += rnd() & 0xfff, jc.th[k] = base;
            jc.h = (frac16)(rnd() & ((r & 1) ? 0x7fff : 0x1ff));
            for (int16_t k = 0; k < 5; k++)
                jc.i[k] = rnd(), jc.v[k] = rnd();
            jc.z = (int16_t)((uint16_t)rnd() % 5), jc.vlim = 0;
            ja = jc;
            for (int16_t n = 0; n < 32; n++) {
                int16_t k3 = rnd() & 3;
                frac16 t = (r & 2) ? rnd() : (frac16)(jc.th[k3] + (rnd() & 0x7ff) - 1024);
                cmp16(mc_jeita(&jc, t), ASM(mc_jeita)(&ja, t));
                cmp16(jc.z, ja.z);
                cmp16(jc.vlim, ja.vlim);
            }
        }
        mc_jeita_t j1 = {{0, 3277, 14746, 19661}, 328, {0, 8192, 16384, 16384, 0}, {0, 27525, 27525, 26870, 0}, 0, 0}, j2 = j1;
        TIME((j1.z = 0, sink = mc_jeita(&j1, 8000)), cc);
        TIME((j2.z = 0, sink = ASM(mc_jeita)(&j2, 8000)), ca);
    }
    row("jeita", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_wind_t wc = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), (int16_t)(rnd() & 15), rnd(), rnd(),
                            (int16_t)((uint16_t)rnd() % 3), rnd(), rnd(), rnd()},
                      wa = wc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 w = rnd();
                cmp16(mc_wind(&wc, w), ASM(mc_wind)(&wa, w));
                cmp16((frac16)(wc.wf >> 16), (frac16)(wa.wf >> 16));
                cmp16((frac16)wc.wf, (frac16)wa.wf);
            }
        }
        mc_wind_t n1 = {30000L << 16, 4, 6554, 3745, 2, 29491, 32767, 31130}, n2 = n1;
        TIME(sink = mc_wind(&n1, 30000), cc);
        TIME(sink = ASM(mc_wind)(&n2, 30000), ca);
    }
    row("wind", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_chg_t gc = {rnd(), rnd(), rnd(), rnd(), rnd(), (int16_t)((uint16_t)rnd() % 8 + 1), (int16_t)((uint16_t)rnd() % 300),
                           (int16_t)((uint16_t)rnd() % 4), 0, (int16_t)((uint16_t)rnd() % 300)},
                     ga;
            gc.cnt = (int16_t)((uint16_t)rnd() % (uint16_t)gc.nterm);
            if ((r & 7) == 3)
                gc.t = 32767, gc.tmax = 32767;
            ga = gc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 v = rnd(), i = rnd();
                cmp16(mc_chg(&gc, v, i), ASM(mc_chg)(&ga, v, i));
                cmp16(gc.st, ga.st);
                cmp16(gc.cnt, ga.cnt);
                cmp16(gc.t, ga.t);
            }
        }
        mc_chg_t c1 = {19661, 1638, 16384, 819, 26870, 10, 18000, 1, 3, 100}, c2 = c1;
        TIME((c1.cnt = 3, sink = mc_chg(&c1, 27000, 700)), cc);
        TIME((c2.cnt = 3, sink = ASM(mc_chg)(&c2, 27000, 700)), ca);
    }
    row("chg", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 512; r++) {
            mc_pqref_t pc = {rnd(), rnd(), (frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 1)};
            mc_dq_t v = {rnd(), rnd()}, oc, oa;
            if (r & 1)
                v.d >>= rnd() & 7, v.q >>= rnd() & 7;
            if (r == 3)
                v.d = v.q = pc.p = pc.q = -32768;
            mc_pqref(&pc, &v, &oc);
            ASM(mc_pqref)(&pc, &v, &oa);
            cmp16(oc.d, oa.d);
            cmp16(oc.q, oa.q);
        }
        static const mc_pqref_t r1 = {13107, 4915, 19661, 0};
        static const mc_dq_t vv = {26206, 655};
        static mc_dq_t o1;
        TIME(mc_pqref(&r1, &vv, &o1), cc);
        TIME(ASM(mc_pqref)(&r1, &vv, &o1), ca);
    }
    row("pqref", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_secres_t sc = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), (frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()),
                              rnd(), rnd(), rnd(), rnd(), (frac16)(rnd() & 0x7fff), (int16_t)((r & 3) != 0), 0},
                        sa = sc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 f = rnd(), v = rnd();
                cmp16(mc_secres(&sc, f, v), ASM(mc_secres)(&sa, f, v));
                cmp16(sc.dvo, sa.dvo);
                cmp16((frac16)sc.df, (frac16)sa.df);
                cmp16((frac16)sc.dv, (frac16)sa.dv);
            }
        }
        mc_secres_t e1 = {0, 0, 16384, 26214, 2000, 2000, 3277, 1, 0}, e2 = e1;
        TIME(sink = mc_secres(&e1, 16100, 26000), cc);
        TIME(sink = ASM(mc_secres)(&e2, 16100, 26000), ca);
    }
    row("secres", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            frac16 lo = rnd(), hi = rnd();
            if (lo > hi) {
                frac16 t = lo;
                lo = hi, hi = t;
            }
            mc_pibc_t bc = {rnd(), rnd(), rnd(), (int16_t)(rnd() & 3), hi, lo, (frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd())},
                      ba = bc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 e = rnd();
                if ((n & 15) == 9)
                    e = -32768, bc.kp = bc.ki = bc.kb = ba.kp = ba.ki = ba.kb = -32768;
                cmp16(mc_pibc(&bc, e), ASM(mc_pibc)(&ba, e));
                cmp16((frac16)(bc.integ >> 16), (frac16)(ba.integ >> 16));
                cmp16((frac16)bc.integ, (frac16)ba.integ);
            }
        }
        mc_pibc_t p1 = {6554, 655, 9830, 1, 8192, -8192, 0}, p2 = p1;
        TIME(sink = mc_pibc(&p1, 12000), cc);
        TIME(sink = ASM(mc_pibc)(&p2, 12000), ca);
    }
    row("pibc", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_vuf_t uc = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), (int16_t)(rnd() & 15), rnd(), (int16_t)((uint16_t)rnd() % 8),
                           (int16_t)((uint16_t)rnd() % 8), (int16_t)(rnd() & 1)},
                     ua;
            if ((r & 7) == 3)
                uc.cnt = 32767;
            ua = uc;
            for (int16_t n = 0; n < 32; n++) {
                mc_2ph_t ps = {rnd(), rnd()}, ng = {rnd(), rnd()};
                if (r & 1)
                    ng.alpha >>= rnd() & 7, ng.beta >>= rnd() & 7;
                if ((n & 15) == 5)
                    ps.alpha = ps.beta = ng.alpha = ng.beta = -32768;
                if ((n & 15) == 6)
                    ps.alpha = ps.beta = 0;
                cmp16(mc_vuf(&uc, &ps, &ng), ASM(mc_vuf)(&ua, &ps, &ng));
                cmp16((frac16)uc.uf, (frac16)ua.uf);
                cmp16(uc.cnt, ua.cnt);
                cmp16(uc.trip, ua.trip);
            }
        }
        static const mc_2ph_t vp = {13107, 7000}, vn = {300, -200};
        mc_vuf_t f1 = {0, 8, 655, 2000, 0, 0}, f2 = f1;
        TIME(sink = mc_vuf(&f1, &vp, &vn), cc);
        TIME(sink = ASM(mc_vuf)(&f2, &vp, &vn), ca);
    }
    row("vuf", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t r = 0; r < 512; r++) {
            mc_scap_t kc = {rnd(), rnd(), (int16_t)(rnd() & 3), rnd(), 0}, ka;
            frac16 v = rnd();
            if (r == 7)
                v = kc.imax = -32768;
            ka = kc;
            cmp16(mc_scap(&kc, v), ASM(mc_scap)(&ka, v));
            cmp16(kc.plim, ka.plim);
        }
        mc_scap_t s1 = {1311, 17067, 1, 13107, 0}, s2 = s1;
        TIME(sink = mc_scap(&s1, 20000), cc);
        TIME(sink = ASM(mc_scap)(&s2, 20000), ca);
    }
    row("scap", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_catch_t tc = {655, 3, 8, 0, 0, 0, 0, 0, 0}, ta = tc;
        for (int16_t i = 0; i < N; i++) {
            frac16 va = in3[i].a, vb = in3[i].b;
            if (i & 2)
                va >>= 7, vb >>= 7;
            cmp16(mc_catch(&tc, va, vb), ASM(mc_catch)(&ta, va, vb));
            cmp16(tc.cnt, ta.cnt);
            cmp16(tc.th, ta.th);
            cmp16(tc.dth, ta.dth);
            cmp16((frac16)(tc.w32 >> 16), (frac16)(ta.w32 >> 16));
            cmp16((frac16)tc.w32, (frac16)ta.w32);
            if ((i & 15) == 15) {
                tc.st = ta.st = (i & 48) ? 0 : 1;
                tc.emin = ta.emin = in3[i].c & 0x3ff;
                tc.sh = ta.sh = err[i] & 15;
                tc.ncnt = ta.ncnt = 2 + (in3[i].a & 15);
                tc.w32 = ta.w32 = (frac32)((uint32_t)(uint16_t)err[i] << 16 | (uint16_t)in3[i].b);
                if ((i & 127) == 127)
                    tc.cnt = ta.cnt = (i & 128) ? 32767 : -32767;
            }
        }
        TIME(sink = mc_catch(&tc, in3[i_].a, in3[i_].b), cc);
        TIME(sink = ASM(mc_catch)(&ta, in3[i_].a, in3[i_].b), ca);
    }
    row("catch", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_stall_t lc = {26214, 16384, 16384, 1638, 20, 0, 0}, la = lc;
        for (int16_t i = 0; i < N; i++) {
            frac16 ea = in3[i].a, eb = in3[i].b, w = in3[i].c;
            if (i & 2)
                ea >>= 3, eb >>= 3;
            cmp16(mc_stall(&lc, ea, eb, w), ASM(mc_stall)(&la, ea, eb, w));
            cmp16(lc.cnt, la.cnt);
            if ((i & 15) == 15) {
                lc.kemf = la.kemf = err[i];
                lc.klo = la.klo = in3[i].a & 0x7fff;
                lc.khm = la.khm = in3[i].b & 0x7fff;
                lc.wmin = la.wmin = in3[i].c & 0xfff;
                lc.nmax = la.nmax = 1 + (err[i] & 31);
                lc.fault = la.fault = 0;
                if ((i & 127) == 127)
                    lc.cnt = la.cnt = 32767;
            }
        }
        TIME(sink = mc_stall(&lc, in3[i_].a, in3[i_].b, in3[i_].c), cc);
        TIME(sink = ASM(mc_stall)(&la, in3[i_].a, in3[i_].b, in3[i_].c), ca);
    }
    row("stall", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_ophase_t pc = {9, 13107, 1000, 3, 0, {0, 0, 0}, {0, 0, 0}}, pa = pc;
        for (int16_t i = 0; i < N; i++) {
            mc_3ph_t x = in3[i];
            if ((i & 63) == 7)
                x.a = -32768;
            if ((i & 64) && (i & 15) < 12)
                x.b = (frac16)(x.b >> 9);                   /* phase b nearly open */
            if ((i & 31) == 0) {
                pc.sh = pa.sh = err[i] & 15;
                pc.kr = pa.kr = (i & 32) ? (frac16)(in2[i].alpha & 0x7fff) : 13107;
                pc.imin = pa.imin = (frac16)(in2[i].beta >> 2);
                pc.n = pa.n = err[i] & 7;
                pc.fault = pa.fault = 0;
                if ((i & 127) == 96)
                    pc.cnt[2] = pa.cnt[2] = 32767;
            }
            cmp16((int16_t)mc_ophase(&pc, &x), (int16_t)ASM(mc_ophase)(&pa, &x));
            for (int16_t j = 0; j < 3; j++) {
                cmp16(pc.cnt[j], pa.cnt[j]);
                cmp16((int16_t)pc.M[j], (int16_t)pa.M[j]);
                cmp16((int16_t)(pc.M[j] >> 16), (int16_t)(pa.M[j] >> 16));
            }
        }
        TIME(sink = (frac16)mc_ophase(&pc, &in3[i_]), cc);
        TIME(sink = (frac16)ASM(mc_ophase)(&pa, &in3[i_]), ca);
    }
    row("ophase", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        frac16 ip[6];
        for (int16_t i = 0; i < N; i++) {
            int16_t j = i ^ 1;
            ip[0] = in3[i].a, ip[1] = in3[i].b, ip[2] = in3[i].c;
            ip[3] = err[i], ip[4] = in3[j].a, ip[5] = in3[j].b;
            for (int16_t k = 0; k < 6; k++) {
                if (i & 1)
                    ip[k] >>= (i >> 1) & 15;
                else if (i & 2)
                    ip[k] = 16000 + (ip[k] & 1023);
            }
            if ((i & 63) == 4)
                for (int16_t k = 0; k < 6; k++)
                    ip[k] = (i & 64) ? -32768 : 32767;
            cmp16(mc_ipd(ip), ASM(mc_ipd)(ip));
        }
        for (int16_t k = 0; k < 6; k++)
            ip[k] = 16000 + (in3[k].a & 1023);
        TIME(sink = mc_ipd(ip), cc);
        TIME(sink = ASM(mc_ipd)(ip), ca);
    }
    row("ipd", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_sms_t sc = {16384, 17067, 6, 1820, 0, 0}, sa = sc;
        for (int16_t i = 0; i < N; i++) {
            frac16 th = in3[i].a, f = (i & 1) ? err[i] : (frac16)(sc.fg + (in3[i].b >> 6));
            cmp16(mc_sms(&sc, th, f), ASM(mc_sms)(&sa, th, f));
            cmp16(sc.x, sa.x);
            cmp16(sc.dth, sa.dth);
            if ((i & 15) == 15) {
                sc.fg = sa.fg = in3[i].c;
                sc.kf = sa.kf = err[i];
                sc.sh = sa.sh = in3[i].a & 15;
                sc.thm = sa.thm = (i & 32) ? (frac16)-32768 : in3[i].b & 0x7fff;
            }
        }
        TIME(sink = mc_sms(&sc, in3[i_].a, err[i_]), cc);
        TIME(sink = ASM(mc_sms)(&sa, in3[i_].a, err[i_]), ca);
    }
    row("sms", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_vsg_t gc = {16384, 1000, 75, 25200, 8000, 26000, 328, 11, 0, 0, 0, 0}, ga = gc;
        for (int16_t i = 0; i < N; i++) {
            frac16 p = in3[i].a, q = in3[i].b;
            if ((i & 31) == 3)
                p = q = (i & 32) ? 32767 : (frac16)-32768;
            cmp16(mc_vsg(&gc, p, q), ASM(mc_vsg)(&ga, p, q));
            cmp16(gc.e, ga.e);
            cmp16((int16_t)gc.dw32, (int16_t)ga.dw32);
            cmp16((int16_t)(gc.dw32 >> 16), (int16_t)(ga.dw32 >> 16));
            cmp16((int16_t)gc.th32, (int16_t)ga.th32);
            if ((i & 15) == 15) {
                gc.pref = ga.pref = in3[i].c;
                gc.qref = ga.qref = err[i];
                gc.kj = ga.kj = in3[i].a;
                gc.kd = ga.kd = (i & 64) ? (frac16)-32768 : in3[i].b;
                gc.kq = ga.kq = err[i] >> 1;
                gc.e0 = ga.e0 = in3[i].c >> 1;
                gc.wg = ga.wg = in3[i].a >> 4;
                gc.sh = ga.sh = in3[i].b & 15;
            }
        }
        TIME(sink = mc_vsg(&gc, in3[i_].a, in3[i_].b), cc);
        TIME(sink = ASM(mc_vsg)(&ga, in3[i_].a, in3[i_].b), ca);
    }
    row("vsg", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        static frac16 bc[40], ba[40];
        mc_rc_t rc = {40, 2, 32767, 19661, 0, 0}, ra = rc;
        for (int16_t i = 0; i < N; i++) {
            frac16 e = err[i];
            if ((i & 31) == 9)
                e = (i & 32) ? 32767 : (frac16)-32768;
            cmp16(mc_rc(&rc, bc, e), ASM(mc_rc)(&ra, ba, e));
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
        TIME(sink = mc_rc(&rc, bc, err[i_]), cc);
        TIME(sink = ASM(mc_rc)(&ra, ba, err[i_]), ca);
    }
    row("rc", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        static frac16 tgc[64], tga[64];
        for (int16_t i = 0; i < N; i++) {
            mc_cog_t c = {(int16_t)((i & 7) == 7 ? 0 : i & 7), (frac16)(err[i] & 0x7fff), tgc}, a = c;
            a.tab = tga;
            if ((i & 31) == 0)
                for (int16_t k = 0; k < 64; k++)
                    tgc[k] = tga[k] = in3[(i + k) & (N - 1)].c;
            uint16_t th = (uint16_t)in3[i].a;
            cmp16(mc_cog(&c, th, in3[i].b), ASM(mc_cog)(&a, th, in3[i].b));
            for (int16_t k = 0; k < 64; k += 9)
                cmp16(tgc[k], tga[k]);
        }
        for (int16_t k = 0; k < 64; k++)
            cmp16(tgc[k], tga[k]);
        mc_cog_t c = {6, 4000, tgc}, a = c;
        a.tab = tga;
        TIME(sink = mc_cog(&c, (uint16_t)in3[i_].a, in3[i_].b), cc);
        TIME(sink = ASM(mc_cog)(&a, (uint16_t)in3[i_].a, in3[i_].b), ca);
    }
    row("cog", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_mff_t fc = {0, 0, 0, 0, 0, 0, 0}, fa;
        for (int16_t i = 0; i < N; i++) {
            fc.kj = rnd(); fc.shj = rnd() & 15; fc.kb = rnd(); fc.tc = rnd(); fc.kz = rnd(); fc.shz = rnd() & 15;
            frac16 w = rnd();
            fc.wprev = (i & 1) ? (frac16)(w + (rnd() >> 5)) : rnd();
            if ((i & 63) == 9)
                w = (frac16)-32768, fc.wprev = 32767, fc.kj = fc.kz = fc.kb = fc.tc = (frac16)-32768, fc.shj = fc.shz = 0;
            fa = fc;
            cmp16(mc_mff(&fc, w), ASM(mc_mff)(&fa, w));
            cmp16(fc.wprev, fa.wprev);
        }
        mc_mff_t f0 = {16384, 8, 6554, 1638, 25600, 8, 0};
        fc = fa = f0;
        TIME(sink = mc_mff(&fc, in3[i_].a), cc);
        TIME(sink = ASM(mc_mff)(&fa, in3[i_].a), ca);
    }
    row("mff", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_ilbal_t bc, ba;
        for (int16_t i = 0; i < N; i++) {
            bc.ln = i % 3; bc.kb = err[i]; bc.sh = (i >> 2) & 3;
            bc.dmax = in3[i].c & 0x7fff; bc.d = in3[i].a;
            for (int16_t k = 0; k < 4; k++)
                bc.i[k] = err[(i + 17 * k + 3) & (N - 1)], bc.dk[k] = 0;
            if ((i & 31) == 7)
                bc.i[0] = bc.i[1] = bc.i[2] = bc.i[3] = (frac16)-32768, bc.i[i & 3] = 32767;
            ba = bc;
            mc_ilbal(&bc);
            ASM(mc_ilbal)(&ba);
            for (int16_t k = 0; k < 4; k++)
                cmp16(bc.dk[k], ba.dk[k]);
            cmp16(bc.avg, ba.avg);
        }
        bc.ln = ba.ln = 2;
        TIME(mc_ilbal(&bc), cc);
        TIME(ASM(mc_ilbal)(&ba), ca);
    }
    row("ilbal (4)", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_shed_t lc = {4, 8192, 400, 3, 1, 0}, la = lc;
        uint16_t pc[8], pa[8];
        for (int16_t i = 0; i < N; i++) {
            frac16 x = (i & 1) ? in3[i].a : (frac16)(in3[i].a & 0x7fff);
            int16_t nm = lc.nmax;
            cmp16(mc_shed(&lc, x, pc), ASM(mc_shed)(&la, x, pa));
            cmp16(lc.cnt, la.cnt);
            for (int16_t k = 0; k < nm; k++)
                cmp16((frac16)pc[k], (frac16)pa[k]);
            if ((i & 15) == 15) {
                lc.nmax = la.nmax = 1 + (err[i] & 7);
                lc.n = la.n = 1 + (uint16_t)in3[i].b % (uint16_t)lc.nmax;
                lc.ion = la.ion = (in3[i].c & 0x7fff) >> (err[i] >> 3 & 7);
                lc.hyst = la.hyst = in3[i].b & 0x7ff;
                lc.dwell = la.dwell = (err[i] >> 6) & 7;
                if ((i & 127) == 127)
                    lc.cnt = la.cnt = 32767;
            }
        }
        TIME(sink = mc_shed(&lc, in3[i_].a, pc), cc);
        TIME(sink = ASM(mc_shed)(&la, in3[i_].a, pa), ca);
    }
    row("shed", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            cmp16(mc_mtpa((frac16)(in3[i].a & 0x3fff), in3[i].b), ASM(mc_mtpa)((frac16)(in3[i].a & 0x3fff), in3[i].b));
            cmp16(mc_mtpa(in3[i].c, err[i]), ASM(mc_mtpa)(in3[i].c, err[i]));     /* clamps, saturates */
        }
        cmp16(mc_mtpa((frac16)-32768, (frac16)-32768), ASM(mc_mtpa)((frac16)-32768, (frac16)-32768));
        TIME(sink = mc_mtpa(8192, in3[i_].b), cc);
        TIME(sink = ASM(mc_mtpa)(8192, in3[i_].b), ca);
    }
    row("mtpa", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_fwff_t fc = {9830, 13107, 19661, 20480, 2, -29491, 0, 0}, fa = fc;
        for (int16_t i = 0; i < N; i++) {
            frac16 w = err[i], iq = in3[i].a;
            if ((i & 31) == 5)
                w = iq = (frac16)-32768;
            cmp16(mc_fwff(&fc, w, iq), ASM(mc_fwff)(&fa, w, iq));
            cmp16(fc.r, fa.r);
            if ((i & 15) == 15) {
                fc.vmax = fa.vmax = in3[i].b;
                fc.psi = fa.psi = in3[i].c;
                fc.lq = fa.lq = (i & 32) ? (frac16)-32768 : err[i];
                fc.kd = fa.kd = in3[i].a;
                fc.sh = fa.sh = in3[i].b & 7;
                fc.idmin = fa.idmin = (frac16)-(in3[i].c & 0x7fff);
            }
        }
        TIME(sink = mc_fwff(&fc, err[i_], in3[i_].a), cc);
        TIME(sink = ASM(mc_fwff)(&fa, err[i_], in3[i_].a), ca);
    }
    row("fwff", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_mtpv_t mc = {3277, 16384, 16384, 16384, 8192, 2, -32768, 0, 0, 0, 0, 0}, ma = mc;
        for (int16_t i = 0; i < N; i++) {
            frac16 w = (i & 1) ? in3[i].a : (frac16)(in3[i].a >> 6);
            cmp16(mc_mtpv(&mc, w), ASM(mc_mtpv)(&ma, w));
            cmp16(mc.f, ma.f);
            cmp16(mc.psid, ma.psid);
            cmp16(mc.psiq, ma.psiq);
            cmp16(mc.iqmax, ma.iqmax);
            if ((i & 15) == 15) {
                mc.vmax = ma.vmax = in3[i].b;
                mc.psi = ma.psi = in3[i].c & 0x7fff;
                mc.k = ma.k = (frac16)((err[i] & 0x7fff) >> (in3[i].a & 15));
                mc.kd = ma.kd = in3[i].a;
                mc.kq = ma.kq = err[i];
                mc.sh = ma.sh = in3[i].b & 3;
                mc.idmin = ma.idmin = (frac16)(in3[i].c | 0x8000);
            }
        }
        TIME(sink = mc_mtpv(&mc, in3[i_].a), cc);
        TIME(sink = ASM(mc_mtpv)(&ma, in3[i_].a), ca);
    }
    row("mtpv", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_df22_t fc, fa;
        for (int16_t i = 0; i < N; i++) {
            frac16 r = (frac16)(in3[i].a & 0x7fff);
            if (i == 0)
                r = 32767;
            mc_notch(err[i], r, &fc);
            ASM(mc_notch)(err[i], r, &fa);
            cmp16(fc.b0, fa.b0);
            cmp16(fc.b1, fa.b1);
            cmp16(fc.b2, fa.b2);
            cmp16(fc.a1, fa.a1);
            cmp16(fc.a2, fa.a2);
        }
        mc_notch((frac16)-32768, 32767, &fc);
        ASM(mc_notch)((frac16)-32768, 32767, &fa);
        cmp16(fc.b1, fa.b1);
        cmp16(fc.a1, fa.a1);
        TIME(mc_notch(err[i_], 31000, &fc), cc);
        TIME(ASM(mc_notch)(err[i_], 31000, &fa), ca);
    }
    row("notch", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_anf_t fc = {31130, 29573, 2000, 0, 0, 0, 0, 0, 0}, fa = fc;
        for (int16_t i = 0; i < N; i++) {
            if ((i & 63) == 0) {
                fc.rho = fa.rho = (frac16)(in3[i].a & 0x7fff);
                fc.rho2 = fa.rho2 = (frac16)(in3[i].b & 0x7fff);
                fc.mu = fa.mu = (frac16)(in3[i].c & ((i & 64) ? 0x7fff : 0xfff));
            }
            frac16 x = (i & 128) ? in3[i].c : err[i];
            cmp16(mc_anf(&fc, x), ASM(mc_anf)(&fa, x));
            cmp16((frac16)fc.a, (frac16)fa.a);
            cmp16((frac16)(fc.a >> 16), (frac16)(fa.a >> 16));
            cmp16(fc.y2, fa.y2);
        }
        TIME(sink = mc_anf(&fc, in3[i_].a), cc);
        TIME(sink = ASM(mc_anf)(&fa, in3[i_].a), ca);
    }
    row("anf", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        static frac16 fco[16], fbc[32], fba[32];
        for (int16_t k = 0; k < 16; k++)
            fco[k] = (frac16)(in3[k].a >> 1);
        mc_fir_t fc = {fco, fbc, 16, 0}, fa = {fco, fba, 16, 0};
        for (int16_t i = 0; i < N; i++) {
            frac16 x = (i & 64) ? (frac16)(in3[i].b >> 3) : in3[i].b;
            cmp16(mc_fir(&fc, x), ASM(mc_fir)(&fa, x));
            cmp16(fc.idx, fa.idx);
            if ((i & 127) == 127) {
                fc.n = fa.n = 1 + (err[i] & 15);
                fc.idx = fa.idx = 0;
                for (int16_t k = 0; k < 32; k++)
                    fbc[k] = fba[k] = 0;
            }
        }
        fc.n = fa.n = 16;
        TIME(sink = mc_fir(&fc, in3[i_].a), cc);
        TIME(sink = ASM(mc_fir)(&fa, in3[i_].a), ca);
    }
    row("fir16", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_goertzel_t gc = {0, 0, 2045222520L, 654032292L, 11}, ga = gc;     /* w = 2 pi 0.05 */
        mc_goertzel_t hc = {0, 0, -2147418112L, 16777216L, 0}, ha = hc;    /* w near pi, saturates */
        for (int16_t i = 0; i < N * 2; i++) {
            frac16 x = err[i & (N - 1)];
            mc_goertzel(&gc, x);
            ASM(mc_goertzel)(&ga, x);
            mc_goertzel(&hc, i & 1 ? 32767 : (frac16)-32768);
            ASM(mc_goertzel)(&ha, i & 1 ? 32767 : (frac16)-32768);
            if (gc.s1 != ga.s1 || gc.s2 != ga.s2 || hc.s1 != ha.s1 || hc.s2 != ha.s2)
                bad++;
            if ((i & 15) == 15) {
                mc_goertzel_get(&gc, &o2c);
                ASM(mc_goertzel_get)(&ga, &o2a);
                cmp16(o2c.alpha, o2a.alpha);
                cmp16(o2c.beta, o2a.beta);
                mc_goertzel_get(&hc, &o2c);
                ASM(mc_goertzel_get)(&ha, &o2a);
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
        TIME(mc_goertzel(&gc, err[i_]), cc);
        TIME(ASM(mc_goertzel)(&ga, err[i_]), ca);
    }
    row("goertzel", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_sinc_t fc, fa;
        for (int16_t i = 0; i < N; i++) {
            if ((i & 63) == 0) {
                static const int16_t nd[4] = {1, 3, 5, 8}, sh[4] = {4, 9, 11, 13};
                int16_t m = i >> 6;
                mc_sinc_t z = {nd[m], sh[m], 0, 0, 2048UL * nd[m] * nd[m] * nd[m], 0, 0, 0, 0, 0, 0};
                fc = fa = z;
            }
            uint16_t w = (uint16_t)err[i];
            if ((i >> 6) == 1)
                w &= (uint16_t)(in3[i].a & in3[i].b);      /* sparse: toward -1 */
            else if ((i >> 6) == 3)
                w = (i & 32) ? 0xffff : w | (uint16_t)in3[i].a;
            cmp16(mc_sinc(&fc, w), ASM(mc_sinc)(&fa, w));
            cmp16(fc.cnt, fa.cnt);
            cmp16((frac16)fc.i3, (frac16)fa.i3);
            cmp16((frac16)(fc.i3 >> 16), (frac16)(fa.i3 >> 16));
            cmp16((frac16)fc.d3, (frac16)fa.d3);
            cmp16((frac16)(fc.d3 >> 16), (frac16)(fa.d3 >> 16));
        }
        mc_sinc_t z = {1, 4, 0, 0, 2048, 0, 0, 0, 0, 0, 0};
        fc = fa = z;
        TIME(sink = mc_sinc(&fc, (uint16_t)err[i_]), cc);
        TIME(sink = ASM(mc_sinc)(&fa, (uint16_t)err[i_]), ca);
    }
    row("sinc (ndec 1)", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            mc_3ph_t d = in3[(i + 1) & (N - 1)];
            if (i & 4)
                d.b = d.a;
            if (i & 8)
                d.c = d.a;
            mc_cur3sh(&in3[i], &d, &o3c);
            ASM(mc_cur3sh)(&in3[i], &d, &o3a);
            cmp16(o3c.a, o3a.a);
            cmp16(o3c.b, o3a.b);
            cmp16(o3c.c, o3a.c);
        }
        TIME(mc_cur3sh(&in3[i_], &in3[(i_ + 1) & (N - 1)], &o3c), cc);
        TIME(ASM(mc_cur3sh)(&in3[i_], &in3[(i_ + 1) & (N - 1)], &o3a), ca);
    }
    row("cur3sh", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_ofs_t oc = {3, 2000, 0, 0, {0, 0, 0}, 0, {0, 0, 0}}, oa = oc;
        mc_3ph_t yc, ya;
        for (int16_t i = 0; i < N; i++) {
            mc_3ph_t x = in3[i];
            if ((i & 63) == 3)
                x.a = -32768;
            if ((i & 31) == 0) {
                static const int16_t sh[8] = {0, 1, 3, 4, 2, 14, 3, 1};
                mc_ofs_t z = {sh[i >> 5], (frac16)(in2[i].alpha & 0x7fff), 0, 0, {0, 0, 0}, 0, {0, 0, 0}};
                oc = oa = z;
            }
            if (i & 1)
                x.a >>= 4, x.b >>= 5, x.c >>= 6;
            cmp16(mc_ofs(&oc, &x, &yc), ASM(mc_ofs)(&oa, &x, &ya));
            cmp16(yc.a, ya.a);
            cmp16(yc.b, ya.b);
            cmp16(yc.c, ya.c);
            cmp16(oc.cnt, oa.cnt);
            for (int16_t j = 0; j < 3; j++) {
                cmp16(oc.off[j], oa.off[j]);
                cmp16((int16_t)oc.sum[j], (int16_t)oa.sum[j]);
                cmp16((int16_t)(oc.sum[j] >> 16), (int16_t)(oa.sum[j] >> 16));
            }
        }
        mc_ofs_t z = {14, 2000, 0, 0, {0, 0, 0}, 0, {0, 0, 0}};
        oc = oa = z;
        TIME(sink = mc_ofs(&oc, &in3[i_], &yc), cc);
        TIME(sink = ASM(mc_ofs)(&oa, &in3[i_], &ya), ca);
    }
    row("ofs (calibrating)", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_ofs_t oc = {0, 2000, 1, 0, {300, -200, 32767}, 0, {0, 0, 0}}, oa = oc;
        mc_3ph_t yc, ya;
        TIME(sink = mc_ofs(&oc, &in3[i_], &yc), cc);
        TIME(sink = ASM(mc_ofs)(&oa, &in3[i_], &ya), ca);
        for (int16_t i = 0; i < N; i++) {
            cmp16(mc_ofs(&oc, &in3[i], &yc), ASM(mc_ofs)(&oa, &in3[i], &ya));
            cmp16(yc.a, ya.a);
            cmp16(yc.b, ya.b);
            cmp16(yc.c, ya.c);
        }
    }
    row("ofs (running)", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_1sh_t oc, oa;
        for (int16_t i = 0; i < N; i++) {
            mc_3ph_t d = {in3[i].a & 0x7fff, in3[i].b & 0x7fff, in3[i].c & 0x7fff};
            if (i & 1)
                d.c = d.a;                              /* ties */
            if (i & 2)
                d.b = i & 4 ? 32767 : 0;                /* period ends */
            frac16 tmin = i & 8 ? 32767 : err[i] & 4095, toff = i & 16 ? 32767 : tmin / 2;
            mc_1sh_pwm(&d, tmin, toff, &oc);
            ASM(mc_1sh_pwm)(&d, tmin, toff, &oa);
            for (int16_t k = 0; k < 3; k++) {
                cmp16(oc.rise[k], oa.rise[k]);
                cmp16(oc.fall[k], oa.fall[k]);
            }
            cmp16(oc.t1, oa.t1);
            cmp16(oc.t2, oa.t2);
            cmp16(oc.imax, oa.imax);
            cmp16(oc.imin, oa.imin);
            cmp16(oc.ok, oa.ok);
            frac16 s1 = i & 32 ? (frac16)-32768 : err[i], s2 = i & 64 ? (frac16)-32768 : in3[i].c;
            mc_3ph_t rc, ra;
            mc_1sh_cur(&oc, s1, s2, &rc);
            ASM(mc_1sh_cur)(&oc, s1, s2, &ra);
            cmp16(rc.a, ra.a);
            cmp16(rc.b, ra.b);
            cmp16(rc.c, ra.c);
        }
        frac16 tm = 1500;
        TIME(mc_1sh_pwm(&in3[i_], tm, 700, &oc), cc);   /* timing only (in3 has negative duties) */
        TIME(ASM(mc_1sh_pwm)(&in3[i_], tm, 700, &oa), ca);
        row("1sh_pwm", cc, ca, loop, bad - b0);
        b0 = bad;
        mc_3ph_t rc;
        TIME(mc_1sh_cur(&oc, err[i_], in3[i_].a, &rc), cc);
        TIME(ASM(mc_1sh_cur)(&oc, err[i_], in3[i_].a, &rc), ca);
    }
    row("1sh_cur", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_dtc_t c1 = {655, 16384, 3}, c2 = {32767, 32767, 4}, c3 = {0, -32768, 0};
        for (int16_t i = 0; i < N; i++) {
            const mc_dtc_t *c = i & 1 ? &c1 : i & 2 ? &c2 : &c3;
            mc_3ph_t dc = in3[(i + 3) & (N - 1)], da;
            dc.a &= 0x7fff; dc.b &= 0x7fff; dc.c &= 0x7fff;
            da = dc;
            mc_deadtime(c, &in3[i], &dc);
            ASM(mc_deadtime)(c, &in3[i], &da);
            cmp16(dc.a, da.a);
            cmp16(dc.b, da.b);
            cmp16(dc.c, da.c);
        }
        mc_3ph_t dc = {16384, 16384, 16384}, da = dc;
        TIME(mc_deadtime(&c1, &in3[i_], &dc), cc);
        TIME(ASM(mc_deadtime)(&c1, &in3[i_], &da), ca);
    }
    row("deadtime", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_npbal_t c1 = {16384, 3, 655, 32767}, c2 = {32767, 4, 0, 32767}, c3 = {8000, 0, 32767, 20000};
        for (int16_t i = 0; i < N; i++) {
            const mc_npbal_t *c = i & 1 ? &c1 : i & 2 ? &c2 : &c3;
            const mc_3ph_t *r = &in3[(i + 3) & (N - 1)];
            mc_3ph_t dc, da;
            dc.a = (frac16)(((int32_t)r->a * c->dmax) >> 15);
            dc.b = (frac16)(((int32_t)r->b * c->dmax) >> 15);
            dc.c = (frac16)(((int32_t)r->c * c->dmax) >> 15);
            da = dc;
            cmp16(mc_npbal(c, &dc, &in3[i], err[i]), ASM(mc_npbal)(c, &da, &in3[i], err[i]));
            cmp16(dc.a, da.a);
            cmp16(dc.b, da.b);
            cmp16(dc.c, da.c);
        }
        mc_3ph_t dc = {16384, -8192, -8192}, da = dc;
        TIME(sink = mc_npbal(&c1, &dc, &in3[i_], 0), cc);
        TIME(sink = ASM(mc_npbal)(&c1, &da, &in3[i_], 0), ca);
    }
    row("npbal", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            mc_3ph_t v = {rnd(), rnd(), rnd()}, c = {rnd(), rnd(), rnd()}, dc, da;
            frac16 v0 = rnd();
            if (i & 1)
                v0 >>= 4;
            if (i & 2)
                v.a >>= 1, v.b >>= 1, v.c >>= 1;
            if ((i & 63) == 9)
                v.a = v.b = v.c = 32767, v0 = 32767, c.a = c.b = c.c = 32767;
            if ((i & 63) == 10)
                v.a = (frac16)-32768, v.b = v.c = 32767, v0 = (frac16)-32768, c.a = (frac16)-32768;
            cmp16(mc_vienna(&v, &c, v0, &dc), ASM(mc_vienna)(&v, &c, v0, &da));
            cmp16(dc.a, da.a);
            cmp16(dc.b, da.b);
            cmp16(dc.c, da.c);
        }
        mc_3ph_t v = {29490, -14745, -14745}, c = {16384, -8192, -8192}, dc;
        TIME(sink = mc_vienna(&v, &c, 0, &dc), cc);
        TIME(sink = ASM(mc_vienna)(&v, &c, 0, &dc), ca);
    }
    row("vienna", cc, ca, loop, bad - b0);
    b0 = bad;
    {
        mc_minp_t mc = {1000, {0, 0, 0}}, ma = mc;
        for (int16_t i = 0; i < N; i++) {
            if ((i & 63) == 0) {
                mc.dmin = ma.dmin = (frac16)(in3[i].c & 0x3fff) >> (i & 64 ? 0 : 4);
                mc.e[0] = ma.e[0] = mc.e[1] = ma.e[1] = mc.e[2] = ma.e[2] = 0;
            }
            mc_3ph_t dc = in3[(i + 5) & (N - 1)], da;
            dc.a &= 0x7fff, dc.b &= 0x7fff, dc.c &= 0x7fff;
            if (i & 1)
                dc.a >>= 6, dc.c = (frac16)(32767 - (dc.c >> 6));
            da = dc;
            cmp16(mc_minpulse(&mc, &dc), ASM(mc_minpulse)(&ma, &da));
            cmp16(dc.a, da.a);
            cmp16(dc.b, da.b);
            cmp16(dc.c, da.c);
            cmp16(mc.e[0], ma.e[0]);
            cmp16(mc.e[2], ma.e[2]);
        }
        mc_3ph_t dc = {300, 16384, 32600}, da = dc;
        TIME(sink = mc_minpulse(&mc, &dc), cc);
        TIME(sink = ASM(mc_minpulse)(&ma, &da), ca);
    }
    row("minpulse", cc, ca, loop, bad - b0);
    for (int16_t m = 0; m < 4; m++) {
        static const char *const names[] = {"dpwm_min", "dpwm_max", "dpwm_60", "spwm"};
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            mc_svm_dpwm(&in2[i], m, &o3c);
            ASM(mc_svm_dpwm)(&in2[i], m, &o3a);
            cmp16(o3c.a, o3a.a);
            cmp16(o3c.b, o3a.b);
            cmp16(o3c.c, o3a.c);
        }
        TIME(mc_svm_dpwm(&in2[i_], m, &o3c), cc);
        TIME(ASM(mc_svm_dpwm)(&in2[i_], m, &o3a), ca);
        row(names[m], cc, ca, loop, bad - b0);
    }
    (void)sink;

    printf("total mismatches %ld\n", (long)bad);
    printf("checksum %08lx\n", (unsigned long)hash);
    return 0;
}
