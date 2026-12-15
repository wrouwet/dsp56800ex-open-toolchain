/* On the MC56F83789: every function in C and in assembly on the same
 * pseudo-random inputs (stateful ones on a sequence), outputs compared
 * bit for bit, a checksum of the C outputs (the host build prints the
 * same), and cycles per call for both (call included, loop subtracted).
 * Built for the host with -DHOST (C only, for the checksum). */
#include <stdint.h>
#include "pclib.h"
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
    {
        /* m 3: a result every 8 samples; random inputs, full-scale ones too */
        pc_thd_t tc = {3, 0, 0, 0, 0, 0, 0, 0}, ta = tc;
        for (int16_t i = 0; i < N; i++) {
            frac16 x = i % 24 < 8 ? (frac16)-32768 : in3[i].a;
            cmp16(pc_thd(&tc, x, &sc[i]), ASM(pc_thd)(&ta, x, &sc[i]));
            cmp16(tc.frms, ta.frms);
            cmp16(tc.rms, ta.rms);
            cmp16(tc.thd, ta.thd);
            if (tc.sa != ta.sa || tc.sb != ta.sb || tc.sq != ta.sq || tc.k != ta.k)
                bad++;
        }
        pc_thd_t uc = {7, 0, 0, 0, 0, 0, 0, 0}, ua = uc;
        TIME(sink = pc_thd(&uc, in3[i_].a, &sc[i_]), cc);
        TIME(sink = ASM(pc_thd)(&ua, in3[i_].a, &sc[i_]), ca);
        row("thd (m 7)", cc, ca, loop, bad - b0);
        /* the end of a period alone */
        uint32_t ce = cycles();
        uc.k = 127;
        sink = pc_thd(&uc, 1000, &sc[0]);
        ce = cycles() - ce;
        uint32_t ae = cycles();
        ua.k = 127;
        sink = ASM(pc_thd)(&ua, 1000, &sc[0]);
        ae = cycles() - ae;
        printf("%-12s C %4lu  asm %4lu  cycles (the call that ends a period)\n", "thd end",
               (unsigned long)ce, (unsigned long)ae);
    }

    b0 = bad;
    {
        pc_pmeas_t mc = {0, 0, 0, 5}, ma = mc;
        pc_pmeas_t fc = {0, 0, 0, 0}, fa = fc;
        pc_power_t oc, oa;
        for (int16_t i = 0; i < N; i++) {
            pc_pmeas(&mc, in3[i].a, in3[i].b);
            ASM(pc_pmeas)(&ma, in3[i].a, in3[i].b);
            frac16 v = i & 1 ? (frac16)-32768 : in3[i].c;
            pc_pmeas(&fc, v, (frac16)-32768);
            ASM(pc_pmeas)(&fa, v, (frac16)-32768);
            pc_pmeas_get(&mc, &oc);
            ASM(pc_pmeas_get)(&ma, &oa);
            cmp16(oc.vrms, oa.vrms);
            cmp16(oc.irms, oa.irms);
            cmp16(oc.p, oa.p);
            pc_pmeas_get(&fc, &oc);
            ASM(pc_pmeas_get)(&fa, &oa);
            cmp16(oc.vrms, oa.vrms);
            cmp16(oc.p, oa.p);
            if (mc.vv != ma.vv || mc.ii != ma.ii || mc.vi != ma.vi || fc.vi != fa.vi)
                bad++;
        }
        TIME(pc_pmeas(&mc, in3[i_].a, in3[i_].b), cc);
        TIME(ASM(pc_pmeas)(&ma, in3[i_].a, in3[i_].b), ca);
        row("pmeas (sh 5)", cc, ca, loop, bad - b0);
        b0 = bad;
        TIME(pc_pmeas_get(&mc, &oc), cc);
        TIME(ASM(pc_pmeas_get)(&ma, &oa), ca);
        cmp16(oc.vrms, oa.vrms);
    }
    row("pmeas_get", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        pc_mppt_t mc = {0, 300, -20000, 30000, 0, 0}, ma = mc;
        pc_mppt_t ec = {32700, 32767, -32768, 32767, 0, 0}, ea = ec;     /* steps past int16 */
        for (int16_t i = 0; i < N; i++) {
            frac16 v = in3[i].a, c = i & 3 ? in3[i].b : (frac16)-32768;
            cmp16(pc_mppt_po(&mc, v, c), ASM(pc_mppt_po)(&ma, v, c));
            cmp16(pc_mppt_po(&ec, v, v), ASM(pc_mppt_po)(&ea, v, v));
            if (mc.pprev != ma.pprev || mc.vprev != ma.vprev)
                bad++;
        }
        TIME(sink = pc_mppt_po(&mc, in3[i_].a, in3[i_].b), cc);
        TIME(sink = ASM(pc_mppt_po)(&ma, in3[i_].a, in3[i_].b), ca);
    }
    row("mppt_po", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        pc_mppt_t mc = {0, 300, -20000, 30000, 0, 0}, ma = mc;
        pc_mppt_t ec = {32700, 32767, -32768, 32767, 0, 0}, ea = ec;
        for (int16_t i = 0; i < N; i++) {
            frac16 v = i & 7 ? in3[i].a : in3[i > 0 ? i - 1 : 0].a;      /* some dV = 0 */
            frac16 c = i & 3 ? in3[i].b : (frac16)-32768;
            cmp16(pc_mppt_ic(&mc, v, c), ASM(pc_mppt_ic)(&ma, v, c));
            cmp16(pc_mppt_ic(&ec, (frac16)-32768, c), ASM(pc_mppt_ic)(&ea, (frac16)-32768, c));
            if (mc.pprev != ma.pprev || mc.vprev != ma.vprev)
                bad++;
        }
        TIME(sink = pc_mppt_ic(&mc, in3[i_].a, in3[i_].b), cc);
        TIME(sink = ASM(pc_mppt_ic)(&ma, in3[i_].a, in3[i_].b), ca);
    }
    row("mppt_ic", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            pc_vimp_t z = {rnd(), rnd(), (frac16)(rnd() & 0x7fff), rnd(), rnd()};
            if (i & 1)
                z.rv >>= 4, z.xv >>= 4, z.kr >>= 2, z.kx >>= 2;
            dsp_dq_t c = {rnd(), rnd()}, vc = {rnd(), rnd()}, va = vc;
            if (i & 2)
                c.d >>= 2, c.q >>= 2;
            if ((i & 63) == 9)
                c.d = c.q = (frac16)-32768, z.ith = 0, z.kr = z.kx = (frac16)-32768;
            cmp16(pc_vimp(&z, &c, &vc), ASM(pc_vimp)(&z, &c, &va));
            cmp16(vc.d, va.d);
            cmp16(vc.q, va.q);
        }
        pc_vimp_t z = {655, 1638, 4915, 16384, 32767};
        dsp_dq_t c = {16384, -8192}, vc = {29491, 0};
        TIME(sink = pc_vimp(&z, &c, &vc), cc);
        TIME(sink = ASM(pc_vimp)(&z, &c, &vc), ca);
    }
    row("vimp", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        pc_gprot_t gc, ga;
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
            cmp16(pc_gprot(&gc, v, f), ASM(pc_gprot)(&ga, v, f));
            for (int16_t k = 0; k < 8; k++)
                cmp16(gc.l[k].cnt, ga.l[k].cnt);
        }
        TIME(sink = pc_gprot(&gc, err[i_], in3[i_].c), cc);
        TIME(sink = ASM(pc_gprot)(&ga, err[i_], in3[i_].c), ca);
    }
    row("gprot", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        pc_gcurve_t gc, ga;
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
            cmp16(pc_gcurve(&gc, x), ASM(pc_gcurve)(&ga, x));
            cmp16((frac16)gc.acc, (frac16)ga.acc);
            cmp16((frac16)(gc.acc >> 16), (frac16)(ga.acc >> 16));
        }
        pc_gcurve_t g0 = {{-2621, -655, 655, 2621}, {14418, 0, 0, -14418}, 6, 0, 0};
        gc = ga = g0;
        TIME(sink = pc_gcurve(&gc, 2000), cc);
        TIME(sink = ASM(pc_gcurve)(&ga, 2000), ca);
    }
    row("gcurve", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        pc_prechg_t pc = {16384, 64, 8192, 12, 5, 0, 0, 0}, pa = pc;
        for (int16_t i = 0; i < N; i++) {
            frac16 v = (i & 1) ? in3[i].a : (frac16)(pc.vlast + (err[i] >> 6));
            cmp16(pc_prechg(&pc, v), ASM(pc_prechg)(&pa, v));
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
        TIME(sink = pc_prechg(&pc, in3[i_].a), cc);
        TIME(sink = ASM(pc_prechg)(&pa, in3[i_].a), ca);
    }
    row("prechg", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            frac16 vr = i & 4 ? (frac16)(in3[i].c & 0xff) : in3[i].c;
            if (i == 5)
                vr = (frac16)-32768;
            cmp16(pc_pfc_iref(in3[i].a, in3[i].b, vr), ASM(pc_pfc_iref)(in3[i].a, in3[i].b, vr));
            cmp16(pc_pfc_iref((frac16)-32768, err[i], vr), ASM(pc_pfc_iref)((frac16)-32768, err[i], vr));
        }
        TIME(sink = pc_pfc_iref(in3[i_].a, in3[i_].b, 20000), cc);
        TIME(sink = ASM(pc_pfc_iref)(in3[i_].a, in3[i_].b, 20000), ca);
    }
    row("pfc_iref", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        pc_pffd_t lc = {32767, 16384, 0, 31130, 0, 0}, la = lc;
        for (int16_t i = 0; i < N; i++) {
            frac16 vac = in3[i].a, vb = (i & 1) ? in3[i].b : (frac16)(in3[i].b & 0x7fff);
            frac16 ir = (i & 2) ? in3[i].c : (frac16)(lc.iprev + (in3[i].c >> 6));
            if ((i & 63) == 9)
                vac = -32768, ir = 32767, lc.iprev = la.iprev = -32768;
            lc.dpi = la.dpi = (i & 4) ? err[i] : err[i] >> 4;
            cmp16(pc_pffd(&lc, vac, vb, ir), ASM(pc_pffd)(&la, vac, vb, ir));
            cmp16(lc.iprev, la.iprev);
            if ((i & 15) == 15) {
                lc.kff = la.kff = in3[i].a;
                lc.kl = la.kl = in3[i].b;
                lc.dmin = la.dmin = (i & 16) ? -32768 : err[i] >> 2;
                lc.dmax = la.dmax = (i & 32) ? 32767 : in3[i].c;
            }
        }
        lc.dmin = la.dmin = 0, lc.dmax = la.dmax = 31130;
        TIME(sink = pc_pffd(&lc, in3[i_].a, 26214, in3[i_].c), cc);
        TIME(sink = ASM(pc_pffd)(&la, in3[i_].a, 26214, in3[i_].c), ca);
    }
    row("pffd", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        pc_pfccap_t pc = {0, 0, 0}, pa;
        for (int16_t i = 0; i < N; i++) {
            pc.kc = rnd() & 0x7fff; pc.sh = rnd() & 15;
            frac16 vac = rnd(), ir = rnd();
            pc.vprev = (i & 1) ? (frac16)(vac + (rnd() >> 6)) : rnd();
            if (i & 2)
                ir &= 0x7fff;
            if ((i & 63) == 9)
                vac = 32767, pc.vprev = (frac16)-32768, pc.kc = 32767, pc.sh = 0;
            pa = pc;
            cmp16(pc_pfccap(&pc, vac, ir), ASM(pc_pfccap)(&pa, vac, ir));
            cmp16(pc.vprev, pa.vprev);
        }
        pc.kc = pa.kc = 26050, pc.sh = pa.sh = 14;
        TIME(sink = pc_pfccap(&pc, in3[i_].a, 1000), cc);
        TIME(sink = ASM(pc_pfccap)(&pa, in3[i_].a, 1000), ca);
    }
    row("pfccap", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            pc_pfcmcm_t c = {(frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 15)};
            frac16 vo = (frac16)((rnd() & 0x7fff) | 1), vin = (frac16)(rnd() & 0x7fff), ic = rnd();
            if (i & 1)
                vin = (frac16)(vin % vo);
            if (i & 2)
                c.sh = 0;
            if ((i & 63) == 9)
                vin = 0;
            cmp16(pc_pfcmcm(&c, vin, vo, ic), ASM(pc_pfcmcm)(&c, vin, vo, ic));
        }
        pc_pfcmcm_t c = {16384, 0};
        TIME(sink = pc_pfcmcm(&c, 20000, 26214, 600), cc);
        TIME(sink = ASM(pc_pfcmcm)(&c, 20000, 26214, 600), ca);
    }
    row("pfcmcm", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            pc_crm_t cc1 = {(int16_t)(rnd() & 0x7fff), (int16_t)(rnd() & ((i & 1) ? 0x7fff : 0x3ff)), 0, 0, 0}, ca1;
            int16_t a = rnd() & 0x7fff, b = rnd() & 0x7fff;
            cc1.tmin = a < b ? a : b, cc1.tmax = a < b ? b : a;
            frac16 vin = (frac16)(rnd() & 0x7fff), vo = rnd();
            if (i & 2)
                cc1.ton >>= 6;
            if ((i & 63) == 9)
                vo = vin;
            ca1 = cc1;
            cmp16(pc_crm(&cc1, vin, vo), ASM(pc_crm)(&ca1, vin, vo));
            cmp16(cc1.toff, ca1.toff);
        }
        pc_crm_t c1 = {2000, 100, 400, 16000, 0}, c2 = c1;
        TIME(sink = pc_crm(&c1, 18000, 26214), cc);
        TIME(sink = ASM(pc_crm)(&c2, 18000, 26214), ca);
    }
    row("crm", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            pc_fsbb_t cc1 = {(frac16)(rnd() & 0x7fff), (frac16)(rnd() & ((i & 1) ? 0x7fff : 0xfff)), 0}, ca1;
            frac16 vin = rnd(), vo = rnd();
            if (i & 2)
                vin &= 0x7fff;
            if ((i & 63) == 5)
                vo = vin;
            ca1 = cc1;
            cmp16(pc_fsbb(&cc1, vin, vo), ASM(pc_fsbb)(&ca1, vin, vo));
            cmp16(cc1.dboost, ca1.dboost);
        }
        pc_fsbb_t c1 = {29491, 1638, 0}, c2 = c1;
        TIME(sink = pc_fsbb(&c1, 20000, 26214), cc);
        TIME(sink = ASM(pc_fsbb)(&c2, 20000, 26214), ca);
    }
    row("fsbb", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            pc_fcbal_t cc1 = {(frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 15), (frac16)(rnd() & 0x7fff), rnd(), 0}, ca1;
            frac16 d = rnd(), vfc = rnd(), vo = rnd();
            if (i & 1)
                d &= 0x7fff, vfc &= 0x7fff, vo &= 0x7fff;
            ca1 = cc1;
            cmp16(pc_fcbal(&cc1, d, vfc, vo), ASM(pc_fcbal)(&ca1, d, vfc, vo));
            cmp16(cc1.db, ca1.db);
        }
        pc_fcbal_t c1 = {16384, 15, 3277, 1000, 0}, c2 = c1;
        TIME(sink = pc_fcbal(&c1, 13107, 9000, 32767), cc);
        TIME(sink = ASM(pc_fcbal)(&c2, 13107, 9000, 32767), ca);
    }
    row("fcbal", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            pc_clllc_t cc1, ca1;
            for (int16_t j = 0; j < 2; j++)
                cc1.d[j].pmin = rnd(), cc1.d[j].kf = rnd(), cc1.d[j].ups = rnd(), cc1.d[j].kps = rnd(), cc1.d[j].psmax = rnd();
            cc1.per = cc1.ps = cc1.act = 0;
            ca1 = cc1;
            frac16 u = rnd(), dir = rnd();
            cmp16(pc_clllc(&cc1, u, dir), ASM(pc_clllc)(&ca1, u, dir));
            cmp16(cc1.ps, ca1.ps);
            cmp16(cc1.act, ca1.act);
        }
        pc_clllc_t c1 = {{{500, 1000, 3277, 300, 240}, {500, 1000, 3277, 300, 240}}, 0, 0, 0}, c2 = c1;
        TIME(sink = pc_clllc(&c1, 1000, -1), cc);
        TIME(sink = ASM(pc_clllc)(&c2, 1000, -1), ca);
    }
    row("clllc", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        pc_ttpfc_t tc = {1000, 300, 0, 0}, ta = tc;
        pc_ttpfc_t uc = {32767, 32767, 1, -5}, ua = uc;
        for (int16_t i = 0; i < N * 4; i++) {
            frac16 v = (i & 64) ? (frac16)(err[i & (N - 1)] >> 4) : in3[i & (N - 1)].a;
            frac16 d = in3[i & (N - 1)].b;
            cmp16(pc_ttpfc(&tc, v, d), ASM(pc_ttpfc)(&ta, v, d));
            cmp16(pc_ttpfc(&uc, err[i & (N - 1)], d), ASM(pc_ttpfc)(&ua, err[i & (N - 1)], d));
            if (tc.pol != ta.pol || tc.lim != ta.lim || uc.pol != ua.pol || uc.lim != ua.lim)
                bad++;
            if ((i & 255) == 0)
                uc.vth = ua.vth = in3[i & (N - 1)].c & 0x7fff;
        }
        TIME(sink = pc_ttpfc(&tc, 20000, err[i_]), cc);
        TIME(sink = ASM(pc_ttpfc)(&ta, 20000, err[i_]), ca);
    }
    row("ttpfc", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        pc_droop_t dc = {0, 0, 16384, 29491, 3277, 6554, 4, 0, 0}, da = dc;
        pc_droop_t gc = {0, 0, -32768, 32767, 32767, -32768, 0, 0, 0}, ga = gc;
        for (int16_t i = 0; i < N; i++) {
            pc_droop(&dc, in3[i].a, in3[i].b);
            ASM(pc_droop)(&da, in3[i].a, in3[i].b);
            gc.sh = ga.sh = i & 15;
            pc_droop(&gc, err[i], i & 2 ? (frac16)-32768 : 32767);
            ASM(pc_droop)(&ga, err[i], i & 2 ? (frac16)-32768 : 32767);
            cmp16(dc.f, da.f);
            cmp16(dc.v, da.v);
            cmp16(gc.f, ga.f);
            cmp16(gc.v, ga.v);
            if (dc.pf != da.pf || gc.qf != ga.qf)
                bad++;
        }
        TIME(pc_droop(&dc, in3[i_].a, in3[i_].b), cc);
        TIME(ASM(pc_droop)(&da, in3[i_].a, in3[i_].b), ca);
    }
    row("droop (sh 4)", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        pc_lclad_t lc = {20767, 2048, 1, 0, 0}, la = lc;
        for (int16_t i = 0; i < N; i++) {
            frac16 ur = in3[i].a, vc = (i & 1) ? in3[i].b : (frac16)(lc.vprev + (in3[i].b >> 5));
            cmp16(pc_lclad(&lc, ur, vc), ASM(pc_lclad)(&la, ur, vc));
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
        TIME(sink = pc_lclad(&lc, in3[i_].a, in3[i_].b), cc);
        TIME(sink = ASM(pc_lclad)(&la, in3[i_].a, in3[i_].b), ca);
    }
    row("lclad", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        pc_cccv_t cc1 = {{9830, 655, 0, 31130, 0, 0, 0}, {9830, 655, 0, 31130, 0, 0, 0}}, ca1 = cc1;
        pc_cccv_t cc2 = {{32767, 32767, 3, 32767, -32768, 0, 0}, {16384, 32767, 2, 20000, -20000, 0, 0}}, ca2 = cc2;
        for (int16_t i = 0; i < N; i++) {
            cmp16(pc_cccv(&cc1, in2[i].alpha, in2[i].beta), ASM(pc_cccv)(&ca1, in2[i].alpha, in2[i].beta));
            cmp16(pc_cccv(&cc2, err[i], in3[i].c), ASM(pc_cccv)(&ca2, err[i], in3[i].c));
            if (cc1.piv.integ != ca1.piv.integ || cc1.pii.integ != ca1.pii.integ ||
                cc2.piv.integ != ca2.piv.integ || cc2.pii.integ != ca2.pii.integ)
                bad++;
        }
        TIME(sink = pc_cccv(&cc1, in2[i_].alpha, in2[i_].beta), cc);
        TIME(sink = ASM(pc_cccv)(&ca1, in2[i_].alpha, in2[i_].beta), ca);
    }
    row("cccv", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        static frac16 ocv[17];
        for (int16_t j = 0; j < 17; j++)
            ocv[j] = (frac16)(j == 16 ? 32767 : j * 2048);
        pc_soc_t lc = {2, 328, 3, 0, 64, 4, ocv, 1288490189L}, la = lc;
        for (int16_t i = 0; i < N; i++) {
            frac16 x = (i & 1) ? in3[i].a : in3[i].a >> 10, v = in3[i].b;
            if ((i & 63) == 3)
                x = -32768;
            cmp16(pc_soc(&lc, x, v), ASM(pc_soc)(&la, x, v));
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
        TIME(sink = pc_soc(&lc, 0, in3[i_].b), cc);
        TIME(sink = ASM(pc_soc)(&la, 0, in3[i_].b), ca);
    }
    row("soc (rest)", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++)
            cmp16(pc_dab_phase(err[i]), ASM(pc_dab_phase)(err[i]));
        const frac16 edge[] = {0, 1, -1, 32767, -32767, -32768, 16384, -16384};
        for (int16_t i = 0; i < 8; i++)
            cmp16(pc_dab_phase(edge[i]), ASM(pc_dab_phase)(edge[i]));
        TIME(sink = pc_dab_phase(err[i_]), cc);
        TIME(sink = ASM(pc_dab_phase)(err[i_]), ca);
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
            cmp16(pc_dabeps(&dc, p, m), ASM(pc_dabeps)(&da, p, m));
            cmp16(dc, da);
        }
        frac16 dc, da;
        TIME(sink = pc_dabeps(&dc, 16384, 16384), cc);
        TIME(sink = ASM(pc_dabeps)(&da, 16384, 16384), ca);
    }
    row("dabeps", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        pc_llc_t lc = {1500, 20000, -3000, 4000, 0, 0}, la = lc;
        for (int16_t i = 0; i < N; i++) {
            frac16 u = err[i] >> (i & 7);
            cmp16(pc_llc(&lc, u), ASM(pc_llc)(&la, u));
            cmp16(lc.period, la.period);
            if ((i & 63) == 63) {
                lc.pmin = la.pmin = in3[i].a & 0x3fff;
                lc.pspan = la.pspan = in3[i].b & 0x3fff;
                lc.uoff = la.uoff = in3[i].c >> 2;
                lc.uon = la.uon = lc.uoff + (err[i] & 0x1fff);
            }
        }
        cmp16(pc_llc(&lc, (frac16)-32768), ASM(pc_llc)(&la, (frac16)-32768));
        cmp16(pc_llc(&lc, 32767), ASM(pc_llc)(&la, 32767));
        cmp16(lc.period, la.period);
        TIME(sink = pc_llc(&lc, err[i_]), cc);
        TIME(sink = ASM(pc_llc)(&la, err[i_]), ca);
    }
    row("llc", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        pc_srllc_t lc = {4, 2, 40, 50, 30, 3277, 1638, 0, 0}, la = lc;
        for (int16_t i = 0; i < N; i++) {
            uint16_t per = (i & 1) ? (uint16_t)in3[i].a : 2000 + (in3[i].a & 255);
            int16_t tbd = (i & 2) ? err[i] : err[i] >> 8;
            frac16 x = (i & 4) ? in3[i].b : in3[i].b >> 2;
            cmp16(pc_srllc(&lc, per, tbd, x), ASM(pc_srllc)(&la, per, tbd, x));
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
        TIME(sink = pc_srllc(&lc, 2000, err[i_], in3[i_].b), cc);
        TIME(sink = ASM(pc_srllc)(&la, 2000, err[i_], in3[i_].b), ca);
    }
    row("srllc", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        pc_psfb_t pc = {200, 1800, 120, -60, 400, -300, 1500, 3000, 0, 0, 0, 0}, pa = pc;
        for (int16_t i = 0; i < N; i++) {
            frac16 u = err[i], il = in3[i].a >> (i & 3);
            if ((i & 63) == 9)
                u = il = (i & 64) ? 32767 : (frac16)-32768;
            cmp16(pc_psfb(&pc, u, il), ASM(pc_psfb)(&pa, u, il));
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
        TIME(sink = pc_psfb(&pc, err[i_], in3[i_].a), cc);
        TIME(sink = ASM(pc_psfb)(&pa, err[i_], in3[i_].a), ca);
    }
    row("psfb", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        pc_pcmc_t pc = {1966, 4588, 16384, 0, 31130, 0, 0, 0}, pa = pc;
        for (int16_t i = 0; i < N; i++) {
            frac16 iref = err[i], i0 = in3[i].a;
            if ((i & 7) == 3)
                i0 = (frac16)(iref - (in3[i].b & 0xff));
            cmp16(pc_pcmc(&pc, iref, i0), ASM(pc_pcmc)(&pa, iref, i0));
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
        TIME(sink = pc_pcmc(&pc, err[i_], in3[i_].a), cc);
        TIME(sink = ASM(pc_pcmc)(&pa, err[i_], in3[i_].a), ca);
    }
    row("pcmc", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        pc_burst_t uc = {3277, 4260, 6554, 3, 5, 1, 0, 0, 0}, ua = uc;
        for (int16_t i = 0; i < N; i++) {
            frac16 u = (i & 1) ? err[i] : (frac16)(in3[i].a >> 2);
            cmp16(pc_burst(&uc, u), ASM(pc_burst)(&ua, u));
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
        TIME(sink = pc_burst(&uc, err[i_]), cc);
        TIME(sink = ASM(pc_burst)(&ua, err[i_]), ca);
    }
    row("burst", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        pc_qrv_t qc = {10, 60, 1, 0}, qa = qc;
        for (int16_t i = 0; i < N; i++) {
            int16_t treq = (i & 1) ? in3[i].a & 0x7fff : (int16_t)(300 + ((uint16_t)in3[i].a >> 6));
            int16_t td = (i & 2) ? in3[i].b & 0x7fff : (in3[i].b & 511), tr = (i & 4) ? in3[i].c & 0x7fff : (in3[i].c & 255);
            cmp16(pc_qrv(&qc, treq, td, tr), ASM(pc_qrv)(&qa, treq, td, tr));
            cmp16(qc.n, qa.n);
            if ((i & 15) == 15) {
                qc.nmax = qa.nmax = 1 + (err[i] & 15) % 15;
                qc.h = qa.h = in3[i].a & 255;
                qc.n = qa.n = (in3[i].b & 31) - 8;
            }
        }
        TIME(sink = pc_qrv(&qc, 900, 300, 100), cc);
        TIME(sink = ASM(pc_qrv)(&qa, 900, 300, 100), ca);
    }
    row("qrv", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_psr_t pc = {rnd(), (int16_t)(rnd() & 15), (int16_t)((r & 7) == 3 ? 32765 : 0), rnd(), 0, (int16_t)((r & 15) == 5)}, pa = pc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 v = (r & 1) ? rnd() : (frac16)(pc.vp - (rnd() & 0x3ff));
                cmp16(pc_psr(&pc, v), ASM(pc_psr)(&pa, v));
                cmp16(pc.k, pa.k);
                cmp16(pc.vp, pa.vp);
                cmp16(pc.vknee, pa.vknee);
                cmp16(pc.done, pa.done);
            }
        }
        pc_psr_t p1 = {328, 4, 10, 17000, 0, 0}, p2 = p1;
        TIME(sink = pc_psr(&p1, 16990), cc);
        TIME(sink = ASM(pc_psr)(&p2, 16990), ca);
    }
    row("psr", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            frac16 lo = rnd(), hi = rnd();
            if (lo > hi) {
                frac16 t = lo;
                lo = hi, hi = t;
            }
            pc_qi_t qc = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), rnd(), rnd(), rnd(), (int16_t)(r & 7),
                          (frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff), rnd(), lo, hi, rnd(), rnd(), rnd()},
                    qa;
            if ((r & 3) == 1)
                qc.ki >>= 8, qc.kp >>= 6, qc.kd >>= 6, qc.ip >>= 8;
            qa = qc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 ia = (r & 2) ? rnd() : (frac16)(qc.id + (rnd() >> 6));
                if ((n & 15) == 0) {
                    int16_t ce = (int16_t)((rnd() & 255) - 128);
                    pc_qi_ce(&qc, ce, ia);
                    ASM(pc_qi_ce)(&qa, ce, ia);
                } else
                    cmp16(pc_qi(&qc, ia), ASM(pc_qi)(&qa, ia));
                cmp16(qc.id, qa.id);
                cmp16(qc.ep, qa.ep);
                cmp16(qc.op, qa.op);
                cmp16((frac16)(qc.ip >> 16), (frac16)(qa.ip >> 16));
                cmp16((frac16)qc.ip, (frac16)qa.ip);
            }
        }
        pc_qi_t q1 = {0, 16384, 655, 0, 0, 8192, 16384, 1966, 9830, 22938, 11469, 0, 22938}, q2 = q1;
        TIME(sink = pc_qi(&q1, 11000), cc);
        TIME(sink = ASM(pc_qi)(&q2, 11000), ca);
    }
    row("qi", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t n = 0; n < N; n++) {
            pc_leddim_t lc = {rnd(), rnd(), (int16_t)(rnd() & 15), rnd(), rnd(), (int16_t)(rnd() & 15), (int16_t)(n & 1)};
            if (n & 2)
                lc.bt &= 0x3fff, lc.dmin &= 0xfff, lc.kd &= 0x7fff, lc.ki &= 0x7fff;
            frac16 b = in3[n].a, dc, da;
            cmp16(pc_leddim(&lc, b, &dc), ASM(pc_leddim)(&lc, b, &da));
            cmp16(dc, da);
        }
        pc_leddim_t l1 = {9830, 27307, 2, 655, 25600, 6, 1};
        frac16 dd;
        TIME(sink = pc_leddim(&l1, 3000, &dd), cc);
        TIME(sink = ASM(pc_leddim)(&l1, 3000, &dd), ca);
    }
    row("leddim", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_brown_t bc = {rnd(), rnd(), (int16_t)(rnd() & 3), (frac16)(rnd() & 0x7fff), rnd(), (int16_t)(rnd() & 63),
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
                cmp16(pc_brown(&bc, v), ASM(pc_brown)(&ba, v));
                cmp16(bc.pk, ba.pk);
                cmp16(bc.vpk, ba.vpk);
                cmp16(bc.sgn, ba.sgn);
                cmp16(bc.cnt, ba.cnt);
                cmp16(bc.low, ba.low);
                cmp16(bc.hc, ba.hc);
                cmp16(bc.ok, ba.ok);
            }
        }
        pc_brown_t b1 = {19661, 14746, 2, 655, 3277, 40, 800, 20000, 26000, 0, 199, 0, 1, 1}, b2 = b1;
        TIME(sink = pc_brown(&b1, 900), cc);
        TIME(sink = ASM(pc_brown)(&b2, 900), ca);
    }
    row("brown", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < N; r++) {
            pc_sync_t sc = {(frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 7), rnd(),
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
            cmp16(pc_sync(&sc, m), ASM(pc_sync)(&sa, m));
            cmp16(sc.cnt, sa.cnt);
            cmp16(sc.trim, sa.trim);
        }
        pc_sync_t s1 = {1638, 33, 1820, 1000, 590, 164, 10, 0}, s2 = s1;
        static frac16 sm[6] = {29491, 16384, 1200, 29400, 16390, 1000};
        TIME(sink = pc_sync(&s1, sm), cc);
        TIME(sink = ASM(pc_sync)(&s2, sm), ca);
    }
    row("sync", cc, ca, loop, bad - b0);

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
            pc_hrduty_t hc = {(int16_t)(rnd() & 0x7fff), lo, hi, (int16_t)(r & 4), rnd(), rnd()}, ha;
            if (r & 8)
                hc.e1 &= 0x7fff, hc.e2 &= 0x7fff, hc.per &= 0x3ff;
            ha = hc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 d = rnd();
                cmp16(pc_hrduty(&hc, d), ASM(pc_hrduty)(&ha, d));
                cmp16(hc.e1, ha.e1);
                cmp16(hc.e2, ha.e2);
            }
        }
        pc_hrduty_t h1 = {100, 0, 100, 1, 1234, 20000}, h2 = h1;
        TIME(sink = pc_hrduty(&h1, 12345), cc);
        TIME(sink = ASM(pc_hrduty)(&h2, 12345), ca);
    }
    row("hrduty", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        static pc_rcmu_t rc, ra;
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
                cmp16(pc_rcmu(&rc, i), ASM(pc_rcmu)(&ra, i));
                cmp16(rc.idx, ra.idx);
                for (int16_t j = 0; j < 4; j++)
                    cmp16(rc.cnt[j], ra.cnt[j]);
                for (int16_t k = 0; k < 16; k++)
                    cmp16(rc.ring[k], ra.ring[k]);
            }
        }
        static pc_rcmu_t r1 = {15, 0, 0, {885, 1769, 4424, 9503}, {10, 5, 1, 10}, {0}, {0}};
        for (int16_t k = 0; k < 16; k++)
            r1.ring[k] = 1638;
        ra = r1;
        TIME(sink = pc_rcmu(&r1, 1700), cc);
        TIME(sink = ASM(pc_rcmu)(&ra, 1700), ca);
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
            cmp16(pc_riso(v, rsh, rc2), ASM(pc_riso)(v, rsh, ra2));
            cmp16(rc2[0], ra2[0]);
            cmp16(rc2[1], ra2[1]);
        }
        static frac16 v1[4] = {9000, 10661, 14000, 5661}, o1[2];
        TIME(sink = pc_riso(v1, 3, o1), cc);
        TIME(sink = ASM(pc_riso)(v1, 3, o1), ca);
    }
    row("riso", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_hiccup_t hc = {rnd(), (int16_t)(rnd() & 7), (int16_t)(rnd() & 31), (frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 7),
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
                cmp16(pc_hiccup(&hc, i, vref), ASM(pc_hiccup)(&ha, i, vref));
                cmp16(hc.st, ha.st);
                cmp16(hc.cnt, ha.cnt);
                cmp16(hc.oc, ha.oc);
                cmp16(hc.ntry, ha.ntry);
                cmp16(hc.ref, ha.ref);
            }
        }
        pc_hiccup_t h1 = {26214, 3, 2000, 33, 5, 4000, 0, 100, 0, 1, 10000}, h2 = h1;
        TIME(sink = pc_hiccup(&h1, 9000, 16384), cc);
        TIME(sink = ASM(pc_hiccup)(&h2, 9000, 16384), ca);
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
            pc_lshare_t lc = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), rnd(), (frac16)(rnd() & 0x3ff), lo, hi,
                              (frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 7), (int16_t)(rnd() & 7), (int16_t)(rnd() & 1)},
                        la;
            if (r & 1)
                lc.ef &= 0x7ff;
            if ((r & 7) == 5)
                lc.cnt = 32766;
            la = lc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 io = rnd(), ib = (r & 2) ? rnd() : (frac16)(io + (rnd() >> 4) - 2048);
                cmp16(pc_lshare(&lc, io, ib), ASM(pc_lshare)(&la, io, ib));
                cmp16((frac16)(lc.t >> 16), (frac16)(la.t >> 16));
                cmp16((frac16)lc.t, (frac16)la.t);
                cmp16(lc.cnt, la.cnt);
                cmp16(lc.fault, la.fault);
            }
        }
        pc_lshare_t l1 = {0, 30, 98, 0, 655, 3277, 1000, 0, 0}, l2 = l1;
        TIME(sink = pc_lshare(&l1, 9000, 9900), cc);
        TIME(sink = ASM(pc_lshare)(&l2, 9000, 9900), ca);
    }
    row("lshare", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_lvrt_t lc = {rnd(), (frac16)(rnd() & ((r & 1) ? 0x7fff : 0xfff)), rnd(), (int16_t)((uint16_t)rnd() % 5 - 1),
                            (frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x3ff), (frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 1)},
                      la = lc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 u = rnd();
                dsp_dq_t ic = {rnd(), rnd()}, ia = ic;
                cmp16(pc_lvrt(&lc, u, &ic), ASM(pc_lvrt)(&la, u, &ia));
                cmp16(ic.d, ia.d);
                cmp16(ic.q, ia.q);
                cmp16(lc.ilim, la.ilim);
                cmp16(lc.fault, la.fault);
            }
        }
        pc_lvrt_t l1 = {16384, 1638, 16384, 2, 18022, 2, 18022, 0}, l2 = l1;
        dsp_dq_t v1 = {14746, 0}, v2 = v1;
        TIME((v1.d = 14746, v1.q = 0, sink = pc_lvrt(&l1, 8192, &v1)), cc);
        TIME((v2.d = 14746, v2.q = 0, sink = ASM(pc_lvrt)(&l2, 8192, &v2)), ca);
    }
    row("lvrt", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_apf_t pc = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), (int16_t)(rnd() & 15), rnd(), 0, 0, 0}, pa = pc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 x[4];
                for (int16_t k = 0; k < 4; k++)
                    x[k] = rnd();
                if (r & 1)
                    x[0] >>= rnd() & 15, x[1] >>= rnd() & 15;
                if ((r & 7) == 2)
                    x[0] = x[1] = x[2] = x[3] = -32768;
                dsp_2ph_t oc, oa;
                pc_apf(&pc, x, &oc);
                ASM(pc_apf)(&pa, x, &oa);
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
        pc_apf_t p1 = {0, 9, 0, 0, 0, 0}, p2 = p1;
        dsp_2ph_t o1, o2;
        TIME(pc_apf(&p1, xa, &o1), cc);
        TIME(ASM(pc_apf)(&p2, xa, &o2), ca);
    }
    row("apf", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_triac_t tc = {(frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 63), rnd(), rnd(), rnd(), (int16_t)(rnd() & 3),
                             (int16_t)(rnd() & 255), rnd(), rnd(), 0},
                       ta;
            if (r & 1)
                tc.vh &= 0x3ff, tc.step &= 0x7ff, tc.thalf &= 0xff;
            if ((r & 7) == 3)
                tc.cnt = 32766, tc.tg = rnd();
            ta = tc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 v = (r & 2) ? rnd() : (frac16)((rnd() & 0x7ff) - 1024);
                cmp16(pc_triac(&tc, v), ASM(pc_triac)(&ta, v));
                cmp16(tc.sgn, ta.sgn);
                cmp16(tc.cnt, ta.cnt);
                cmp16(tc.thalf, ta.thalf);
                cmp16(tc.c, ta.c);
                cmp16(tc.tfire, ta.tfire);
            }
        }
        pc_triac_t t1 = {1638, 5, 655, 26214, 9830, 0, 99, 100, 70, 0}, t2 = t1;
        TIME((t1.sgn = 0, t1.cnt = 99, sink = pc_triac(&t1, 3000)), cc);
        TIME((t2.sgn = 0, t2.cnt = 99, sink = ASM(pc_triac)(&t2, 3000)), ca);
    }
    row("triac", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_cellbal_t bc = {(frac16)(rnd() & 0x3ff), (frac16)(rnd() & 0x1ff), rnd(), (int16_t)((uint16_t)rnd() % 16 + 1),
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
                cmp16((frac16)pc_cellbal(&bc, v), (frac16)ASM(pc_cellbal)(&ba, v));
                cmp16(bc.nsel, ba.nsel);
                cmp16(bc.vmin, ba.vmin);
            }
        }
        static const frac16 vb[12] = {22500, 22610, 22480, 22700, 22520, 22650, 22490, 22800, 22505, 22600, 22470, 22550};
        pc_cellbal_t b1 = {66, 20, 20971, 12, 4, 0, 0, 0}, b2 = b1;
        TIME((b1.mask = 0, sink = (frac16)pc_cellbal(&b1, vb)), cc);
        TIME((b2.mask = 0, sink = (frac16)ASM(pc_cellbal)(&b2, vb)), ca);
    }
    row("cellbal", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_vshift_t vc = {(frac32)((uint32_t)(rnd() & 0x7fff) << 16 | (uint16_t)rnd()), (int16_t)(rnd() & 15), (frac16)(rnd() & 0x7fff),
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
                cmp16(pc_vshift(&vc, p), ASM(pc_vshift)(&va, p));
                cmp16(vc.cnt, va.cnt);
                cmp16(vc.dth, va.dth);
                cmp16((frac16)(vc.pref >> 16), (frac16)(va.pref >> 16));
                cmp16((frac16)vc.pref, (frac16)va.pref);
            }
        }
        pc_vshift_t v1 = {3200L << 16, 3, 1456, 8, 100, 0, 0}, v2 = v1;
        TIME(sink = pc_vshift(&v1, 3215), cc);
        TIME(sink = ASM(pc_vshift)(&v2, 3215), ca);
    }
    row("vshift", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_coil_t oc = {rnd(), rnd(), rnd(), (int16_t)((uint16_t)rnd() % 40), (int16_t)((uint16_t)rnd() % 4),
                            (int16_t)((uint16_t)rnd() % 50)},
                      oa;
            if ((r & 7) == 3)
                oc.cnt = 32767;
            oa = oc;
            for (int16_t n = 0; n < 32; n++) {
                int16_t cmd = (n & 15) == 15 ? 0 : (r & 2) ? rnd() : 1;
                frac16 vs = (r & 1) ? rnd() : (frac16)(8000 + (rnd() & 0x3fff));
                cmp16(pc_coil(&oc, cmd, vs), ASM(pc_coil)(&oa, cmd, vs));
                cmp16(oc.st, oa.st);
                cmp16(oc.cnt, oa.cnt);
            }
        }
        pc_coil_t o1 = {16384, 5734, 9557, 1000, 2, 1000}, o2 = o1;
        TIME(sink = pc_coil(&o1, 1, 18000), cc);
        TIME(sink = ASM(pc_coil)(&o2, 1, 18000), ca);
    }
    row("coil", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_dcir_t dc = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), (frac16)(rnd() & 0x7fff), rnd(), (int16_t)(rnd() & 15),
                            rnd(), rnd(), (int16_t)(rnd() & 7)},
                      da;
            if ((r & 7) == 3)
                dc.n = 32767, dc.dimin = (frac16)(rnd() & 0xff);
            da = dc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 v = (r & 2) ? rnd() : (frac16)(dc.vp + (rnd() & 0x3ff) - 512), i = rnd();
                cmp16(pc_dcir(&dc, v, i), ASM(pc_dcir)(&da, v, i));
                cmp16((frac16)dc.r, (frac16)da.r);
                cmp16(dc.n, da.n);
            }
        }
        pc_dcir_t d1 = {3277L << 16, 3277, 16384, 3, 22000, 0, 0}, d2 = d1;
        TIME((d1.vp = 22000, d1.ip = 0, sink = pc_dcir(&d1, 22300, 6000)), cc);
        TIME((d2.vp = 22000, d2.ip = 0, sink = ASM(pc_dcir)(&d2, 22300, 6000)), ca);
    }
    row("dcir", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            int32_t eq = (int32_t)((((uint32_t)(uint16_t)rnd() << 8) % 2000000UL) + 1);
            if (r & 1)
                eq = (int32_t)((uint16_t)rnd() % 30000 + 1);
            pc_epulse_t uc = {eq, (int32_t)(((int32_t)rnd() * 2) % eq), (frac16)(rnd() & 0x3ff), (int16_t)((uint16_t)rnd() % 20 + 1),
                              (int16_t)((uint16_t)rnd() % 20), (int16_t)((uint16_t)rnd() % 3 - 1)},
                        ua;
            if ((r & 7) == 3)
                uc.eq = 2147483647L - 32768, uc.acc = uc.eq - 5;
            ua = uc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 pw = rnd();
                cmp16(pc_epulse(&uc, pw), ASM(pc_epulse)(&ua, pw));
                cmp16((frac16)(uc.acc >> 16), (frac16)(ua.acc >> 16));
                cmp16((frac16)uc.acc, (frac16)ua.acc);
                cmp16(uc.cnt, ua.cnt);
            }
        }
        pc_epulse_t u1 = {1L << 28, 1000, 8, 200, 5, 1}, u2 = u1;
        TIME(sink = pc_epulse(&u1, 4000), cc);
        TIME(sink = ASM(pc_epulse)(&u2, 4000), ca);
    }
    row("epulse", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_gscan_t gc = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), rnd(), rnd(), (frac16)(rnd() & 0xfff),
                             (int16_t)((uint16_t)rnd() % 20 + 1), 0, (int16_t)(rnd() & 1), rnd(), rnd()},
                       ga;
            gc.tcnt = (int16_t)((uint16_t)rnd() % (uint16_t)gc.tper);
            ga = gc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 v = rnd(), i = rnd(), vt = rnd();
                if ((n & 15) == 3)
                    v = i = -32768;
                cmp16(pc_gscan(&gc, v, i, vt), ASM(pc_gscan)(&ga, v, i, vt));
                cmp16(gc.st, ga.st);
                cmp16(gc.tcnt, ga.tcnt);
                cmp16(gc.vs, ga.vs);
                cmp16(gc.vbest, ga.vbest);
                cmp16((frac16)(gc.pbest >> 16), (frac16)(ga.pbest >> 16));
                cmp16((frac16)gc.pbest, (frac16)ga.pbest);
            }
        }
        pc_gscan_t h1 = {100000000L, 23593, 3277, 328, 1000, 0, 1, 15000, 20000}, h2 = h1;
        TIME((h1.vs = 15000, sink = pc_gscan(&h1, 15000, 20000, 19000)), cc);
        TIME((h2.vs = 15000, sink = ASM(pc_gscan)(&h2, 15000, 20000, 19000)), ca);
    }
    row("gscan", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_jeita_t jc, ja;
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
                cmp16(pc_jeita(&jc, t), ASM(pc_jeita)(&ja, t));
                cmp16(jc.z, ja.z);
                cmp16(jc.vlim, ja.vlim);
            }
        }
        pc_jeita_t j1 = {{0, 3277, 14746, 19661}, 328, {0, 8192, 16384, 16384, 0}, {0, 27525, 27525, 26870, 0}, 0, 0}, j2 = j1;
        TIME((j1.z = 0, sink = pc_jeita(&j1, 8000)), cc);
        TIME((j2.z = 0, sink = ASM(pc_jeita)(&j2, 8000)), ca);
    }
    row("jeita", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_wind_t wc = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), (int16_t)(rnd() & 15), rnd(), rnd(),
                            (int16_t)((uint16_t)rnd() % 3), rnd(), rnd(), rnd()},
                      wa = wc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 w = rnd();
                cmp16(pc_wind(&wc, w), ASM(pc_wind)(&wa, w));
                cmp16((frac16)(wc.wf >> 16), (frac16)(wa.wf >> 16));
                cmp16((frac16)wc.wf, (frac16)wa.wf);
            }
        }
        pc_wind_t n1 = {30000L << 16, 4, 6554, 3745, 2, 29491, 32767, 31130}, n2 = n1;
        TIME(sink = pc_wind(&n1, 30000), cc);
        TIME(sink = ASM(pc_wind)(&n2, 30000), ca);
    }
    row("wind", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_chg_t gc = {rnd(), rnd(), rnd(), rnd(), rnd(), (int16_t)((uint16_t)rnd() % 8 + 1), (int16_t)((uint16_t)rnd() % 300),
                           (int16_t)((uint16_t)rnd() % 4), 0, (int16_t)((uint16_t)rnd() % 300)},
                     ga;
            gc.cnt = (int16_t)((uint16_t)rnd() % (uint16_t)gc.nterm);
            if ((r & 7) == 3)
                gc.t = 32767, gc.tmax = 32767;
            ga = gc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 v = rnd(), i = rnd();
                cmp16(pc_chg(&gc, v, i), ASM(pc_chg)(&ga, v, i));
                cmp16(gc.st, ga.st);
                cmp16(gc.cnt, ga.cnt);
                cmp16(gc.t, ga.t);
            }
        }
        pc_chg_t c1 = {19661, 1638, 16384, 819, 26870, 10, 18000, 1, 3, 100}, c2 = c1;
        TIME((c1.cnt = 3, sink = pc_chg(&c1, 27000, 700)), cc);
        TIME((c2.cnt = 3, sink = ASM(pc_chg)(&c2, 27000, 700)), ca);
    }
    row("chg", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 512; r++) {
            pc_pqref_t pc = {rnd(), rnd(), (frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 1)};
            dsp_dq_t v = {rnd(), rnd()}, oc, oa;
            if (r & 1)
                v.d >>= rnd() & 7, v.q >>= rnd() & 7;
            if (r == 3)
                v.d = v.q = pc.p = pc.q = -32768;
            pc_pqref(&pc, &v, &oc);
            ASM(pc_pqref)(&pc, &v, &oa);
            cmp16(oc.d, oa.d);
            cmp16(oc.q, oa.q);
        }
        static const pc_pqref_t r1 = {13107, 4915, 19661, 0};
        static const dsp_dq_t vv = {26206, 655};
        static dsp_dq_t o1;
        TIME(pc_pqref(&r1, &vv, &o1), cc);
        TIME(ASM(pc_pqref)(&r1, &vv, &o1), ca);
    }
    row("pqref", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_secres_t sc = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), (frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()),
                              rnd(), rnd(), rnd(), rnd(), (frac16)(rnd() & 0x7fff), (int16_t)((r & 3) != 0), 0},
                        sa = sc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 f = rnd(), v = rnd();
                cmp16(pc_secres(&sc, f, v), ASM(pc_secres)(&sa, f, v));
                cmp16(sc.dvo, sa.dvo);
                cmp16((frac16)sc.df, (frac16)sa.df);
                cmp16((frac16)sc.dv, (frac16)sa.dv);
            }
        }
        pc_secres_t e1 = {0, 0, 16384, 26214, 2000, 2000, 3277, 1, 0}, e2 = e1;
        TIME(sink = pc_secres(&e1, 16100, 26000), cc);
        TIME(sink = ASM(pc_secres)(&e2, 16100, 26000), ca);
    }
    row("secres", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_vuf_t uc = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), (int16_t)(rnd() & 15), rnd(), (int16_t)((uint16_t)rnd() % 8),
                           (int16_t)((uint16_t)rnd() % 8), (int16_t)(rnd() & 1)},
                     ua;
            if ((r & 7) == 3)
                uc.cnt = 32767;
            ua = uc;
            for (int16_t n = 0; n < 32; n++) {
                dsp_2ph_t ps = {rnd(), rnd()}, ng = {rnd(), rnd()};
                if (r & 1)
                    ng.alpha >>= rnd() & 7, ng.beta >>= rnd() & 7;
                if ((n & 15) == 5)
                    ps.alpha = ps.beta = ng.alpha = ng.beta = -32768;
                if ((n & 15) == 6)
                    ps.alpha = ps.beta = 0;
                cmp16(pc_vuf(&uc, &ps, &ng), ASM(pc_vuf)(&ua, &ps, &ng));
                cmp16((frac16)uc.uf, (frac16)ua.uf);
                cmp16(uc.cnt, ua.cnt);
                cmp16(uc.trip, ua.trip);
            }
        }
        static const dsp_2ph_t vp = {13107, 7000}, vn = {300, -200};
        pc_vuf_t f1 = {0, 8, 655, 2000, 0, 0}, f2 = f1;
        TIME(sink = pc_vuf(&f1, &vp, &vn), cc);
        TIME(sink = ASM(pc_vuf)(&f2, &vp, &vn), ca);
    }
    row("vuf", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 512; r++) {
            pc_scap_t kc = {rnd(), rnd(), (int16_t)(rnd() & 3), rnd(), 0}, ka;
            frac16 v = rnd();
            if (r == 7)
                v = kc.imax = -32768;
            ka = kc;
            cmp16(pc_scap(&kc, v), ASM(pc_scap)(&ka, v));
            cmp16(kc.plim, ka.plim);
        }
        pc_scap_t s1 = {1311, 17067, 1, 13107, 0}, s2 = s1;
        TIME(sink = pc_scap(&s1, 20000), cc);
        TIME(sink = ASM(pc_scap)(&s2, 20000), ca);
    }
    row("scap", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_arcdet_t ac = {(int32_t)(rnd() & 0x3fff), (frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()),
                              (int16_t)((uint16_t)rnd() % 12 + 1), 0, (int16_t)(rnd() & 15), rnd(), (int16_t)(rnd() & 3), rnd(),
                              (int16_t)(rnd() & 15), (int16_t)((uint16_t)rnd() % 10), (int16_t)((uint16_t)rnd() % 20 - 3),
                              (int16_t)(rnd() & 1), 0},
                        aa;
            ac.n = (int16_t)((uint16_t)rnd() % (uint16_t)ac.nf);
            if ((r & 7) == 3)
                ac.cnt = 32767, ac.ntrip = 32767;
            aa = ac;
            for (int16_t n = 0; n < 32; n++) {
                frac16 x = (r & 2) ? rnd() : (frac16)(rnd() >> 4);
                if ((n & 15) == 9)
                    x = -32768;
                cmp16(pc_arcdet(&ac, x), ASM(pc_arcdet)(&aa, x));
                cmp16((frac16)ac.acc, (frac16)aa.acc);
                cmp16((frac16)(ac.base >> 16), (frac16)(aa.base >> 16));
                cmp16((frac16)ac.base, (frac16)aa.base);
                cmp16(ac.n, aa.n);
                cmp16(ac.cnt, aa.cnt);
                cmp16(ac.e, aa.e);
            }
        }
        pc_arcdet_t d1 = {80000, 279000000L, 256, 255, 8, 16384, 2, 66, 4, 8, 2, 0, 0}, d2 = d1;
        TIME((d1.n = 255, d1.acc = 80000, sink = pc_arcdet(&d1, 300)), cc);
        TIME((d2.n = 255, d2.acc = 80000, sink = ASM(pc_arcdet)(&d2, 300)), ca);
    }
    row("arcdet", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        pc_sms_t sc = {16384, 17067, 6, 1820, 0, 0}, sa = sc;
        for (int16_t i = 0; i < N; i++) {
            frac16 th = in3[i].a, f = (i & 1) ? err[i] : (frac16)(sc.fg + (in3[i].b >> 6));
            cmp16(pc_sms(&sc, th, f), ASM(pc_sms)(&sa, th, f));
            cmp16(sc.x, sa.x);
            cmp16(sc.dth, sa.dth);
            if ((i & 15) == 15) {
                sc.fg = sa.fg = in3[i].c;
                sc.kf = sa.kf = err[i];
                sc.sh = sa.sh = in3[i].a & 15;
                sc.thm = sa.thm = (i & 32) ? (frac16)-32768 : in3[i].b & 0x7fff;
            }
        }
        TIME(sink = pc_sms(&sc, in3[i_].a, err[i_]), cc);
        TIME(sink = ASM(pc_sms)(&sa, in3[i_].a, err[i_]), ca);
    }
    row("sms", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        pc_vsg_t gc = {16384, 1000, 75, 25200, 8000, 26000, 328, 11, 0, 0, 0, 0}, ga = gc;
        for (int16_t i = 0; i < N; i++) {
            frac16 p = in3[i].a, q = in3[i].b;
            if ((i & 31) == 3)
                p = q = (i & 32) ? 32767 : (frac16)-32768;
            cmp16(pc_vsg(&gc, p, q), ASM(pc_vsg)(&ga, p, q));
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
        TIME(sink = pc_vsg(&gc, in3[i_].a, in3[i_].b), cc);
        TIME(sink = ASM(pc_vsg)(&ga, in3[i_].a, in3[i_].b), ca);
    }
    row("vsg", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        pc_ilbal_t bc, ba;
        for (int16_t i = 0; i < N; i++) {
            bc.ln = i % 3; bc.kb = err[i]; bc.sh = (i >> 2) & 3;
            bc.dmax = in3[i].c & 0x7fff; bc.d = in3[i].a;
            for (int16_t k = 0; k < 4; k++)
                bc.i[k] = err[(i + 17 * k + 3) & (N - 1)], bc.dk[k] = 0;
            if ((i & 31) == 7)
                bc.i[0] = bc.i[1] = bc.i[2] = bc.i[3] = (frac16)-32768, bc.i[i & 3] = 32767;
            ba = bc;
            pc_ilbal(&bc);
            ASM(pc_ilbal)(&ba);
            for (int16_t k = 0; k < 4; k++)
                cmp16(bc.dk[k], ba.dk[k]);
            cmp16(bc.avg, ba.avg);
        }
        bc.ln = ba.ln = 2;
        TIME(pc_ilbal(&bc), cc);
        TIME(ASM(pc_ilbal)(&ba), ca);
    }
    row("ilbal (4)", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        pc_shed_t lc = {4, 8192, 400, 3, 1, 0}, la = lc;
        uint16_t pc[8], pa[8];
        for (int16_t i = 0; i < N; i++) {
            frac16 x = (i & 1) ? in3[i].a : (frac16)(in3[i].a & 0x7fff);
            int16_t nm = lc.nmax;
            cmp16(pc_shed(&lc, x, pc), ASM(pc_shed)(&la, x, pa));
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
        TIME(sink = pc_shed(&lc, in3[i_].a, pc), cc);
        TIME(sink = ASM(pc_shed)(&la, in3[i_].a, pa), ca);
    }
    row("shed", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            dsp_3ph_t v = {rnd(), rnd(), rnd()}, c = {rnd(), rnd(), rnd()}, dc, da;
            frac16 v0 = rnd();
            if (i & 1)
                v0 >>= 4;
            if (i & 2)
                v.a >>= 1, v.b >>= 1, v.c >>= 1;
            if ((i & 63) == 9)
                v.a = v.b = v.c = 32767, v0 = 32767, c.a = c.b = c.c = 32767;
            if ((i & 63) == 10)
                v.a = (frac16)-32768, v.b = v.c = 32767, v0 = (frac16)-32768, c.a = (frac16)-32768;
            cmp16(pc_vienna(&v, &c, v0, &dc), ASM(pc_vienna)(&v, &c, v0, &da));
            cmp16(dc.a, da.a);
            cmp16(dc.b, da.b);
            cmp16(dc.c, da.c);
        }
        dsp_3ph_t v = {29490, -14745, -14745}, c = {16384, -8192, -8192}, dc;
        TIME(sink = pc_vienna(&v, &c, 0, &dc), cc);
        TIME(sink = ASM(pc_vienna)(&v, &c, 0, &dc), ca);
    }
    row("vienna", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_dcinj_t dc = {0, 0, (int16_t)((r & 15) == 5 ? 14 : (uint16_t)rnd() % 6), 0, (frac16)(rnd() & 0x7fff),
                             (frac16)(rnd() & 0x7fff), rnd(), (int16_t)((uint16_t)rnd() % 10),
                             (int16_t)((uint16_t)rnd() % 20), (int16_t)(rnd() & 1), 0},
                       da;
            dc.k = (int16_t)((uint16_t)rnd() % (uint16_t)(1 << dc.m));
            if ((r & 15) == 5)
                dc.k = (int16_t)(16383 - (rnd() & 7));
            dc.acc = (int32_t)dc.k * rnd();
            dc.u = (frac32)((((int32_t)dc.umax << 16) >> 15) * rnd());
            if ((r & 7) == 3)
                dc.cnt = 32767, dc.ntrip = 32767;
            da = dc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 x = (r & 2) ? rnd() : (frac16)(rnd() >> 4);
                if ((n & 15) == 9)
                    x = -32768;
                cmp16(pc_dcinj(&dc, x), ASM(pc_dcinj)(&da, x));
                cmp16((frac16)dc.acc, (frac16)da.acc);
                cmp16((frac16)(dc.acc >> 16), (frac16)(da.acc >> 16));
                cmp16((frac16)dc.u, (frac16)da.u);
                cmp16(dc.k, da.k);
                cmp16(dc.cnt, da.cnt);
                cmp16(dc.trip, da.trip);
                cmp16(dc.dc, da.dc);
            }
        }
        pc_dcinj_t d1 = {0, 0, 6, 0, 4096, 3277, 164, 10, 0, 0, 0}, d2 = d1;
        TIME(sink = pc_dcinj(&d1, in3[i_].a), cc);
        TIME(sink = ASM(pc_dcinj)(&d2, in3[i_].a), ca);
        row("dcinj", cc, ca, loop, bad - b0);
        TIME((d1.k = 63, sink = pc_dcinj(&d1, in3[i_].a)), cc);
        TIME((d2.k = 63, sink = ASM(pc_dcinj)(&d2, in3[i_].a)), ca);
    }
    row("dcinj (end)", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_soh_t hc = {(int32_t)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()) >> (rnd() & 15),
                           (int16_t)(rnd() & 15), (frac16)((uint16_t)rnd() % 4000 + 1), (int16_t)(rnd() & 15),
                           (frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 1), (frac16)(rnd() & 0x7fff),
                           (int16_t)((uint16_t)rnd() % 20), 0},
                     ha;
            if ((r & 7) == 3)
                hc.n = 32767;
            ha = hc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 i = (r & 2) ? rnd() : (frac16)(rnd() >> 6);
                int16_t rest = (rnd() & 3) == 0;
                frac16 sv = (frac16)(rnd() & 0x7fff);
                if ((n & 15) == 9)
                    i = -32768;
                cmp16(pc_soh(&hc, i, rest, sv), ASM(pc_soh)(&ha, i, rest, sv));
                cmp16((frac16)hc.q, (frac16)ha.q);
                cmp16((frac16)(hc.q >> 16), (frac16)(ha.q >> 16));
                cmp16(hc.s0, ha.s0);
                cmp16(hc.valid, ha.valid);
                cmp16(hc.n, ha.n);
                cmp16(hc.est, ha.est);
            }
        }
        pc_soh_t h1 = {0, 10, 6554, 2, 29491, 1, 32767, 0, 0}, h2 = h1;
        TIME(sink = pc_soh(&h1, in3[i_].a, 0, 0), cc);
        TIME(sink = ASM(pc_soh)(&h2, in3[i_].a, 0, 0), ca);
        row("soh", cc, ca, loop, bad - b0);
        TIME((h1.q = -20000000L, h1.s0 = 29491, sink = pc_soh(&h1, 0, 1, 9830)), cc);
        TIME((h2.q = -20000000L, h2.s0 = 29491, sink = ASM(pc_soh)(&h2, 0, 1, 9830)), ca);
    }
    row("soh (window)", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_sfra_t fc = {rnd(), rnd(), (frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 15), (int16_t)((uint16_t)rnd() % 20),
                            (int16_t)((uint16_t)rnd() % 100), (int16_t)((uint16_t)rnd() % 30), (int16_t)((r & 15) == 7),
                            {0, 0}, (frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()),
                            (frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()),
                            (frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()),
                            (frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd())},
                      fa;
            if ((r & 7) == 3)
                fc.s1 = 2147483647L - (rnd() & 0x7fff), fc.c2 = -2147483647L + (rnd() & 0x7fff);
            fa = fc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 x1 = rnd(), x2 = rnd();
                if ((n & 15) == 9)
                    x1 = x2 = -32768;
                cmp16(pc_sfra(&fc, x1, x2), ASM(pc_sfra)(&fa, x1, x2));
                cmp16(fc.th, fa.th);
                cmp16(fc.cnt, fa.cnt);
                cmp16(fc.done, fa.done);
                cmp16(fc.sc.sin, fa.sc.sin);
                cmp16((frac16)fc.s1, (frac16)fa.s1);
                cmp16((frac16)(fc.s1 >> 16), (frac16)(fa.s1 >> 16));
                cmp16((frac16)fc.c1, (frac16)fa.c1);
                cmp16((frac16)(fc.c1 >> 16), (frac16)(fa.c1 >> 16));
                cmp16((frac16)fc.s2, (frac16)fa.s2);
                cmp16((frac16)(fc.s2 >> 16), (frac16)(fa.s2 >> 16));
                cmp16((frac16)fc.c2, (frac16)fa.c2);
                cmp16((frac16)(fc.c2 >> 16), (frac16)(fa.c2 >> 16));
            }
            if ((r & 15) == 9)
                fc.s1 = fc.c1 = fc.s2 = fc.c2 = 0;
            if ((r & 15) == 13)
                fc.s1 = -2147483647L - 1;
            if ((r & 15) == 5)
                fc.s1 >>= 20, fc.c1 >>= 22, fc.s2 >>= 21, fc.c2 >>= 25;
            pc_sfra_res_t rc, ra;
            pc_sfra_get(&fc, &rc);
            ASM(pc_sfra_get)(&fc, &ra);
            cmp16(rc.m1, ra.m1);
            cmp16(rc.m2, ra.m2);
            cmp16(rc.ph, ra.ph);
            cmp16(rc.k, ra.k);
        }
        pc_sfra_t f1 = {0, 512, 6554, 13, 0, 8192, 0, 0, {0, 0}, 0, 0, 0, 0}, f2 = f1;
        TIME(sink = pc_sfra(&f1, in3[i_].a, in3[i_].b), cc);
        TIME(sink = ASM(pc_sfra)(&f2, in3[i_].a, in3[i_].b), ca);
        row("sfra", cc, ca, loop, bad - b0);
        pc_sfra_res_t r1, r2;
        TIME(pc_sfra_get(&f1, &r1), cc);
        TIME(ASM(pc_sfra_get)(&f2, &r2), ca);
    }
    row("sfra_get", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            frac16 a1 = rnd(), a2 = rnd();
            pc_avp_t ac = {rnd(), (frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 15), a1 < a2 ? a1 : a2,
                           a1 < a2 ? a2 : a1, (frac16)(rnd() & 0x7fff), rnd(), 0,
                           (frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd())},
                     aa;
            if ((r & 7) == 3)
                ac.slew = (frac16)(rnd() & 0xff);
            aa = ac;
            for (int16_t n = 0; n < 32; n++) {
                frac16 io = rnd();
                if ((n & 15) == 9)
                    io = -32768;
                cmp16(pc_avp(&ac, io), ASM(pc_avp)(&aa, io));
                cmp16(ac.v, aa.v);
                cmp16((frac16)ac.il, (frac16)aa.il);
                cmp16((frac16)(ac.il >> 16), (frac16)(aa.il >> 16));
            }
        }
        pc_avp_t a1 = {16384, 3277, 6, 13107, 19661, 66, 16384, 0, 0}, a2 = a1;
        TIME(sink = pc_avp(&a1, in3[i_].a), cc);
        TIME(sink = ASM(pc_avp)(&a2, in3[i_].a), ca);
    }
    row("avp", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 512; r++) {
            pc_sremu_t sc_ = {(int16_t)(rnd() & 1), (int16_t)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff),
                              (int16_t)((uint16_t)rnd() % 200), 0, 0},
                       sa;
            int16_t ton = (int16_t)(rnd() & 0x7fff);
            frac16 vin = rnd(), vout = rnd();
            if ((r & 7) == 3)
                vin = (frac16)(rnd() & 0x7fff), vout = (frac16)(rnd() & 0x7fff),
                ton = (int16_t)((uint16_t)rnd() % 2000), sc_.period = 2000;
            sa = sc_;
            cmp16(pc_sremu(&sc_, ton, vin, vout), ASM(pc_sremu)(&sa, ton, vin, vout));
            cmp16(sc_.dcm, sa.dcm);
        }
        pc_sremu_t s1 = {0, 1000, 31130, 20, 0, 0}, s2 = s1;
        TIME(sink = pc_sremu(&s1, 300, 26214, 9830), cc);
        TIME(sink = ASM(pc_sremu)(&s2, 300, 26214, 9830), ca);
    }
    row("sremu", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_rocof_t rc = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), (int16_t)(rnd() & 15),
                             (frac16)(rnd() & 0x7fff), (int16_t)((uint16_t)rnd() % 60),
                             (int16_t)((uint16_t)rnd() % 70), (int16_t)(rnd() & 1), 0},
                       ra;
            if ((r & 7) == 3)
                rc.cnt = 32767, rc.n = 32767;
            ra = rc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 f = rnd();
                if ((n & 15) == 9)
                    f = -32768;
                cmp16(pc_rocof(&rc, f), ASM(pc_rocof)(&ra, f));
                cmp16((frac16)rc.fl, (frac16)ra.fl);
                cmp16((frac16)(rc.fl >> 16), (frac16)(ra.fl >> 16));
                cmp16(rc.cnt, ra.cnt);
                cmp16(rc.trip, ra.trip);
            }
        }
        pc_rocof_t r1 = {0, 4, 884, 50, 0, 0, 0}, r2 = r1;
        TIME(sink = pc_rocof(&r1, in3[i_].a), cc);
        TIME(sink = ASM(pc_rocof)(&r2, in3[i_].a), ca);
    }
    row("rocof", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 256; r++) {
            pc_sop_t sc_ = {rnd(), rnd(), (frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff), 0, 0, 0, 0}, sa;
            frac16 ocv = rnd(), rr = (frac16)(rnd() & 0x7fff);
            if ((r & 7) == 3)
                rr = (frac16)(rnd() & 3);
            if ((r & 7) == 5)
                rr = (frac16)(rnd() & 0xfff), ocv = (frac16)(sc_.vmin + (rnd() & 0x3ff) - 0x100);
            sa = sc_;
            cmp16(pc_sop(&sc_, ocv, rr), ASM(pc_sop)(&sa, ocv, rr));
            cmp16(sc_.ichg, sa.ichg);
            cmp16(sc_.pdis, sa.pdis);
            cmp16(sc_.pchg, sa.pchg);
        }
        pc_sop_t s1 = {19661, 27525, 26214, 13107, 0, 0, 0, 0}, s2 = s1;
        TIME(sink = pc_sop(&s1, 24248, 6554), cc);
        TIME(sink = ASM(pc_sop)(&s2, 24248, 6554), ca);
    }
    row("sop", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_sagdet_t dc = {(int32_t)((uint32_t)(uint16_t)rnd() << 15 ^ (uint16_t)rnd()), (frac16)(rnd() & 0x7fff),
                              (int16_t)((uint16_t)rnd() % 10), (int16_t)((uint16_t)rnd() % 12), (int16_t)(rnd() & 15),
                              (frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff), (int16_t)((uint16_t)rnd() % 30),
                              (int16_t)((uint16_t)rnd() % 40), (int16_t)(rnd() & 7)},
                        da;
            if ((r & 7) == 3)
                dc.cf = dc.cs = 32767, dc.nf = dc.ns = 32767;
            da = dc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 v = rnd(), ve = rnd();
                if ((n & 15) == 9)
                    v = -32768;
                if ((n & 3) == 1)
                    ve = (frac16)(v + (int16_t)((uint16_t)rnd() % 2000) - 1000);
                cmp16(pc_sagdet(&dc, v, ve), ASM(pc_sagdet)(&da, v, ve));
                cmp16(dc.cf, da.cf);
                cmp16(dc.cs, da.cs);
                cmp16((frac16)dc.ms, (frac16)da.ms);
                cmp16((frac16)(dc.ms >> 16), (frac16)(da.ms >> 16));
            }
        }
        pc_sagdet_t s1 = {687194767L, 4915, 3, 0, 9, 16687, 20395, 50, 0, 0}, s2 = s1;
        TIME(sink = pc_sagdet(&s1, in3[i_].a, in3[i_].b), cc);
        TIME(sink = ASM(pc_sagdet)(&s2, in3[i_].a, in3[i_].b), ca);
    }
    row("sagdet", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_fan_t fc, fa;
            frac16 *w = &fc.ton;
            for (int16_t j = 0; j < 16; j++)
                w[j] = rnd();
            fc.sh = rnd() & 15;
            fc.step = (frac16)(rnd() & 0x7fff);
            fc.nkick = (int16_t)(rnd() & 7);
            fc.nst = (int16_t)((uint16_t)rnd() % 8);
            fc.kc = (int16_t)(rnd() % 4);
            if ((r & 7) == 5)
                fc.cnt = 32767, fc.kp = -32768;
            fa = fc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 t = rnd(), spd = rnd();
                if ((n & 15) == 9)
                    t = -32768;
                cmp16(pc_fan(&fc, t, spd), ASM(pc_fan)(&fa, t, spd));
                cmp16(fc.on, fa.on);
                cmp16(fc.kc, fa.kc);
                cmp16(fc.cnt, fa.cnt);
                cmp16(fc.fault, fa.fault);
            }
        }
        pc_fan_t f1 = {7373, 5734, 6554, 19114, 3, 9830, 32767, 100, 33, 3277, 200, 1, 0, 0, 0, 16384}, f2 = f1;
        TIME(sink = pc_fan(&f1, in3[i_].a, in3[i_].b), cc);
        TIME(sink = ASM(pc_fan)(&f2, in3[i_].a, in3[i_].b), ca);
    }
    row("fan", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            pc_sstart_t sc = {(frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff), rnd(),
                              (int16_t)(1 + (uint16_t)rnd() % 30), rnd(), rnd(), (int16_t)((uint16_t)rnd() % 30),
                              (int16_t)(rnd() & 3), rnd(), (int16_t)((uint16_t)rnd() % 32),
                              (int16_t)((r & 3) == 1 ? 32767 : (uint16_t)rnd() % 30), 0, 0, 0},
                        sa;
            sa = sc;
            for (int16_t n = 0; n < 32; n++) {
                int16_t en = (rnd() & 31) != 7;
                frac16 vo = (n & 1) ? rnd() : (frac16)(sc.vref + (int16_t)((uint16_t)rnd() % 2000) - 1000);
                if ((n & 15) == 9)
                    vo = (n & 16) ? 32767 : (frac16)-32768;
                cmp16(pc_sstart(&sc, en, vo), ASM(pc_sstart)(&sa, en, vo));
                cmp16(sc.st, sa.st);
                cmp16(sc.cnt, sa.cnt);
                cmp16(sc.ucnt, sa.ucnt);
                cmp16((int16_t)(sc.pg | sc.sr << 1 | sc.fault << 2), (int16_t)(sa.pg | sa.sr << 1 | sa.fault << 2));
            }
        }
        pc_sstart_t s1 = {26214, 33, 655, 100, 29491, 22938, 20, 2, 26214, 0, 0, 0, 1, 0}, s2 = s1;
        TIME(sink = pc_sstart(&s1, 1, (frac16)(26214 + (in3[i_].a >> 6))), cc);
        TIME(sink = ASM(pc_sstart)(&s2, 1, (frac16)(26214 + (in3[i_].a >> 6))), ca);
    }
    row("sstart (regulating)", cc, ca, loop, bad - b0);
    (void)sink;

    printf("total mismatches %ld\n", (long)bad);
    printf("checksum %08lx\n", (unsigned long)hash);
    return 0;
}
