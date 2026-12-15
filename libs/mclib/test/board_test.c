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
        static dsp_3ph_t dt[N];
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
            dsp_3ph_t d = {(frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff)};
            dsp_3ph_t c = {rnd(), rnd(), rnd()};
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
        mc_decoup_t kc = {0, 0, 0, 0, {0, 0}};
        dsp_dq_t uc = {0, 0}, ua = uc;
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
        mc_torque_t tk = {0, 0, 0};
        for (int16_t i = 0; i < N; i++) {
            tk.psi = err[i]; tk.dl = in3[i].c; tk.sh = i & 3;
            if ((i & 63) == 9)
                tk.psi = 32767, tk.dl = (frac16)-32768;
            dsp_dq_t id = {in2[i].alpha, err[(i + 13) & (N - 1)]};
            if ((i & 63) == 9)
                id.d = (frac16)-32768, id.q = (frac16)-32768;
            cmp16(mc_torque(&tk, &id), ASM(mc_torque)(&tk, &id));
        }
        dsp_dq_t id = {in2[0].alpha, err[1]};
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
            dsp_dq_t v = {rnd(), rnd()};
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
        dsp_dq_t v = {1000, 20000};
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
        mc_sinenc_t ec = {FRAC16(0.05), FRAC16(-0.03), 20480, 18204, FRAC16(0.1), 0, 0, 0}, ea = ec;
        for (int16_t i = 0; i < N; i++) {
            uint16_t cnt = (uint16_t)(in3[i].c >> 4);
            cmp16(mc_sinenc(&ec, in3[i].a, in3[i].b, cnt), ASM(mc_sinenc)(&ea, in3[i].a, in3[i].b, cnt));
            cmp16((frac16)ec.cnt, (frac16)ea.cnt);
            cmp16(ec.phi, ea.phi);
            cmp16(ec.amp2, ea.amp2);
        }
        TIME(sink = mc_sinenc(&ec, in3[i_].a, in3[i_].b, (uint16_t)i_), cc);
        TIME(sink = ASM(mc_sinenc)(&ea, in3[i_].a, in3[i_].b, (uint16_t)i_), ca);
    }
    row("sinenc", cc, ca, loop, bad - b0);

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
            dsp_dq_t id = {err[i], in3[i].a};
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
        dsp_dq_t id = {err[3], in3[3].a};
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
            const dsp_dq_t *v = (const dsp_dq_t *)&in3[i], *c = (const dsp_dq_t *)&in3[(i + 7) & (N - 1)].b;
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
        dsp_dq_t tv = {1000, 19000}, ti = {-3000, 9000};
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
            dsp_dq_t u = {in2[i].alpha, in2[i].beta};
            if (i & 16)
                u.d = u.q = (frac16)-32768;
            cmp16(mc_fw(&fc, &u), ASM(mc_fw)(&fa, &u));
            cmp16(mc_fw(&gc, &u), ASM(mc_fw)(&ga, &u));
            if (fc.pi.integ != fa.pi.integ || gc.pi.integ != ga.pi.integ)
                bad++;
        }
        TIME(sink = mc_fw(&fc, (const dsp_dq_t *)&in2[i_]), cc);
        TIME(sink = ASM(mc_fw)(&fa, (const dsp_dq_t *)&in2[i_]), ca);
    }
    row("fw", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            mc_dtcv_t cc1 = {(frac16)(rnd() & ((i & 1) ? 0x7fff : 0x3ff)), (frac16)(rnd() & ((i & 2) ? 0x7fff : 0x3ff)),
                             (int16_t)(rnd() & 1), (int16_t)((rnd() & 0x7fff) % 3 - 1), (int16_t)(rnd() & 7), 0}, ca1;
            dsp_2ph_t p = {rnd(), rnd()};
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
        dsp_2ph_t p = {-9000, 12000};
        TIME(sink = mc_dtcv(&c1, &p, 30, 200), cc);
        TIME(sink = ASM(mc_dtcv)(&c2, &p, 30, 200), ca);
    }
    row("dtcv", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            mc_rzpwm_t cc1 = {(uint16_t)rnd(), (frac16)(rnd() & 0x7fff), 0}, ca1 = cc1;
            dsp_3ph_t dc = {(frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff)}, da = dc;
            cmp16(mc_rzpwm(&cc1, &dc), ASM(mc_rzpwm)(&ca1, &da));
            cmp16(dc.a, da.a);
            cmp16(dc.b, da.b);
            cmp16(dc.c, da.c);
            cmp16((int16_t)cc1.x, (int16_t)ca1.x);
            cmp16(cc1.q, ca1.q);
        }
        mc_rzpwm_t c1 = {1, 32767, 0}, c2 = c1;
        dsp_3ph_t d1 = {20000, 12000, 15000}, d2 = d1;
        TIME(sink = mc_rzpwm(&c1, &d1), cc);
        TIME(sink = ASM(mc_rzpwm)(&c2, &d2), ca);
    }
    row("rzpwm", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t i = 0; i < N; i++) {
            mc_srm_t cc1 = {rnd(), rnd(), (frac16)(rnd() & ((i & 1) ? 0x7fff : 0x3ff)), (int16_t)(rnd() & 7)}, ca1;
            dsp_3ph_t ip = {rnd(), rnd(), rnd()};
            frac16 th = rnd(), ir = rnd();
            if (i & 2)
                ip.a = (frac16)(ir + (rnd() & 0x7ff) - 1024), ip.b = (frac16)(ir + (rnd() & 0x7ff) - 1024),
                ip.c = (frac16)(ir + (rnd() & 0x7ff) - 1024);
            ca1 = cc1;
            cmp16(mc_srm(&cc1, &ip, th, ir), ASM(mc_srm)(&ca1, &ip, th, ir));
            cmp16(cc1.g, ca1.g);
        }
        mc_srm_t c1 = {-3277, 24576, 655, 1}, c2 = c1;
        dsp_3ph_t ip = {16000, 300, 9000};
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
            dsp_3ph_t x = in3[i];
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
        for (int16_t i = 0; i < N; i++) {
            dsp_3ph_t d = in3[(i + 1) & (N - 1)];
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
        dsp_3ph_t yc, ya;
        for (int16_t i = 0; i < N; i++) {
            dsp_3ph_t x = in3[i];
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
        dsp_3ph_t yc, ya;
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
            dsp_3ph_t d = {in3[i].a & 0x7fff, in3[i].b & 0x7fff, in3[i].c & 0x7fff};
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
            dsp_3ph_t rc, ra;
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
        dsp_3ph_t rc;
        TIME(mc_1sh_cur(&oc, err[i_], in3[i_].a, &rc), cc);
        TIME(ASM(mc_1sh_cur)(&oc, err[i_], in3[i_].a, &rc), ca);
    }
    row("1sh_cur", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        mc_dtc_t c1 = {655, 16384, 3}, c2 = {32767, 32767, 4}, c3 = {0, -32768, 0};
        for (int16_t i = 0; i < N; i++) {
            const mc_dtc_t *c = i & 1 ? &c1 : i & 2 ? &c2 : &c3;
            dsp_3ph_t dc = in3[(i + 3) & (N - 1)], da;
            dc.a &= 0x7fff; dc.b &= 0x7fff; dc.c &= 0x7fff;
            da = dc;
            mc_deadtime(c, &in3[i], &dc);
            ASM(mc_deadtime)(c, &in3[i], &da);
            cmp16(dc.a, da.a);
            cmp16(dc.b, da.b);
            cmp16(dc.c, da.c);
        }
        dsp_3ph_t dc = {16384, 16384, 16384}, da = dc;
        TIME(mc_deadtime(&c1, &in3[i_], &dc), cc);
        TIME(ASM(mc_deadtime)(&c1, &in3[i_], &da), ca);
    }
    row("deadtime", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_angchk_t ac = {(frac32)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), rnd(), rnd(),
                              (int16_t)(rnd() & 15), (int16_t)((uint16_t)rnd() % 20 - 3), (int16_t)((uint16_t)rnd() % 20),
                              (int16_t)(rnd() & 1), 0},
                        aa;
            if ((r & 7) == 3)
                ac.cnt = 32767, ac.nmax = 32767;
            if ((r & 7) == 5)
                ac.wmin = (frac16)(rnd() & 0x3fff);
            aa = ac;
            for (int16_t n = 0; n < 32; n++) {
                uint16_t t1 = (uint16_t)rnd(), t2 = (uint16_t)rnd();
                frac16 w = rnd();
                if ((n & 15) == 9)
                    w = -32768, t2 = (uint16_t)(t1 + 32768u);
                cmp16(mc_angchk(&ac, t1, t2, w), ASM(mc_angchk)(&aa, t1, t2, w));
                cmp16((frac16)ac.o, (frac16)aa.o);
                cmp16((frac16)(ac.o >> 16), (frac16)(aa.o >> 16));
                cmp16(ac.cnt, aa.cnt);
                cmp16(ac.fault, aa.fault);
                cmp16(ac.d, aa.d);
            }
        }
        mc_angchk_t c1 = {0, 3641, 1638, 10, 50, 0, 0, 0}, c2 = c1;
        TIME(sink = mc_angchk(&c1, (uint16_t)in3[i_].a, (uint16_t)in3[i_].b, 6554), cc);
        TIME(sink = ASM(mc_angchk)(&c2, (uint16_t)in3[i_].a, (uint16_t)in3[i_].b, 6554), ca);
    }
    row("angchk", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 256; r++) {
            mc_ctune_t t = {(frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 15),
                            (frac16)(rnd() & 0x7fff)};
            if ((r & 7) == 1)
                t.wc = (frac16)(rnd() & 0x3ff);
            dsp_pi_t pc = {1, 2, 3, 4, 5, 6, 7}, pa = pc;
            cmp16(mc_ctune(&t, &pc), ASM(mc_ctune)(&t, &pa));
            cmp16(pc.kp, pa.kp);
            cmp16(pc.ki, pa.ki);
            cmp16(pc.sh, pa.sh);
            cmp16(pc.upper, pa.upper);
        }
        mc_ctune_t t1 = {3277, 25600, 7, 1638};
        dsp_pi_t p1, p2;
        TIME(sink = mc_ctune(&t1, &p1), cc);
        TIME(sink = ASM(mc_ctune)(&t1, &p2), ca);
    }
    row("ctune", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_fid_t fc = {(int32_t)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()),
                           (int32_t)((uint32_t)(uint16_t)rnd() << 16 | (uint16_t)rnd()), (int16_t)(rnd() & 15),
                           (int16_t)(rnd() & 15), (frac16)(rnd() & 0x7fff), 0},
                     fa;
            if ((r & 7) == 3)
                fc.tcl = 2147483647L - (rnd() & 0x7fff), fc.kbl = -2147483647L + (rnd() & 0x7fff);
            if ((r & 7) == 5)
                fc.wmin = (frac16)(rnd() & 0xff);
            fa = fc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 w = rnd(), t = rnd();
                if ((n & 15) == 9)
                    w = t = -32768;
                cmp16(mc_fid(&fc, w, t), ASM(mc_fid)(&fa, w, t));
                cmp16(fc.e, fa.e);
                cmp16((frac16)fc.tcl, (frac16)fa.tcl);
                cmp16((frac16)(fc.tcl >> 16), (frac16)(fa.tcl >> 16));
                cmp16((frac16)fc.kbl, (frac16)fa.kbl);
                cmp16((frac16)(fc.kbl >> 16), (frac16)(fa.kbl >> 16));
            }
        }
        mc_fid_t f1 = {0, 0, 12, 10, 1638, 0}, f2 = f1;
        TIME(sink = mc_fid(&f1, in3[i_].a, in3[i_].b), cc);
        TIME(sink = ASM(mc_fid)(&f2, in3[i_].a, in3[i_].b), ca);
    }
    row("fid", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_gfd_t gc = {(int32_t)((uint32_t)(uint16_t)rnd() << 15 ^ (uint16_t)rnd()), (int16_t)(rnd() & 15),
                           (frac16)(rnd() & 0x7fff), (int16_t)((uint16_t)rnd() % 50), (frac16)(rnd() & 0x7fff),
                           (int16_t)((uint16_t)rnd() % 20), (int16_t)((uint16_t)rnd() % 60),
                           (int16_t)((uint16_t)rnd() % 30), (int16_t)(rnd() & 3), 0},
                     ga;
            if ((r & 7) == 3)
                gc.clo = gc.chi = 32767, gc.nlo = gc.nhi = 32767;
            ga = gc;
            for (int16_t n = 0; n < 32; n++) {
                dsp_3ph_t i = in3[(r * 32 + n) & (N - 1)];
                if ((r & 3) == 1)
                    i.c = (frac16)(-i.a - i.b + (rnd() & 255) - 128);
                cmp16(mc_gfd(&gc, &i), ASM(mc_gfd)(&ga, &i));
                cmp16(gc.i0, ga.i0);
                cmp16(gc.clo, ga.clo);
                cmp16(gc.chi, ga.chi);
                cmp16((frac16)gc.m, (frac16)ga.m);
                cmp16((frac16)(gc.m >> 16), (frac16)(ga.m >> 16));
            }
        }
        mc_gfd_t g1 = {0, 6, 655, 500, 9830, 3, 0, 0, 0, 0}, g2 = g1;
        TIME(sink = mc_gfd(&g1, &in3[i_]), cc);
        TIME(sink = ASM(mc_gfd)(&g2, &in3[i_]), ca);
    }
    row("gfd", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_spdlim_t lc = {(frac16)(rnd() & 0x7fff), (frac16)(rnd() & 0x7fff), (int16_t)(rnd() & 15),
                              (frac16)(rnd() & 0x7fff), (int16_t)((uint16_t)rnd() % 30),
                              (int16_t)((uint16_t)rnd() % 40), (int16_t)(rnd() & 1), 0},
                        la;
            if ((r & 7) == 3)
                lc.cnt = 32767, lc.n = 32767;
            la = lc;
            for (int16_t n = 0; n < 32; n++) {
                frac16 t = rnd(), w = rnd();
                if ((n & 15) == 9)
                    w = -32768;
                if ((n & 15) == 10)
                    t = -32768;
                cmp16(mc_spdlim(&lc, t, w), ASM(mc_spdlim)(&la, t, w));
                cmp16(lc.lim, la.lim);
                cmp16(lc.cnt, la.cnt);
                cmp16(lc.trip, la.trip);
            }
        }
        mc_spdlim_t l1 = {19661, 32767, 4, 22938, 20, 0, 0, 0}, l2 = l1;
        TIME(sink = mc_spdlim(&l1, in3[i_].a, in3[i_].b), cc);
        TIME(sink = ASM(mc_spdlim)(&l2, in3[i_].a, in3[i_].b), ca);
    }
    row("spdlim", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_dcbrake_t bc = {(int16_t)((uint16_t)rnd() % 50), (frac16)(rnd() & 0x7fff),
                               (frac16)(1 + (uint16_t)rnd() % 3000), (frac16)(rnd() & 0x7fff),
                               (int16_t)((uint16_t)rnd() % 50), (frac16)(rnd() & 0x7fff),
                               (int16_t)((uint16_t)rnd() % 6), (int16_t)((uint16_t)rnd() % 40),
                               (frac16)(rnd() & 0x7fff)},
                         ba;
            ba = bc;
            for (int16_t n = 0; n < 64; n++) {
                int16_t cmd = (rnd() & 31) != 7;
                frac16 w = (n & 1) ? rnd() : (frac16)((int16_t)((uint16_t)rnd() % 2000) - 1000);
                if ((n & 15) == 9)
                    w = -32768;
                cmp16(mc_dcbrake(&bc, cmd, w), ASM(mc_dcbrake)(&ba, cmd, w));
                cmp16(bc.st, ba.st);
                cmp16(bc.cnt, ba.cnt);
            }
        }
        mc_dcbrake_t d1 = {200, 19661, 328, 328, 100, 3277, 3, 0, 19661}, d2 = d1;
        TIME(sink = mc_dcbrake(&d1, 1, in3[i_].a), cc);
        TIME(sink = ASM(mc_dcbrake)(&d2, 1, in3[i_].a), ca);
    }
    row("dcbrake", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        mc_therm_t tc = {8192, 27984, 1000, 224, 110, 14, 14, 28, 4096, 25395, 22938, 0, 0, 0, 0, 0}, ta;
        ta = tc;
        for (int16_t i = 0; i < N; i++) {
            frac16 w = (i & 3) == 2 ? (frac16)-32768 : in3[i].c;
            cmp16(mc_therm(&tc, in3[i].a, in3[i].b, w), ASM(mc_therm)(&ta, in3[i].a, in3[i].b, w));
            cmp16(tc.tf, ta.tf);
            cmp16(tc.trip, ta.trip);
            cmp16((int16_t)tc.rw, (int16_t)ta.rw);
            cmp16((int16_t)tc.rf, (int16_t)ta.rf);
            if ((i & 15) == 15) {
                frac16 *fc = &tc.kcu, *fa = &ta.kcu;
                for (int16_t j = 0; j < 11; j++)
                    fc[j] = fa[j] = (j & 1) ? rnd() : (frac16)(rnd() & 0x3ff);
                tc.rw = ta.rw = (int32_t)(((uint32_t)rnd() << 16) | (uint16_t)rnd());
                tc.rf = ta.rf = (int32_t)(((uint32_t)rnd() << 16) | (uint16_t)rnd());
            }
        }
        TIME(sink = mc_therm(&tc, in3[i_].a, in3[i_].b, in3[i_].c), cc);
        TIME(sink = ASM(mc_therm)(&ta, in3[i_].a, in3[i_].b, in3[i_].c), ca);
    }
    row("therm", cc, ca, loop, bad - b0);

    b0 = bad;
    {
        for (int16_t r = 0; r < 64; r++) {
            mc_hbrake_t hc = {(int16_t)((uint16_t)rnd() % 30), (int16_t)((uint16_t)rnd() % 30),
                              (frac16)(rnd() & 0x7fff), (int16_t)((uint16_t)rnd() % 30),
                              (int16_t)((uint16_t)rnd() % 30), (int16_t)((uint16_t)rnd() % 40),
                              (int16_t)((uint16_t)rnd() % 6), (int16_t)((uint16_t)rnd() % 40), (int16_t)(rnd() & 1),
                              (int16_t)((r & 3) == 1 ? 32767 : (uint16_t)rnd() % 50), (int16_t)((r & 7) == 1)},
                        ha;
            ha = hc;
            for (int16_t n = 0; n < 64; n++) {
                int16_t in = rnd() & 3;
                if ((rnd() & 7) != 0)
                    in = (int16_t)((in & 2) | 1);
                frac16 w = (n & 1) ? rnd() : (frac16)((int16_t)((uint16_t)rnd() % 2000) - 1000);
                if ((n & 15) == 9)
                    w = -32768;
                cmp16(mc_hbrake(&hc, in, w), ASM(mc_hbrake)(&ha, in, w));
                cmp16(hc.st, ha.st);
                cmp16(hc.cnt, ha.cnt);
                cmp16(hc.fcnt, ha.fcnt);
            }
        }
        mc_hbrake_t h1 = {50, 40, 328, 20, 40, 60, 4, 0, 1, 0, 0}, h2 = h1;
        TIME(sink = mc_hbrake(&h1, 2, in3[i_].a), cc);
        TIME(sink = ASM(mc_hbrake)(&h2, 2, in3[i_].a), ca);
    }
    row("hbrake (stopping)", cc, ca, loop, bad - b0);
    (void)sink;

    printf("total mismatches %ld\n", (long)bad);
    printf("checksum %08lx\n", (unsigned long)hash);
    return 0;
}
