/* On the target: every function in C and (on the 56800EF) in EFPU
 * assembly on the same pseudo-random inputs, outputs compared bit for bit,
 * a checksum of the C outputs' bit patterns (the host build prints the
 * same: the EFPU, soft float and SSE all round like IEEE single), and
 * cycles per call (call included, loop subtracted).
 * Built for the host with -DHOST (C only, for the checksum). On the EX
 * (soft float) the assembly is skipped. */
#include <stdint.h>
#include "flib.h"
#ifdef HOST
#include <stdio.h>
#define cycles() 0UL
#define board_init()
#else
#include "board.h"
#endif

#define N 64
static uint32_t lcg = 12345;
/* uniform in lo .. hi, from 24 random bits (exact in float) */
static float frnd(float lo, float hi)
{
    lcg = lcg * 1664525u + 1013904223u;
    return lo + (hi - lo) * ((float)(lcg >> 8) * (1.0f / 16777216.0f));
}

static uint32_t hash = 2166136261u;
static uint32_t bits(float f)
{
    union { float f; uint32_t u; } u = {f};
    return u.u;
}
static void hf(float v)
{
    uint32_t b = bits(v);
    hash = (hash ^ (b & 0xffff)) * 16777619u;
    hash = (hash ^ (b >> 16)) * 16777619u;
}

static int32_t bad;
static void cmpf(float c, float a)
{
    if (bits(c) != bits(a))
        bad++;
    hf(c);
}

#if defined(HOST) || defined(C_ONLY) || !defined(__DSP56800EF__)
#define ASM(f) f
#define HAVE_ASM 0
#else
#define ASM(f) f##_asm
#define HAVE_ASM 1
#endif

#define TIME(stmt, out) do { uint32_t t0_ = cycles(); \
        for (int16_t i_ = 0; i_ < N; i_++) { stmt; } \
        out = (cycles() - t0_); } while (0)

static void row(const char *name, uint32_t cc, uint32_t ca, uint32_t loop, int32_t mism)
{
    printf("%-14s C %5lu  asm %5lu  cycles/call   mismatches %ld\n", name,
           (unsigned long)((cc - loop) / N), (unsigned long)(HAVE_ASM ? (ca - loop) / N : 0),
           (long)mism);
}

static float xa[N], xb[N], xc[N], th[N];
static f32_3ph_t i3[N];
static f32_2ph_t v2[N];
static f32_sincos_t sc[N];
static f32_dq_t dq[N];
static float outc[N], outa[N];
static volatile float sink;

int main(void)
{
    board_init();
    for (int16_t i = 0; i < N; i++) {
        xa[i] = frnd(-2.0f, 2.0f);
        xb[i] = frnd(-2.0f, 2.0f);
        xc[i] = frnd(0.001f, 100.0f);
        th[i] = frnd(-3.14159f, 3.14159f);
        i3[i].a = frnd(-1.0f, 1.0f);
        i3[i].b = frnd(-1.0f, 1.0f);
        i3[i].c = -i3[i].a - i3[i].b;
        v2[i].alpha = frnd(-0.6f, 0.6f);
        v2[i].beta = frnd(-0.6f, 0.6f);
        dsp_sincos_f32(th[i], &sc[i]);
        dq[i].d = frnd(-1.0f, 1.0f);
        dq[i].q = frnd(-1.0f, 1.0f);
    }
    uint32_t t, ta, loop;
    int32_t b0;
    TIME(sink = xa[i_], loop);

    /* dot product: lengths 1 .. N */
    b0 = bad;
    for (int16_t n = 1; n <= N; n++)
        cmpf(dsp_dot_f32(xa, xb, n), ASM(dsp_dot_f32)(xa, xb, n));
    TIME(sink = dsp_dot_f32(xa, xb, 16), t);
    TIME(sink = ASM(dsp_dot_f32)(xa, xb, 16), ta);
    row("dot (16)", t, ta, loop, bad - b0);

    /* FIR, 9 taps, in blocks of 16 (history carried across) */
    {
        static const float h[9] = {0.02f, -0.05f, 0.1f, 0.2f, 0.46f, 0.2f, 0.1f, -0.05f, 0.02f};
        float zc[8] = {0}, za[8] = {0};
        dsp_fir_f32_t fc = {h, zc, 9}, fa = {h, za, 9};
        b0 = bad;
        for (int16_t k = 0; k < N; k += 16) {
            dsp_fir_f32(&fc, xa + k, outc + k, 16);
            ASM(dsp_fir_f32)(&fa, xa + k, outa + k, 16);
        }
        for (int16_t i = 0; i < N; i++)
            cmpf(outc[i], outa[i]);
        t = cycles();
        dsp_fir_f32(&fc, xa, outc, N);
        t = cycles() - t;
        ta = cycles();
        ASM(dsp_fir_f32)(&fa, xa, outa, N);
        ta = cycles() - ta;
        row("fir 9 (/smp)", t, ta, 0, bad - b0);
    }

    /* biquad cascade, 2 sections */
    {
        static const float coef[10] = {0.0675f, 0.135f, 0.0675f, -1.143f, 0.413f,
                                       0.2f, -0.3f, 0.2f, -0.9f, 0.3f};
        float sc_[4] = {0}, sa_[4] = {0};
        dsp_biquad_f32_t bc = {coef, sc_, 2}, ba = {coef, sa_, 2};
        b0 = bad;
        dsp_biquad_f32(&bc, xa, outc, N);
        ASM(dsp_biquad_f32)(&ba, xa, outa, N);
        for (int16_t i = 0; i < N; i++)
            cmpf(outc[i], outa[i]);
        t = cycles();
        dsp_biquad_f32(&bc, xa, outc, N);
        t = cycles() - t;
        ta = cycles();
        ASM(dsp_biquad_f32)(&ba, xa, outa, N);
        ta = cycles() - ta;
        row("biquad 2 (/smp)", t, ta, 0, bad - b0);
    }

    {
        float yc = 0, ya = 0;
        b0 = bad;
        for (int16_t i = 0; i < N; i++)
            cmpf(dsp_lpf1_f32(&yc, 0.05f, xa[i]), ASM(dsp_lpf1_f32)(&ya, 0.05f, xa[i]));
        TIME(sink = dsp_lpf1_f32(&yc, 0.05f, xa[i_]), t);
        TIME(sink = ASM(dsp_lpf1_f32)(&ya, 0.05f, xa[i_]), ta);
        row("lpf1", t, ta, loop, bad - b0);
    }

    {
        f32_sincos_t oc, oa;
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            dsp_sincos_f32(th[i], &oc);
            ASM(dsp_sincos_f32)(th[i], &oa);
            cmpf(oc.sin, oa.sin);
            cmpf(oc.cos, oa.cos);
        }
        TIME(dsp_sincos_f32(th[i_], &oc), t);
        TIME(ASM(dsp_sincos_f32)(th[i_], &oa), ta);
        row("sincos", t, ta, loop, bad - b0);
    }

    b0 = bad;
    for (int16_t i = 0; i < N; i++)
        cmpf(dsp_atan2_f32(xa[i], xb[i]), ASM(dsp_atan2_f32)(xa[i], xb[i]));
    {
        /* zeros, axes, the diagonal and the tan(pi/8) fold */
        static const float sp[][2] = {{0.0f, 0.0f}, {-0.0f, 0.0f}, {0.0f, -1.0f}, {-0.0f, -1.0f}, {1.0f, 0.0f},
                                      {-1.0f, -0.0f}, {1.0f, 1.0f}, {-1.0f, -1.0f}, {0.414213562f, 1.0f},
                                      {-2.0f, 0.828427125f}, {1e-30f, -1e30f}};
        for (int16_t i = 0; i < (int16_t)(sizeof sp / sizeof sp[0]); i++)
            cmpf(dsp_atan2_f32(sp[i][0], sp[i][1]), ASM(dsp_atan2_f32)(sp[i][0], sp[i][1]));
    }
    TIME(sink = dsp_atan2_f32(xa[i_], xb[i_]), t);
    TIME(sink = ASM(dsp_atan2_f32)(xa[i_], xb[i_]), ta);
    row("atan2", t, ta, loop, bad - b0);

    {
        f32_sincos_t oc, oa;
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            dsp_sincos_crd_f32(th[i], &oc);
            ASM(dsp_sincos_crd_f32)(th[i], &oa);
            cmpf(oc.sin, oa.sin);
            cmpf(oc.cos, oa.cos);
        }
        TIME(dsp_sincos_crd_f32(th[i_], &oc), t);
        TIME(ASM(dsp_sincos_crd_f32)(th[i_], &oa), ta);
        row("sincos crd", t, ta, loop, bad - b0);
    }

    {
        float mc, ma;
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            cmpf(dsp_atan2_crd_f32(xa[i], xb[i], &mc), ASM(dsp_atan2_crd_f32)(xa[i], xb[i], &ma));
            cmpf(mc, ma);
        }
        static const float sp[][2] = {{0.0f, 0.0f}, {-0.0f, 0.0f}, {0.0f, -1.0f}, {-0.0f, -1.0f}, {1.0f, 0.0f},
                                      {-1.0f, -0.0f}, {1.0f, 1.0f}, {-1.0f, -1.0f}, {3e-20f, -1e-20f},
                                      {-2e30f, 0.8e30f}, {1e-30f, -1e30f}};
        for (int16_t i = 0; i < (int16_t)(sizeof sp / sizeof sp[0]); i++) {
            cmpf(dsp_atan2_crd_f32(sp[i][0], sp[i][1], &mc), ASM(dsp_atan2_crd_f32)(sp[i][0], sp[i][1], &ma));
            cmpf(mc, ma);
            cmpf(dsp_atan2_crd_f32(sp[i][0], sp[i][1], 0), ASM(dsp_atan2_crd_f32)(sp[i][0], sp[i][1], 0));
        }
        TIME(sink = dsp_atan2_crd_f32(xa[i_], xb[i_], &mc), t);
        TIME(sink = ASM(dsp_atan2_crd_f32)(xa[i_], xb[i_], &ma), ta);
        row("atan2 crd", t, ta, loop, bad - b0);
    }

    b0 = bad;
    for (int16_t i = 0; i < N; i++)
        cmpf(dsp_sqrt_f32(xc[i]), dsp_sqrt_f32(xc[i]));
    TIME(sink = dsp_sqrt_f32(xc[i_]), t);
    row("sqrt", t, t, loop, bad - b0);

    {
        f32_2ph_t oc, oa;
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            mc_clarke_f32(&i3[i], &oc);
            ASM(mc_clarke_f32)(&i3[i], &oa);
            cmpf(oc.alpha, oa.alpha);
            cmpf(oc.beta, oa.beta);
        }
        TIME(mc_clarke_f32(&i3[i_], &oc), t);
        TIME(ASM(mc_clarke_f32)(&i3[i_], &oa), ta);
        row("clarke", t, ta, loop, bad - b0);
    }
    {
        f32_dq_t oc, oa;
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            mc_park_f32(&v2[i], &sc[i], &oc);
            ASM(mc_park_f32)(&v2[i], &sc[i], &oa);
            cmpf(oc.d, oa.d);
            cmpf(oc.q, oa.q);
        }
        TIME(mc_park_f32(&v2[i_], &sc[i_], &oc), t);
        TIME(ASM(mc_park_f32)(&v2[i_], &sc[i_], &oa), ta);
        row("park", t, ta, loop, bad - b0);
    }
    {
        f32_2ph_t oc, oa;
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            mc_park_inv_f32(&dq[i], &sc[i], &oc);
            ASM(mc_park_inv_f32)(&dq[i], &sc[i], &oa);
            cmpf(oc.alpha, oa.alpha);
            cmpf(oc.beta, oa.beta);
        }
        TIME(mc_park_inv_f32(&dq[i_], &sc[i_], &oc), t);
        TIME(ASM(mc_park_inv_f32)(&dq[i_], &sc[i_], &oa), ta);
        row("park_inv", t, ta, loop, bad - b0);
    }
    {
        f32_3ph_t oc, oa;
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            mc_svm_f32(&v2[i], &oc);
            ASM(mc_svm_f32)(&v2[i], &oa);
            cmpf(oc.a, oa.a);
            cmpf(oc.b, oa.b);
            cmpf(oc.c, oa.c);
        }
        TIME(mc_svm_f32(&v2[i_], &oc), t);
        TIME(ASM(mc_svm_f32)(&v2[i_], &oa), ta);
        row("svm", t, ta, loop, bad - b0);
    }
    {
        mc_pi_f32_t pc = {1.5f, 0.2f, -1.0f, 1.0f, 0.0f}, pa = pc;
        b0 = bad;
        for (int16_t i = 0; i < N; i++)
            cmpf(mc_pi_f32(&pc, xa[i]), ASM(mc_pi_f32)(&pa, xa[i]));
        TIME(sink = mc_pi_f32(&pc, xa[i_]), t);
        TIME(sink = ASM(mc_pi_f32)(&pa, xa[i_]), ta);
        row("pi", t, ta, loop, bad - b0);
    }
    {
        mc_ramp_f32_t r = {0.05f, 0.1f, 0.0f};
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            float v = mc_ramp_f32(&r, xa[i / 8]);
            cmpf(v, v);
        }
        TIME(sink = mc_ramp_f32(&r, xa[i_]), t);
        row("ramp", t, t, loop, bad - b0);
    }
    {
        mc_pll_f32_t p = {{0.2f, 0.01f, -0.5f, 0.5f, 0.0f}, 0.0f, 0.0f}, pa = p;
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            f32_2ph_t v = {sc[i].cos, sc[i].sin};
            mc_pll_f32(&p, &v);
            ASM(mc_pll_f32)(&pa, &v);
            cmpf(p.theta, pa.theta);
            cmpf(p.w, pa.w);
            cmpf(p.pi.i, pa.pi.i);
        }
        TIME(mc_pll_f32(&p, &v2[i_]), t);
        TIME(ASM(mc_pll_f32)(&pa, &v2[i_]), ta);
        row("pll", t, ta, loop, bad - b0);
    }
    {
        mc_foc_f32_t f = {{0.8f, 0.05f, -0.5f, 0.5f, 0.0f}, {0.8f, 0.05f, -0.5f, 0.5f, 0.0f},
                          0.0f, 0.3f, {0, 0}, {0, 0}};
        f32_3ph_t d;
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            mc_foc_f32(&f, &i3[i], th[i], &d);
            cmpf(d.a, d.a);
            cmpf(d.b, d.b);
            cmpf(d.c, d.c);
        }
        TIME(mc_foc_f32(&f, &i3[i_], th[i_], &d), t);
        row("foc step", t, t, loop, bad - b0);
    }
    {
        pc_2p2z_f32_t cc = {0.9f, -1.2f, 0.4f, -1.1f, 0.15f, -2.0f, 2.0f, 0, 0, 0, 0}, ca = cc;
        b0 = bad;
        for (int16_t i = 0; i < N; i++)
            cmpf(pc_2p2z_f32(&cc, xa[i]), ASM(pc_2p2z_f32)(&ca, xa[i]));
        TIME(sink = pc_2p2z_f32(&cc, xa[i_]), t);
        TIME(sink = ASM(pc_2p2z_f32)(&ca, xa[i_]), ta);
        row("2p2z", t, ta, loop, bad - b0);
    }
    {
        pc_3p3z_f32_t c = {0.9f, -1.2f, 0.4f, 0.05f, -1.1f, 0.15f, 0.02f, -2.0f, 2.0f,
                           0, 0, 0, 0, 0, 0}, ca = c;
        b0 = bad;
        for (int16_t i = 0; i < N; i++)
            cmpf(pc_3p3z_f32(&c, xa[i]), ASM(pc_3p3z_f32)(&ca, xa[i]));
        TIME(sink = pc_3p3z_f32(&c, xa[i_]), t);
        TIME(sink = ASM(pc_3p3z_f32)(&ca, xa[i_]), ta);
        row("3p3z", t, ta, loop, bad - b0);
    }
    {
        float ms = 0, msa = 0;
        b0 = bad;
        for (int16_t i = 0; i < N; i++)
            cmpf(pc_rms_f32(&ms, 0.02f, xa[i]), ASM(pc_rms_f32)(&msa, 0.02f, xa[i]));
        TIME(sink = pc_rms_f32(&ms, 0.02f, xa[i_]), t);
        TIME(sink = ASM(pc_rms_f32)(&msa, 0.02f, xa[i_]), ta);
        row("rms", t, ta, loop, bad - b0);
    }
    b0 = bad;
    for (int16_t i = 0; i < N; i++) {
        float r = pc_pfc_iref_f32(xa[i], xb[i], xc[i], 1.0f);
        cmpf(r, r);
    }
    TIME(sink = pc_pfc_iref_f32(xa[i_], xb[i_], xc[i_], 1.0f), t);
    row("pfc_iref", t, t, loop, bad - b0);

    {
        dsp_pid_f32_t pc = {0.8f, 0.05f, 0.3f, 0.6f, -1.5f, 1.5f, 0, 0, 0}, pa = pc;
        b0 = bad;
        for (int16_t i = 0; i < N; i++)
            cmpf(dsp_pid_f32(&pc, xa[i]), ASM(dsp_pid_f32)(&pa, xa[i]));
        TIME(sink = dsp_pid_f32(&pc, xa[i_]), t);
        TIME(sink = ASM(dsp_pid_f32)(&pa, xa[i_]), ta);
        row("pid", t, ta, loop, bad - b0);
    }
    {
        mc_bemf_f32_t o = {{0.5f, 0.05f, -2, 2, 0}, {0.5f, 0.05f, -2, 2, 0}, 0.98f, 0.05f, 0.02f,
                           {0, 0}, {0, 0}, {0, 0}, {0, 0}},
                      oa = o;
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            o.i.d = oa.i.d = xa[i] * 0.1f, o.i.q = oa.i.q = xb[i] * 0.1f, o.u = oa.u = dq[i];
            float a = mc_bemf_f32(&o);
            cmpf(a, ASM(mc_bemf_f32)(&oa));
            cmpf(o.iest.d, oa.iest.d);
            cmpf(o.iest.q, oa.iest.q);
            cmpf(o.e.d, oa.e.d);
            cmpf(o.pid.i, oa.pid.i);
            cmpf(o.piq.i, oa.piq.i);
        }
        TIME(sink = mc_bemf_f32(&o), t);
        TIME(sink = ASM(mc_bemf_f32)(&oa), ta);
        row("bemf obs", t, ta, loop, bad - b0);
    }
    b0 = bad;
    for (int16_t i = 0; i < N; i++)
        cmpf(mc_mtpa_f32(xc[i] * 0.01f, xa[i]), ASM(mc_mtpa_f32)(xc[i] * 0.01f, xa[i]));
    TIME(sink = mc_mtpa_f32(xc[i_], xa[i_]), t);
    TIME(sink = ASM(mc_mtpa_f32)(xc[i_], xa[i_]), ta);
    row("mtpa", t, ta, loop, bad - b0);
    {
        mc_fw_f32_t fc = {{0.0f, 0.05f, -0.6f, 0.0f, 0.0f}, 0.55f}, fa = fc;
        b0 = bad;
        for (int16_t i = 0; i < N; i++)
            cmpf(mc_fw_f32(&fc, &dq[i]), ASM(mc_fw_f32)(&fa, &dq[i]));
        TIME(sink = mc_fw_f32(&fc, &dq[i_]), t);
        TIME(sink = ASM(mc_fw_f32)(&fa, &dq[i_]), ta);
        row("fw", t, ta, loop, bad - b0);
    }
    {
        pc_mppt_f32_t m = {20.0f, 0.1f, 5.0f, 40.0f, 0, 0}, ma = m;
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            /* every 4th voltage repeats the last one (dv = 0) */
            float vin = (i & 3) == 2 ? m.vprev : xc[i] * 0.4f;
            float v = pc_mppt_po_f32(&m, vin, xa[i] + 4.0f);
            cmpf(v, ASM(pc_mppt_po_f32)(&ma, vin, xa[i] + 4.0f));
            cmpf(m.pprev, ma.pprev);
        }
        TIME(sink = pc_mppt_po_f32(&m, xc[i_], xa[i_]), t);
        TIME(sink = ASM(pc_mppt_po_f32)(&ma, xc[i_], xa[i_]), ta);
        row("mppt p&o", t, ta, loop, bad - b0);
    }
    {
        /* 3 points (start, settling, accumulating, done), then the result */
        static const float ws[3] = {0.0490874f, 0.392699f, 1.9635f};
        b0 = bad;
        for (int16_t k = 0; k < 3; k++) {
            pc_sfra_f32_t f, fa;
            pc_sfra_f32_start(&f, ws[k], 0.2f, 5, N - 8);
            fa = f;
            for (int16_t i = 0; i < N; i++) {
                cmpf(pc_sfra_f32(&f, xa[i], xb[i]), pc_sfra_f32(&fa, xa[i], xb[i]));
                cmpf(f.c, fa.c);
                cmpf(f.s, fa.s);
                cmpf(f.s1, fa.s1);
                cmpf(f.c2, fa.c2);
                if (f.done != fa.done || f.cnt != fa.cnt)
                    bad++;
            }
            cmpf(f.c1, fa.c1);
            cmpf(f.s2, fa.s2);
            pc_sfra_f32_res_t r;
            pc_sfra_f32_get(&f, &r);
            cmpf(r.gain, r.gain);
            cmpf(r.phase, r.phase);
        }
        pc_sfra_f32_t f;
        pc_sfra_f32_start(&f, 0.1f, 0.2f, 0, 30000);
        TIME(sink = pc_sfra_f32(&f, xa[i_], xb[i_]), t);
        row("sfra", t, t, loop, bad - b0);
    }
    {
        mc_fid_f32_t f = {0.05f, 0.2f, 0.01f, 0.02f, 0.1f, 0}, fa = f;
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            /* w spans the band and both signs */
            cmpf(mc_fid_f32(&f, xa[i] * 0.5f, xb[i]), mc_fid_f32(&fa, xa[i] * 0.5f, xb[i]));
            cmpf(f.tc, fa.tc);
            cmpf(f.kb, fa.kb);
        }
        TIME(sink = mc_fid_f32(&f, xa[i_], xb[i_]), t);
        row("fid", t, t, loop, bad - b0);
    }
    {
        pc_avp_f32_t a = {1.0f, 0.1f, 0.2f, 0.85f, 1.1f, 0.01f, 1.0f, 0.0f}, aa = a;
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            float io = (i & 7) < 4 ? xa[i] * 2.0f : 3.0f;
            cmpf(pc_avp_f32(&a, io), pc_avp_f32(&aa, io));
            cmpf(a.il, aa.il);
        }
        TIME(sink = pc_avp_f32(&a, xa[i_]), t);
        row("avp", t, t, loop, bad - b0);
    }
    {
        /* the current is switched off for 16 of every 32 calls: the
         * winding crosses tlim and thys both ways */
        mc_therm_f32_t hc = {0.3f, 0.004f, 0.01f, 3.0f, 0.3f, 0.1f, 0.1f, 0.01f, 25.0f, 40.0f, 35.0f,
                             25.0f, 25.0f, 0}, ha = hc;
        static const f32_dq_t off = {0.0f, 0.0f};
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            const f32_dq_t *ii = (i & 16) ? &off : &dq[i];
            cmpf(mc_therm_f32(&hc, ii, xa[i]), mc_therm_f32(&ha, ii, xa[i]));
            cmpf(hc.tf, ha.tf);
            cmpf((float)hc.trip, (float)ha.trip);
        }
        TIME(sink = mc_therm_f32(&hc, &dq[i_], xa[i_]), t);
        row("therm", t, t, loop, bad - b0);
    }

    b0 = bad;
    for (int16_t n = 0; n <= N; n += 7)
        cmpf(dsp_goertzel_f32(xa, n, 1.2f), ASM(dsp_goertzel_f32)(xa, n, 1.2f));
    t = cycles();
    sink = dsp_goertzel_f32(xa, N, 1.2f);
    t = cycles() - t;
    ta = cycles();
    sink = ASM(dsp_goertzel_f32)(xa, N, 1.2f);
    ta = cycles() - ta;
    row("goertzel(/smp)", t, ta, 0, bad - b0);
    {
        float wc[8] = {0}, zc[8] = {0}, wa[8] = {0}, za[8] = {0};
        dsp_lms_f32_t lc = {wc, zc, 8, 0.02f}, la = {wa, za, 8, 0.02f};
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            float d = xa[i] * 0.5f - xb[i] * 0.25f;
            cmpf(dsp_lms_f32(&lc, xb[i], d), ASM(dsp_lms_f32)(&la, xb[i], d));
        }
        for (int16_t j = 0; j < 8; j++)
            cmpf(wc[j], wa[j]);
        TIME(sink = dsp_lms_f32(&lc, xa[i_], xb[i_]), t);
        TIME(sink = ASM(dsp_lms_f32)(&la, xa[i_], xb[i_]), ta);
        row("lms (8 taps)", t, ta, loop, bad - b0);
    }
    {
        mc_smo_f32_t o = {0.05f, 0.002f, 0.5f, 0.05f, 0.1f, {0, 0}, {0, 0}, {0, 0}}, oa = o;
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            f32_2ph_t cur = {xa[i] * 0.1f, xb[i] * 0.1f};
            float a = mc_smo_f32(&o, &v2[i], &cur);
            cmpf(a, ASM(mc_smo_f32)(&oa, &v2[i], &cur));
            cmpf(o.iest.alpha, oa.iest.alpha);
            cmpf(o.iest.beta, oa.iest.beta);
            cmpf(o.z.beta, oa.z.beta);
            cmpf(o.e.alpha, oa.e.alpha);
        }
        TIME(sink = mc_smo_f32(&o, &v2[i_], &v2[(i_ + 1) & (N - 1)]), t);
        TIME(sink = ASM(mc_smo_f32)(&oa, &v2[i_], &v2[(i_ + 1) & (N - 1)]), ta);
        row("smo", t, ta, loop, bad - b0);
    }

    /* ---- vectors (flib_vector.h): lengths 0, 1, 7, 16, N; timed at 16 ---- */
#define VSZ(body) do { static const int16_t sz_[] = {0, 1, 7, 16, N}; \
        for (int16_t z_ = 0; z_ < 5; z_++) { int16_t n = sz_[z_]; body; } } while (0)
#define VCMP(n) do { for (int16_t k_ = 0; k_ < (n); k_++) cmpf(outc[k_], outa[k_]); } while (0)
    /* y = f(a, b) element-wise; asm form if it has one (else the C twice) */
#define VBIN(name, fc, fa) do { b0 = bad; \
        VSZ(fc(xa, xb, outc, n); fa(xa, xb, outa, n); VCMP(n)); \
        TIME(fc(xa, xb, outc, 16), t); TIME(fa(xa, xb, outa, 16), ta); \
        row(name, t, ta, loop, bad - b0); } while (0)
    VBIN("vadd (16)", dsp_vadd_f32, ASM(dsp_vadd_f32));
    VBIN("vsub (16)", dsp_vsub_f32, ASM(dsp_vsub_f32));
    VBIN("vmul (16)", dsp_vmul_f32, ASM(dsp_vmul_f32));
    b0 = bad;
    VSZ(dsp_vscale_f32(xa, 1.7f, outc, n); ASM(dsp_vscale_f32)(xa, 1.7f, outa, n); VCMP(n));
    TIME(dsp_vscale_f32(xa, 1.7f, outc, 16), t);
    TIME(ASM(dsp_vscale_f32)(xa, 1.7f, outa, 16), ta);
    row("vscale (16)", t, ta, loop, bad - b0);
    b0 = bad;
    VSZ(dsp_voffset_f32(xa, -0.3f, outc, n); dsp_voffset_f32(xa, -0.3f, outa, n); VCMP(n));
    TIME(dsp_voffset_f32(xa, -0.3f, outc, 16), t);
    row("voffset (16)", t, t, loop, bad - b0);
    b0 = bad;
    VSZ(for (int16_t k = 0; k < n; k++) outc[k] = outa[k] = xb[k];
        dsp_vaxpy_f32(0.7f, xa, outc, n); ASM(dsp_vaxpy_f32)(0.7f, xa, outa, n); VCMP(n));
    TIME(dsp_vaxpy_f32(0.7f, xa, outc, 16), t);
    TIME(ASM(dsp_vaxpy_f32)(0.7f, xa, outa, 16), ta);
    row("vaxpy (16)", t, ta, loop, bad - b0);
    b0 = bad;
    VSZ(dsp_vabs_f32(xa, outc, n); dsp_vneg_f32(xa, outa, n);       /* C only: hashed */
        for (int16_t k = 0; k < n; k++) { hf(outc[k]); hf(outa[k]); });
    TIME(dsp_vabs_f32(xa, outc, 16), t);
    TIME(dsp_vneg_f32(xa, outa, 16), ta);
    row("vabs/vneg (16)", t, ta, loop, bad - b0);
    b0 = bad;
    VSZ(dsp_vclip_f32(xa, -0.8f, 1.1f, outc, n); ASM(dsp_vclip_f32)(xa, -0.8f, 1.1f, outa, n); VCMP(n));
    TIME(dsp_vclip_f32(xa, -0.8f, 1.1f, outc, 16), t);
    TIME(ASM(dsp_vclip_f32)(xa, -0.8f, 1.1f, outa, 16), ta);
    row("vclip (16)", t, ta, loop, bad - b0);
    b0 = bad;
    VSZ(dsp_vfill_f32(xa[3], outc, n); dsp_vcopy_f32(outc, outa, n); VCMP(n));
    TIME(dsp_vfill_f32(1.5f, outc, 16), t);
    TIME(dsp_vcopy_f32(xa, outa, 16), ta);
    row("vfill/vcopy", t, ta, loop, bad - b0);
    /* reductions */
#define VRED(name, fc, fa) do { b0 = bad; VSZ(cmpf(fc(xa, n), fa(xa, n))); \
        TIME(sink = fc(xa, 16), t); TIME(sink = fa(xa, 16), ta); \
        row(name, t, ta, loop, bad - b0); } while (0)
    VRED("vsum (16)", dsp_vsum_f32, ASM(dsp_vsum_f32));
    VRED("vpower (16)", dsp_vpower_f32, ASM(dsp_vpower_f32));
    VRED("vmean (16)", dsp_vmean_f32, dsp_vmean_f32);
    VRED("vrms (16)", dsp_vrms_f32, dsp_vrms_f32);
    VRED("vvar (16)", dsp_vvar_f32, dsp_vvar_f32);
    VRED("vstd (16)", dsp_vstd_f32, dsp_vstd_f32);
    {
        int16_t ic, ia;
        /* repeated values: the first occurrence wins */
        float rep[8] = {0.5f, -1.0f, 2.0f, 2.0f, -2.0f, 0.0f, -0.0f, 2.0f};
        b0 = bad;
        VSZ(cmpf(dsp_vmax_f32(xa, n, &ic), ASM(dsp_vmax_f32)(xa, n, &ia)); if (ic != ia) bad++);
        cmpf(dsp_vmax_f32(rep, 8, &ic), ASM(dsp_vmax_f32)(rep, 8, &ia));
        if (ic != ia || ic != 2)
            bad++;
        cmpf(dsp_vmax_f32(rep + 5, 2, &ic), ASM(dsp_vmax_f32)(rep + 5, 2, &ia));      /* 0, -0 */
        cmpf(dsp_vmax_f32(rep + 6, 2, (int16_t *)0), ASM(dsp_vmax_f32)(rep + 6, 2, (int16_t *)0));
        hf((float)ic);
        TIME(sink = dsp_vmax_f32(xa, 16, &ic), t);
        TIME(sink = ASM(dsp_vmax_f32)(xa, 16, &ia), ta);
        row("vmax (16)", t, ta, loop, bad - b0);
        b0 = bad;
        VSZ(cmpf(dsp_vmin_f32(xa, n, &ic), dsp_vmin_f32(xa, n, &ia)); hf((float)ic);
            cmpf(dsp_vabsmax_f32(xa, n, &ic), dsp_vabsmax_f32(xa, n, &ia)); hf((float)ic));
        TIME(sink = dsp_vmin_f32(xa, 16, &ic), t);
        TIME(sink = dsp_vabsmax_f32(xa, 16, &ia), ta);
        row("vmin/vabsmax", t, ta, loop, bad - b0);
    }
    /* complex (n complex elements: 2n floats, N / 2 at most) */
    b0 = bad;
    VSZ(if (n <= N / 2) { dsp_cmagsq_f32(xa, outc, n); ASM(dsp_cmagsq_f32)(xa, outa, n); VCMP(n); });
    TIME(dsp_cmagsq_f32(xa, outc, 16), t);
    TIME(ASM(dsp_cmagsq_f32)(xa, outa, 16), ta);
    row("cmagsq (16)", t, ta, loop, bad - b0);
    b0 = bad;
    VSZ(if (n <= N / 2) { dsp_cmag_f32(xa, outc, n); dsp_cmag_f32(xa, outa, n); VCMP(n); });
    TIME(dsp_cmag_f32(xa, outc, 16), t);
    row("cmag (16)", t, t, loop, bad - b0);
    b0 = bad;
    VSZ(if (n <= N / 2) { dsp_cmul_f32(xa, xb, outc, n); ASM(dsp_cmul_f32)(xa, xb, outa, n); VCMP(2 * n); });
    TIME(dsp_cmul_f32(xa, xb, outc, 16), t);
    TIME(ASM(dsp_cmul_f32)(xa, xb, outa, 16), ta);
    row("cmul (16)", t, ta, loop, bad - b0);
    b0 = bad;
    /* C only: hashed */
    VSZ(if (n <= N / 2) { dsp_cmulconj_f32(xa, xb, outc, n); for (int16_t k = 0; k < 2 * n; k++) hf(outc[k]);
        dsp_cmulreal_f32(xa, xb, outc, n); for (int16_t k = 0; k < 2 * n; k++) hf(outc[k]);
        dsp_cconj_f32(xb, outc, n); for (int16_t k = 0; k < 2 * n; k++) hf(outc[k]);
        float dc[2]; dsp_cdot_f32(xa, xb, n, dc); hf(dc[0]); hf(dc[1]); });
    TIME(dsp_cmulconj_f32(xa, xb, outc, 16), t);
    TIME({ float dc_[2]; dsp_cdot_f32(xa, xb, 16, dc_); sink = dc_[0]; }, ta);
    row("cmulconj/cdot", t, ta, loop, bad - b0);
#undef VSZ
#undef VCMP
#undef VBIN
#undef VRED

    /* ---- filters, batch 2 (flib_filter.h) ---- */
    {
        static const float h[12] = {0.01f, -0.03f, 0.07f, 0.12f, 0.2f, 0.26f, 0.2f, 0.12f, 0.07f, -0.03f,
                                    0.01f, 0.005f};
        float z[12] = {0};
        dsp_firdec_f32_t fd = {h, z, 12, 4};
        b0 = bad;
        dsp_firdec_f32(&fd, xa, outc, N);
        for (int16_t i = 0; i < N / 4; i++) hf(outc[i]);
        t = cycles();
        dsp_firdec_f32(&fd, xa, outc, N);
        t = cycles() - t;
        row("firdec 12/4", t / (N / 4) * N, t / (N / 4) * N, 0, bad - b0);   /* per output */
        float zi[4] = {0};
        dsp_firint_f32_t fi = {h, zi, 12, 3};
        static float yi[3 * 16];
        dsp_firint_f32(&fi, xa, yi, 16);
        for (int16_t i = 0; i < 48; i++) hf(yi[i]);
        t = cycles();
        dsp_firint_f32(&fi, xa, yi, 16);
        t = cycles() - t;
        row("firint 12/3", t / 48 * N, t / 48 * N, 0, bad - b0);       /* per output */
    }
    {
        float co[10], sc1[8] = {0}, sa1[8] = {0};
        dsp_biquad_design_f32(BQ_LPF, 0.05f, 0.707f, 0.0f, co);
        dsp_biquad_design_f32(BQ_PEAK, 0.12f, 2.0f, 6.0f, co + 5);
        for (int16_t k = 0; k < 10; k++) hf(co[k]);
        dsp_biquad1_f32_t bc = {co, sc1, 2}, ba = {co, sa1, 2};
        b0 = bad;
        dsp_biquad1_f32(&bc, xa, outc, N);
        ASM(dsp_biquad1_f32)(&ba, xa, outa, N);
        for (int16_t i = 0; i < N; i++) cmpf(outc[i], outa[i]);
        for (int16_t k = 0; k < 8; k++) cmpf(sc1[k], sa1[k]);
        t = cycles();
        dsp_biquad1_f32(&bc, xa, outc, N);
        t = cycles() - t;
        ta = cycles();
        ASM(dsp_biquad1_f32)(&ba, xa, outa, N);
        ta = cycles() - ta;
        row("biquad1 2 (/smp)", t, ta, 0, bad - b0);
        b0 = bad;
        for (int16_t ty = BQ_LPF; ty <= BQ_APF; ty++) {
            dsp_biquad_design_f32(ty, 0.031f * (float)(ty + 1), 0.5f + 0.3f * (float)ty, -9.0f + 3.0f * (float)ty, co);
            for (int16_t k = 0; k < 5; k++) hf(co[k]);
        }
        TIME(dsp_biquad_design_f32(BQ_PEAK, 0.1f, 1.0f, xa[i_], co), t);
        row("bq design", t, t, loop, bad - b0);
    }
    {
        static float cv[N + 16], ca[N + 16];
        static const int16_t nas[4] = {1, 5, 17, 40}, nbs[4] = {1, 9, 3, 16};
        b0 = bad;
        for (int16_t k = 0; k < 4; k++) {
            dsp_conv_f32(xa, nas[k], xb, nbs[k], cv);
            ASM(dsp_conv_f32)(xa, nas[k], xb, nbs[k], ca);
            for (int16_t i = 0; i < nas[k] + nbs[k] - 1; i++) cmpf(cv[i], ca[i]);
            dsp_corr_f32(xa, nas[k], xb, nbs[k], cv);
            for (int16_t i = 0; i < nas[k] + nbs[k] - 1; i++) hf(cv[i]);
        }
        t = cycles();
        dsp_conv_f32(xa, 32, xb, 16, cv);
        t = cycles() - t;
        ta = cycles();
        ASM(dsp_conv_f32)(xa, 32, xb, 16, ca);
        ta = cycles() - ta;
        row("conv 32x16", t, ta, 0, bad - b0);
        t = cycles();
        dsp_corr_f32(xa, 32, xb, 16, cv);
        t = cycles() - t;
        row("corr 32x16", t, t, 0, bad - b0);
    }
    {
        float w[8] = {0}, z[8] = {0};
        dsp_nlms_f32_t nl = {w, z, 8, 0.3f, 1e-6f};
        b0 = bad;
        for (int16_t i = 0; i < N; i++) hf(dsp_nlms_f32(&nl, xa[i], xb[i] * 0.5f));
        for (int16_t k = 0; k < 8; k++) hf(w[k]);
        TIME(sink = dsp_nlms_f32(&nl, xa[i_], xb[i_]), t);
        row("nlms (8 taps)", t, t, loop, bad - b0);
        float mb[12];
        dsp_mavg_f32_t ma;
        dsp_mavg_f32_init(&ma, mb, 12);
        for (int16_t i = 0; i < N; i++) hf(dsp_mavg_f32(&ma, xa[i]));
        TIME(sink = dsp_mavg_f32(&ma, xa[i_]), t);
        row("mavg 12", t, t, loop, bad - b0);
        float z3[2] = {0}, z5[4] = {0};
        for (int16_t i = 0; i < N; i++) { hf(dsp_median3_f32(z3, xa[i])); hf(dsp_median5_f32(z5, xa[i])); }
        TIME(sink = dsp_median3_f32(z3, xa[i_]), t);
        TIME(sink = dsp_median5_f32(z5, xa[i_]), ta);
        row("median3/5", t, ta, loop, bad - b0);
        float c1[3] = {0.2f, 0.1f, -0.7f}, z1[2] = {0}, zd[2] = {0};
        for (int16_t i = 0; i < N; i++) { hf(dsp_iir1_f32(c1, z1, xa[i])); hf(dsp_dcblock_f32(0.995f, zd, xa[i])); }
        TIME(sink = dsp_iir1_f32(c1, z1, xa[i_]), t);
        TIME(sink = dsp_dcblock_f32(0.995f, zd, xa[i_]), ta);
        row("iir1/dcblock", t, ta, loop, bad - b0);
        float sb[16];
        dsp_sdft_f32_t sd;
        dsp_sdft_f32_init(&sd, sb, 16, 3);
        for (int16_t i = 0; i < N; i++) { dsp_sdft_f32(&sd, xa[i]); hf(sd.re); hf(sd.im); }
        dsp_sdft_f32_reset(&sd);
        hf(sd.re);
        hf(sd.im);
        TIME(dsp_sdft_f32(&sd, xa[i_]), t);
        row("sdft", t, t, loop, bad - b0);
    }
    /* ---- fast math (flib_fastmath.h): hashed, timed per call ---- */
#define FM1(name, f, arg) do { b0 = bad; for (int16_t i = 0; i < N; i++) hf(f(arg)); \
        TIME(sink = f(xa[i_]), t); row(name, t, t, loop, bad - b0); } while (0)
    FM1("exp", dsp_exp_f32, xa[i] * 20.0f);
    FM1("exp2", dsp_exp2_f32, xa[i] * 20.0f);
    FM1("log", dsp_log_f32, xc[i]);
    FM1("log2", dsp_log2_f32, xc[i]);
    FM1("log10", dsp_log10_f32, xc[i]);
    FM1("tanh", dsp_tanh_f32, xa[i] * 3.0f);
    FM1("sigmoid", dsp_sigmoid_f32, xa[i] * 8.0f);
    FM1("inv", dsp_inv_f32, xc[i]);
    FM1("isqrt", dsp_isqrt_f32, xc[i]);
    FM1("tan", dsp_tan_f32, xa[i] * 0.75f);
    FM1("atan", dsp_atan_f32, xa[i] * 5.0f);
    FM1("asin", dsp_asin_f32, xa[i] * 0.5f);
    FM1("acos", dsp_acos_f32, xa[i] * 0.5f);
#undef FM1
    b0 = bad;
    for (int16_t i = 0; i < N; i++) { hf(dsp_pow_f32(xc[i], xa[i])); hf(dsp_hypot_f32(xa[i], xb[i])); }
    TIME(sink = dsp_pow_f32(xc[i_], xa[i_]), t);
    TIME(sink = dsp_hypot_f32(xa[i_], xb[i_]), ta);
    row("pow/hypot", t, ta, loop, bad - b0);
    b0 = bad;
    dsp_vexp_f32(xa, outc, N);
    dsp_vlog_f32(xc, outa, N);
    for (int16_t i = 0; i < N; i++) { hf(outc[i]); hf(outa[i]); }
    dsp_vsin_f32(th, outc, N);
    dsp_vcos_f32(th, outa, N);
    for (int16_t i = 0; i < N; i++) { hf(outc[i]); hf(outa[i]); }
    TIME(dsp_vexp_f32(xa, outc, 16), t);
    TIME(dsp_vsin_f32(th, outc, 16), ta);
    row("vexp/vsin (16)", t, ta, loop, bad - b0);

    /* ---- transforms (flib_transform.h) ---- */
    {
        static float tw[DSP_CFFT_TW_LEN(256)], fc[512], fa[512];  /* > DSP_RFFT_TW_LEN(256) */
        static const int16_t ns[] = {2, 4, 8, 32, 64, 256};
        dsp_cfft_f32_t f;
        b0 = bad;
        for (int16_t k = 0; k < (int16_t)(sizeof ns / sizeof ns[0]); k++) {
            int16_t n = ns[k];
            dsp_cfft_init_f32(&f, tw, n);
            for (int16_t i = 0; i < 2 * n; i++) fc[i] = fa[i] = xa[i & (N - 1)] + 0.25f * xb[(i * 7) & (N - 1)];
            dsp_cfft_f32(&f, fc, 0);
            ASM(dsp_cfft_f32)(&f, fa, 0);
            for (int16_t i = 0; i < 2 * n; i++) cmpf(fc[i], fa[i]);
            dsp_cfft_f32(&f, fc, 1);
            ASM(dsp_cfft_f32)(&f, fa, 1);
            for (int16_t i = 0; i < 2 * n; i++) cmpf(fc[i], fa[i]);
        }
        t = cycles();
        dsp_cfft_f32(&f, fc, 0);
        t = cycles() - t;
        ta = cycles();
        ASM(dsp_cfft_f32)(&f, fa, 0);
        ta = cycles() - ta;
        row("cfft 256", t, ta, 0, bad - b0);
        for (int16_t i = 0; i < 512; i++) fc[i] = fa[i] = xa[(i * 5) & (N - 1)];
        t = cycles();
        dsp_bitrev_f32(fc, 256);
        t = cycles() - t;
        ta = cycles();
        ASM(dsp_bitrev_f32)(fa, 256);
        ta = cycles() - ta;
        for (int16_t i = 0; i < 512; i++) cmpf(fc[i], fa[i]);
        row("bitrev 256", t, ta, 0, bad - b0);
        dsp_rfft_f32_t r;
        static const int16_t rn[] = {4, 8, 32, 256};
        for (int16_t k = 0; k < (int16_t)(sizeof rn / sizeof rn[0]); k++) {
            int16_t n = rn[k];
            dsp_rfft_init_f32(&r, tw, n);
            for (int16_t i = 0; i < n; i++) fc[i] = fa[i] = xa[i & (N - 1)] * xb[(i * 3) & (N - 1)];
            dsp_rfft_f32(&r, fc, 0);
            ASM(dsp_rfft_f32)(&r, fa, 0);
            for (int16_t i = 0; i < n; i++) { cmpf(fc[i], fa[i]); hf(fc[i]); }
            if (n == 256) {
                dsp_rfft_power_f32(fc, fa, 256);
                for (int16_t i = 0; i <= 128; i++) hf(fa[i]);
                for (int16_t i = 0; i < n; i++) fa[i] = fc[i];
            }
            dsp_rfft_f32(&r, fc, 1);
            ASM(dsp_rfft_f32)(&r, fa, 1);
            for (int16_t i = 0; i < n; i++) { cmpf(fc[i], fa[i]); hf(fc[i]); }
        }
        t = cycles();
        dsp_rfft_f32(&r, fc, 0);
        t = cycles() - t;
        ta = cycles();
        ASM(dsp_rfft_f32)(&r, fa, 0);
        ta = cycles() - ta;
        row("rfft 256", t, ta, 0, bad - b0);
        for (int16_t ty = WIN_HANN; ty <= WIN_BARTLETT; ty++) {
            dsp_window_f32(ty, fa, 33);
            for (int16_t i = 0; i < 33; i++) hf(fa[i]);
        }
        t = cycles();
        dsp_window_f32(WIN_HANN, fa, 64);
        t = cycles() - t;
        row("window hann 64", t, t, 0, bad - b0);
    }

    /* ---- matrices and quaternions (flib_matrix.h) ---- */
    {
        static float ma[36], mb[36], mc[36], md[36], mw[36];
        static const int16_t sh[4][3] = {{1, 1, 1}, {2, 3, 4}, {6, 6, 6}, {5, 2, 3}};
        b0 = bad;
        for (int16_t k = 0; k < 4; k++) {
            int16_t r = sh[k][0], n = sh[k][1], c = sh[k][2];
            dsp_mat_mult_f32(xa, xb, mc, r, n, c);
            ASM(dsp_mat_mult_f32)(xa, xb, md, r, n, c);
            for (int16_t i = 0; i < r * c; i++) cmpf(mc[i], md[i]);
        }
        t = cycles();
        dsp_mat_mult_f32(xa, xb, mc, 6, 6, 6);
        t = cycles() - t;
        ta = cycles();
        ASM(dsp_mat_mult_f32)(xa, xb, md, 6, 6, 6);
        ta = cycles() - ta;
        row("mat mult 6x6", t, ta, 0, bad - b0);
        b0 = bad;
        for (int16_t i = 0; i < 36; i++) ma[i] = xa[i] + ((i % 7) == 0 ? 6.0f : 0.0f);   /* dominant diagonal */
        for (int16_t i = 0; i < 36; i++) mw[i] = ma[i];
        hf((float)dsp_mat_inv_f32(mw, mb, 6, 1e-6f));
        for (int16_t i = 0; i < 36; i++) hf(mb[i]);
        for (int16_t i = 0; i < 36; i++) mw[i] = ma[i];
        t = cycles();
        dsp_mat_inv_f32(mw, mb, 6, 1e-6f);
        t = cycles() - t;
        row("mat inv 6x6", t, t, 0, bad - b0);
        dsp_mat_mult_f32(ma, ma, mc, 6, 6, 6);          /* not symmetric: use a a^T */
        dsp_mat_trans_f32(ma, mb, 6, 6);
        dsp_mat_mult_f32(ma, mb, mc, 6, 6, 6);
        for (int16_t i = 0; i < 6; i++) mc[i * 7] += 1.0f;
        hf((float)dsp_mat_chol_f32(mc, md, 6));
        for (int16_t i = 0; i < 36; i++) hf(md[i]);
        hf((float)dsp_mat_ldlt_f32(mc, mw, 6));
        for (int16_t i = 0; i < 36; i++) hf(mw[i]);
        float sol[6];
        hf((float)dsp_mat_solve_spd_f32(mc, xb, sol, mw, 6));
        for (int16_t i = 0; i < 6; i++) hf(sol[i]);
        t = cycles();
        dsp_mat_chol_f32(mc, md, 6);
        t = cycles() - t;
        ta = cycles();
        dsp_mat_solve_spd_f32(mc, xb, sol, mw, 6);
        ta = cycles() - ta;
        row("chol/spd 6x6", t, ta, 0, bad - b0);
        dsp_mat_add_f32(xa, xb, mc, 4, 5);
        dsp_mat_sub_f32(xa, xb, md, 4, 5);
        for (int16_t i = 0; i < 20; i++) { hf(mc[i]); hf(md[i]); }
        dsp_mat_scale_f32(xa, 0.7f, mc, 4, 5);
        dsp_mat_vec_f32(xa, xb, md, 4, 5);
        for (int16_t i = 0; i < 20; i++) hf(mc[i]);
        for (int16_t i = 0; i < 4; i++) hf(md[i]);
        hf(dsp_mat_det2_f32(xa));
        hf(dsp_mat_det3_f32(xa));
        hf(dsp_mat_inv2_f32(xa, mc));
        hf(dsp_mat_inv3_f32(xa, md));
        for (int16_t i = 0; i < 9; i++) hf(md[i]);
        TIME(sink = dsp_mat_inv3_f32(xa + (i_ & 15), md), t);
        row("mat inv3", t, t, loop, bad - b0);
        f32_quat_t q = {xa[0], xa[1], xa[2], xa[3]}, u, v, w;
        dsp_quat_normalize_f32(&q, &u);
        dsp_quat_inv_f32(&q, &v);
        dsp_quat_mul_f32(&u, &v, &w);
        hf(u.w); hf(u.z); hf(v.x); hf(w.w); hf(w.y);
        float rm[9], rv[3];
        dsp_quat_to_rot_f32(&u, rm);
        dsp_rot_to_quat_f32(rm, &w);
        dsp_quat_rotate_f32(&u, xb, rv);
        for (int16_t i = 0; i < 9; i++) hf(rm[i]);
        hf(w.w); hf(w.x); hf(rv[0]); hf(rv[2]);
        TIME(dsp_quat_mul_f32(&u, &v, &w), t);
        TIME(dsp_quat_rotate_f32(&u, xb, rv), ta);
        row("quat mul/rot", t, ta, loop, bad - b0);
    }

    /* ---- interpolation, look-up, limits, ramps (flib_util.h): hashed ---- */
    {
        static float ty[33], zg[6 * 5], xs[10], ys[10], mm[10], wk[10];
        for (int16_t i = 0; i < 33; i++) ty[i] = xa[i] * 2.0f;
        for (int16_t i = 0; i < 30; i++) zg[i] = xb[i];
        for (int16_t i = 0; i < 10; i++) xs[i] = (float)i * 0.5f + xc[i] * 0.001f, ys[i] = xa[i];
        dsp_lut1_f32_t lt = {ty, 33, -2.0f, 8.0f};
        dsp_lut2_f32_t l2 = {zg, 6, 5, -1.0f, 2.5f, -1.0f, 2.0f};
        dsp_spline_init_f32(xs, ys, 10, mm, wk);
        static const float pc[5] = {0.5f, -1.0f, 0.25f, 0.125f, -0.0625f};
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            hf(dsp_lut1_f32(&lt, xa[i] * 2.5f));
            hf(dsp_lutper_f32(&lt, xb[i] * 5.0f));
            hf(dsp_pwl_f32(xs, ys, 10, xc[i] * 0.05f));
            hf(dsp_lut2_f32(&l2, xa[i], xb[i]));
            hf(dsp_spline_f32(xs, ys, mm, 10, xc[i] * 0.05f));
            hf(dsp_poly_f32(pc, 4, xa[i]));
        }
        for (int16_t i = 0; i < 10; i++) hf(mm[i]);
        TIME(sink = dsp_lut1_f32(&lt, xa[i_]), t);
        TIME(sink = dsp_lut2_f32(&l2, xa[i_], xb[i_]), ta);
        row("lut1/lut2", t, ta, loop, bad - b0);
        TIME(sink = dsp_pwl_f32(xs, ys, 10, xc[i_] * 0.05f), t);
        TIME(sink = dsp_spline_f32(xs, ys, mm, 10, xc[i_] * 0.05f), ta);
        row("pwl/spline 10", t, ta, loop, bad - b0);
        float hs = 0;
        dsp_integ_f32_t ig = {0.05f, -1.0f, 1.0f, 0, 0};
        dsp_dramp_f32_t dr = {0.01f, 0.02f, 0};
        dsp_flexramp_f32_t fr = {0, 0, 0, 0};
        dsp_sramp_f32_t sr = {0.02f, 0.002f, 0, 0};
        dsp_flexramp_start_f32(&fr, 1.5f, 40);
        for (int16_t i = 0; i < N; i++) {
            float vx = xa[i], vy = xb[i];
            dsp_vlimit_f32(&vx, &vy, 1.0f);
            hf(vx); hf(vy);
            hf(dsp_hyst_f32(&hs, xa[i], 0.5f, -0.5f, -1.0f, 1.0f));
            hf(dsp_deadband_f32(xa[i], 0.3f));
            hf(dsp_sign_f32(xb[i]));
            hf(dsp_integ_f32(&ig, xa[i]));
            hf(dsp_dramp_f32(&dr, xb[i], xa[i], (int16_t)((i & 7) == 3)));
            hf(dsp_flexramp_f32(&fr));
            hf(dsp_sramp_f32(&sr, i < 40 ? 1.0f : -0.5f));
        }
        TIME(sink = dsp_integ_f32(&ig, xa[i_]), t);
        TIME(sink = dsp_sramp_f32(&sr, xa[i_]), ta);
        row("integ/sramp", t, ta, loop, bad - b0);
    }

    /* ---- controllers (flib_ctrl.h): hashed, timed per call ---- */
    {
        ctl_pis_f32_t ps = {0.8f, 0.05f, -1.0f, 1.0f, 0};
        ctl_pibc_f32_t pb = {0.8f, 0.04f, 0.5f, -1.0f, 1.0f, 0};
        ctl_pi2_f32_t p2 = {0.6f, 0.01f, -1.0f, 1.0f, 0, 0};
        ctl_pid2_f32_t pd = {0.8f, 0.04f, 0.5f, 0.8f, 0.0f, 0.7f, -1.0f, 1.0f, 0, 0, 0};
        ctl_betaip_f32_t bi = {0.8f, 0.04f, 0.5f, -1.0f, 1.0f, 0};
        ctl_pilp_f32_t pl = {0.8f, 0.04f, -1.0f, 1.0f, 0.5f, 0, 0};
        ctl_nlpid_f32_t nl = {0.8f, 0.04f, 0.1f, 0.8f, 0.8f, 1.2f, 0.05f, -1.0f, 1.0f, 0, 0};
        ctl_df11_f32_t ll;
        ctl_pr_f32_t pr;
        ctl_adrc_f32_t ad;
        ctl_refgen_f32_t g = {REF_SINE, 1.0f, 0.0f, 0.03f, 0.25f, 0};
        static const float A[4] = {0.9f, 0.1f, -0.2f, 0.95f}, B[2] = {0.5f, 0.1f}, C[2] = {1.0f, -0.5f};
        ctl_ss_f32_t ss = {2, A, B, C, 0.1f, {0, 0, 0, 0}};
        ctl_leadlag_f32(&ll, 0.02f, 0.005f, 1e-3f);
        ctl_pr_init_f32(&pr, 0.5f, 2.0f, 314.159f, 5.0f, 1e-4f);
        ctl_adrc_init_f32(&ad, 10.0f, 20.0f, 80.0f, 1e-3f, -5.0f, 5.0f);
        hf(ll.b0); hf(ll.a1); hf(pr.b0); hf(pr.a1); hf(pr.a2); hf(ad.l3);
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            float r = xa[i], y = xb[i] * 0.5f;
            hf(ctl_pis_f32(&ps, r, y));
            hf(ctl_pibc_f32(&pb, r, y));
            hf(ctl_pi2_f32(&p2, r, y));
            hf(ctl_pid2_f32(&pd, r, y));
            hf(ctl_betaip_f32(&bi, r, y));
            hf(ctl_pilp_f32(&pl, r - y));
            hf(ctl_nlpid_f32(&nl, r, y));
            hf(ctl_df11_f32(&ll, r));
            hf(ctl_pr_f32(&pr, r));
            hf(ctl_adrc_f32(&ad, r, y));
            hf(ctl_ss_f32(&ss, r));
            g.type = (int16_t)(i % 5);
            hf(ctl_refgen_f32(&g));
        }
        TIME(sink = ctl_pis_f32(&ps, xa[i_], xb[i_]), t);
        TIME(sink = ctl_pid2_f32(&pd, xa[i_], xb[i_]), ta);
        row("pis/pid2", t, ta, loop, bad - b0);
        TIME(sink = ctl_nlpid_f32(&nl, xa[i_], xb[i_]), t);
        TIME(sink = ctl_adrc_f32(&ad, xa[i_], xb[i_]), ta);
        row("nlpid/adrc", t, ta, loop, bad - b0);
        TIME(sink = ctl_pr_f32(&pr, xa[i_]), t);
        TIME(sink = ctl_ss_f32(&ss, xa[i_]), ta);
        row("pr/ss2", t, ta, loop, bad - b0);
    }

    /* ---- motor control, batch 7 (flib_motor.h): hashed ---- */
    {
        mc_ato_f32_t at = {0.2f, 0.01f, 0, 0, 0};
        mc_bemfab_f32_t ob = {0.5f, 1e-3f, 1e-4f, {2.0f, 0.2f, -100, 100, 0}, {2.0f, 0.2f, -100, 100, 0}, {0, 0}, {0, 0}};
        mc_fluxobs_f32_t fo = {0.5f, 1e-3f, 10.0f, 1e-4f, {0, 0}};
        mc_acim_rfo_f32_t rf = {0.1f, 0.2f, 1e-4f, 0, 0, 0};
        mc_acim_mras_f32_t mr = {1.0f, 0.0098f, 0.105f, 0.1f, 0.21f, 1e-4f, 5.0f, {200.0f, 5.0f, -1000, 1000, 0},
                                 {0, 0}, {0, 0}, {0, 0}, 0};
        mc_luen_f32_t lu = {1e-3f, 1e-4f, 300.0f, 3e4f, 1e3f, 0, 0, 0};
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            f32_3ph_t p3, d3;
            f32_2ph_t m2;
            f32_dq_t o, cv = {dq[i].d * 1.2f, dq[i].q * 1.2f};
            mc_clarke_inv_f32(&v2[i], &p3);
            hf(p3.a); hf(p3.b); hf(p3.c);
            mc_decouple_f32(&dq[i], &dq[(i + 1) & (N - 1)], xc[i], 0.001f, 0.0015f, 0.05f, &o);
            hf(o.d); hf(o.q);
            mc_elim_dcbus_f32(&v2[i], 0.5f + xc[i] * 0.01f, 0.57735f, &m2);
            hf(m2.alpha); hf(m2.beta);
            mc_circlim_f32(&cv, 1.0f, (int16_t)(i % 3));
            hf(cv.d); hf(cv.q);
            mc_svm_u0n_f32(&v2[i], &d3); hf(d3.a); hf(d3.c);
            mc_svm_u7n_f32(&v2[i], &d3); hf(d3.b);
            mc_dpwm_f32(&v2[i], &d3); hf(d3.a); hf(d3.b); hf(d3.c);
            hf((float)mc_svm_sector_f32(&v2[i]));
            mc_deadtime_f32(&d3, &i3[i], 0.02f, 0.1f); hf(d3.a); hf(d3.c);
            mc_curr3_f32(&i3[i], &d3, &p3); hf(p3.a); hf(p3.b); hf(p3.c);
            mc_curr2_f32(i3[i].a, i3[i].b, &p3); hf(p3.c);
            hf(mc_ato_f32(&at, sc[i].sin, sc[i].cos));
            f32_2ph_t cur = {xa[i] * 0.1f, xb[i] * 0.1f}, vv = {v2[i].alpha * 20.0f, v2[i].beta * 20.0f};
            hf(mc_bemfab_f32(&ob, &vv, &cur));
            hf(mc_fluxobs_f32(&fo, &vv, &cur, 300.0f));
            hf(mc_acim_rfo_f32(&rf, &dq[i], 100.0f));
            hf(mc_acim_mras_f32(&mr, &vv, &cur));
            hf(mc_vf_f32(xa[i] * 50.0f, 2.0f, 230.0f, 50.0f, 240.0f));
            hf(mc_enc_speed_f32((int16_t)(i * 3 - 50), 0.001f * (float)(i + 1), 1024.0f));
            hf(mc_luen_f32(&lu, xa[i] * 0.01f + (float)i * 0.001f, 0.5f));
            hf(mc_torque_f32(&dq[i], 4.0f, 0.05f, 0.0004f, 0.0009f));
            hf(mc_mtpv_id_f32(0.1f, 0.0004f, 0.0009f, 12.0f, 100.0f + xc[i]));
        }
        TIME(sink = mc_bemfab_f32(&ob, &v2[i_], &v2[(i_ + 3) & (N - 1)]), t);
        TIME(sink = mc_fluxobs_f32(&fo, &v2[i_], &v2[(i_ + 3) & (N - 1)], 300.0f), ta);
        row("bemfab/fluxobs", t, ta, loop, bad - b0);
        TIME(sink = mc_acim_mras_f32(&mr, &v2[i_], &v2[(i_ + 3) & (N - 1)]), t);
        TIME(sink = mc_ato_f32(&at, sc[i_].sin, sc[i_].cos), ta);
        row("mras/ato", t, ta, loop, bad - b0);
        TIME({ f32_3ph_t d_; mc_dpwm_f32(&v2[i_], &d_); sink = d_.a; }, t);
        TIME({ f32_dq_t c_ = dq[i_]; mc_circlim_f32(&c_, 0.5f, CIRC_D); sink = c_.q; }, ta);
        row("dpwm/circlim", t, ta, loop, bad - b0);
    }

    /* ---- power and grid, batch 8 (flib_power.h): hashed ---- */
    {
        pc_spll1_f32_t p1;
        pc_spll1_init_f32(&p1, 314.159f, 1e-4f, 50.0f, 0.5f);
        pc_spll3_f32_t p3 = {{50.0f, 0.5f, -150, 150, 0}, 314.159f, 1e-4f, 0, 314.159f, 0, 0};
        pc_spllnotch_f32_t pn;
        pc_spllnotch_init_f32(&pn, 314.159f, 1e-4f, 50.0f, 0.5f);
        pc_dsogi_f32_t ds;
        pc_dsogi_init_f32(&ds, 314.159f, 1.41421356f, 1e-4f);
        pc_droop_f32_t dr = {50.0f, 230.0f, 1000.0f, 0.0f, 0.001f, 0.01f, 0.05f, 0, 0};
        pc_vsg_f32_t vg = {0.5f, 20.0f, 314.159f, 1e-4f, 314.159f, 0, 0};
        pc_mpptic_f32_t mp = {20.0f, 0.05f, 0.0f, 40.0f, 0, 0};
        hf(p1.sogi.b0); hf(pn.nb1); hf(ds.sa.qb0);
        b0 = bad;
        for (int16_t i = 0; i < N; i++) {
            hf(pc_spll1_f32(&p1, sc[i].cos));
            hf(pc_spll3_f32(&p3, &i3[i]));
            hf(pc_spllnotch_f32(&pn, sc[i].cos));
            f32_2ph_t pos;
            pc_dsogi_f32(&ds, &v2[i], &pos);
            hf(pos.alpha); hf(pos.beta);
            float f, v;
            pc_droop_f32(&dr, 1000.0f + xa[i] * 100.0f, xb[i] * 50.0f, &f, &v);
            hf(f); hf(v);
            hf(pc_vsg_f32(&vg, 100.0f, 90.0f + xa[i]));
            hf(pc_mpptic_f32(&mp, 25.0f + xa[i], 7.0f + xb[i] * 0.1f));
            hf(pc_sfs_f32(50.0f + xa[i], 50.0f, 0.02f, 0.05f, 0.1f));
        }
        pc_pmeter_f32_res_t pm;
        pc_pmeter_f32(xa, xb, N, &pm);
        hf(pm.vrms); hf(pm.irms); hf(pm.p); hf(pm.q); hf(pm.pf);
        hf(pc_thd_f32(xa, N, 2, 7));
        TIME(sink = pc_spll1_f32(&p1, sc[i_].cos), t);
        TIME(sink = pc_spll3_f32(&p3, &i3[i_]), ta);
        row("spll1/spll3", t, ta, loop, bad - b0);
        TIME(sink = pc_spllnotch_f32(&pn, sc[i_].cos), t);
        TIME({ f32_2ph_t p_; pc_dsogi_f32(&ds, &v2[i_], &p_); sink = p_.alpha; }, ta);
        row("spllnotch/dsogi", t, ta, loop, bad - b0);
        t = cycles();
        pc_thd_f32(xa, N, 2, 7);
        t = cycles() - t;
        ta = cycles();
        pc_pmeter_f32(xa, xb, N, &pm);
        ta = cycles() - ta;
        row("thd/pmeter 64", t, ta, 0, bad - b0);
    }

    /* ---- batch 10 (flib_misc.h): hashed ---- */
    {
        static float wk[N], sorted[N], pr[8];
        float r[4], ar[4], kr[3], g1[3] = {0}, g2[3] = {0}, sb[8] = {0};
        static const float hs[3] = {0.5f, -0.25f, 0.125f};
        static const int16_t dl[3] = {0, 3, 7};
        dsp_firsparse_f32_t sp = {hs, dl, 3, sb, 8, 0};
        dsp_kf1_f32_t k1 = {1e-6f, 0.01f, 0, 1};
        dsp_kfcv_f32_t kc = {0.01f, 1.0f, 1e-4f, 0, 0, 1, 0, 1};
        static int16_t q15[N];
        static int32_t q31[N];
        b0 = bad;
        for (int16_t i = 0; i < 8; i++) pr[i] = xc[i] * 0.001f + 0.05f;
        hf(dsp_mse_f32(xa, xb, N));
        hf(dsp_entropy_f32(pr, 8));
        hf(dsp_kl_f32(pr, pr + 1, 7));
        hf(dsp_logsumexp_f32(xa, N));
        hf(dsp_wavg_f32(xa, xc, N));
        for (int16_t i = 0; i < N; i++) sorted[i] = xa[i];
        dsp_sort_f32(sorted, N, 0);
        for (int16_t i = 0; i < N; i++) hf(sorted[i]);
        dsp_sort_f32(sorted, 13, 1);
        for (int16_t i = 0; i < 13; i++) hf(sorted[i]);
        hf(dsp_vmedian_f32(xb, wk, N));
        hf(dsp_vmedian_f32(xb, wk, 9));
        hf(dsp_dist_euclid_f32(xa, xb, N));
        hf(dsp_dist_cityblock_f32(xa, xb, N));
        hf(dsp_dist_chebyshev_f32(xa, xb, N));
        hf(dsp_dist_cosine_f32(xa, xb, N));
        hf(dsp_dist_minkowski_f32(xa, xb, 16, 3.0f));
        hf(dsp_dist_braycurtis_f32(xa, xb, N));
        hf(dsp_dist_canberra_f32(xa, xb, N));
        dsp_autocorr_f32(xa, N, r, 3);
        hf(dsp_levinson_f32(r, ar, kr, 3));
        for (int16_t i = 0; i < 4; i++) { hf(r[i]); hf(ar[i]); }
        for (int16_t i = 0; i < N; i++) {
            float f = dsp_firlat_f32(kr, g1, 3, xa[i]);
            hf(f);
            hf(dsp_iirlat_f32(kr, i & 1 ? ar : 0, g2, 3, f));
            hf(dsp_firsparse_f32(&sp, xa[i]));
            hf(dsp_kf1_f32(&k1, xa[i]));
            dsp_kfcv_f32(&kc, (float)i * 0.01f + xb[i] * 0.01f);
            hf(kc.x); hf(kc.v); hf(kc.p01);
        }
        dsp_f32_to_q15(xa, q15, N);
        dsp_q15_to_f32(q15, wk, N);
        for (int16_t i = 0; i < N; i++) { hf((float)q15[i]); hf(wk[i]); }
        dsp_f32_to_q31(xb, q31, N);
        dsp_q31_to_f32(q31, wk, N);
        for (int16_t i = 0; i < N; i++) { hf((float)(q31[i] >> 8)); hf(wk[i]); }
        for (int16_t i = 0; i < N; i++) sorted[i] = xa[i];
        t = cycles();
        dsp_sort_f32(sorted, N, 0);
        t = cycles() - t;
        row("sort 64", t, t, 0, bad - b0);
        TIME(sink = dsp_kf1_f32(&k1, xa[i_]), t);
        TIME(dsp_kfcv_f32(&kc, xa[i_]), ta);
        row("kf1/kfcv", t, ta, loop, bad - b0);
        TIME(sink = dsp_firlat_f32(kr, g1, 3, xa[i_]), t);
        TIME(sink = dsp_iirlat_f32(kr, ar, g2, 3, xa[i_]), ta);
        row("firlat/iirlat 3", t, ta, loop, bad - b0);
    }

    /* ---- batch 11 (flib_design.h): hashed ---- */
    {
        static float w[33], h[33], tab[33], y[16], z[16], a[16 * 3], wk[2 * 9 + 3], buf[5];
        float xs[3];
        b0 = bad;
        dsp_kaiser_f32(w, 33, 6.0f);
        for (int16_t i = 0; i < 33; i++) hf(w[i]);
        dsp_tukey_f32(w, 33, 0.5f);
        for (int16_t i = 0; i < 33; i++) hf(w[i]);
        dsp_gauss_f32(w, 33, 0.4f);
        for (int16_t i = 0; i < 33; i++) hf(w[i]);
        hf(dsp_kaiser_beta_f32(60.0f));
        hf(dsp_kaiser_beta_f32(30.0f));
        hf((float)dsp_kaiser_len_f32(60.0f, 0.05f));
        for (int16_t t = FIR_LP; t <= FIR_BS; t++) {
            dsp_fir_design_f32(h, 33, t, 0.15f, 0.3f, t == FIR_BS ? w : 0);
            for (int16_t i = 0; i < 33; i++) hf(h[i]);
        }
        dsp_dct_init_f32(tab, 16);
        dsp_dct2_f32(tab, xa, y, 16);
        dsp_idct2_f32(tab, y, z, 16);
        for (int16_t i = 0; i < 16; i++) { hf(y[i]); hf(z[i]); }
        for (int16_t r = 0; r < 16; r++) {
            float u = (float)r * 0.125f - 1.0f;
            a[r * 3] = 1.0f, a[r * 3 + 1] = u, a[r * 3 + 2] = u * u;
        }
        hf((float)dsp_lsq_f32(a, xb, xs, wk, 16, 3));
        for (int16_t i = 0; i < 3; i++) hf(xs[i]);
        for (int16_t i = 0; i < 5; i++) buf[i] = 0.0f;
        ctl_smith_f32_t sm = {{0.5f, 0.025f, -10.0f, 10.0f, 0.0f}, 2.0f, 0.95f, 0.0f, buf, 5, 0};
        pc_freqmeter_f32_t fm = {1e-4f, 0.0f, 0.0f, 0.0f, 0};
        for (int16_t i = 0; i < N; i++) {
            hf(ctl_smith_f32(&sm, 1.0f, xa[i]));
            hf(pc_freqmeter_f32(&fm, xb[i]));
        }
        TIME(sink = ctl_smith_f32(&sm, 1.0f, xa[i_]), t);
        TIME(sink = pc_freqmeter_f32(&fm, xb[i_]), ta);
        row("smith/freqm", t, ta, loop, bad - b0);
        t = cycles();
        dsp_dct2_f32(tab, xa, y, 16);
        t = cycles() - t;
        row("dct2 16", t, t, 0, bad - b0);
    }

    printf("total mismatches %ld\n", (long)bad);
    printf("checksum %08lx\n", (unsigned long)hash);
    return 0;
}
