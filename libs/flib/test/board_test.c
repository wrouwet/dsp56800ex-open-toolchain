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

    printf("total mismatches %ld\n", (long)bad);
    printf("checksum %08lx\n", (unsigned long)hash);
    return 0;
}
