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
    (void)sink;

    printf("total mismatches %ld\n", (long)bad);
    printf("checksum %08lx\n", (unsigned long)hash);
    return 0;
}
