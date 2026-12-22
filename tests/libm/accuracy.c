/* runtime/libm.c on the host (under dsc_ names) against glibc: the exact
 * functions must give glibc's bits, the approximations stay within a few
 * ulp of the exact value (glibc in double) over their main ranges.
 * Prints the worst error per function; exits 1 if a bound is exceeded.
 * Build: gcc -O2 -ffp-contract=off accuracy.c -lm (tests/test_libm.py). */
#define _GNU_SOURCE
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DSC_MATH_NAME(f) dsc_##f
#include "../../runtime/libm.c"

static uint32_t rs = 1;
static float urand(float lo, float hi)
{
    rs = rs * 1103515245u + 12345u;
    uint32_t r = rs >> 8;
    rs = rs * 1103515245u + 12345u;
    r ^= (rs >> 8) << 12;
    return lo + (hi - lo) * (float)((r & 0xffffff) / 16777216.0);
}

static uint32_t ub(float f)
{
    uint32_t u;
    memcpy(&u, &f, 4);
    return u;
}

/* error of a float result against the exact double, in ulp of the exact */
static double ulps(float got, double want)
{
    if (want == 0)
        return got == 0 ? 0 : 1e9;
    int e;
    frexp(want, &e);
    double ulp = ldexp(1.0, (e - 1 > -126 ? e - 1 : -126) - 23);
    return fabs((double)got - want) / ulp;
}

static int fails;

#define CHECK1(name, ours, ref, lo, hi, bound) do { \
        double worst = 0; float at = 0; \
        for (int i = 0; i < 200000; i++) { \
            float x = urand(lo, hi); \
            double u = ulps(ours(x), ref((double)x)); \
            if (u > worst) worst = u, at = x; \
        } \
        printf("%-8s [%g, %g]: worst %.2f ulp (at %g)%s\n", name, (double)(lo), (double)(hi), worst, \
               (double)at, worst > bound ? "  FAIL" : ""); \
        if (worst > bound) fails++; \
    } while (0)

static double ref_atan2(double y, double x) { return atan2(y, x); }

int main(void)
{
    /* exact functions: glibc's bits */
    long bad = 0;
    for (int i = 0; i < 400000; i++) {
        float x = urand(-1e6f, 1e6f), y = urand(-100.0f, 100.0f);
        if (i & 1)
            x = urand(-10.0f, 10.0f);
        if ((i & 7) == 3)
            x = (float)(int)x + 0.5f;           /* halfway cases */
        int e1, e2;
        bad += ub(dsc_floorf(x)) != ub(floorf(x)) || ub(dsc_ceilf(x)) != ub(ceilf(x)) ||
               ub(dsc_truncf(x)) != ub(truncf(x)) || ub(dsc_roundf(x)) != ub(roundf(x)) ||
               ub(dsc_fabsf(x)) != ub(fabsf(x)) || ub(dsc_copysignf(y, x)) != ub(copysignf(y, x)) ||
               ub(dsc_fminf(x, y)) != ub(fminf(x, y)) || ub(dsc_fmaxf(x, y)) != ub(fmaxf(x, y)) ||
               ub(dsc_ldexpf(x, (i % 40) - 20)) != ub(ldexpf(x, (i % 40) - 20)) ||
               ub(dsc_frexpf(x, &e1)) != ub(frexpf(x, &e2)) || e1 != e2 ||
               ub(dsc_sqrtf(fabsf(x))) != ub(sqrtf(fabsf(x)));
        if (y != 0)
            bad += ub(dsc_fmodf(x, y)) != ub(fmodf(x, y));
    }
    printf("exact functions (floor ceil trunc round fabs copysign fmin fmax ldexp frexp sqrt fmod): "
           "%ld differences from glibc\n", bad);
    if (bad)
        fails++;

    CHECK1("sinf", dsc_sinf, sin, -100.0f, 100.0f, 2.0);
    CHECK1("sinf", dsc_sinf, sin, -1000.0f, 1000.0f, 2.0);
    CHECK1("sinf", dsc_sinf, sin, -4096.0f, 4096.0f, 2.0);
    CHECK1("cosf", dsc_cosf, cos, -1000.0f, 1000.0f, 2.0);
    CHECK1("sinf", dsc_sinf, sin, -3.2f, 3.2f, 2.5);
    CHECK1("tanf", dsc_tanf, tan, -1.5f, 1.5f, 3.0);
    CHECK1("asinf", dsc_asinf, asin, -1.0f, 1.0f, 2.5);
    CHECK1("acosf", dsc_acosf, acos, -1.0f, 1.0f, 2.5);
    CHECK1("atanf", dsc_atanf, atan, -100.0f, 100.0f, 2.5);
    CHECK1("expf", dsc_expf, exp, -87.0f, 88.0f, 2.5);
    CHECK1("exp2f", dsc_exp2f, exp2, -125.0f, 127.0f, 2.5);
    CHECK1("logf", dsc_logf, log, 1e-30f, 1e30f, 2.5);
    CHECK1("logf", dsc_logf, log, 0.5f, 2.0f, 2.5);
    CHECK1("log2f", dsc_log2f, log2, 1e-30f, 1e30f, 2.5);
    CHECK1("log10f", dsc_log10f, log10, 1e-30f, 1e30f, 2.5);
    CHECK1("tanhf", dsc_tanhf, tanh, -10.0f, 10.0f, 3.0);
    /* the C99 / GNU additions (bounds as in include/dsc_math.h) */
    CHECK1("expm1f", dsc_expm1f, expm1, -17.0f, 88.0f, 2.0);
    CHECK1("expm1f", dsc_expm1f, expm1, -1.0f, 1.0f, 2.0);
    CHECK1("log1pf", dsc_log1pf, log1p, -0.999f, 1e6f, 2.5);
    CHECK1("log1pf", dsc_log1pf, log1p, -0.01f, 0.01f, 2.5);
    CHECK1("sinhf", dsc_sinhf, sinh, -88.0f, 88.0f, 2.5);
    CHECK1("sinhf", dsc_sinhf, sinh, -1.0f, 1.0f, 2.5);
    CHECK1("coshf", dsc_coshf, cosh, -88.0f, 88.0f, 2.0);
    CHECK1("asinhf", dsc_asinhf, asinh, -1e6f, 1e6f, 3.5);
    CHECK1("asinhf", dsc_asinhf, asinh, -1.0f, 1.0f, 3.5);
    CHECK1("acoshf", dsc_acoshf, acosh, 1.0f, 1e6f, 3.5);
    CHECK1("acoshf", dsc_acoshf, acosh, 1.0f, 2.0f, 3.6);
    CHECK1("atanhf", dsc_atanhf, atanh, -0.999f, 0.999f, 3.6);
    CHECK1("cbrtf", dsc_cbrtf, cbrt, -1e30f, 1e30f, 3.0);
    CHECK1("cbrtf", dsc_cbrtf, cbrt, -2.0f, 2.0f, 3.0);
    CHECK1("erff", dsc_erff, erf, -4.0f, 4.0f, 4.0);
    CHECK1("erfcf", dsc_erfcf, erfc, -4.0f, 9.0f, 8.0);
    CHECK1("exp10f", dsc_exp10f, exp10, -37.0f, 38.0f, 1.5);
    {
        /* exact ones: glibc's bits (fmaf: one rounding, as glibc's) */
        long bad2 = 0;
        rs = 7;
        for (int i = 0; i < 400000; i++) {
            float x = urand(-1e4f, 1e4f), y = urand(-50.0f, 50.0f), z = urand(-1e5f, 1e5f), ip, ip2;
            if (i & 1)
                x = (float)(int)x + 0.5f;       /* halfway cases */
            float s, c;
            dsc_sincosf(x, &s, &c);
            bad2 += ub(dsc_rintf(x)) != ub(rintf(x)) || dsc_lrintf(x) != lrintf(x) ||
                    dsc_lroundf(x) != lroundf(x) || ub(dsc_fmaf(x, y, z)) != ub(fmaf(x, y, z)) ||
                    ub(dsc_modff(x, &ip)) != ub(modff(x, &ip2)) || ub(ip) != ub(ip2) ||
                    ub(dsc_nextafterf(x, y)) != ub(nextafterf(x, y)) ||
                    ub(dsc_fdimf(x, y)) != ub(fdimf(x, y)) || ub(dsc_logbf(x)) != ub(logbf(x)) ||
                    (x != 0 && dsc_ilogbf(x) != ilogbf(x)) || ub(dsc_scalbnf(x, i % 30 - 15)) != ub(scalbnf(x, i % 30 - 15)) ||
                    ub(s) != ub(dsc_sinf(x)) || ub(c) != ub(dsc_cosf(x));
            if (y != 0)
                bad2 += ub(dsc_remainderf(x, y)) != ub(remainderf(x, y));
        }
        printf("exact additions (rint lrint lround fma modf nextafter fdim logb ilogb scalbn remainder, "
               "sincos = sin, cos): %ld differences\n", bad2);
        if (bad2)
            fails++;
    }
    {
        double w = 0;
        for (int i = 0; i < 200000; i++) {
            float y = urand(-100.0f, 100.0f), x = urand(-100.0f, 100.0f);
            w = fmax(w, ulps(dsc_atan2f(y, x), ref_atan2(y, x)));
            float a = urand(-1e30f, 1e30f), b = urand(-1e-10f, 1e-10f);
            w = fmax(w, ulps(dsc_hypotf(a, x), hypot(a, x)) > 2 ? 1e9 : 0);
            w = fmax(w, ulps(dsc_hypotf(b, x), hypot(b, x)) > 2 ? 1e9 : 0);
        }
        printf("atan2f, hypotf: worst %.2f ulp%s\n", w, w > 3 ? "  FAIL" : "");
        if (w > 3)
            fails++;
    }
    /* powf's shortcuts (y = 2, 0.5, 1, -1): correctly rounded (glibc's powf
     * is not: it rounds exact halfway squares the odd way), so against x x
     * in double (exact), sqrtf and 1 / x in double */
    {
        long bad = 0;
        static const float ys[4] = {2.0f, 0.5f, 1.0f, -1.0f};
        rs = 11;
        for (int i = 0; i < 400000; i++) {
            float x = urand(-1e6f, 1e6f);
            if (i & 1)
                x = urand(1e-30f, 1e-6f) * (i & 2 ? 1 : -1);
            float y = ys[i & 3];
            float a = dsc_powf(x, y);
            float b = y == 2.0f ? (float)((double)x * x) : y == 0.5f ? sqrtf(x)
                      : y == 1.0f ? x : (float)(1.0 / (double)x);
            bad += !(a != a && b != b) && ub(a) != ub(b);       /* any NaN matches */
        }
        printf("powf shortcuts (y = 2, 0.5, 1, -1): %ld not correctly rounded%s\n", bad, bad ? "  FAIL" : "");
        if (bad)
            fails++;
    }
    /* powf against powl (80-bit). The double core (the EX's): correctly
     * rounded except within ~2^-20 ulp of a halfway point, so the worst
     * error stays at 0.5 ulp (+ 1e-5). The float-pair core (the EF's):
     * within 0.5 + 2^-12 ulp, results below 2^-126 flushed to 0. Ranges:
     * moderate, x near 1 with large y, results near the overflow and in
     * the denormals, integer powers of negative x. */
    {
        for (int core = 0; core < 2; core++) {
            float (*fn)(float, float) = core ? dsc___powf_f : dsc___powf_d;
            double w = 0, bound = core ? 0.50025 : 0.50001;
            float wx = 0, wy = 0;
            long n = 0, flushed = 0, cr = 0;
            rs = 1;
            for (int i = 0; i < 1600000; i++) {
                float x, y;
                switch (i & 7) {
                case 0: case 1: x = urand(1e-3f, 1e3f), y = urand(-20.0f, 20.0f); break;
                case 2: x = urand(0.0f, 4.0f), y = urand(-60.0f, 60.0f); break;
                case 3: x = 1.0f + urand(-1e-3f, 1e-3f), y = urand(-1e5f, 1e5f); break;
                case 4: x = urand(1.5f, 3e4f), y = 127.9f / log2f(x) * urand(0.98f, 1.0f); break;
                case 5: x = urand(1.5f, 3e4f), y = -149.0f / log2f(x) * urand(0.94f, 1.0f); break;
                case 6: x = urand(-30.0f, 30.0f), y = (float)((int)urand(-25.0f, 25.0f)); break;
                default: x = urand(0.9f, 1.1f), y = urand(-800.0f, 800.0f); break;
                }
                if (x == 0)
                    continue;
                long double ref = powl(x, y);
                if (!isfinite((double)ref) || fabsl(ref) > 3.4028234e38L)
                    continue;
                float got = fn(x, y);
                double u;
                if (fabsl(ref) < 1.17549435e-38L) {     /* denormal: ulp 2^-149 */
                    if (core) {
                        flushed += got != 0;
                        continue;
                    }
                    u = (double)(fabsl((long double)got - ref) / 1.40129846e-45L);
                } else {
                    int e;
                    frexpl(ref, &e);
                    u = (double)(fabsl((long double)got - ref) / ldexpl(1.0L, e - 24));
                }
                n++;
                cr += got == (float)ref;
                if (u > w)
                    w = u, wx = x, wy = y;
            }
            printf("powf, %s core (%ld points): worst %.6f ulp (at %g ^ %g), %.4f %% correctly rounded%s%s\n",
                   core ? "float-pair" : "double", n, w, (double)wx, (double)wy, 100.0 * cr / n,
                   flushed ? ", denormal not flushed" : "", w > bound || flushed ? "  FAIL" : "");
            if (w > bound || flushed)
                fails++;
        }
        /* special cases: the same bits as glibc's powf (C99 Annex F) */
        static const float sv[] = {0.0f, -0.0f, 1.0f, -1.0f, 0.5f, -0.5f, 2.0f, -2.0f, 3.0f, -3.0f, 0.25f,
                                   1e-45f, -1e-45f, 1e30f, -1e30f, INFINITY, -INFINITY, NAN, 1.5f, -1.5f,
                                   16777216.0f, -16777215.0f, 8388609.0f, 1e10f, 0.999999f, 1.000001f};
        int bad = 0;
        for (unsigned i = 0; i < sizeof sv / sizeof sv[0]; i++)
            for (unsigned j = 0; j < sizeof sv / sizeof sv[0]; j++) {
                float a = dsc___powf_d(sv[i], sv[j]), b = powf(sv[i], sv[j]);
                if (!(ub(a) == ub(b) || (isnan(a) && isnan(b)))) {
                    if (bad++ < 5)
                        printf("  powf(%g, %g): %a, glibc %a\n", (double)sv[i], (double)sv[j], (double)a,
                               (double)b);
                }
            }
        printf("powf special cases: %d differ from glibc%s\n", bad, bad ? "  FAIL" : "");
        if (bad)
            fails++;
    }
    /* special values (IEEE on the host and the EX) */
    int sp = dsc_logf(0.0f) == -INFINITY && isnan(dsc_logf(-1.0f)) && isnan(dsc_sqrtf(-1.0f)) &&
             dsc_expf(100.0f) == INFINITY && dsc_expf(-100.0f) == 0 && dsc_atan2f(0.0f, -1.0f) == (float)M_PI &&
             isnan(dsc_asinf(1.5f)) && dsc_tanhf(-20.0f) == -1.0f;
    printf("special values: %s\n", sp ? "ok" : "FAIL");
    if (!sp)
        fails++;
    printf("%s\n", fails ? "FAIL" : "ok");
    return fails != 0;
}
