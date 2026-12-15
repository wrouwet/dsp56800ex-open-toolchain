/* runtime/libm.c on the host (under dsc_ names) against glibc: the exact
 * functions must give glibc's bits, the approximations stay within a few
 * ulp of the exact value (glibc in double) over their main ranges.
 * Prints the worst error per function; exits 1 if a bound is exceeded.
 * Build: gcc -O2 -ffp-contract=off accuracy.c -lm (tests/test_libm.py). */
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

    CHECK1("sinf", dsc_sinf, sin, -100.0f, 100.0f, 2.5);
    CHECK1("sinf", dsc_sinf, sin, -1000.0f, 1000.0f, 3.5);
    CHECK1("sinf", dsc_sinf, sin, -4096.0f, 4096.0f, 5.0);
    CHECK1("cosf", dsc_cosf, cos, -1000.0f, 1000.0f, 3.5);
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
