/* runtime/libm.c on the host (under dsc_ names) against glibc in double,
 * over every float in each function's tested range: the worst error in
 * ulp of the result and the share correctly rounded (to nearest).
 * Build: gcc -O2 -ffp-contract=off -fopenmp exhaustive.c -lm
 * Run:   ./a.out [function ...]     (all by default; a few minutes each) */
#define _GNU_SOURCE
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define DSC_MATH_NAME(f) dsc_##f
#include "../../runtime/libm.c"

static float fb(uint32_t u)
{
    float f;
    memcpy(&f, &u, 4);
    return f;
}

/* the error of y against the exact value e, in ulp of e (float) */
static double ulperr(float y, double e)
{
    if (isnan(e))
        return isnan(y) ? 0 : 1e9;
    if (isinf(e) || fabs(e) > 3.4028234663852886e38)
        return (isinf(y) && (y > 0) == (e > 0)) ? 0 : 1e9;
    double a = fabs(e);
    int ex;
    frexp(a < 1.1754943508222875e-38 ? 1.1754943508222875e-38 : a, &ex);
    double ulp = ldexp(1.0, ex - 24);
    return fabs((double)y - e) / ulp;
}

typedef float (*f1)(float);
typedef double (*d1)(double);

struct fn {
    const char *name;
    f1 f;
    d1 d;
    float lo, hi;       /* inputs from lo to hi (both signs if lo < 0) */
};

static const struct fn FNS[] = {
    {"sinf", dsc_sinf, sin, -100.0f, 100.0f},
    {"cosf", dsc_cosf, cos, -100.0f, 100.0f},
    {"tanf", dsc_tanf, tan, -100.0f, 100.0f},
    {"asinf", dsc_asinf, asin, -1.0f, 1.0f},
    {"acosf", dsc_acosf, acos, -1.0f, 1.0f},
    {"atanf", dsc_atanf, atan, -1e30f, 1e30f},
    {"expf", dsc_expf, exp, -87.0f, 88.7f},
    {"exp2f", dsc_exp2f, exp2, -126.0f, 127.9f},
    {"logf", dsc_logf, log, 1.2e-38f, 3.4e38f},
    {"log2f", dsc_log2f, log2, 1.2e-38f, 3.4e38f},
    {"log10f", dsc_log10f, log10, 1.2e-38f, 3.4e38f},
    {"tanhf", dsc_tanhf, tanh, -20.0f, 20.0f},
    {"sqrtf", dsc_sqrtf, sqrt, 1.2e-38f, 3.4e38f},
    {"expm1f", dsc_expm1f, expm1, -17.0f, 88.0f},
    {"log1pf", dsc_log1pf, log1p, -0.99999994f, 3.4e38f},
    {"sinhf", dsc_sinhf, sinh, -88.0f, 88.0f},
    {"coshf", dsc_coshf, cosh, -88.0f, 88.0f},
    {"asinhf", dsc_asinhf, asinh, -3.4e38f, 3.4e38f},
    {"acoshf", dsc_acoshf, acosh, 1.0f, 3.4e38f},
    {"atanhf", dsc_atanhf, atanh, -0.99999994f, 0.99999994f},
    {"cbrtf", dsc_cbrtf, cbrt, -3.4e38f, 3.4e38f},
    {"erff", dsc_erff, erf, -10.0f, 10.0f},
    {"erfcf", dsc_erfcf, erfc, -10.0f, 9.19f},
    {"exp10f", dsc_exp10f, exp10, -37.9f, 38.5f},
    {"floorf", dsc_floorf, floor, -3.4e38f, 3.4e38f},
    {"rintf", dsc_rintf, nearbyint, -3.4e38f, 3.4e38f},
};

static void run(const struct fn *s)
{
    /* every float with lo <= x <= hi: walk the bit patterns of |x| */
    double worst = 0;
    float worst_x = 0;
    uint64_t n = 0, cr = 0;
    float lo = s->lo, hi = s->hi;
    float plo = lo < 0 ? 0.0f : lo;
    float phi = hi;
    uint32_t a, b;
    memcpy(&a, &plo, 4);
    memcpy(&b, &phi, 4);
    int both = lo < 0;
#pragma omp parallel
    {
        double w = 0;
        float wx = 0;
        uint64_t nn = 0, cc = 0;
#pragma omp for schedule(static)
        for (int64_t u = a; u <= (int64_t)b; u++) {
            for (int sg = 0; sg <= both; sg++) {
                float x = fb((uint32_t)u | (sg ? 0x80000000u : 0));
                if (sg && x < lo)
                    continue;
                float y = s->f(x);
                double e = s->d((double)x);
                double er = ulperr(y, e);
                nn++;
                if ((float)e == y || er <= 0.5)
                    cc++;
                if (er > w) {
                    w = er;
                    wx = x;
                }
            }
        }
#pragma omp critical
        {
            n += nn;
            cr += cc;
            if (w > worst) {
                worst = w;
                worst_x = wx;
            }
        }
    }
    printf("%-7s %12llu inputs  worst %8.3f ulp at %-14.9g  correctly rounded %7.3f %%\n", s->name,
           (unsigned long long)n, worst, worst_x, 100.0 * cr / n);
    fflush(stdout);
}

int main(int argc, char **argv)
{
    for (size_t i = 0; i < sizeof FNS / sizeof FNS[0]; i++) {
        int want = argc < 2;
        for (int k = 1; k < argc; k++)
            if (!strcmp(argv[k], FNS[i].name))
                want = 1;
        if (want)
            run(&FNS[i]);
    }
    return 0;
}
