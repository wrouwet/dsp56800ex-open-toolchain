/* runtime/libm.c gives the same bits everywhere: the same code (included
 * here under dsc_ names, so the host's gcc compiles it too instead of
 * using glibc) on the host, the EX (soft float) and the EF (EFPU, sqrtf on
 * FSSQRT). Inputs and results stay in the normal range (the EFPU flushes
 * denormals). tests/libm/accuracy.c checks the accuracy against glibc. */
#include "harness.h"
#define DSC_MATH_NAME(f) dsc_##f
#include "../../runtime/libm.c"

static volatile const float xs[] = {0.001f, -0.37f, 0.5f, 0.785398f, 1.0f, -1.5707963f, 2.0f, 3.14159f,
                                    -3.5f, 10.0f, 100.0f, -250.75f, 1234.5f, 0.999f, -0.999f, 7.25f};
static volatile const float ys[] = {1.0f, -2.0f, 0.25f, -0.001f, 3.0f, 1e5f, -7.5f, 0.6f};

static uint32_t b(float f)
{
    union { float f; uint32_t u; } u = {f};
    return u.u;
}

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(xs); i++) {
        float x = xs[i], a = dsc_fabsf(x);
        int e;
        R32(b(dsc_sinf(x)));
        R32(b(dsc_cosf(x)));
        if (a < 1.5f)
            R32(b(dsc_tanf(x)));
        R32(b(dsc_atanf(x)));
        if (a <= 1.0f) {
            R32(b(dsc_asinf(x)));
            R32(b(dsc_acosf(x)));
        }
        if (a < 80.0f) {
            R32(b(dsc_expf(x)));
            R32(b(dsc_exp2f(x)));
        }
        R32(b(dsc_logf(a)));
        R32(b(dsc_log2f(a)));
        R32(b(dsc_log10f(a)));
        R32(b(dsc_sqrtf(a)));
        R32(b(dsc_tanhf(x)));
        R32(b(dsc_floorf(x)) ^ b(dsc_ceilf(x)) ^ b(dsc_roundf(x)) ^ b(dsc_truncf(x)));
        R32(b(dsc_frexpf(x, &e)));
        R16(e);
        R32(b(dsc_ldexpf(x, (int)i - 8)));
        /* both powf cores by name (powf itself is the float-pair one on the EF) */
        R32(b(dsc___powf_d(a, 11.5f)) ^ b(dsc___powf_d(a, -0.37f)));
        R32(b(dsc___powf_d(x, 3.0f)) ^ b(dsc___powf_d(x, -7.0f)) ^ b(dsc___powf_d(a, 2.0f)));
        R32(b(dsc___powf_f(a, 11.5f)) ^ b(dsc___powf_f(a, -0.37f)));
        R32(b(dsc___powf_f(x, 3.0f)) ^ b(dsc___powf_f(x, -7.0f)) ^ b(dsc___powf_f(a, 2.0f)));
        /* the C99 / GNU additions */
        float sn, cs, ip;
        dsc_sincosf(x, &sn, &cs);
        R32(b(sn) ^ b(cs));
        if (a < 80.0f) {
            R32(b(dsc_expm1f(x)));
            R32(b(dsc_sinhf(x)) ^ b(dsc_coshf(x)));
        }
        R32(b(dsc_log1pf(a)) ^ b(dsc_asinhf(x)) ^ b(dsc_acoshf(1.0f + a)));
        if (a < 1.0f)
            R32(b(dsc_atanhf(x)));
        R32(b(dsc_cbrtf(x)));
        R32(b(dsc_erff(x)) ^ b(dsc_erfcf(x)));
        if (a < 30.0f)
            R32(b(dsc_exp10f(x)));
        R32(b(dsc_rintf(x)) ^ b(dsc_modff(x, &ip)) ^ b(ip));
        R32((uint32_t)dsc_lrintf(x) ^ (uint32_t)dsc_lroundf(x));
        R16(dsc_ilogbf(x));
        R32(b(dsc_logbf(x)) ^ b(dsc_scalbnf(x, 3)) ^ b(dsc_nextafterf(x, 0.0f)));
        R32(b(dsc_fmaf(x, 1.25f, -0.375f)));
        for (unsigned j = 0; j < N_ELEMS(ys); j++) {
            float y = ys[j];
            R32(b(dsc_atan2f(y, x)));
            R32(b(dsc_hypotf(x, y)));
            R32(b(dsc_fmodf(x, y)));
            R32(b(dsc_remainderf(x, y)) ^ b(dsc_fdimf(x, y)));
        }
    }
}
