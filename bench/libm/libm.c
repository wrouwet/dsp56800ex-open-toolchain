/* The math library (runtime/libm.c), function by function: cycles per
 * call over N arguments in each function's usual range, and a checksum of
 * the results' bit patterns per function that bench/run.py compares with
 * a host build (gcc -ffp-contract=off). Soft float on the 56800EX, the
 * floating-point unit with -mcpu=56800ef. */
#include <stdint.h>
#include "board.h"
/* runtime/libm.c under bm_ names, so the host build runs the same code */
#define DSC_MATH_NAME(f) bm_##f
#include "../../runtime/libm.c"

#define N 32

static float a[N], b[N], out[N];
static uint32_t lcg = 2463534242u;
static float frnd(float lo, float hi)
{
    lcg = lcg * 1664525u + 1013904223u;
    return lo + (hi - lo) * ((float)(lcg >> 8) * (1.0f / 16777216.0f));
}

static uint32_t hash;
static void mixf(float f)
{
    union { float f; uint32_t u; } u = {f};
    hash = (hash ^ (u.u & 0xffff)) * 16777619u;
    hash = (hash ^ (u.u >> 16)) * 16777619u;
}

#define BARRIER() __asm__ volatile("" ::: "memory")
/* one function: arguments set up by init (index i), the call timed over N */
#define FN(name, init, expr) do { \
        for (int16_t i = 0; i < N; i++) { init; } \
        hash = 2166136261u; \
        uint32_t t0_ = cycles(); \
        for (int16_t i = 0; i < N; i++) { BARRIER(); out[i] = expr; } \
        uint32_t c_ = cycles() - t0_; \
        for (int16_t i = 0; i < N; i++) mixf(out[i]); \
        uint32_t p_ = c_ * 100 / N; \
        printf("%-10s %8lu cycles  %6lu.%02lu cycles/call  hash %08lx\n", name, (unsigned long)c_, \
               (unsigned long)(p_ / 100), (unsigned long)(p_ % 100), (unsigned long)hash); \
    } while (0)

int main(void)
{
    board_init();
    printf("\nThe math library, cycles per call (%d calls, call included), 100 MHz\n", N);
    FN("sinf", a[i] = frnd(-10, 10), bm_sinf(a[i]));
    FN("cosf", a[i] = frnd(-10, 10), bm_cosf(a[i]));
    FN("tanf", a[i] = frnd(-1.5f, 1.5f), bm_tanf(a[i]));
    FN("asinf", a[i] = frnd(-1, 1), bm_asinf(a[i]));
    FN("acosf", a[i] = frnd(-1, 1), bm_acosf(a[i]));
    FN("atanf", a[i] = frnd(-10, 10), bm_atanf(a[i]));
    FN("atan2f", (a[i] = frnd(-10, 10), b[i] = frnd(-10, 10)), bm_atan2f(a[i], b[i]));
    FN("expf", a[i] = frnd(-20, 20), bm_expf(a[i]));
    FN("exp2f", a[i] = frnd(-20, 20), bm_exp2f(a[i]));
    FN("logf", a[i] = frnd(0.001f, 1000), bm_logf(a[i]));
    FN("log2f", a[i] = frnd(0.001f, 1000), bm_log2f(a[i]));
    FN("log10f", a[i] = frnd(0.001f, 1000), bm_log10f(a[i]));
    FN("tanhf", a[i] = frnd(-5, 5), bm_tanhf(a[i]));
    FN("powf", (a[i] = frnd(0.01f, 100), b[i] = frnd(-5, 5)), bm_powf(a[i], b[i]));
    FN("sqrtf", a[i] = frnd(0, 1000), bm_sqrtf(a[i]));
    FN("hypotf", (a[i] = frnd(-10, 10), b[i] = frnd(-10, 10)), bm_hypotf(a[i], b[i]));
    FN("fmodf", (a[i] = frnd(-100, 100), b[i] = frnd(0.5f, 10)), bm_fmodf(a[i], b[i]));
    FN("floorf", a[i] = frnd(-1000, 1000), bm_floorf(a[i]));
    FN("roundf", a[i] = frnd(-1000, 1000), bm_roundf(a[i]));
    FN("ldexpf", a[i] = frnd(-10, 10), bm_ldexpf(a[i], (int)(i - 16)));
    FN("sincosf", a[i] = frnd(-10, 10), (bm_sincosf(a[i], &b[i], &out[i]), b[i] + out[i]));
    FN("expm1f", a[i] = frnd(-2, 2), bm_expm1f(a[i]));
    FN("log1pf", a[i] = frnd(-0.9f, 10), bm_log1pf(a[i]));
    FN("sinhf", a[i] = frnd(-5, 5), bm_sinhf(a[i]));
    FN("coshf", a[i] = frnd(-5, 5), bm_coshf(a[i]));
    FN("asinhf", a[i] = frnd(-10, 10), bm_asinhf(a[i]));
    FN("acoshf", a[i] = frnd(1, 10), bm_acoshf(a[i]));
    FN("atanhf", a[i] = frnd(-0.99f, 0.99f), bm_atanhf(a[i]));
    FN("cbrtf", a[i] = frnd(-1000, 1000), bm_cbrtf(a[i]));
    FN("erff", a[i] = frnd(-3, 3), bm_erff(a[i]));
    FN("erfcf", a[i] = frnd(-3, 9), bm_erfcf(a[i]));
    FN("fmaf", (a[i] = frnd(-10, 10), b[i] = frnd(-10, 10)), bm_fmaf(a[i], b[i], 0.37f));
    FN("exp10f", a[i] = frnd(-10, 10), bm_exp10f(a[i]));
    FN("rintf", a[i] = frnd(-1000, 1000), bm_rintf(a[i]));
    FN("remainderf", (a[i] = frnd(-100, 100), b[i] = frnd(0.5f, 10)), bm_remainderf(a[i], b[i]));
    FN("modff", a[i] = frnd(-1000, 1000), bm_modff(a[i], &b[i]));
    FN("nextafterf", (a[i] = frnd(-10, 10), b[i] = frnd(-10, 10)), bm_nextafterf(a[i], b[i]));
    return 0;
}
