/* Float clamps against constants: on the DSP56800EF the compiler makes
 * them FSMAX / FSMIN; the results must be the select's bits (inputs equal
 * to a bound, both zeros, tiny and huge values). */
#include "harness.h"

static volatile const float fv[] = {0.0f, -0.0f, 0.9f, -0.9f, 0.89999998f, 0.90000004f, 1.0f, -1.0f,
                                    2.0f, -2.0f, 1e-30f, -1e-30f, 1e30f, -1e30f, 0.5f, -0.25f};

static uint32_t bits(float f)
{
    union { float f; uint32_t u; } u = {f};
    return u.u;
}

__attribute__((noinline)) static float clamp(float x)
{
    return x > 0.9f ? 0.9f : x < -0.9f ? -0.9f : x;
}

__attribute__((noinline)) static float clamp2(float x)
{
    return x < -1.0f ? -1.0f : x > 2.0f ? 2.0f : x;
}

__attribute__((noinline)) static float lo(float x) { return 2.0f < x ? x : 2.0f; }
__attribute__((noinline)) static float hi(float x) { return x >= -0.25f ? -0.25f : x; }
__attribute__((noinline)) static float z(float x) { return x < 0.0f ? 0.0f : x; }
__attribute__((noinline)) static float same(float x) { return x > 0.5f ? 0.5f : x < 0.5f ? 0.5f : x; }
__attribute__((noinline)) static float wrong(float x) { return x > -0.5f ? -0.5f : x < 0.5f ? 0.5f : x; }

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(fv); i++) {
        float x = fv[i];
        R32(bits(clamp(x)));
        R32(bits(clamp2(x)));
        R32(bits(lo(x)));
        R32(bits(hi(x)));
        R32(bits(z(x)));
        R32(bits(same(x)));
        R32(bits(wrong(x)));
    }
}
