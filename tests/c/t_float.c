/* Single-precision floats (soft float): arithmetic, compares, conversions. */
#include "harness.h"

static volatile const float fv[] = {0.0f, 1.0f, -1.0f, 0.5f, 3.14159265f, -2.71828f,
                                    1e10f, -1e-10f, 123456.789f, 1.0f / 3.0f};
static volatile const int32_t iv[] = {0, 1, -1, 1000, -123456, 2147483647, 16777217, -100};

static uint32_t bits(float f)
{
    union { float f; uint32_t u; } u = {f};
    return u.u;
}

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(fv); i++)
        for (unsigned j = 0; j < N_ELEMS(fv); j++) {
            float a = fv[i], b = fv[j];
            R32(bits(a + b));
            R32(bits(a - b));
            R32(bits(a * b));
            if (b != 0.0f)
                R32(bits(a / b));
            R16((a < b) | (a <= b) << 1 | (a == b) << 2 | (a > b) << 3);
        }
    for (unsigned i = 0; i < N_ELEMS(fv); i++) {
        float a = fv[i];
        if (a > -2e9f && a < 2e9f)
            R32((int32_t)a);
        R32(bits(-a));
    }
    for (unsigned i = 0; i < N_ELEMS(iv); i++) {
        R32(bits((float)iv[i]));
        R32(bits((float)(uint32_t)iv[i]));
        R32(bits((float)(int16_t)iv[i]));
    }
}
