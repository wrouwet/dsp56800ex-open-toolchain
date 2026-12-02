/* Float math from basic operations (bit-exact on both sides: IEEE single,
 * no fused multiply-add): sqrt by Newton, exp and sin by series, atan by
 * a rational approximation, float <-> int edge cases. */
#include "harness.h"

static uint32_t fb(float f) { union { float f; uint32_t u; } u = {f}; return u.u; }

static float my_sqrt(float x)
{
    if (x <= 0.0f)
        return 0.0f;
    float g = x > 1.0f ? x * 0.5f : 1.0f;
    for (int i = 0; i < 12; i++)
        g = 0.5f * (g + x / g);
    return g;
}

static float my_exp(float x)
{
    float term = 1.0f, sum = 1.0f;
    for (int n = 1; n < 20; n++) {
        term = term * x / (float)n;
        sum = sum + term;
    }
    return sum;
}

static float my_sin(float x)
{
    float x2 = x * x, term = x, sum = x;
    for (int n = 1; n < 8; n++) {
        term = -term * x2 / (float)((2 * n) * (2 * n + 1));
        sum = sum + term;
    }
    return sum;
}

static float my_atan(float x)
{
    float a = x < 0 ? -x : x;
    float r;
    if (a <= 1.0f)
        r = a / (1.0f + 0.28f * a * a);
    else
        r = 1.5707964f - a / (a * a + 0.28f);
    return x < 0 ? -r : r;
}

void run_tests(void)
{
    static const float xs[] = {0.0f, 0.5f, 1.0f, 2.0f, 3.14159265f, 10.0f, 1e-4f, 123.456f, -0.75f, -5.0f};
    for (int i = 0; i < 10; i++) {
        float x = xs[i];
        R32(fb(my_sqrt(x)));
        R32(fb(my_exp(x * 0.25f)));
        R32(fb(my_sin(x * 0.3f)));
        R32(fb(my_atan(x)));
    }
    static const float edges[] = {0.5f, 1.5f, -0.5f, -1.5f, 2.5f, 32767.0f, -32768.0f, 2147483520.0f,
                                  -2147483648.0f, 1e-38f, 16777217.0f};
    for (int i = 0; i < 11; i++) {
        R32((uint32_t)(int32_t)edges[i]);
        R16((uint16_t)(int16_t)(int32_t)edges[i]);   /* float -> int16 directly is UB when out of range */
        R32(fb((float)(int32_t)edges[i]));
    }
    static const int32_t ints[] = {0, 1, -1, 16777215, 16777217, 2147483647, -2147483647 - 1, 123456789};
    for (int i = 0; i < 8; i++) {
        R32(fb((float)ints[i]));
        R32(fb((float)(uint32_t)ints[i]));
    }
}
