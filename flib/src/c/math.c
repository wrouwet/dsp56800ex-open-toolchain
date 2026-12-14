/* flib math (see flib.h). */
#include "flib.h"

/* Taylor coefficients 1/n! with alternating signs. */
#define S3  -1.66666667e-1f
#define S5   8.33333333e-3f
#define S7  -1.98412698e-4f
#define S9   2.75573192e-6f
#define S11 -2.50521084e-8f
#define C2  -0.5f
#define C4   4.16666667e-2f
#define C6  -1.38888889e-3f
#define C8   2.48015873e-5f
#define C10 -2.75573192e-7f
#define C12  2.08767570e-9f
#define HALF_PI 1.57079633f

void dsp_sincos_f32(float theta, f32_sincos_t *out)
{
    /* fold to -pi/2 .. pi/2: sin(pi - x) = sin x, cos(pi - x) = -cos x */
    float x = theta, cs = 1.0f;
    if (x > HALF_PI) {
        x = F32_PI - x;
        cs = -1.0f;
    } else if (x < -HALF_PI) {
        x = -F32_PI - x;
        cs = -1.0f;
    }
    float x2 = x * x;
    float s = S11 * x2 + S9;
    s = s * x2 + S7;
    s = s * x2 + S5;
    s = s * x2 + S3;
    s = s * x2;
    s = s * x + x;
    float c = C12 * x2 + C10;
    c = c * x2 + C8;
    c = c * x2 + C6;
    c = c * x2 + C4;
    c = c * x2 + C2;
    c = c * x2 + 1.0f;
    out->sin = s;
    out->cos = c * cs;
}

#define TAN_PI_8 0.414213562f
#define QUARTER_PI 0.785398163f

float dsp_atan2_f32(float y, float x)
{
    float ay = y < 0.0f ? -y : y, ax = x < 0.0f ? -x : x;
    if (ax == 0.0f && ay == 0.0f)
        return 0.0f;
    /* z = min / max in 0 .. 1 */
    int16_t swap = ay > ax;
    float z = swap ? ax / ay : ay / ax;
    float base = 0.0f;
    if (z > TAN_PI_8) {         /* atan z = pi/4 + atan((z - 1) / (z + 1)) */
        z = (z - 1.0f) / (z + 1.0f);
        base = QUARTER_PI;
    }
    float z2 = z * z;
    float p = -1.0f / 15.0f * z2 + 1.0f / 13.0f;
    p = p * z2 - 1.0f / 11.0f;
    p = p * z2 + 1.0f / 9.0f;
    p = p * z2 - 1.0f / 7.0f;
    p = p * z2 + 1.0f / 5.0f;
    p = p * z2 - 1.0f / 3.0f;
    p = p * z2;
    float a = p * z + z;
    a = base + a;
    if (swap)
        a = HALF_PI - a;
    if (x < 0.0f)
        a = F32_PI - a;
    return y < 0.0f ? -a : a;
}

#ifdef __DSP56800EF__
float dsp_sqrt_f32(float x)
{
    return x > 0.0f ? __builtin_elementwise_sqrt(x) : 0.0f;    /* FSSQRT, no errno */
}
#elif defined(__DSC__)
/* Correctly rounded square root of a positive normal float, by integer
 * digit recurrence on the significand (soft float has no sqrtf). */
float dsp_sqrt_f32(float x)
{
    if (!(x > 0.0f))
        return 0.0f;
    union { float f; uint32_t u; } v = {x};
    int16_t e = (int16_t)(v.u >> 23) - 127;
    uint32_t m = (v.u & 0x7fffff) | 0x800000;         /* 1.23 */
    if (e & 1) {                                       /* make the exponent even */
        m <<= 1;
        e--;
    }
    /* 25-bit root (24 bits and a guard bit) of m * 2^25, remainder in a */
    uint64_t a = (uint64_t)m << 25, r = 0, bit = (uint64_t)1 << 50;
    while (bit > a)
        bit >>= 2;
    while (bit) {
        if (a >= r + bit) {
            a -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    /* r: 25 bits (24 + guard), a: remainder (sticky) */
    uint32_t q = (uint32_t)r;
    uint32_t g = q & 1;
    q >>= 1;
    if (g && (a != 0 || (q & 1)))
        q++;
    v.u = ((uint32_t)(e / 2 + 127) << 23) + (q - 0x800000);
    return v.f;
}
#else
#include <math.h>
float dsp_sqrt_f32(float x)
{
    return x > 0.0f ? sqrtf(x) : 0.0f;
}
#endif
