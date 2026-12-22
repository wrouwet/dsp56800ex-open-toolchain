/* flib fast math (flib_fastmath.h): Cephes-style polynomials (Stephen L.
 * Moshier's single-precision Cephes, free to use) with lean argument
 * handling. Every operation rounds once, in the order written; integer
 * steps on the float's bits are exact on every core. */
#include "flib_internal.h"

static uint32_t bits_(float x)
{
    union { float f; uint32_t u; } v = {x};
    return v.u;
}

static float fbits_(uint32_t u)
{
    union { uint32_t u; float f; } v = {u};
    return v.f;
}

#define FLT_MAX_ 3.40282347e38f

/* y 2^n for y in 0.5 .. 2: 0 below 2^-126 (no denormals) */
static float scale2_(float y, int16_t n)
{
    uint32_t u = bits_(y);
    int16_t e = (int16_t)(u >> 23 & 0xff) + n;
    if (e <= 0)
        return 0.0f;
    if (e >= 0xff)
        return FLT_MAX_;
    return fbits_(u + ((uint32_t)(int32_t)n << 23));
}

/* x rounded to an integer, half away from zero (|x| < 2^15) */
static int16_t rnd_(float x)
{
    return (int16_t)(x + (x < 0.0f ? -0.5f : 0.5f));
}

float dsp_exp_f32(float x)
{
    x = fmin_(fmax_(x, -87.3365447f), 88.7228390f);
    float t = 1.44269504088896341f * x;
    int16_t n = rnd_(t);
    float z = (float)n;
    t = z * 0.693359375f;
    x = x - t;
    t = z * -2.12194440e-4f;
    x = x - t;
    z = x * x;
    float y = 1.9875691500E-4f * x + 1.3981999507E-3f;
    y = y * x + 8.3334519073E-3f;
    y = y * x + 4.1665795894E-2f;
    y = y * x + 1.6666665459E-1f;
    y = y * x + 5.0000001201E-1f;
    y = y * z;
    y = y + x;
    y = y + 1.0f;
    return scale2_(y, n);
}

float dsp_exp2_f32(float x)
{
    x = fmin_(fmax_(x, -126.0f), 127.99f);
    int16_t n = rnd_(x);
    x = x - (float)n;
    float y = 1.535336188319500E-004f * x + 1.339887440266574E-003f;
    y = y * x + 9.618437357674640E-003f;
    y = y * x + 5.550332471162809E-002f;
    y = y * x + 2.402264791363012E-001f;
    y = y * x + 6.931472028550421E-001f;
    y = y * x;
    y = y + 1.0f;
    return scale2_(y, n);
}

/* x = 2^e (1 + f), f in -0.29 .. 0.41; y the polynomial part, z = f^2 */
static int16_t log_core_(float x, float *fp, float *yp, float *zp)
{
    uint32_t u = bits_(x);
    int16_t e = (int16_t)(u >> 23) - 126;
    x = fbits_((u & 0x007fffffu) | 0x3f000000u);   /* 0.5 .. 1 */
    if (x < 0.707106781186547524f) {
        e -= 1;
        x = x + x;
    }
    x = x - 1.0f;
    float z = x * x;
    float y = 7.0376836292E-2f * x - 1.1514610310E-1f;
    y = y * x + 1.1676998740E-1f;
    y = y * x - 1.2420140846E-1f;
    y = y * x + 1.4249322787E-1f;
    y = y * x - 1.6668057665E-1f;
    y = y * x + 2.0000714765E-1f;
    y = y * x - 2.4999993993E-1f;
    y = y * x + 3.3333331174E-1f;
    y = y * x;
    y = y * z;
    *fp = x, *yp = y, *zp = z;
    return e;
}

float dsp_log_f32(float x)
{
    if (!(bits_(x) - 0x00800000u < 0x7f000000u))    /* not positive normal */
        return -FLT_MAX_;
    float f, y, z;
    float fe = (float)log_core_(x, &f, &y, &z);
    float t = fe * -2.12194440e-4f;
    y = y + t;
    t = 0.5f * z;
    y = y - t;
    z = f + y;
    t = fe * 0.693359375f;
    return z + t;
}

float dsp_log2_f32(float x)
{
    if (!(bits_(x) - 0x00800000u < 0x7f000000u))
        return -FLT_MAX_;
    float f, y, z;
    float fe = (float)log_core_(x, &f, &y, &z);
    float t = 0.5f * z;
    y = y - t;
    z = y * 0.44269504088896340736f;               /* log2 e = 1 + this */
    t = f * 0.44269504088896340736f;
    z = z + t;
    z = z + y;
    z = z + f;
    return z + fe;
}

float dsp_log10_f32(float x)
{
    if (!(bits_(x) - 0x00800000u < 0x7f000000u))
        return -FLT_MAX_;
    float f, y, z;
    float fe = (float)log_core_(x, &f, &y, &z);
    float t = 0.5f * z;
    y = y - t;
    t = f + y;
    z = t * 7.00731903251827651129E-4f;
    t = y * 4.3359375E-1f;
    z = z + t;
    t = f * 4.3359375E-1f;
    z = z + t;
    t = fe * 2.48745663981195213739E-4f;
    z = z + t;
    t = fe * 3.0078125E-1f;
    return z + t;
}

float dsp_pow_f32(float x, float y)
{
    return dsp_exp2_f32(y * dsp_log2_f32(x));
}

float dsp_tanh_f32(float x)
{
    float a = __builtin_fabsf(x);
    if (a > 9.0f)
        return x < 0.0f ? -1.0f : 1.0f;
    if (a >= 0.625f) {
        float e = dsp_exp_f32(a + a);
        e = e + 1.0f;
        float t = 2.0f / e;
        t = 1.0f - t;
        return x < 0.0f ? -t : t;
    }
    float z = x * x;
    float y = -5.70498872745E-3f * z + 2.06390887954E-2f;
    y = y * z - 5.37397155531E-2f;
    y = y * z + 1.33314422036E-1f;
    y = y * z - 3.33332819422E-1f;
    y = y * z;
    return y * x + x;
}

float dsp_sigmoid_f32(float x)
{
    float e = dsp_exp_f32(-fmax_(x, -87.0f));
    e = 1.0f + e;
    return 1.0f / e;
}

float dsp_inv_f32(float x)
{
    return 1.0f / x;
}

float dsp_isqrt_f32(float x)
{
    return 1.0f / dsp_sqrt_f32(x);
}

/* pi/4 in four parts (the first three short enough that their products
 * with an octant below 2^13 are exact) */
#define DP1_ 0.78515625f
#define DP2_ 2.4187564849853515625e-4f
#define DP3_ 3.7747668102383613586e-8f
#define DP4_ 1.2816720341285448e-12f

float dsp_tan_f32(float x)
{
    float a = __builtin_fabsf(x);
    int16_t j = (int16_t)(1.27323954473516f * a);     /* 4 / pi */
    float y = (float)j;
    if (j & 1) {
        j += 1;
        y += 1.0f;
    }
    float t = y * DP1_;
    a = a - t;
    t = y * DP2_;
    a = a - t;
    t = y * DP3_;
    a = a - t;
    t = y * DP4_;
    a = a - t;
    float z = a * a, r;
    if (z > 1.0e-8f) {
        r = 9.38540185543E-3f * z + 3.11992232697E-3f;
        r = r * z + 2.44301354525E-2f;
        r = r * z + 5.34112807005E-2f;
        r = r * z + 1.33387994085E-1f;
        r = r * z + 3.33331568548E-1f;
        r = r * z;
        r = r * a + a;
    } else
        r = a;
    if (j & 2)
        r = -1.0f / r;
    return x < 0.0f ? -r : r;
}

float dsp_atan_f32(float x)
{
    float a = __builtin_fabsf(x), y;
    if (a > 2.414213562373095f) {                     /* tan(3 pi / 8) */
        y = 1.5707963267948966192f;
        a = -1.0f / a;
    } else if (a > 0.4142135623730950f) {             /* tan(pi / 8) */
        y = 0.7853981633974483096f;
        float n = a - 1.0f, d = a + 1.0f;
        a = n / d;
    } else
        y = 0.0f;
    float z = a * a;
    float p = 8.05374449538e-2f * z - 1.38776856032E-1f;
    p = p * z + 1.99777106478E-1f;
    p = p * z - 3.33329491539E-1f;
    p = p * z;
    p = p * a + a;
    y = y + p;
    return x < 0.0f ? -y : y;
}

/* asin on 0 .. 1 */
static float asin_pos_(float a)
{
    float z;
    int16_t flag = 0;
    if (a > 0.5f) {
        z = 1.0f - a;
        z = 0.5f * z;
        a = dsp_sqrt_f32(z);
        flag = 1;
    } else
        z = a * a;
    float y = 4.2163199048E-2f * z + 2.4181311049E-2f;
    y = y * z + 4.5470025998E-2f;
    y = y * z + 7.4953002686E-2f;
    y = y * z + 1.6666752422E-1f;
    y = y * z;
    y = y * a + a;
    if (flag) {
        y = y + y;
        y = 1.5707963267948966192f - y;
    }
    return y;
}

float dsp_asin_f32(float x)
{
    float a = fmin_(__builtin_fabsf(x), 1.0f);
    float y = asin_pos_(a);
    return x < 0.0f ? -y : y;
}

float dsp_acos_f32(float x)
{
    x = clamp_(x, -1.0f, 1.0f);
    if (x < -0.5f) {
        float z = 1.0f + x;
        z = 0.5f * z;
        float a = asin_pos_(dsp_sqrt_f32(z));
        a = 2.0f * a;
        return 3.141592653589793238f - a;
    }
    if (x > 0.5f) {
        float z = 1.0f - x;
        z = 0.5f * z;
        float a = asin_pos_(dsp_sqrt_f32(z));
        return 2.0f * a;
    }
    float a = asin_pos_(__builtin_fabsf(x));
    if (x < 0.0f)
        a = -a;
    return 1.5707963267948966192f - a;
}

float dsp_hypot_f32(float x, float y)
{
    float s = y * y;
    s = x * x + s;
    return dsp_sqrt_f32(s);
}

void dsp_vexp_f32(const float *a, float *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++)
        y[i] = dsp_exp_f32(a[i]);
}

void dsp_vlog_f32(const float *a, float *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++)
        y[i] = dsp_log_f32(a[i]);
}

void dsp_vsin_f32(const float *a, float *y, int16_t n)
{
    f32_sincos_t sc;
    for (int16_t i = 0; i < n; i++) {
        dsp_sincos_f32(a[i], &sc);
        y[i] = sc.sin;
    }
}

void dsp_vcos_f32(const float *a, float *y, int16_t n)
{
    f32_sincos_t sc;
    for (int16_t i = 0; i < n; i++) {
        dsp_sincos_f32(a[i], &sc);
        y[i] = sc.cos;
    }
}
