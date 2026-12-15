/* Single-precision math library (include/dsc_math.h). Exact operations by
 * bit manipulation, sqrtf correctly rounded, the transcendental functions
 * with the Cephes single-precision polynomials (Stephen L. Moshier's
 * Cephes library, whose float routines are free to use), computed in float
 * in a fixed order so every target gives the same bits. int is 16 bits
 * here: anything that can exceed it is int32_t. */
#include <stdint.h>
#include "../include/dsc_math.h"

#define F(f) DSC_MATH_NAME(f)

static uint32_t bits(float x)
{
    union { float f; uint32_t u; } v = {x};
    return v.u;
}

static float fbits(uint32_t u)
{
    union { uint32_t u; float f; } v = {u};
    return v.f;
}

#define PIO4F   0.7853981633974483096f
#define PIO2F   1.5707963267948966192f
#define PIF     3.141592653589793238f
#define LOG2EF  1.44269504088896341f
#define SQRTHF  0.707106781186547524f

/* ---- exact operations ---------------------------------------------------- */
float F(fabsf)(float x)
{
    return fbits(bits(x) & 0x7fffffffu);
}

float F(copysignf)(float x, float y)
{
    return fbits((bits(x) & 0x7fffffffu) | (bits(y) & 0x80000000u));
}

/* x rounded toward zero to an integer (as truncf) */
float F(truncf)(float x)
{
    uint32_t u = bits(x);
    int16_t e = (int16_t)((u >> 23) & 0xff) - 127;
    if (e >= 23)
        return x;                           /* integer, Inf or NaN */
    if (e < 0)
        return fbits(u & 0x80000000u);      /* |x| < 1: +-0 */
    return fbits(u & ~(0x007fffffu >> e));
}

float F(floorf)(float x)
{
    float t = F(truncf)(x);
    return (x < 0.0f && t != x) ? t - 1.0f : t;
}

float F(ceilf)(float x)
{
    float t = F(truncf)(x);
    return (x > 0.0f && t != x) ? t + 1.0f : t;
}

/* halfway cases away from zero */
float F(roundf)(float x)
{
    uint32_t u = bits(x);
    int16_t e = (int16_t)((u >> 23) & 0xff) - 127;
    if (e >= 23)
        return x;
    if (e < -1)
        return fbits(u & 0x80000000u);      /* |x| < 0.5 */
    if (e == -1)
        return fbits((u & 0x80000000u) | 0x3f800000u);  /* 0.5 <= |x| < 1: +-1 */
    uint32_t half = 0x00400000u >> e;
    u += half;
    return fbits(u & ~(0x007fffffu >> e));
}

float F(ldexpf)(float x, int n)
{
    uint32_t u = bits(x);
    int32_t e = (int32_t)((u >> 23) & 0xff);
    if (e == 0 || e == 0xff)
        return x;                           /* zero (denormals: as zero), Inf, NaN */
    e += n;
    if (e >= 0xff)
        return fbits((u & 0x80000000u) | 0x7f800000u);  /* overflow: Inf */
    if (e <= 0)
        return fbits(u & 0x80000000u);      /* underflow: +-0 */
    return fbits((u & 0x807fffffu) | ((uint32_t)e << 23));
}

float F(frexpf)(float x, int *ep)
{
    uint32_t u = bits(x);
    int16_t e = (int16_t)((u >> 23) & 0xff);
    if (e == 0 || e == 0xff) {
        *ep = 0;
        return e == 0 ? fbits(u & 0x80000000u) : x;
    }
    *ep = e - 126;
    return fbits((u & 0x807fffffu) | 0x3f000000u);      /* 0.5 <= |m| < 1 */
}

float F(fminf)(float x, float y)
{
    if (x != x)
        return y;
    if (y != y)
        return x;
    return y < x ? y : x;
}

float F(fmaxf)(float x, float y)
{
    if (x != x)
        return y;
    if (y != y)
        return x;
    return y > x ? y : x;
}

/* the exact remainder x - n y, n = trunc(x / y), by long division of the
 * significands */
float F(fmodf)(float x, float y)
{
    uint32_t ux = bits(x), uy = bits(y), sx = ux & 0x80000000u;
    int16_t ex = (int16_t)((ux >> 23) & 0xff), ey = (int16_t)((uy >> 23) & 0xff);
    if ((uy << 1) == 0 || ex == 0xff || ey == 0xff || y != y)
        return (x * y) / (x * y);           /* NaN (Inf, NaN or y == 0) */
    if ((ux << 1) <= (uy << 1))
        return (ux << 1) == (uy << 1) ? fbits(sx) : x;
    if (ex == 0)
        return fbits(sx);                   /* denormal x (as zero) */
    if (ey == 0)
        return (x * y) / (x * y);
    uint32_t mx = (ux & 0x007fffffu) | 0x00800000u, my = (uy & 0x007fffffu) | 0x00800000u;
    for (; ex > ey; ex--) {
        uint32_t d = mx - my;
        if (mx >= my) {
            if (d == 0)
                return fbits(sx);
            mx = d;
        }
        mx <<= 1;
    }
    if (mx >= my) {
        mx -= my;
        if (mx == 0)
            return fbits(sx);
    }
    while (mx < 0x00800000u) {              /* normalise */
        mx <<= 1;
        ex--;
    }
    if (ex <= 0)
        return fbits(sx);                   /* would be denormal: +-0 */
    return fbits(sx | ((uint32_t)ex << 23) | (mx & 0x007fffffu));
}

/* ---- square root and hypot ------------------------------------------------- */
float F(sqrtf)(float x)
{
#if defined(__DSP56800EF__)
    if (x < 0.0f)
        return fbits(0x7fc00000u);
    return __builtin_elementwise_sqrt(x);   /* FSSQRT */
#else
    uint32_t u = bits(x);
    if ((u & 0x7fffffffu) == 0)
        return x;                           /* +-0 */
    if (u >> 31)
        return fbits(0x7fc00000u);          /* negative: NaN */
    int16_t e = (int16_t)(u >> 23);
    if (e == 0xff)
        return x;                           /* Inf, NaN */
    if (e == 0)
        return 0.0f;                        /* denormal: as zero */
    e -= 127;
    uint32_t m = (u & 0x7fffffu) | 0x800000u;
    if (e & 1) {
        m <<= 1;
        e--;
    }
    /* 25-bit root (24 bits and a guard bit) of R = m 2^25 (< 2^50), two
     * radicand bits per step: the remainder stays below 2^27, so 32-bit
     * arithmetic does (no 64-bit helpers on the EX) */
    uint32_t r = 0, a = 0;
    for (int16_t s = 48; s >= 0; s -= 2) {
        uint32_t pair = s >= 25 ? (m >> (s - 25)) & 3 : s == 24 ? (m << 1) & 2 : 0;
        a = (a << 2) | pair;
        uint32_t t = (r << 2) | 1;
        if (a >= t) {
            a -= t;
            r = (r << 1) | 1;
        } else
            r <<= 1;
    }
    uint32_t q = r, g = q & 1;
    q >>= 1;
    if (g && (a != 0 || (q & 1)))
        q++;
    return fbits(((uint32_t)(e / 2 + 127) << 23) + (q - 0x800000u));
#endif
}

/* sqrt(x^2 + y^2) scaled by a power of two, so it doesn't overflow or lose
 * small arguments */
float F(hypotf)(float x, float y)
{
    float a = F(fabsf)(x), b = F(fabsf)(y);
    if (a < b) {
        float t = a;
        a = b;
        b = t;
    }
    if (b == 0.0f)
        return a;
    uint32_t ua = bits(a);
    if ((ua >> 23) == 0xff)
        return a;                           /* Inf (or NaN) */
    int16_t e = (int16_t)(ua >> 23) - 127;
    int16_t k = -e;                         /* a 2^k in 1 .. 2 */
    float as = F(ldexpf)(a, k), bs = F(ldexpf)(b, k);
    float s = bs * bs;
    s = as * as + s;
    return F(ldexpf)(F(sqrtf)(s), -k);
}

/* ---- sin, cos, tan --------------------------------------------------------- */
/* Cephes sinf.c: octant j of x / (pi/4), reduced with pi/4 in three parts */
#define DP1 0.78515625f
#define DP2 2.4187564849853515625e-4f
#define DP3 3.77489497744594108e-8f
#define FOPI 1.27323954473516f              /* 4 / pi */

static float sin_poly(float x, float z)
{
    float y = -1.9515295891E-4f * z + 8.3321608736E-3f;
    y = y * z - 1.6666654611E-1f;
    y = y * z;
    return y * x + x;
}

static float cos_poly(float z)
{
    float y = 2.443315711809948E-005f * z - 1.388731625493765E-003f;
    y = y * z + 4.166664568298827E-002f;
    y = y * z;
    y = y * z;
    float h = 0.5f * z;
    y = y - h;
    return y + 1.0f;
}

/* x reduced to -pi/4 .. pi/4 (|x| as input); returns the octant */
static int32_t reduce(float *xp)
{
    float x = *xp;
    int32_t j = (int32_t)(FOPI * x);
    float y = (float)j;
    if (j & 1) {
        j += 1;
        y += 1.0f;
    }
    float t = y * DP1;
    x = x - t;
    t = y * DP2;
    x = x - t;
    t = y * DP3;
    x = x - t;
    *xp = x;
    return j;
}

float F(sinf)(float x)
{
    int16_t sign = 1;
    if (x < 0.0f) {
        x = -x;
        sign = -1;
    }
    int32_t j = reduce(&x);
    j &= 7;
    if (j > 3) {
        sign = -sign;
        j -= 4;
    }
    float z = x * x, y;
    if (j == 1 || j == 2)
        y = cos_poly(z);
    else
        y = sin_poly(x, z);
    return sign < 0 ? -y : y;
}

float F(cosf)(float x)
{
    int16_t sign = 1;
    if (x < 0.0f)
        x = -x;
    int32_t j = reduce(&x);
    j &= 7;
    if (j > 3) {
        j -= 4;
        sign = -sign;
    }
    if (j > 1)
        sign = -sign;
    float z = x * x, y;
    if (j == 1 || j == 2)
        y = sin_poly(x, z);
    else
        y = cos_poly(z);
    return sign < 0 ? -y : y;
}

float F(tanf)(float x)
{
    int16_t sign = 1;
    if (x < 0.0f) {
        x = -x;
        sign = -1;
    }
    int32_t j = reduce(&x);
    float z = x * x, y;
    if (z > 1.0e-8f) {                      /* |x| > 1e-4 (x may be negative) */
        y = 9.38540185543E-3f * z + 3.11992232697E-3f;
        y = y * z + 2.44301354525E-2f;
        y = y * z + 5.34112807005E-2f;
        y = y * z + 1.33387994085E-1f;
        y = y * z + 3.33331568548E-1f;
        y = y * z;
        y = y * x + x;
    } else
        y = x;
    if (j & 2)
        y = -1.0f / y;
    return sign < 0 ? -y : y;
}

/* ---- inverse trigonometric -------------------------------------------------- */
float F(asinf)(float x)
{
    float a = F(fabsf)(x), z;
    int16_t flag = 0;
    if (a > 1.0f)
        return fbits(0x7fc00000u);          /* NaN */
    if (a > 0.5f) {
        z = 1.0f - a;
        z = 0.5f * z;
        a = F(sqrtf)(z);
        flag = 1;
    } else
        z = a * a;
    float y;
    if (a < 1.0e-4f)
        y = a;
    else {
        y = 4.2163199048E-2f * z + 2.4181311049E-2f;
        y = y * z + 4.5470025998E-2f;
        y = y * z + 7.4953002686E-2f;
        y = y * z + 1.6666752422E-1f;
        y = y * z;
        y = y * a + a;
    }
    if (flag) {
        y = y + y;
        y = PIO2F - y;
    }
    return x < 0.0f ? -y : y;
}

float F(acosf)(float x)
{
    if (x < -1.0f || x > 1.0f)
        return fbits(0x7fc00000u);
    if (x < -0.5f) {
        float z = 1.0f + x;
        z = 0.5f * z;
        float a = F(asinf)(F(sqrtf)(z));
        a = 2.0f * a;
        return PIF - a;
    }
    if (x > 0.5f) {
        float z = 1.0f - x;
        z = 0.5f * z;
        float a = F(asinf)(F(sqrtf)(z));
        return 2.0f * a;
    }
    return PIO2F - F(asinf)(x);
}

float F(atanf)(float x)
{
    float a = F(fabsf)(x), y;
    if (a > 2.414213562373095f) {           /* tan(3 pi / 8) */
        y = PIO2F;
        a = -1.0f / a;
    } else if (a > 0.4142135623730950f) {   /* tan(pi / 8) */
        y = PIO4F;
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

float F(atan2f)(float y, float x)
{
    if (x != x || y != y)
        return x + y;
    if (x == 0.0f) {
        if (y == 0.0f)
            return (bits(x) >> 31) ? F(copysignf)(PIF, y) : y;   /* +-0 or +-pi */
        return y > 0.0f ? PIO2F : -PIO2F;
    }
    float z = F(atanf)(y / x);
    if (x < 0.0f) {
        if (y < 0.0f || (y == 0.0f && (bits(y) >> 31)))
            z = z - PIF;
        else
            z = z + PIF;
    }
    return z;
}

/* ---- exponential and logarithm ---------------------------------------------- */
#define EXP_C1 0.693359375f
#define EXP_C2 -2.12194440e-4f
#define MAXLOGF 88.72283905206835f
#define MINLOGF -87.33654475055310f

float F(expf)(float x)
{
    if (x != x)
        return x;
    if (x > MAXLOGF)
        return fbits(0x7f800000u);          /* overflow: Inf */
    if (x < MINLOGF)
        return 0.0f;
    /* x = n ln 2 + r, |r| <= ln 2 / 2 */
    float t = LOG2EF * x;
    t = t + 0.5f;
    float z = F(floorf)(t);
    int16_t n = (int16_t)z;
    t = z * EXP_C1;
    x = x - t;
    t = z * EXP_C2;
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
    return F(ldexpf)(y, n);
}

float F(exp2f)(float x)
{
    if (x != x)
        return x;
    if (x > 128.0f)
        return fbits(0x7f800000u);
    if (x < -126.0f)
        return 0.0f;
    /* x = n + r, |r| <= 1/2 */
    float t = x + 0.5f;
    float z = F(floorf)(t);
    int16_t n = (int16_t)z;
    x = x - z;
    float y = 1.535336188319500E-004f * x + 1.339887440266574E-003f;
    y = y * x + 9.618437357674640E-003f;
    y = y * x + 5.550332471162809E-002f;
    y = y * x + 2.402264791363012E-001f;
    y = y * x + 6.931472028550421E-001f;
    y = y * x;
    y = y + 1.0f;
    return F(ldexpf)(y, n);
}

/* log(x) = e ln 2 + log(1 + f), the Cephes polynomial: f in *fp, the
 * polynomial part f^3 P(f) in *yp, f^2 in *zp; returns e */
static int16_t log_core(float x, float *fp, float *yp, float *zp)
{
    int e;
    x = F(frexpf)(x, &e);                   /* 0.5 <= x < 1 */
    if (x < SQRTHF) {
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
    return (int16_t)e;
}

static float log_special(float x, int16_t *done)
{
    uint32_t u = bits(x);
    *done = 1;
    if (x != x)
        return x;
    if ((u & 0x7fffffffu) == 0 || (u & 0x7f800000u) == 0)
        return fbits(0xff800000u);          /* +-0 (and denormals): -Inf */
    if (u >> 31)
        return fbits(0x7fc00000u);          /* negative: NaN */
    if ((u >> 23) == 0xff)
        return x;                           /* +Inf */
    *done = 0;
    return 0.0f;
}

float F(logf)(float x)
{
    int16_t done;
    float s = log_special(x, &done), f, y, z;
    if (done)
        return s;
    float fe = (float)log_core(x, &f, &y, &z);
    float t = fe * EXP_C2;
    y = y + t;
    t = 0.5f * z;
    y = y - t;
    z = f + y;
    t = fe * EXP_C1;
    return z + t;
}

float F(log2f)(float x)
{
    int16_t done;
    float s = log_special(x, &done), f, y, z;
    if (done)
        return s;
    float fe = (float)log_core(x, &f, &y, &z);
    float t = 0.5f * z;
    y = y - t;
    /* log2(e) = 1 + LOG2EA */
    z = y * 0.44269504088896340736f;
    t = f * 0.44269504088896340736f;
    z = z + t;
    z = z + y;
    z = z + f;
    return z + fe;
}

float F(log10f)(float x)
{
    int16_t done;
    float s = log_special(x, &done), f, y, z;
    if (done)
        return s;
    float fe = (float)log_core(x, &f, &y, &z);
    float t = 0.5f * z;
    y = y - t;
    /* log10(e) = L10EA + L10EB, log10(2) = L102A + L102B */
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

/* ---- hyperbolic --------------------------------------------------------------- */
float F(tanhf)(float x)
{
    float a = F(fabsf)(x);
    if (a > 9.0f)
        return x < 0.0f ? -1.0f : 1.0f;
    if (a >= 0.625f) {
        float e = a + a;
        e = F(expf)(e);
        e = e + 1.0f;
        float t = 2.0f / e;
        t = 1.0f - t;
        return x < 0.0f ? -t : t;
    }
    if (a < 1.0e-5f)
        return x;
    float z = x * x;
    float y = -5.70498872745E-3f * z + 2.06390887954E-2f;
    y = y * z - 5.37397155531E-2f;
    y = y * z + 1.33314422036E-1f;
    y = y * z - 3.33332819422E-1f;
    y = y * z;
    return y * x + x;
}

/* ---- powf: log2 and exp2 in double -------------------------------------- */

/* In float, exp(y log x) loses |y log x| 2^-24 of relative accuracy, so
 * the core runs in double (software on every DSC core): log2 |x| from the
 * atanh series, t = y log2 |x|, 2^t = 2^k 2^f with |f| <= 1/2 from the
 * exponential series, scaled by 2^k exactly in double and rounded to
 * float once (also into the denormals). The double result is within
 * about 2^-44 relative, so the float result is the correctly rounded one
 * except within 2^-20 ulp of a halfway point. */
static double pw_bits(uint64_t u)
{
    union { uint64_t u; double d; } v = {u};
    return v.d;
}

static double pw_log2(double x)                 /* x > 0, normal */
{
    union { double d; uint64_t u; } v = {x};
    int32_t e = (int32_t)(v.u >> 52) - 1023;
    double m = pw_bits((v.u & 0x000fffffffffffffull) | 0x3ff0000000000000ull);
    if (m > 1.4142135623730951) {
        m = m * 0.5;
        e += 1;
    }
    double s = (m - 1.0) / (m + 1.0), z = s * s;    /* |s| <= 0.1716 */
    double p = 1.0 / 21;
    p = p * z + 1.0 / 19;
    p = p * z + 1.0 / 17;
    p = p * z + 1.0 / 15;
    p = p * z + 1.0 / 13;
    p = p * z + 1.0 / 11;
    p = p * z + 1.0 / 9;
    p = p * z + 1.0 / 7;
    p = p * z + 1.0 / 5;
    p = p * z + 1.0 / 3;
    p = p * z;
    /* ln m = 2 s (1 + p); log2 m = (2 / ln 2) (s + s p) */
    double l = (s * p + s) * 2.8853900817779268;
    return l + (double)e;
}

static double pw_exp2(double f)                 /* |f| <= 1/2 */
{
    double z = f * 0.6931471805599453;
    double p = 1.0 / 6227020800.0;              /* 1/13! */
    p = p * z + 1.0 / 479001600.0;
    p = p * z + 1.0 / 39916800.0;
    p = p * z + 1.0 / 3628800.0;
    p = p * z + 1.0 / 362880.0;
    p = p * z + 1.0 / 40320.0;
    p = p * z + 1.0 / 5040.0;
    p = p * z + 1.0 / 720.0;
    p = p * z + 1.0 / 120.0;
    p = p * z + 1.0 / 24.0;
    p = p * z + 1.0 / 6.0;
    p = p * z + 0.5;
    p = p * z + 1.0;
    return p * z + 1.0;
}

float F(powf)(float x, float y)
{
    uint32_t ux = bits(x), uy = bits(y);
    uint32_t ax = ux & 0x7fffffffu, ay = uy & 0x7fffffffu;
    if (ay == 0 || ux == 0x3f800000u)
        return 1.0f;                            /* x^0, 1^y (even NaN) */
    if (ax > 0x7f800000u || ay > 0x7f800000u)
        return x + y;                           /* NaN */
    int16_t yint = 0;                           /* 0 not an integer, 1 odd, 2 even */
    if (ay >= 0x4b800000u)
        yint = 2;                               /* |y| >= 2^24 (or Inf) */
    else if (ay >= 0x3f800000u) {
        int16_t sh = (int16_t)(150 - (int16_t)(ay >> 23));
        uint32_t m = (ay & 0x7fffffu) | 0x800000u;
        if ((m & ((1ul << sh) - 1)) == 0)
            yint = ((m >> sh) & 1) ? 1 : 2;
    }
    if (ay == 0x7f800000u) {                    /* y = +-Inf */
        if (ax == 0x3f800000u)
            return 1.0f;
        return (ax < 0x3f800000u) == !(uy >> 31) ? 0.0f : fbits(0x7f800000u);
    }
    uint32_t sign = (ux >> 31) && yint == 1 ? 0x80000000u : 0;
    if (ax == 0 || ax == 0x7f800000u)           /* +-0, +-Inf */
        return fbits(sign | ((ax == 0) == (uy >> 31) ? 0x7f800000u : 0));
    if ((ux >> 31) && yint == 0)
        return fbits(0x7fc00000u);              /* negative ** non-integer */
    double t = (double)y * pw_log2((double)fbits(ax));
    if (t >= 128.0)
        return fbits(sign | 0x7f800000u);       /* overflow */
    if (t < -151.0)
        return fbits(sign);                     /* underflow */
    int32_t k = (int32_t)(t >= 0 ? t + 0.5 : t - 0.5);
    double r = pw_exp2(t - (double)k) * pw_bits((uint64_t)(k + 1023) << 52);
    return fbits(bits((float)r) | sign);
}
