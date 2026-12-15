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

/* The C99 special cases of powf; returns 1 with the result in *r, else 0
 * with |x| (finite, nonzero) in *ax and the result's sign in *sign. */
static int16_t pw_special(float x, float y, float *r, uint32_t *axp, uint32_t *sign)
{
    uint32_t ux = bits(x), uy = bits(y);
    uint32_t ax = ux & 0x7fffffffu, ay = uy & 0x7fffffffu;
    *r = 1.0f;
    if (ay == 0 || ux == 0x3f800000u)
        return 1;                               /* x^0, 1^y (even NaN) */
    *r = x + y;
    if (ax > 0x7f800000u || ay > 0x7f800000u)
        return 1;                               /* NaN */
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
        *r = ax == 0x3f800000u ? 1.0f
             : (ax < 0x3f800000u) == !(uy >> 31) ? 0.0f : fbits(0x7f800000u);
        return 1;
    }
    *sign = (ux >> 31) && yint == 1 ? 0x80000000u : 0;
    if (ax == 0 || ax == 0x7f800000u) {         /* +-0, +-Inf */
        *r = fbits(*sign | ((ax == 0) == (uy >> 31) ? 0x7f800000u : 0));
        return 1;
    }
    if ((ux >> 31) && yint == 0) {
        *r = fbits(0x7fc00000u);                /* negative ** non-integer */
        return 1;
    }
    *axp = ax;
    return 0;
}

/* powf in software double (the EX's, and the host's): correctly rounded
 * except near halfway points. */
float F(__powf_d)(float x, float y)
{
    float r;
    uint32_t ax, sign;
    if (pw_special(x, y, &r, &ax, &sign))
        return r;
    double t = (double)y * pw_log2((double)fbits(ax));
    if (t >= 128.0)
        return fbits(sign | 0x7f800000u);       /* overflow */
    if (t < -151.0)
        return fbits(sign);                     /* underflow */
    int32_t k = (int32_t)(t >= 0 ? t + 0.5 : t - 0.5);
    double d = pw_exp2(t - (double)k) * pw_bits((uint64_t)(k + 1023) << 52);
    return fbits(bits((float)d) | sign);
}

/* ---- powf in float pairs (the EF's) ---------------------------------------
 * The same reduction with hi + lo float pairs (Dekker's exact product by
 * Veltkamp splitting, exact sums) instead of double: log2 |x| = e +
 * log2 c + log2(1 + r) with c from a 47-entry table and |r| <= 0.0111,
 * t = y log2 |x| as a pair, 2^t = 2^k 2^(i/64) 2^z with a 65-entry table
 * and |z| <= 1/128. About 2^-38 relative before the final rounding:
 * within 0.5 + 2^-12 ulp. Results below 2^-126 are 0, as the EFPU
 * flushes them. Every step is a float operation in a fixed order, so a
 * host build gives the EF's bits. */
/* j = -19 .. 27: 1 / c (c = 1 + j / 64, rounded to float) and
 * -log2 of that float as hi + lo */
static const float pf_logt[47][3] = {
    {1.42222226f, -0.508146942f, 3.057534e-09f},
    {1.39130437f, -0.476438075f, 4.48875515e-09f},
    {1.36170208f, -0.445411116f, 1.32453106e-08f},
    {1.33333337f, -0.415037543f, 3.07052328e-10f},
    {1.30612242f, -0.385290116f, -1.02535722e-08f},
    {1.27999997f, -0.356143773f, -5.3764464e-09f},
    {1.25490201f, -0.3275747f, -8.96874219e-09f},
    {1.23076928f, -0.299560338f, 2.65525801e-09f},
    {1.20754719f, -0.272079557f, -9.75422765e-09f},
    {1.18518519f, -0.245112509f, -5.00619615e-11f},
    {1.16363633f, -0.218640238f, -2.74580181e-09f},
    {1.14285719f, -0.192645147f, 5.00692909e-09f},
    {1.12280703f, -0.167109996f, -5.0377541e-10f},
    {1.10344827f, -0.142019004f, 4.13171453e-09f},
    {1.08474576f, -0.117356956f, 2.67970868e-09f},
    {1.06666672f, -0.093109481f, 1.40277379e-09f},
    {1.04918027f, -0.0692625791f, -2.73680123e-09f},
    {1.03225803f, -0.0458036475f, 8.7089419e-10f},
    {1.01587307f, -0.02272016f, 1.58595692e-10f},
    {1.0f, 0.0f, 0.0f},
    {0.984615386f, 0.0223678108f, 8.54366133e-10f},
    {0.969696999f, 0.0443940759f, 4.92277441e-10f},
    {0.955223858f, 0.0660892203f, 3.70311404e-09f},
    {0.941176474f, 0.087462835f, 8.62015181e-10f},
    {0.927536249f, 0.108524427f, 3.08798609e-09f},
    {0.914285719f, 0.129283011f, -2.07634554e-09f},
    {0.901408434f, 0.149747148f, -1.77919457e-09f},
    {0.888888896f, 0.169924989f, 1.35070721e-09f},
    {0.876712322f, 0.189824566f, 3.38385386e-09f},
    {0.864864886f, 0.209453329f, 1.25104271e-09f},
    {0.853333354f, 0.228818655f, 5.47867252e-10f},
    {0.842105269f, 0.247927502f, 8.96993757e-10f},
    {0.83116883f, 0.266786546f, -3.47654461e-09f},
    {0.820512831f, 0.285402209f, -8.5150198e-09f},
    {0.810126603f, 0.303780705f, 7.16280324e-09f},
    {0.800000012f, 0.321928084f, -1.05071054e-08f},
    {0.790123463f, 0.339849979f, 1.34503297e-08f},
    {0.780487776f, 0.357552052f, 6.81847379e-09f},
    {0.771084309f, 0.375039488f, -2.9856595e-09f},
    {0.761904776f, 0.392317384f, 1.14250414e-08f},
    {0.752941191f, 0.409390897f, 1.13630367e-08f},
    {0.744186044f, 0.426264763f, -2.80186208e-09f},
    {0.735632181f, 0.442943513f, -1.21702159e-08f},
    {0.727272749f, 0.459431589f, -1.30081146e-08f},
    {0.719101131f, 0.475733429f, -1.30068578e-08f},
    {0.711111128f, 0.491853058f, 3.057534e-09f},
    {0.703296721f, 0.507794619f, -1.46854608e-08f},
};
/* i = -32 .. 32: 2^(i / 64) as hi + lo */
static const float pf_expt[65][2] = {
    {0.707106769f, 1.21016175e-08f},
    {0.714806676f, -6.71496458e-09f},
    {0.722590387f, 1.66209997e-08f},
    {0.730458915f, -1.81432878e-08f},
    {0.738413095f, -2.25044943e-08f},
    {0.746453881f, -1.71181007e-08f},
    {0.754582226f, -1.24796866e-08f},
    {0.762799084f, -8.81428441e-09f},
    {0.771105409f, 4.03545242e-09f},
    {0.779502213f, -1.28823325e-08f},
    {0.787990451f, -2.83051271e-08f},
    {0.796571076f, -2.45156839e-10f},
    {0.805245161f, 4.91810859e-09f},
    {0.81401372f, -8.63004157e-09f},
    {0.822877765f, -2.56248605e-08f},
    {0.83183831f, -1.96014938e-08f},
    {0.840896428f, -1.23776633e-08f},
    {0.850053191f, -1.43257362e-08f},
    {0.859309673f, -2.4248088e-08f},
    {0.868666947f, -2.92511171e-08f},
    {0.878126085f, -4.61788519e-09f},
    {0.88768822f, 2.67159894e-08f},
    {0.897354543f, -5.70752245e-09f},
    {0.907126069f, 1.86812912e-08f},
    {0.917004049f, -5.61963898e-09f},
    {0.926989555f, 7.18280591e-09f},
    {0.93708384f, -2.33150281e-08f},
    {0.947287977f, 1.40516923e-08f},
    {0.957603276f, 4.92266405e-09f},
    {0.96803087f, 2.67853615e-08f},
    {0.978572071f, -8.51090221e-09f},
    {0.98922801f, 3.01636316e-09f},
    {1.0f, 0.0f},
    {1.01088929f, -5.71160541e-09f},
    {1.0218972f, -4.81155986e-08f},
    {1.03302491f, -2.80908932e-08f},
    {1.04427373f, 4.83347016e-08f},
    {1.05564523f, -4.90716943e-08f},
    {1.06714046f, -5.93375198e-08f},
    {1.07876074f, 5.46159455e-08f},
    {1.09050775f, -1.30775399e-08f},
    {1.10238254f, 4.260502e-08f},
    {1.1143868f, -5.43554002e-08f},
    {1.12652159f, 3.12364143e-08f},
    {1.13878858f, 5.38622231e-08f},
    {1.15118921f, 2.19222827e-08f},
    {1.1637249f, -4.05144149e-08f},
    {1.17639697f, 2.56697508e-08f},
    {1.18920708f, 3.79763527e-08f},
    {1.20215678f, -5.06975653e-08f},
    {1.21524739f, -3.26739489e-08f},
    {1.22848058f, -4.13620036e-08f},
    {1.24185777f, 4.4968381e-08f},
    {1.25538075f, 7.32223748e-09f},
    {1.26905096f, 1.41933332e-09f},
    {1.28287005f, -3.81662169e-08f},
    {1.29683959f, -4.01899953e-08f},
    {1.31096125f, -3.49657157e-08f},
    {1.32523668f, -3.49637332e-08f},
    {1.33966756f, -3.46167397e-08f},
    {1.35425556f, -1.01233493e-08f},
    {1.36900246f, -3.84588184e-08f},
    {1.38390994f, -5.87557736e-08f},
    {1.39897966f, 8.68943406e-09f},
    {1.41421354f, 2.4203235e-08f},
};
#define PF_IL2H 1.44269502f
#define PF_IL2L 1.92596303e-08f
#define PF_LN2H 0.693147182f
#define PF_LN2L -1.90465421e-09f

static void pf_split(float a, float *h, float *l)
{
    float c = 4097.0f * a;
    float hh = c - (c - a);
    *h = hh;
    *l = a - hh;
}

/* p + e = a b exactly */
static void pf_prod(float a, float b, float *p, float *e)
{
    float ah, al, bh, bl, pp = a * b;
    pf_split(a, &ah, &al);
    pf_split(b, &bh, &bl);
    *p = pp;
    *e = (((ah * bh - pp) + ah * bl) + al * bh) + al * bl;
}

/* s + e = a + b exactly */
static void pf_sum(float a, float b, float *s, float *e)
{
    float ss = a + b, bb = ss - a;
    *s = ss;
    *e = (a - (ss - bb)) + (b - bb);
}

/* the same for |a| >= |b| (or a == 0) */
static void pf_fsum(float a, float b, float *s, float *e)
{
    float ss = a + b;
    *s = ss;
    *e = b - (ss - a);
}

float F(__powf_f)(float x, float y)
{
    float r;
    uint32_t ax, sign;
    if (pw_special(x, y, &r, &ax, &sign))
        return r;
    /* |x| = 2^e m, sqrt(1/2) <= m < sqrt(2) */
    int32_t e = (int32_t)(ax >> 23) - 127;
    uint32_t mb = ax & 0x7fffffu;
    if (e == -127) {                            /* denormal */
        e = -126;
        while (!(mb & 0x800000u)) {
            mb <<= 1;
            e -= 1;
        }
        mb &= 0x7fffffu;
    }
    float m = fbits(mb | 0x3f800000u);
    if (m > 1.41421354f) {
        m = m * 0.5f;
        e += 1;
    }
    float jf = (m - 1.0f) * 64.0f;
    int16_t j = (int16_t)(jf >= 0 ? jf + 0.5f : jf - 0.5f);
    const float *lt = pf_logt[j + 19];
    /* r = m / c - 1 = rh + rl exactly */
    float ph, pl, rh, rl;
    pf_prod(m, lt[0], &ph, &pl);
    pf_fsum(ph - 1.0f, pl, &rh, &rl);
    /* ln(1 + r) = u + small: r - r^2 / 2 exact in the pair, the rest in float */
    float sh, sl, u, ue;
    pf_prod(rh, rh, &sh, &sl);
    pf_fsum(rh, -0.5f * sh, &u, &ue);
    float q = -0.125f;
    q = q * rh + 0.142857143f;
    q = q * rh - 0.166666667f;
    q = q * rh + 0.2f;
    q = q * rh - 0.25f;
    q = q * rh + 0.333333333f;
    q = q * sh;
    q = q * rh;
    float small = (((ue + rl) - 0.5f * sl) - rh * rl) + q;
    /* log2 |x| = L = e + log2 c + ln(1 + r) / ln 2 */
    float vh, vl, s1, e1, h, e2, lh, ll;
    pf_prod(u, PF_IL2H, &vh, &vl);
    float lo2 = (vl + u * PF_IL2L) + small * PF_IL2H;
    pf_sum((float)e, lt[1], &s1, &e1);
    pf_sum(s1, vh, &h, &e2);
    pf_fsum(h, ((e1 + e2) + lt[2]) + lo2, &lh, &ll);
    /* t = y L */
    float th, tl;
    th = y * lh;
    if (th >= 128.0f)
        return fbits(sign | 0x7f800000u);       /* overflow */
    if (th <= -127.0f)
        return fbits(sign);                     /* below 2^-126 */
    pf_prod(y, lh, &th, &tl);
    pf_fsum(th, tl + y * ll, &th, &tl);
    /* 2^t = 2^k 2^(i / 64) 2^g, |g| <= 1/128, z = (g + tl) ln 2 */
    int32_t k = (int32_t)(th >= 0 ? th + 0.5f : th - 0.5f);
    float f1 = th - (float)k;
    float fi = f1 * 64.0f;
    int16_t i = (int16_t)(fi >= 0 ? fi + 0.5f : fi - 0.5f);
    float g = f1 - (float)i * 0.015625f;
    float zh, zl;
    pf_prod(g, PF_LN2H, &zh, &zl);
    pf_sum(zh, (zl + g * PF_LN2L) + tl * PF_LN2H, &zh, &zl);  /* tl may be 2^-18: fold it in */
    float q2 = 0.00833333333f;
    q2 = q2 * zh + 0.0416666667f;
    q2 = q2 * zh + 0.166666667f;
    q2 = q2 * zh + 0.5f;
    q2 = q2 * (zh * zh);
    const float *et = pf_expt[i + 32];
    float mh, ml, rh2, re;
    pf_prod(et[0], zh, &mh, &ml);
    pf_fsum(et[0], mh, &rh2, &re);
    float f = rh2 + ((((re + ml) + et[0] * (zl + q2)) + et[1] * zh) + et[1]);
    int32_t ex = (int32_t)(bits(f) >> 23) + k;
    if (ex >= 255)
        return fbits(sign | 0x7f800000u);
    if (ex <= 0)
        return fbits(sign);
    return fbits(((uint32_t)ex << 23 | (bits(f) & 0x7fffffu)) | sign);
}

float F(powf)(float x, float y)
{
#if defined(__DSP56800EF__)
    return F(__powf_f)(x, y);
#else
    return F(__powf_d)(x, y);
#endif
}
