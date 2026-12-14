/* Single-precision code shaped for the DSP56800EF's EFPU (-mcpu=56800ef):
 * multiply-add chains, compares feeding branches and selects, conversions
 * from and to 16- and 32-bit integers, floats crossing calls, enough live
 * values to spill F registers, float arrays and structs in memory.
 * Every value stays a normal number (or zero), where the EFPU is exactly
 * IEEE single precision; on the EX the same code runs in soft float. */
#include "harness.h"

static volatile const float xv[] = {1.5f, -2.25f, 0.1f, 3.0e5f, -7.0e-3f, 1.0f / 3.0f,
                                    2.0f, -0.5f, 1234.5678f, 1.0e-20f, -9.75f, 6.0e5f};
static volatile const int16_t sv[] = {0, 1, -1, 7, -300, 32767, -32768, 12345};

static uint32_t bits(float f)
{
    union { float f; uint32_t u; } u = {f};
    return u.u;
}

#define RF(x) R32(bits(x))

__attribute__((noinline)) static float dot(const float *a, const float *b, int16_t n)
{
    float s = 0.0f;
    for (int16_t i = 0; i < n; i++)
        s += a[i] * b[i];
    return s;
}

__attribute__((noinline)) static float horner(float x)
{
    /* 1 - x/2 + x^2/24 - x^3/720 */
    return ((-1.0f / 720.0f * x + 1.0f / 24.0f) * x - 0.5f) * x + 1.0f;
}

__attribute__((noinline)) static float msub(float a, float b, float c)
{
    return a * b - c;
}

__attribute__((noinline)) static float nmadd(float a, float b, float c)
{
    return -(a * b + c);
}

__attribute__((noinline)) static float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : x > hi ? hi : x;
}

__attribute__((noinline)) static int16_t cmps(float a, float b)
{
    return (int16_t)((a == b) | (a != b) << 1 | (a < b) << 2 | (a <= b) << 3 |
                     (a > b) << 4 | (a >= b) << 5);
}

__attribute__((noinline)) static int16_t branchy(float a, float b)
{
    int16_t k = 0;
    if (a < b)
        k += 1;
    if (a >= b * 2.0f)
        k += 10;
    if (a == 0.0f)
        k += 100;
    if (!(a > -b))
        k += 1000;
    return k;
}

/* More live floats than F registers: spills and reloads. */
__attribute__((noinline)) static float many(const volatile float *v)
{
    float a = v[0], b = v[1], c = v[2], d = v[3], e = v[4], f = v[5], g = v[6], h = v[7],
          i = v[8], j = v[10];
    float s1 = a * b + c, s2 = d * e + f, s3 = g * h + i, s4 = j * a + b;
    float t1 = s1 * s2 - s3, t2 = s3 * s4 + s1, t3 = s2 - s4 * c;
    return t1 * a + t2 * d + t3 * g + (h - i) * (j + e) + f * b;
}

struct pt { float x, y; int16_t tag; float w; };

__attribute__((noinline)) static struct pt blend(struct pt p, struct pt q, float t)
{
    struct pt r;
    r.x = p.x + (q.x - p.x) * t;
    r.y = p.y + (q.y - p.y) * t;
    r.tag = (int16_t)(p.tag + q.tag);
    r.w = p.w > q.w ? p.w : q.w;
    return r;
}

static float fmax_c(float a, float b)
{
#ifdef __DSP56800EF__
    return __builtin_fmaxf(a, b);           /* FSMAX */
#else
    return a < b ? b : a;
#endif
}

static float fmin_c(float a, float b)
{
#ifdef __DSP56800EF__
    return __builtin_fminf(a, b);           /* FSMIN */
#else
    return b < a ? b : a;
#endif
}

/* A Q15 FIR in float: products accumulate in an F register. */
__attribute__((noinline)) static void fir(const float *x, float *y, int16_t n)
{
    static const float h[5] = {0.1f, 0.2f, 0.4f, 0.2f, 0.1f};
    for (int16_t i = 4; i < n; i++) {
        float s = 0.0f;
        for (int16_t k = 0; k < 5; k++)
            s += h[k] * x[i - k];
        y[i] = s;
    }
}

void run_tests(void)
{
    float a[12], b[12];
    for (int16_t i = 0; i < 12; i++) {
        a[i] = xv[i];
        b[i] = xv[11 - i] * 0.25f;
    }
    for (int16_t n = 0; n <= 12; n += 3)
        RF(dot(a, b, n));
    for (int16_t i = 0; i < 12; i++) {
        float x = xv[i];
        RF(horner(x));
        RF(msub(x, xv[(i + 3) % 12], xv[(i + 5) % 12]));
        RF(nmadd(x, xv[(i + 1) % 12], xv[(i + 7) % 12]));
        RF(clampf(x, -1.0f, 1000.0f));
        RF(fmax_c(x, xv[(i + 2) % 12]));
        RF(fmin_c(x, xv[(i + 2) % 12]));
        RF(-x);
        RF(__builtin_fabsf(x));
        RF(-__builtin_fabsf(x));
        RF(x / xv[(i + 4) % 12]);
    }
    for (int16_t i = 0; i < 12; i++)
        for (int16_t j = 0; j < 12; j += 5) {
            RS16(cmps(xv[i], xv[j]));
            RS16(branchy(xv[i], xv[j]));
        }
    RS16(cmps(0.0f, -0.0f));
    RS16(branchy(-0.0f, 0.0f));
    RF(many(xv));
    RF(many(xv + 1));

    /* conversions */
    for (int16_t i = 0; i < 8; i++) {
        int16_t s = sv[i];
        float f = s;
        RF(f);
        RF((float)(uint16_t)s);
        RS16((int16_t)(f * 0.5f));
        R16((uint16_t)(f < 0 ? -f : f));
        int32_t l = (int32_t)s * 65537;
        RF((float)l);
        R32((int32_t)((float)l * 0.75f));
        R32((uint32_t)((float)(uint32_t)l));
    }
    for (int16_t i = 0; i < 12; i++) {
        float x = xv[i];
        if (x > -2.0e9f && x < 2.0e9f)
            R32((int32_t)x);
        if (x >= 0.0f && x < 4.0e9f)
            R32((uint32_t)x);
    }

    /* structs and arrays in memory */
    struct pt p = {1.0f, -2.0f, 3, 0.5f}, q = {4.0f, 8.0f, -1, 0.25f};
    for (int16_t i = 0; i <= 4; i++) {
        struct pt r = blend(p, q, i * 0.25f);
        RF(r.x);
        RF(r.y);
        RS16(r.tag);
        RF(r.w);
    }
    float y[12];
    fir(a, y, 12);
    for (int16_t i = 4; i < 12; i++)
        RF(y[i]);
}
