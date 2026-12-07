/* Q16.16 fixed-point library: multiply and divide with rounding and
 * saturation (64-bit intermediates), bit-by-bit square root, log2 by
 * normalise-and-square, exp2 by a polynomial on the fraction, sine by
 * table interpolation, and a few compositions (hypot, pow). */
#include "harness.h"

typedef int32_t fix;
#define FIX_ONE 65536L
#define FIX_MAX 0x7fffffffL
#define FIX_MIN (-0x7fffffffL - 1)

static fix fix_mul(fix a, fix b)
{
    int64_t p = (int64_t)a * b + 0x8000;           /* round to nearest */
    p >>= 16;
    if (p > FIX_MAX)
        return FIX_MAX;
    if (p < FIX_MIN)
        return FIX_MIN;
    return (fix)p;
}

static fix fix_div(fix a, fix b)
{
    if (b == 0)
        return a >= 0 ? FIX_MAX : FIX_MIN;
    int64_t n = (int64_t)a * FIX_ONE;
    /* Round half away from zero. */
    int64_t q = (n + ((n < 0) == (b < 0) ? b / 2 : -b / 2)) / b;
    if (q > FIX_MAX)
        return FIX_MAX;
    if (q < FIX_MIN)
        return FIX_MIN;
    return (fix)q;
}

/* sqrt of a non-negative Q16.16: the integer square root of a << 16. */
static fix fix_sqrt(fix a)
{
    if (a <= 0)
        return 0;
    uint64_t x = (uint64_t)a << 16, r = 0, bit = 1ull << 46;
    while (bit > x)
        bit >>= 2;
    while (bit) {
        if (x >= r + bit) {
            x -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    return (fix)r;
}

/* log2 of a positive Q16.16: the integer part from the leading bit, then
 * 16 fraction bits by repeated squaring. */
static fix fix_log2(fix a)
{
    if (a <= 0)
        return FIX_MIN;
    int16_t e = 0;
    uint32_t m = (uint32_t)a;
    while (m >= 2 * (uint32_t)FIX_ONE) {
        m >>= 1;
        e++;
    }
    while (m < (uint32_t)FIX_ONE) {
        m <<= 1;
        e--;
    }
    fix r = (fix)e * FIX_ONE;
    for (int16_t b = 15; b >= 0; b--) {
        m = (uint32_t)(((uint64_t)m * m) >> 16);
        if (m >= 2 * (uint32_t)FIX_ONE) {
            m >>= 1;
            r |= 1L << b;
        }
    }
    return r;
}

/* exp2: 2^int by shifting, 2^frac by a 5th-order polynomial (Horner). */
static fix fix_exp2(fix a)
{
    if (a >= 15 * FIX_ONE)
        return FIX_MAX;
    if (a <= -17 * FIX_ONE)
        return 0;
    int16_t i = (int16_t)(a >> 16);
    fix f = a & 0xffff;                             /* 0 <= f < 1 */
    static const fix c[] = {123, 869, 6311, 36382, 157402, 454245};  /* x 2^-18 */
    int64_t p = c[0];
    for (unsigned k = 1; k < sizeof c / sizeof c[0]; k++)
        p = ((p * f) >> 16) + c[k];
    fix frac = (fix)((p + 2) >> 2) + FIX_ONE - 113574;   /* 2^f, Q16.16 */
    return i >= 0 ? frac << i : frac >> -i;
}

/* sine of a Q16.16 angle in turns (1.0 = 360 degrees): a quarter-wave table
 * of 33 points and linear interpolation between them. */
static const int32_t quarter[33] = {
    0, 3212, 6393, 9512, 12540, 15447, 18205, 20788, 23170, 25330, 27246,
    28899, 30274, 31357, 32138, 32610, 32768, 32610, 32138, 31357, 30274,
    28899, 27246, 25330, 23170, 20788, 18205, 15447, 12540, 9512, 6393, 3212, 0,
};

static fix fix_sin_turns(fix t)
{
    uint16_t u = (uint16_t)t;                       /* fraction of a turn */
    int16_t neg = u >= 0x8000;
    u &= 0x7fff;                                    /* half turn */
    uint16_t idx = u >> 10;                         /* 32 steps per half turn */
    uint16_t w = u & 0x3ff;
    int32_t a = quarter[idx], b = quarter[idx + 1];
    int32_t v = a + (((b - a) * (int32_t)w + 512) >> 10);   /* Q15 */
    fix r = v << 1;                                 /* Q16 */
    return neg ? -r : r;
}

static fix fix_hypot(fix x, fix y)
{
    return fix_sqrt(fix_mul(x, x) + fix_mul(y, y));
}

static fix fix_pow(fix x, fix y)
{
    return fix_exp2(fix_mul(y, fix_log2(x)));
}

/* -0x8000L: with 16-bit int, -0x8000 is unsigned and so +32768. */
static volatile const fix vals[] = {
    0, 1, 0x8000, 0x10000, 0x18000, 0x20000, 0x30000, 0x100000, 0x7fff0000,
    -1, -0x8000L, -0x10000, -0x24000, 0x0001234, 0x3243f, 0x2b7e1, -0x7fffffff,
};
#define NV (sizeof vals / sizeof vals[0])

void run_tests(void)
{
    for (unsigned i = 0; i < NV; i++) {
        fix a = vals[i];
        R32(fix_sqrt(a));
        R32(fix_log2(a));
        R32(fix_exp2(a >> 3));
        R32(fix_sin_turns(a));
        for (unsigned j = 0; j < NV; j += 3) {
            fix b = vals[j];
            R32(fix_mul(a, b));
            R32(fix_div(a, b));
        }
    }
    /* Identities, with their error. */
    int32_t worst_sq = 0, worst_lg = 0;
    for (fix x = 0x1000; x < 0x400000; x += x / 3 + 77) {
        fix s = fix_sqrt(x);
        int32_t e = fix_mul(s, s) - x;
        if (e < 0)
            e = -e;
        if (e > worst_sq)
            worst_sq = e;
        fix l = fix_exp2(fix_log2(x));
        int32_t d = (int32_t)(((int64_t)(l - x) * 1000) / x);   /* per mille */
        if (d < 0)
            d = -d;
        if (d > worst_lg)
            worst_lg = d;
    }
    R32(worst_sq);
    R32(worst_lg);
    int32_t sum = 0;
    for (int16_t k = 0; k < 64; k++) {
        fix s = fix_sin_turns((fix)k << 10), c = fix_sin_turns(((fix)k << 10) + 0x4000);
        sum += fix_mul(s, s) + fix_mul(c, c) - FIX_ONE;     /* sin^2 + cos^2 - 1 */
        R32(s);
    }
    R32(sum);
    R32(fix_hypot(3 * FIX_ONE, 4 * FIX_ONE));
    R32(fix_hypot(0x1000, 0x2000));
    R32(fix_pow(2 * FIX_ONE, FIX_ONE / 2));
    R32(fix_pow(10 * FIX_ONE, 3 * FIX_ONE / 2));
}
