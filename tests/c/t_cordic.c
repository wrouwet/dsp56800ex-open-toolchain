/* Fixed-point math: CORDIC sin/cos/atan2/magnitude in Q2.29 (arithmetic
 * shifts of negative 32-bit values), Q16.16 multiply/divide via 64-bit,
 * integer square root and a Q15 exp table interpolation. */
#include "harness.h"

#define ITER 24
static const int32_t atan_tab[ITER] = {   /* atan(2^-i) in Q2.29 */
    421657428, 248918914, 131521918, 66762579, 33510843, 16771757, 8387925, 4194218,
    2097141, 1048574, 524287, 262143, 131071, 65535, 32767, 16383,
    8191, 4095, 2047, 1023, 511, 255, 127, 63};
#define K_INV 326016437   /* 1/K in Q2.29 */
#define HALF_PI 843314857

static void rotate(int32_t angle, int32_t *c, int32_t *s)
{
    int32_t x = K_INV, y = 0, z = angle;
    int i;
    for (i = 0; i < ITER; i++) {
        int32_t dx = y >> i, dy = x >> i;
        if (z >= 0) { x -= dx; y += dy; z -= atan_tab[i]; }
        else { x += dx; y -= dy; z += atan_tab[i]; }
    }
    *c = x;
    *s = y;
}

static int32_t vec(int32_t x, int32_t y, int32_t *mag)
{
    int32_t z = 0;
    int i;
    if (x < 0) {               /* fold into the right half plane */
        int32_t r = vec(-x, -y, mag);
        return r >= 0 ? r - 2 * HALF_PI : r + 2 * HALF_PI;
    }
    for (i = 0; i < ITER; i++) {
        int32_t dx = y >> i, dy = x >> i;
        if (y < 0) { x -= dx; y += dy; z -= atan_tab[i]; }
        else { x += dx; y -= dy; z += atan_tab[i]; }
    }
    *mag = (int32_t)(((int64_t)x * K_INV) >> 29);
    return z;
}

static int32_t qmul(int32_t a, int32_t b) { return (int32_t)(((int64_t)a * b) >> 16); }
static int32_t qdiv(int32_t a, int32_t b) { return (int32_t)(((int64_t)a << 16) / b); }

static uint16_t isqrt32(uint32_t v)
{
    uint32_t r = 0, bit = 1ul << 30;
    while (bit > v) bit >>= 2;
    while (bit) {
        if (v >= r + bit) { v -= r + bit; r = (r >> 1) + bit; }
        else r >>= 1;
        bit >>= 2;
    }
    return (uint16_t)r;
}

static const int16_t exp_tab[9] = {32767, 25520, 19875, 15479, 12055, 9389, 7312, 5695, 4435};

static int16_t qexp_neg(uint16_t x)   /* e^(-x/8192) for x < 65536, Q15 */
{
    uint16_t i = x >> 13, f = x & 0x1fff;
    int16_t a = exp_tab[i], b = exp_tab[i + 1];
    return (int16_t)(a + (int16_t)(((int32_t)(b - a) * f) >> 13));
}

static volatile const int32_t angles[] = {0, 1, -1, 100000000, -100000000, 421657428,
                                          843314857, -843314857, 562341000, -700000000};
static volatile const int32_t pts[][2] = {{1L << 28, 0}, {0, 1L << 28}, {-(1L << 28), 0},
                                          {0, -(1L << 28)}, {3L << 24, 4L << 24}, {-5L * (1L << 20), 12L << 20},
                                          {-7L * (1L << 22), -24L * (1L << 22)}, {123456, -654321}};

void run_tests(void)
{
    unsigned i;
    for (i = 0; i < N_ELEMS(angles); i++) {
        int32_t c, s;
        rotate(angles[i], &c, &s);
        R32(c);
        R32(s);
    }
    for (i = 0; i < N_ELEMS(pts); i++) {
        int32_t m;
        R32(vec(pts[i][0], pts[i][1], &m));
        R32(m);
    }
    for (i = 0; i < 16; i++) {
        int32_t a = s32v[i] >> 8, b = (s32v[(i + 5) & 15] >> 12) | 1;
        R32(qmul(a, b));
        R32(qdiv(a, b));
        R16(isqrt32(u32v[i]));
        RS16(qexp_neg(u16v[i]));
    }
}
