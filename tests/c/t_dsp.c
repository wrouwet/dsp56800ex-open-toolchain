/* DSP-style fixed-point code: Q15 FIR, Q14 biquad IIR, dot products,
 * moving average, saturating add/multiply. All products in 32 bits. */
#include "harness.h"

typedef int16_t q15;

static q15 sat16(int32_t x)
{
    return x > 32767 ? 32767 : x < -32768 ? -32768 : (q15)x;
}

static q15 qmul(q15 a, q15 b)                   /* Q15 x Q15 -> Q15, rounded */
{
    return sat16(((int32_t)a * b + 0x4000) >> 15);
}

static q15 qadd(q15 a, q15 b) { return sat16((int32_t)a + b); }

static const q15 fir_taps[8] = {1200, -3400, 5600, 16000, 16000, 5600, -3400, 1200};

static void fir(const q15 *x, q15 *y, int n)
{
    for (int i = 0; i < n; i++) {
        int32_t acc = 0;
        for (int k = 0; k < 8; k++)
            if (i - k >= 0)
                acc += (int32_t)fir_taps[k] * x[i - k];
        y[i] = sat16(acc >> 15);
    }
}

/* Direct form I biquad, coefficients in Q14. */
static void biquad(const q15 *x, q15 *y, int n)
{
    const int32_t b0 = 4096, b1 = 8192, b2 = 4096, a1 = -11000, a2 = 4500;
    q15 x1 = 0, x2 = 0, y1 = 0, y2 = 0;
    for (int i = 0; i < n; i++) {
        int32_t acc = b0 * x[i] + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
        q15 out = sat16(acc >> 14);
        x2 = x1;
        x1 = x[i];
        y2 = y1;
        y1 = out;
        y[i] = out;
    }
}

static int32_t dot(const q15 *a, const q15 *b, int n)
{
    int32_t s = 0;
    for (int i = 0; i < n; i++)
        s += (int32_t)a[i] * b[i];
    return s;
}

void run_tests(void)
{
    q15 x[32], y[32];
    uint16_t seed = 999;
    for (int i = 0; i < 32; i++) {
        seed = (uint16_t)(seed * 25173u + 13849u);
        x[i] = (q15)((int16_t)seed >> 2);   /* noise, +-8191 */
        if (i == 5)
            x[i] = 32767;                   /* impulse */
    }
    fir(x, y, 32);
    for (int i = 0; i < 32; i += 3)
        RS16(y[i]);
    biquad(x, y, 32);
    for (int i = 0; i < 32; i += 3)
        RS16(y[i]);
    R32(dot(x, y, 32));
    int32_t avg = 0;
    for (int i = 0; i < 32; i++) {
        avg += x[i] - (i >= 8 ? x[i - 8] : 0);
        if (i % 4 == 3)
            R32(avg / 8);
    }
    for (unsigned i = 0; i < N_ELEMS(s16v); i++) {
        RS16(qmul(s16v[i], s16v[(i + 5) & 15]));
        RS16(qadd(s16v[i], s16v[(i + 11) & 15]));
    }
}
