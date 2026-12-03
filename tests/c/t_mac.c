/* Multiply-accumulate loops that become REP + dual-read fractional MAC or
 * IMAC.L hardware loops: counts 1..3 and from a variable, -32768 * -32768
 * (only representable in the 36-bit accumulator), sums past 32 bits
 * (must wrap like C), a running sum carried in, pointers used after the
 * loop. */
#include "harness.h"

#define N 64
static int16_t a[N], b[N];
static volatile int16_t vn = 37;

__attribute__((noinline)) static int32_t dot(const int16_t *p, const int16_t *q, int n)
{
    int32_t s = 0;
    for (int i = 0; i < n; i++)
        s += (int32_t)p[i] * q[i];
    return s;
}

__attribute__((noinline)) static int32_t dot_acc(int32_t s, const int16_t *p, const int16_t *q, int n)
{
    for (int i = 0; i < n; i++)
        s += (int32_t)p[i] * q[i];
    return s;
}

/* Pointer walks; the pointers are used after the loop. */
__attribute__((noinline)) static int32_t dot_ptrs(const int16_t **pp, const int16_t **qq, int n)
{
    const int16_t *p = *pp, *q = *qq;
    int32_t s = 0;
    for (int i = 0; i < n; i++)
        s += (int32_t)*p++ * *q++;
    *pp = p;
    *qq = q;
    return s;
}

__attribute__((noinline)) static int32_t dot16(void)
{
    int32_t s = 0;
    for (int i = 0; i < 16; i++)
        s += (int32_t)a[i] * b[i];
    return s;
}

#define TAPS 32
static int16_t coef[TAPS], fout[24];

__attribute__((noinline)) static void fir(const int16_t *x, int16_t *y, int n)
{
    for (int i = 0; i < n; i++) {
        int32_t acc = 0;
        for (int k = 0; k < TAPS; k++)
            acc += (int32_t)coef[k] * x[i + k];
        y[i] = (int16_t)((acc + 16384) >> 15);
    }
}

void run_tests(void)
{
    const int16_t *p, *q;
    for (int i = 0; i < N; i++) {
        a[i] = (int16_t)(s16v[i & 15] ^ (i * 1237));
        b[i] = (int16_t)(s16v[(i * 7) & 15] + i * 311);
    }
    for (int k = 0; k < TAPS; k++)
        coef[k] = (int16_t)(s16v[k & 15] >> (2 + (k >> 4)));
    fir(a, fout, 24);
    for (int i = 0; i < 24; i++)
        RS16(fout[i]);
    for (int n = 1; n <= 3; n++)
        R32(dot(a, b, n));
    R32(dot(a, b, N));
    R32(dot(a + 3, b + 5, vn));
    R32(dot(a, b, 0));
    R32(dot16());
    R32(dot_acc(123456789, a, b, N));
    R32(dot_acc(-2000000000, a, a, N));
    /* Extremes: -32768 * -32768 and sums far past 32 bits. */
    for (int i = 0; i < N; i++) { a[i] = -32768; b[i] = (i & 1) ? -32768 : 32767; }
    R32(dot(a, a, 1));
    R32(dot(a, a, 2));
    R32(dot(a, a, N));
    R32(dot(a, b, N));
    R32(dot(b, b, N));
    p = a + 1; q = b + 2;
    R32(dot_ptrs(&p, &q, 10));
    R32((uint32_t)(p - a) << 16 | (uint32_t)(q - b));
    R32(dot_ptrs(&p, &q, 1));
    R32((uint32_t)(p - a) << 16 | (uint32_t)(q - b));
}
