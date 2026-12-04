/* DSP kernels in plain C (Q15/Q31 fixed point, as a DSC compiler sees them
 * in application code): cycles per call on the chip, and a checksum of the
 * outputs that bench/run.py compares with a host build of this file. */
#include <stdint.h>
#include "board.h"

#define N_FIR   64
#define TAPS    32
#define N_DOT   256
#define N_FFT   64
#define N_MAT   8
#define N_IIR   64

static int16_t x16[N_DOT + TAPS], y16[N_DOT], coef[TAPS], fir_out[N_FIR];
static int16_t re[N_FFT], im[N_FFT];
static int16_t ma[N_MAT][N_MAT], mb[N_MAT][N_MAT], mc[N_MAT][N_MAT];
static int32_t x32[N_IIR], iir_out[N_IIR];

static uint32_t hash;
static void mix(uint32_t v) { hash = (hash ^ v) * 16777619u; }

static uint32_t rnd_state = 12345;
static int16_t rnd(void)
{
    rnd_state = rnd_state * 1103515245u + 12345u;
    return (int16_t)(rnd_state >> 16);
}

/* FIR: 32 taps, Q15 in, Q31 accumulate, rounded Q15 out. */
__attribute__((noinline)) static void fir(const int16_t *x, int16_t *y, int n)
{
    for (int i = 0; i < n; i++) {
        int32_t acc = 0;
        for (int k = 0; k < TAPS; k++)
            acc += (int32_t)coef[k] * x[i + k];
        y[i] = (int16_t)((acc + (1L << 14)) >> 15);
    }
}

/* Dot product, Q15 x Q15 -> 32-bit sum. */
__attribute__((noinline)) static int32_t dot(const int16_t *a, const int16_t *b, int n)
{
    int32_t acc = 0;
    for (int i = 0; i < n; i++)
        acc += (int32_t)a[i] * b[i];
    return acc;
}

/* Biquad, direct form I, Q31 data with Q14 coefficients. */
static const int16_t bq[5] = {4096, 8192, 4096, -12000, 5000};   /* b0 b1 b2 -a1 -a2, Q14 */
__attribute__((noinline)) static void biquad(const int32_t *x, int32_t *y, int n)
{
    int32_t x1 = 0, x2 = 0, y1 = 0, y2 = 0;
    for (int i = 0; i < n; i++) {
        int64_t acc = (int64_t)bq[0] * x[i] + (int64_t)bq[1] * x1 + (int64_t)bq[2] * x2 +
                      (int64_t)bq[3] * y1 + (int64_t)bq[4] * y2;
        int32_t out = (int32_t)(acc >> 14);
        x2 = x1; x1 = x[i];
        y2 = y1; y1 = out;
        y[i] = out;
    }
}

/* 32-bit biquad as Q31 code is usually written: Q31 coefficients halved
 * (so that a1 = -1.14 fits) and the output doubled, each product the
 * rounding idiom (int32_t)(((int64_t)c * x + 2^30) >> 31), sums in 32 bits.
 * Butterworth low-pass at fs/8. */
static const int32_t iq[5] = {72480027, 144960054, 72480027, 613601312, -221553108};
static int32_t mulr(int32_t a, int32_t b)
{
    return (int32_t)(((int64_t)a * b + ((int64_t)1 << 30)) >> 31);
}
__attribute__((noinline)) static void iir32(const int32_t *x, int32_t *y, int n)
{
    int32_t x1 = 0, x2 = 0, y1 = 0, y2 = 0;
    for (int i = 0; i < n; i++) {
        uint32_t acc = (uint32_t)mulr(iq[0], x[i]);
        acc += (uint32_t)mulr(iq[1], x1);
        acc += (uint32_t)mulr(iq[2], x2);
        acc += (uint32_t)mulr(iq[3], y1);
        acc += (uint32_t)mulr(iq[4], y2);
        int32_t out = (int32_t)(acc << 1);
        x2 = x1; x1 = x[i];
        y2 = y1; y1 = out;
        y[i] = out;
    }
}

/* The same filter with an exact 64-bit accumulator: every product kept in
 * full and one shift at the end (the high 32 bits of the sum of fractional
 * products), as a 32-bit IIR without rounding per product is written. */
__attribute__((noinline)) static void iir64(const int32_t *x, int32_t *y, int n)
{
    int32_t x1 = 0, x2 = 0, y1 = 0, y2 = 0;
    for (int i = 0; i < n; i++) {
        int64_t acc = (int64_t)iq[0] * x[i] + (int64_t)iq[1] * x1 + (int64_t)iq[2] * x2 +
                      (int64_t)iq[3] * y1 + (int64_t)iq[4] * y2;
        int32_t out = (int32_t)((uint32_t)(int32_t)(acc >> 31) << 1);
        x2 = x1; x1 = x[i];
        y2 = y1; y1 = out;
        y[i] = out;
    }
}

/* Radix-2 FFT, 64 points, Q15, scaled by 1/2 per stage. */
static const int16_t sin_q15[N_FFT / 2] = {
    0, 3212, 6393, 9512, 12539, 15446, 18204, 20787, 23170, 25329, 27245, 28898, 30273, 31356,
    32137, 32609, 32767, 32609, 32137, 31356, 30273, 28898, 27245, 25329, 23170, 20787, 18204,
    15446, 12539, 9512, 6393, 3212};
__attribute__((noinline)) static void fft(int16_t *xr, int16_t *xi)
{
    int j = 0;
    for (int i = 1; i < N_FFT; i++) {          /* bit reversal */
        int bit = N_FFT >> 1;
        while (j & bit) { j ^= bit; bit >>= 1; }
        j |= bit;
        if (i < j) {
            int16_t t = xr[i]; xr[i] = xr[j]; xr[j] = t;
            t = xi[i]; xi[i] = xi[j]; xi[j] = t;
        }
    }
    for (int len = 2; len <= N_FFT; len <<= 1) {
        int step = N_FFT / len;
        for (int i = 0; i < N_FFT; i += len)
            for (int k = 0; k < len / 2; k++) {
                int w = k * step;
                int16_t wr = w < N_FFT / 4 ? sin_q15[w + N_FFT / 4] : -sin_q15[w - N_FFT / 4];
                int16_t wi = -sin_q15[w];
                int a = i + k, b = a + len / 2;
                int32_t tr = ((int32_t)xr[b] * wr - (int32_t)xi[b] * wi) >> 15;
                int32_t ti = ((int32_t)xr[b] * wi + (int32_t)xi[b] * wr) >> 15;
                xr[b] = (int16_t)((xr[a] - tr) >> 1);
                xi[b] = (int16_t)((xi[a] - ti) >> 1);
                xr[a] = (int16_t)((xr[a] + tr) >> 1);
                xi[a] = (int16_t)((xi[a] + ti) >> 1);
            }
    }
}

/* 8x8 matrix multiply, Q15. */
__attribute__((noinline)) static void matmul(void)
{
    for (int i = 0; i < N_MAT; i++)
        for (int j = 0; j < N_MAT; j++) {
            int32_t acc = 0;
            for (int k = 0; k < N_MAT; k++)
                acc += (int32_t)ma[i][k] * mb[k][j];
            mc[i][j] = (int16_t)(acc >> 15);
        }
}

static void report(const char *name, uint32_t cyc, uint32_t per, const char *unit)
{
    printf("%-8s %8lu cycles  %6lu.%02lu cycles/%s  hash %08lx\n", name, (unsigned long)cyc,
           (unsigned long)(per / 100), (unsigned long)(per % 100), unit, (unsigned long)hash);
}

/* The empty asm with a memory clobber keeps the compiler from computing a
 * pure kernel (dot) once for all repetitions. */
#define TIME(stmt, reps, out) do { uint32_t t0_ = cycles(); \
    for (int r_ = 0; r_ < (reps); r_++) { __asm__ volatile("" ::: "memory"); stmt; } \
    out = (cycles() - t0_) / (reps); } while (0)

int main(void)
{
    uint32_t c;
    int32_t d = 0;
    board_init();
    printf("\nDSP kernels, cycles per call (average of 10), 100 MHz\n");
    /* Inputs scaled so that no 32-bit sum overflows (same results on the
     * host): |x| < 2^11, |coef| < 2^12. */
    for (int i = 0; i < N_DOT; i++) { x16[i] = rnd() >> 4; y16[i] = rnd() >> 4; }
    for (int i = 0; i < TAPS; i++) coef[i] = rnd() >> 3;
    for (int i = 0; i < N_IIR; i++) x32[i] = (int32_t)rnd() * 256;

    hash = 2166136261u;
    TIME(fir(x16, fir_out, N_FIR), 10, c);
    for (int i = 0; i < N_FIR; i++) mix((uint16_t)fir_out[i]);
    report("fir", c, c * 100 / (N_FIR * TAPS), "tap");

    hash = 2166136261u;
    TIME(d = dot(x16, y16, N_DOT), 10, c);
    mix((uint32_t)d);
    report("dot", c, c * 100 / N_DOT, "MAC");

    hash = 2166136261u;
    TIME(biquad(x32, iir_out, N_IIR), 10, c);
    for (int i = 0; i < N_IIR; i++) mix((uint32_t)iir_out[i]);
    report("biquad", c, c * 100 / N_IIR, "sample");

    hash = 2166136261u;
    TIME(iir32(x32, iir_out, N_IIR), 10, c);
    for (int i = 0; i < N_IIR; i++) mix((uint32_t)iir_out[i]);
    report("iir32", c, c * 100 / N_IIR, "sample");
    hash = 2166136261u;
    TIME(iir64(x32, iir_out, N_IIR), 10, c);
    for (int i = 0; i < N_IIR; i++) mix((uint32_t)iir_out[i]);
    report("iir64", c, c * 100 / N_IIR, "sample");

    hash = 2166136261u;
    {
        uint32_t total = 0;
        for (int r = 0; r < 10; r++) {
            for (int i = 0; i < N_FFT; i++) { re[i] = x16[i] >> 2; im[i] = 0; }
            uint32_t t0 = cycles();
            fft(re, im);
            total += cycles() - t0;
        }
        c = total / 10;
    }
    for (int i = 0; i < N_FFT; i++) { mix((uint16_t)re[i]); mix((uint16_t)im[i]); }
    report("fft64", c, c * 100 / (N_FFT / 2 * 6), "butterfly");

    hash = 2166136261u;
    for (int i = 0; i < N_MAT; i++)
        for (int j = 0; j < N_MAT; j++) { ma[i][j] = x16[i * N_MAT + j]; mb[i][j] = y16[i * N_MAT + j]; }
    TIME(matmul(), 10, c);
    for (int i = 0; i < N_MAT; i++)
        for (int j = 0; j < N_MAT; j++) mix((uint16_t)mc[i][j]);
    report("matmul8", c, c * 100 / (N_MAT * N_MAT * N_MAT), "MAC");
    return 0;
}
