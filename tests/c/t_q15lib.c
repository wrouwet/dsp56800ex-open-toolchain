/* A small Q15 signal-processing library, written the way embedded code is:
 * vector scale/add with rounding, peak search, moving average, a decimating
 * FIR (input stride 2), linear interpolation, autocorrelation at several
 * lags, and column sums of a 2-D buffer (strided dot products of 16+
 * terms). Exercises MAC/REP loops, X:(Rn+N) distances and register steps
 * through ordinary C. */
#include "harness.h"

#define N 48
static volatile int16_t vin[N];
static int16_t x[N], y[N], z[N];
static int16_t frames[24][6];
static const int16_t h[16] = {   /* Q15 low-pass, sums to about 0.99 */
    -120, -310, -280, 410, 1650, 3200, 4500, 5100,
    5100, 4500, 3200, 1650, 410, -280, -310, -120};

static int16_t sat16(int32_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (int16_t)v;
}

/* y = round(a * gain) + b, Q15, saturated. */
__attribute__((noinline)) static void scale_add(int16_t *out, const int16_t *a,
                                                const int16_t *b, int16_t gain, int16_t n)
{
    for (int16_t i = 0; i < n; i++)
        out[i] = sat16((((int32_t)a[i] * gain + 0x4000) >> 15) + b[i]);
}

/* Index of the largest |v| (first one on ties). */
__attribute__((noinline)) static int16_t peak(const int16_t *v, int16_t n)
{
    int16_t best = 0;
    int32_t m = -1;
    for (int16_t i = 0; i < n; i++) {
        int32_t a = v[i] < 0 ? -(int32_t)v[i] : v[i];
        if (a > m) {
            m = a;
            best = i;
        }
    }
    return best;
}

/* Moving average over w samples (running sum). */
__attribute__((noinline)) static void moving_avg(int16_t *out, const int16_t *in, int16_t n,
                                                 int16_t w)
{
    int32_t s = 0;
    for (int16_t i = 0; i < n; i++) {
        s += in[i];
        if (i >= w)
            s -= in[i - w];
        out[i] = (int16_t)(s / (i < w ? i + 1 : w));
    }
}

/* Decimate by 2 with the 16-tap filter: out[m] = sum h[k] * in[2m + k]. */
__attribute__((noinline)) static int16_t decimate2(int16_t *out, const int16_t *in, int16_t n)
{
    int16_t m = 0;
    for (int16_t i = 0; i + 16 <= n; i += 2) {
        int32_t acc = 0;
        for (int16_t k = 0; k < 16; k++)
            acc += (int32_t)h[k] * in[i + k];
        out[m++] = sat16((acc + 0x4000) >> 15);
    }
    return m;
}

/* Interpolate by 2: copies plus midpoints. */
__attribute__((noinline)) static void interp2(int16_t *out, const int16_t *in, int16_t n)
{
    for (int16_t i = 0; i + 1 < n; i++) {
        out[2 * i] = in[i];
        out[2 * i + 1] = (int16_t)(((int32_t)in[i] + in[i + 1]) >> 1);
    }
}

/* Autocorrelation r[lag] = sum v[i] * v[i + lag], 32-bit. */
__attribute__((noinline)) static int32_t autocorr(const int16_t *v, int16_t n, int16_t lag)
{
    int32_t r = 0;
    for (int16_t i = 0; i + lag < n; i++)
        r += (int32_t)v[i] * v[i + lag];
    return r;
}

/* Column c of the frame buffer weighted by the filter taps (stride 6). */
__attribute__((noinline)) static int32_t column(int16_t c)
{
    int32_t s = 0;
    for (int16_t r = 0; r < 16; r++)
        s += (int32_t)h[r] * frames[r][c];
    return s;
}

void run_tests(void)
{
    for (unsigned i = 0; i < N; i++)
        vin[i] = (int16_t)(s16v[i & 15] ^ (int16_t)(i * 0x2d1)) >> (i & 3);
    for (unsigned i = 0; i < N; i++) {
        x[i] = vin[i];
        y[i] = vin[(i * 5) % N];
    }
    for (unsigned r = 0; r < 24; r++)
        for (unsigned c = 0; c < 6; c++)
            frames[r][c] = (int16_t)(vin[(r * 6 + c) % N] - (int16_t)(r * 100));

    static const int16_t gains[] = {32767, -32768, 16384, -12345, 0, 1};
    for (unsigned g = 0; g < N_ELEMS(gains); g++) {
        scale_add(z, x, y, gains[g], N);
        for (unsigned i = 0; i < N; i += 3)
            RS16(z[i]);
    }
    R16(peak(x, N));
    R16(peak(y, 17));
    R16(peak(z, N));

    static const int16_t ws[] = {1, 4, 7};
    for (unsigned t = 0; t < N_ELEMS(ws); t++) {
        moving_avg(z, x, N, ws[t]);
        for (unsigned i = 0; i < N; i += 4)
            RS16(z[i]);
    }

    int16_t m = decimate2(z, x, N);
    R16(m);
    for (int16_t i = 0; i < m; i++)
        RS16(z[i]);

    int16_t big[2 * N];
    interp2(big, x, 24);              /* writes big[0..45] */
    for (unsigned i = 0; i < 46; i++)
        RS16(big[i]);

    for (int16_t lag = 0; lag < 20; lag += 3)
        R32(autocorr(x, N, lag));

    for (int16_t c = 0; c < 6; c++)
        R32(column(c));
}
