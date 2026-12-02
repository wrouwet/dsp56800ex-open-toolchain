/* Fixed-point FFT: 16-point radix-2 decimation in time, Q15 data, Q15
 * twiddles, scaling by 2 per stage; bit reversal; magnitude estimate. */
#include "harness.h"

#define N 16
static const int16_t cos_q15[N / 2] = {32767, 30274, 23170, 12540, 0, -12540, -23170, -30274};
static const int16_t sin_q15[N / 2] = {0, 12540, 23170, 30274, 32767, 30274, 23170, 12540};

static int16_t qmul(int16_t a, int16_t b) { return (int16_t)(((int32_t)a * b) >> 15); }

static void fft(int16_t *re, int16_t *im)
{
    for (unsigned i = 1, j = 0; i < N; i++) {          /* bit reversal */
        unsigned bit = N >> 1;
        for (; j & bit; bit >>= 1)
            j ^= bit;
        j ^= bit;
        if (i < j) {
            int16_t t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    for (unsigned len = 2; len <= N; len <<= 1) {
        unsigned step = N / len;
        for (unsigned i = 0; i < N; i += len)
            for (unsigned k = 0; k < len / 2; k++) {
                int16_t wr = cos_q15[k * step], wi = (int16_t)-sin_q15[k * step];
                unsigned a = i + k, b = i + k + len / 2;
                int16_t tr = (int16_t)(qmul(re[b], wr) - qmul(im[b], wi));
                int16_t ti = (int16_t)(qmul(re[b], wi) + qmul(im[b], wr));
                re[b] = (int16_t)(((int32_t)re[a] - tr) >> 1);   /* int is 16-bit here */
                im[b] = (int16_t)(((int32_t)im[a] - ti) >> 1);
                re[a] = (int16_t)(((int32_t)re[a] + tr) >> 1);
                im[a] = (int16_t)(((int32_t)im[a] + ti) >> 1);
            }
    }
}

static uint16_t mag(int16_t r, int16_t i)            /* alpha-max beta-min */
{
    uint16_t ar = (uint16_t)(r < 0 ? -r : r), ai = (uint16_t)(i < 0 ? -i : i);
    uint16_t mx = ar > ai ? ar : ai, mn = ar > ai ? ai : ar;
    return (uint16_t)(mx + (mn >> 2) + (mn >> 3));
}

void run_tests(void)
{
    int16_t re[N], im[N];
    for (int sig = 0; sig < 3; sig++) {
        for (int n = 0; n < N; n++) {
            int16_t v;
            if (sig == 0)
                v = n == 0 ? 16000 : 0;                    /* impulse */
            else if (sig == 1)
                v = (int16_t)(cos_q15[(n * 2) % 8] / 2);    /* tone, bin 2 */
            else
                v = (int16_t)(s16v[n] >> 2);               /* noise */
            re[n] = v;
            im[n] = (int16_t)(sig == 2 ? s16v[(n + 5) & 15] >> 3 : 0);
        }
        fft(re, im);
        for (int k = 0; k < N; k++) {
            RS16(re[k]);
            RS16(im[k]);
        }
        for (int k = 0; k < N; k += 3)
            R16(mag(re[k], im[k]));
    }
}
