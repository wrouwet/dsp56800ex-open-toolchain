/* flib: transforms (included by flib.h): complex and real FFT, windows,
 * power spectrum. CMSIS-DSP's cfft / rfft_fast and window functions, TI's
 * CFFT / RFFT, Microchip's FFTComplex. Complex data interleaved re, im. */
#ifndef FLIB_TRANSFORM_H
#define FLIB_TRANSFORM_H
#include <stdint.h>

/* Complex FFT of n points (a power of two, 2 .. 4096), in place:
 * forward X[k] = sum x[m] e^{-j 2 pi k m / n}; inverse with e^{+j..} and a
 * 1/n scale (as CMSIS). Decimation in time after a bit reversal: radix 4,
 * after one radix-2 stage when log2 n is odd. tw: each radix-4 stage's
 * twiddles in the order the butterflies use them (dsp_cfft_init_f32 fills
 * them: fewer than DSP_CFFT_TW_LEN(n) = 2 n floats). */
#define DSP_CFFT_TW_LEN(n) (2 * (n))
typedef struct {
    int16_t n;
    const float *tw;
} dsp_cfft_f32_t;
void dsp_cfft_init_f32(dsp_cfft_f32_t *f, float *tw, int16_t n);
void dsp_cfft_f32(const dsp_cfft_f32_t *f, float *x, int16_t inverse);
void dsp_cfft_f32_asm(const dsp_cfft_f32_t *f, float *x, int16_t inverse);
/* the bit-reversal permutation alone (n complex points) */
void dsp_bitrev_f32(float *x, int16_t n);
void dsp_bitrev_f32_asm(float *x, int16_t n);

/* Real FFT of n real samples (n a power of two, 4 .. 4096): an n/2-point
 * complex FFT and a split. Output (CMSIS rfft_fast packing): y[0] = X[0]
 * (real), y[1] = X[n/2] (real), then X[k] re, im for k = 1 .. n/2 - 1.
 * In place (y may be x). The inverse takes that packing back to n real
 * samples (1/n scaled). tw: the n/2-point complex FFT's twiddles (n
 * floats) and the split's cos, sin(2 pi k / n), k = 0 .. n/4 - 1
 * (dsp_rfft_init_f32 fills DSP_RFFT_TW_LEN(n) = 3 n / 2 floats). */
#define DSP_RFFT_TW_LEN(n) (3 * (n) / 2)
typedef struct {
    int16_t n;
    dsp_cfft_f32_t half;
    const float *split;
} dsp_rfft_f32_t;
void dsp_rfft_init_f32(dsp_rfft_f32_t *f, float *tw, int16_t n);
void dsp_rfft_f32(const dsp_rfft_f32_t *f, float *x, int16_t inverse);
void dsp_rfft_f32_asm(const dsp_rfft_f32_t *f, float *x, int16_t inverse);

/* Windows of n points (symmetric: w[0] = w[n-1]) */
enum { WIN_HANN, WIN_HAMMING, WIN_BLACKMAN, WIN_BLACKMAN_HARRIS, WIN_NUTTALL, WIN_FLATTOP, WIN_BARTLETT };
void dsp_window_f32(int16_t type, float *w, int16_t n);

/* power spectrum of a dsp_rfft_f32 output: p[k] = |X[k]|^2, k = 0 .. n/2
 * (n/2 + 1 values) */
void dsp_rfft_power_f32(const float *y, float *p, int16_t n);
#endif
