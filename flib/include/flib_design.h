/* flib: filter design and remaining transforms and estimators (included
 * by flib.h): more windows (Kaiser, Tukey, Gaussian), windowed-sinc FIR
 * design, DCT-II and its inverse, least squares, a Smith predictor and a
 * zero-crossing frequency meter. Frequencies are fractions of the sample
 * rate (0 .. 0.5). */
#ifndef FLIB_DESIGN_H
#define FLIB_DESIGN_H
#include <stdint.h>

/* windows over n points (symmetric, as dsp_window_f32): Kaiser with shape
 * beta (I0 by its power series), Tukey with taper fraction alpha (0:
 * rectangular, 1: Hann), Gaussian with sigma a fraction of (n - 1) / 2 */
void dsp_kaiser_f32(float *w, int16_t n, float beta);
void dsp_tukey_f32(float *w, int16_t n, float alpha);
void dsp_gauss_f32(float *w, int16_t n, float sigma);
/* the Kaiser beta and the length for a stopband attenuation of att dB and
 * a transition width dw (a fraction of the sample rate), Kaiser's formulas */
float dsp_kaiser_beta_f32(float att);
int16_t dsp_kaiser_len_f32(float att, float dw);

/* windowed-sinc FIR design, n taps into h: low-pass at f1, high-pass at
 * f1, band-pass f1 .. f2, band-stop f1 .. f2. w: n window values (null:
 * Hamming). Low-pass and band-stop are scaled to a DC gain of 1, the
 * band-pass to a gain of 1 at its centre, the high-pass to 1 at 0.5. High-
 * pass and band-stop need an odd n (returns -1 otherwise, else 0). */
enum { FIR_LP, FIR_HP, FIR_BP, FIR_BS };
int16_t dsp_fir_design_f32(float *h, int16_t n, int16_t type, float f1, float f2, const float *w);

/* DCT-II y[k] = sum x[i] cos(pi k (2i + 1) / 2n) (no scaling) and its
 * inverse (DCT-III scaled: x[i] = y[0] / n + 2/n sum y[k] cos(...)), O(n^2)
 * with a table of 2n + 1 cosines from dsp_dct_init_f32 */
void dsp_dct_init_f32(float *tab, int16_t n);
void dsp_dct2_f32(const float *tab, const float *x, float *y, int16_t n);
void dsp_idct2_f32(const float *tab, const float *y, float *x, int16_t n);

/* least squares: x (n) minimizing |a x - b| for a (m x n, m >= n, full
 * column rank) by the normal equations (Cholesky); work: 2 n^2 + n floats.
 * Returns 0, or -1 if a^T a is not positive definite. */
int16_t dsp_lsq_f32(const float *a, const float *b, float *x, float *work, int16_t m, int16_t n);

/* Smith predictor around a PI for a plant k e^(-d s) / (tau s + 1): the
 * model's delay-free output fed back in place of the delayed one,
 * a = e^(-ts / tau); buf holds d floats (the model's delay line). */
typedef struct {
    mc_pi_f32_t pi;
    float k, a;
    float ym;               /* model output without the delay */
    float *buf;
    int16_t d, pos;
} ctl_smith_f32_t;
float ctl_smith_f32(ctl_smith_f32_t *s, float ref, float y);

/* frequency meter: the time between positive-going zero crossings, each
 * crossing interpolated between its two samples; f in Hz (0 until two
 * crossings), ts the sample time. */
typedef struct {
    float ts;
    float prev, t, f;
    int16_t n;
} pc_freqmeter_f32_t;
float pc_freqmeter_f32(pc_freqmeter_f32_t *m, float x);
#endif
