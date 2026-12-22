/* flib: more filters (included by flib.h): CMSIS-DSP's filtering set, NXP
 * GDFLIB's and TI's filter helpers. Every operation rounds once, in the
 * order the C writes it. States are structs the caller owns: zero the
 * history arrays before the first call (or use the _init functions). */
#ifndef FLIB_FILTER_H
#define FLIB_FILTER_H
#include <stdint.h>

/* FIR decimator by m: one output per m inputs, out[k] = sum h[j] x[km+m-1-j]
 * (the filter evaluated at every m-th input, the last of each group).
 * Any n per call: p counts the inputs since the last output across calls
 * (start at 0), so every m-th input of the stream gives an output, n / m
 * of them per call when n is a multiple of m; z: taps - 1 history floats
 * (z[0] the most recent). */
typedef struct {
    const float *h;
    float *z;
    int16_t taps, m;
    int16_t p;
} dsp_firdec_f32_t;
void dsp_firdec_f32(dsp_firdec_f32_t *f, const float *in, float *out, int16_t n);

/* FIR interpolator by l (polyphase): each input gives l outputs,
 * out[kl + p] = sum h[p + jl] z[j], j = 0 .. taps/l - 1, with z the inputs
 * (z[0] the current one). taps a multiple of l; z: taps / l floats.
 * Scale h by l for unity gain. */
typedef struct {
    const float *h;
    float *z;
    int16_t taps, l;
} dsp_firint_f32_t;
void dsp_firint_f32(dsp_firint_f32_t *f, const float *in, float *out, int16_t n);

/* Biquad cascade, direct form I, per section (b0 b1 b2 a1 a2):
 * y = b0 x + b1 x1 + b2 x2 - a1 y1 - a2 y2; state x1 x2 y1 y2 per section. */
typedef struct {
    const float *coef;  /* 5 per section */
    float *state;       /* 4 per section */
    int16_t sections;
} dsp_biquad1_f32_t;
void dsp_biquad1_f32(dsp_biquad1_f32_t *s, const float *in, float *out, int16_t n);
void dsp_biquad1_f32_asm(dsp_biquad1_f32_t *s, const float *in, float *out, int16_t n);

/* Biquad coefficients (b0 b1 b2 a1 a2, a0 normalised to 1) from the audio
 * EQ cookbook (R. Bristow-Johnson): f = f0 / fs (0 < f < 0.5), q > 0,
 * gain_db for the peaking and shelving types. */
enum { BQ_LPF, BQ_HPF, BQ_BPF, BQ_NOTCH, BQ_PEAK, BQ_LSHELF, BQ_HSHELF, BQ_APF };
void dsp_biquad_design_f32(int16_t type, float f, float q, float gain_db, float *coef);

/* Normalised LMS: e = d - w.z, w += mu e z / (eps + z.z), z[0] = x the
 * newest input. Returns e. */
typedef struct {
    float *w, *z;
    int16_t taps;
    float mu, eps;
} dsp_nlms_f32_t;
float dsp_nlms_f32(dsp_nlms_f32_t *f, float x, float d);

/* Convolution y[k] = sum a[i] b[k - i] (na + nb - 1 outputs) and
 * cross-correlation r[k] = sum a[i + k] b[i], k = -(nb-1) .. na-1 (na + nb
 * - 1 outputs, r[0] of the output at k = -(nb-1)). Sums in increasing i. */
void dsp_conv_f32(const float *a, int16_t na, const float *b, int16_t nb, float *y);
void dsp_corr_f32(const float *a, int16_t na, const float *b, int16_t nb, float *r);
void dsp_conv_f32_asm(const float *a, int16_t na, const float *b, int16_t nb, float *y);

/* Moving average of the last len samples: a running sum, re-added from
 * the buffer every len samples (no drift). buf: len floats; init zeroes it. */
typedef struct {
    float *buf;
    int16_t len, pos, cnt;
    float sum, inv;     /* inv = 1 / len */
} dsp_mavg_f32_t;
void dsp_mavg_f32_init(dsp_mavg_f32_t *m, float *buf, int16_t len);
float dsp_mavg_f32(dsp_mavg_f32_t *m, float x);

/* Median of the last 3 / 5 samples (z: 2 / 4 floats of history). */
float dsp_median3_f32(float *z, float x);
float dsp_median5_f32(float *z, float x);

/* First-order IIR y = b0 x + b1 x1 - a1 y1 (z: x1, y1), and the DC blocker
 * y = x - x1 + r y1 (z: x1, y1; r just below 1). */
float dsp_iir1_f32(const float *coef, float *z, float x);   /* coef: b0 b1 a1 */
float dsp_dcblock_f32(float r, float *z, float x);

/* Sliding DFT of one bin over the last n samples: X = (X + x - x_n) e^{j w},
 * w = 2 pi k / n; buf: n floats of history; re, im the bin. Exactly
 * periodic only up to rounding: recompute from the buffer now and then
 * (dsp_sdft_f32_reset). */
typedef struct {
    float *buf;
    int16_t n, pos;
    float c, s;         /* cos w, sin w */
    float re, im;
} dsp_sdft_f32_t;
void dsp_sdft_f32_init(dsp_sdft_f32_t *d, float *buf, int16_t n, int16_t k);
void dsp_sdft_f32(dsp_sdft_f32_t *d, float x);
void dsp_sdft_f32_reset(dsp_sdft_f32_t *d);
#endif
