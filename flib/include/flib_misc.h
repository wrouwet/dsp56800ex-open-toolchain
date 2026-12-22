/* flib: statistics, sorting, distances, linear prediction, lattice and
 * sparse filters, Kalman filters and fixed-point conversions (included by
 * flib.h): CMSIS-DSP's remaining statistics, support, distance and
 * filtering functions. Sums in increasing index; every operation rounds
 * once, in the order the C writes it. */
#ifndef FLIB_MISC_H
#define FLIB_MISC_H
#include <stdint.h>

/* ---- statistics ---- */
float dsp_mse_f32(const float *a, const float *b, int16_t n);      /* mean (a - b)^2 */
/* entropy -sum p ln p (p > 0 terms only) and Kullback-Leibler sum p ln(p / q)
 * of probability vectors (natural logarithm, dsp_log_f32) */
float dsp_entropy_f32(const float *p, int16_t n);
float dsp_kl_f32(const float *p, const float *q, int16_t n);
/* ln sum e^a (shifted by the maximum: no overflow) */
float dsp_logsumexp_f32(const float *a, int16_t n);
/* sum w a / sum w (0 if the weights sum to 0) */
float dsp_wavg_f32(const float *a, const float *w, int16_t n);

/* ---- sorting ---- */
/* in place, ascending (descending if desc): insertion sort up to 16
 * elements, heap sort above (not stable) */
void dsp_sort_f32(float *a, int16_t n, int16_t desc);
/* median of a (a copied into work, n floats): the middle one, or the mean
 * of the two middle ones for even n */
float dsp_vmedian_f32(const float *a, float *work, int16_t n);

/* ---- distances between two vectors ---- */
float dsp_dist_euclid_f32(const float *a, const float *b, int16_t n);
float dsp_dist_cityblock_f32(const float *a, const float *b, int16_t n);
float dsp_dist_chebyshev_f32(const float *a, const float *b, int16_t n);
float dsp_dist_cosine_f32(const float *a, const float *b, int16_t n);      /* 1 - cos angle */
float dsp_dist_minkowski_f32(const float *a, const float *b, int16_t n, float p);
float dsp_dist_braycurtis_f32(const float *a, const float *b, int16_t n);
float dsp_dist_canberra_f32(const float *a, const float *b, int16_t n);

/* ---- linear prediction ---- */
/* Levinson-Durbin: the order-p predictor a[1..p] (a[0] = 1) from the
 * autocorrelation r[0..p]; returns the prediction error power, or -1 if
 * r[0] <= 0. k: p reflection coefficients (may be null). */
float dsp_levinson_f32(const float *r, float *a, float *k, int16_t p);
/* autocorrelation r[j] = sum x[i] x[i + j], j = 0 .. p */
void dsp_autocorr_f32(const float *x, int16_t n, float *r, int16_t p);

/* ---- lattice and sparse filters ---- */
/* FIR lattice with reflection coefficients k[0..m-1]: f0 = g0 = x;
 * f_j = f_{j-1} + k_j g_{j-1}(n-1), g_j = k_j f_{j-1} + g_{j-1}(n-1);
 * output f_m; g: m floats of state */
float dsp_firlat_f32(const float *k, float *g, int16_t m, float x);
/* IIR (all-pole) lattice with reflection coefficients k[0..m-1], ladder v
 * (m + 1, may be null: output f_0 then); g: m floats of state */
float dsp_iirlat_f32(const float *k, const float *v, float *g, int16_t m, float x);
/* sparse FIR: y = sum h[j] x(n - d[j]), the delays d (0 .. len-1) in a
 * circular buffer buf of len floats (pos the write position) */
typedef struct {
    const float *h;
    const int16_t *d;
    int16_t taps;
    float *buf;
    int16_t len, pos;
} dsp_firsparse_f32_t;
float dsp_firsparse_f32(dsp_firsparse_f32_t *f, float x);

/* ---- Kalman filters ---- */
/* scalar random walk: x+ = x, var += q; measurement z with variance r */
typedef struct {
    float q, r;
    float x, p;
} dsp_kf1_f32_t;
float dsp_kf1_f32(dsp_kf1_f32_t *k, float z);
/* constant velocity, states position and velocity, step ts: process noise
 * acceleration variance qa, measurement (position) variance r; P the 2 x 2
 * covariance (p00 p01 p11, symmetric) */
typedef struct {
    float ts, qa, r;
    float x, v, p00, p01, p11;
} dsp_kfcv_f32_t;
void dsp_kfcv_f32(dsp_kfcv_f32_t *k, float z);

/* ---- fixed-point conversions (CMSIS support) ---- */
/* float to Q15 / Q31: rounded to nearest, saturated to the format's range;
 * Q15 / Q31 to float: exact (Q31 rounded to 24 bits) */
void dsp_f32_to_q15(const float *a, int16_t *y, int16_t n);
void dsp_q15_to_f32(const int16_t *a, float *y, int16_t n);
void dsp_f32_to_q31(const float *a, int32_t *y, int16_t n);
void dsp_q31_to_f32(const int32_t *a, float *y, int16_t n);
#endif
