/* flib vector arithmetic, statistics and complex vectors (flib_vector.h).
 * Every operation rounds once, in the order written (no fused
 * multiply-add: a * b + c is a product, rounded, then a sum, as FSMADD). */
#include "flib_internal.h"

void dsp_vadd_f32(const float *a, const float *b, float *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++)
        y[i] = a[i] + b[i];
}

void dsp_vsub_f32(const float *a, const float *b, float *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++)
        y[i] = a[i] - b[i];
}

void dsp_vmul_f32(const float *a, const float *b, float *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++)
        y[i] = a[i] * b[i];
}

void dsp_vscale_f32(const float *a, float k, float *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++)
        y[i] = a[i] * k;
}

void dsp_voffset_f32(const float *a, float k, float *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++)
        y[i] = a[i] + k;
}

void dsp_vaxpy_f32(float k, const float *x, float *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++)
        y[i] = k * x[i] + y[i];
}

void dsp_vabs_f32(const float *a, float *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++)
        y[i] = __builtin_fabsf(a[i]);
}

void dsp_vneg_f32(const float *a, float *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++)
        y[i] = -a[i];
}

void dsp_vclip_f32(const float *a, float lo, float hi, float *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++)
        y[i] = clamp_(a[i], lo, hi);
}

void dsp_vfill_f32(float v, float *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++)
        y[i] = v;
}

void dsp_vcopy_f32(const float *a, float *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++)
        y[i] = a[i];
}

float dsp_vsum_f32(const float *a, int16_t n)
{
    float s = 0.0f;
    for (int16_t i = 0; i < n; i++)
        s = s + a[i];
    return s;
}

float dsp_vmean_f32(const float *a, int16_t n)
{
    if (n <= 0)
        return 0.0f;
    return dsp_vsum_f32(a, n) / (float)n;
}

float dsp_vpower_f32(const float *a, int16_t n)
{
    float s = 0.0f;
    for (int16_t i = 0; i < n; i++)
        s = a[i] * a[i] + s;
    return s;
}

float dsp_vrms_f32(const float *a, int16_t n)
{
    if (n <= 0)
        return 0.0f;
    return dsp_sqrt_f32(dsp_vpower_f32(a, n) / (float)n);
}

float dsp_vvar_f32(const float *a, int16_t n)
{
    if (n < 2)
        return 0.0f;
    float m = dsp_vmean_f32(a, n), s = 0.0f;
    for (int16_t i = 0; i < n; i++) {
        float d = a[i] - m;
        s = d * d + s;
    }
    return s / (float)(n - 1);
}

float dsp_vstd_f32(const float *a, int16_t n)
{
    return dsp_sqrt_f32(dsp_vvar_f32(a, n));
}

float dsp_vmax_f32(const float *a, int16_t n, int16_t *idx)
{
    if (n <= 0) {
        if (idx)
            *idx = 0;
        return 0.0f;
    }
    float m = a[0];
    int16_t k = 0;
    for (int16_t i = 1; i < n; i++)
        if (a[i] > m) {
            m = a[i];
            k = i;
        }
    if (idx)
        *idx = k;
    return m;
}

float dsp_vmin_f32(const float *a, int16_t n, int16_t *idx)
{
    if (n <= 0) {
        if (idx)
            *idx = 0;
        return 0.0f;
    }
    float m = a[0];
    int16_t k = 0;
    for (int16_t i = 1; i < n; i++)
        if (a[i] < m) {
            m = a[i];
            k = i;
        }
    if (idx)
        *idx = k;
    return m;
}

float dsp_vabsmax_f32(const float *a, int16_t n, int16_t *idx)
{
    if (n <= 0) {
        if (idx)
            *idx = 0;
        return 0.0f;
    }
    float m = __builtin_fabsf(a[0]);
    int16_t k = 0;
    for (int16_t i = 1; i < n; i++) {
        float v = __builtin_fabsf(a[i]);
        if (v > m) {
            m = v;
            k = i;
        }
    }
    if (idx)
        *idx = k;
    return m;
}

void dsp_cmagsq_f32(const float *z, float *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++) {
        float re = z[2 * i], im = z[2 * i + 1];
        float s = im * im;
        y[i] = re * re + s;
    }
}

void dsp_cmag_f32(const float *z, float *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++) {
        float re = z[2 * i], im = z[2 * i + 1];
        float s = im * im;
        y[i] = dsp_sqrt_f32(re * re + s);
    }
}

void dsp_cmul_f32(const float *a, const float *b, float *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++) {
        float ar = a[2 * i], ai = a[2 * i + 1], br = b[2 * i], bi = b[2 * i + 1];
        float t = ai * bi;
        float re = ar * br - t;
        float u = ai * br;
        float im = ar * bi + u;
        y[2 * i] = re;
        y[2 * i + 1] = im;
    }
}

void dsp_cmulconj_f32(const float *a, const float *b, float *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++) {
        float ar = a[2 * i], ai = a[2 * i + 1], br = b[2 * i], bi = b[2 * i + 1];
        float t = ai * bi;
        float re = ar * br + t;
        float u = ar * bi;
        float im = ai * br - u;
        y[2 * i] = re;
        y[2 * i + 1] = im;
    }
}

void dsp_cmulreal_f32(const float *a, const float *r, float *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++) {
        float k = r[i], re = a[2 * i] * k, im = a[2 * i + 1] * k;
        y[2 * i] = re;
        y[2 * i + 1] = im;
    }
}

void dsp_cconj_f32(const float *a, float *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++) {
        float re = a[2 * i], im = -a[2 * i + 1];
        y[2 * i] = re;
        y[2 * i + 1] = im;
    }
}

void dsp_cdot_f32(const float *a, const float *b, int16_t n, float *out)
{
    float sr = 0.0f, si = 0.0f;
    for (int16_t i = 0; i < n; i++) {
        float ar = a[2 * i], ai = a[2 * i + 1], br = b[2 * i], bi = b[2 * i + 1];
        sr = ar * br + sr;
        float t = ai * bi;
        sr = sr - t;
        si = ar * bi + si;
        si = ai * br + si;
    }
    out[0] = sr;
    out[1] = si;
}
