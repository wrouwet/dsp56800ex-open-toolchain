/* flib statistics, sorting, distances, linear prediction, lattice and
 * sparse filters, Kalman filters, conversions (flib_misc.h). Every
 * operation rounds once, in the order written. */
#include "flib_internal.h"

float dsp_mse_f32(const float *a, const float *b, int16_t n)
{
    if (n <= 0)
        return 0.0f;
    float s = 0.0f;
    for (int16_t i = 0; i < n; i++) {
        float d = a[i] - b[i];
        s = d * d + s;
    }
    return s / (float)n;
}

float dsp_entropy_f32(const float *p, int16_t n)
{
    float s = 0.0f;
    for (int16_t i = 0; i < n; i++)
        if (p[i] > 0.0f) {
            float t = p[i] * dsp_log_f32(p[i]);
            s = s - t;
        }
    return s;
}

float dsp_kl_f32(const float *p, const float *q, int16_t n)
{
    float s = 0.0f;
    for (int16_t i = 0; i < n; i++)
        if (p[i] > 0.0f) {
            float r = p[i] / q[i];
            s = p[i] * dsp_log_f32(r) + s;
        }
    return s;
}

float dsp_logsumexp_f32(const float *a, int16_t n)
{
    if (n <= 0)
        return -3.40282347e38f;
    float m = a[0];
    for (int16_t i = 1; i < n; i++)
        m = fmax_(m, a[i]);
    float s = 0.0f;
    for (int16_t i = 0; i < n; i++)
        s = s + dsp_exp_f32(a[i] - m);
    return m + dsp_log_f32(s);
}

float dsp_wavg_f32(const float *a, const float *w, int16_t n)
{
    float s = 0.0f, sw = 0.0f;
    for (int16_t i = 0; i < n; i++) {
        s = w[i] * a[i] + s;
        sw = sw + w[i];
    }
    return sw != 0.0f ? s / sw : 0.0f;
}

static int16_t before_(float x, float y, int16_t desc)
{
    return desc ? x > y : x < y;
}

static void sift_(float *a, int16_t root, int16_t n, int16_t desc)
{
    for (;;) {
        int16_t c = (int16_t)(2 * root + 1);
        if (c >= n)
            return;
        if (c + 1 < n && before_(a[c], a[c + 1], desc))
            c++;
        if (!before_(a[root], a[c], desc))
            return;
        float t = a[root];
        a[root] = a[c];
        a[c] = t;
        root = c;
    }
}

void dsp_sort_f32(float *a, int16_t n, int16_t desc)
{
    if (n <= 16) {
        for (int16_t i = 1; i < n; i++) {
            float v = a[i];
            int16_t j = i - 1;
            while (j >= 0 && before_(v, a[j], desc)) {
                a[j + 1] = a[j];
                j--;
            }
            a[j + 1] = v;
        }
        return;
    }
    /* heap sort: a max-heap (min-heap when descending), the root swapped to the end */
    for (int16_t i = (int16_t)(n / 2 - 1); i >= 0; i--)
        sift_(a, i, n, desc);
    for (int16_t e = n - 1; e > 0; e--) {
        float t = a[0];
        a[0] = a[e];
        a[e] = t;
        sift_(a, 0, e, desc);
    }
}

float dsp_vmedian_f32(const float *a, float *work, int16_t n)
{
    if (n <= 0)
        return 0.0f;
    for (int16_t i = 0; i < n; i++)
        work[i] = a[i];
    dsp_sort_f32(work, n, 0);
    if (n & 1)
        return work[n / 2];
    float s = work[n / 2 - 1] + work[n / 2];
    return 0.5f * s;
}

float dsp_dist_euclid_f32(const float *a, const float *b, int16_t n)
{
    float s = 0.0f;
    for (int16_t i = 0; i < n; i++) {
        float d = a[i] - b[i];
        s = d * d + s;
    }
    return dsp_sqrt_f32(s);
}

float dsp_dist_cityblock_f32(const float *a, const float *b, int16_t n)
{
    float s = 0.0f;
    for (int16_t i = 0; i < n; i++) {
        float d = a[i] - b[i];
        s = s + __builtin_fabsf(d);
    }
    return s;
}

float dsp_dist_chebyshev_f32(const float *a, const float *b, int16_t n)
{
    float m = 0.0f;
    for (int16_t i = 0; i < n; i++) {
        float d = a[i] - b[i];
        m = fmax_(m, __builtin_fabsf(d));
    }
    return m;
}

float dsp_dist_cosine_f32(const float *a, const float *b, int16_t n)
{
    float ab = 0.0f, aa = 0.0f, bb = 0.0f;
    for (int16_t i = 0; i < n; i++) {
        ab = a[i] * b[i] + ab;
        aa = a[i] * a[i] + aa;
        bb = b[i] * b[i] + bb;
    }
    float d = aa * bb;
    d = dsp_sqrt_f32(d);
    if (!(d > 0.0f))
        return 1.0f;
    float c = ab / d;
    return 1.0f - c;
}

float dsp_dist_minkowski_f32(const float *a, const float *b, int16_t n, float p)
{
    float s = 0.0f;
    for (int16_t i = 0; i < n; i++) {
        float d = a[i] - b[i];
        d = __builtin_fabsf(d);
        if (d > 0.0f)
            s = s + dsp_pow_f32(d, p);
    }
    if (!(s > 0.0f))
        return 0.0f;
    return dsp_pow_f32(s, 1.0f / p);
}

float dsp_dist_braycurtis_f32(const float *a, const float *b, int16_t n)
{
    float num = 0.0f, den = 0.0f;
    for (int16_t i = 0; i < n; i++) {
        float d = a[i] - b[i], s = a[i] + b[i];
        num = num + __builtin_fabsf(d);
        den = den + __builtin_fabsf(s);
    }
    return den > 0.0f ? num / den : 0.0f;
}

float dsp_dist_canberra_f32(const float *a, const float *b, int16_t n)
{
    float s = 0.0f;
    for (int16_t i = 0; i < n; i++) {
        float d = a[i] - b[i];
        float m = __builtin_fabsf(a[i]) + __builtin_fabsf(b[i]);
        if (m > 0.0f)
            s = s + __builtin_fabsf(d) / m;
    }
    return s;
}

void dsp_autocorr_f32(const float *x, int16_t n, float *r, int16_t p)
{
    for (int16_t j = 0; j <= p; j++) {
        float s = 0.0f;
        for (int16_t i = 0; i + j < n; i++)
            s = x[i] * x[i + j] + s;
        r[j] = s;
    }
}

float dsp_levinson_f32(const float *r, float *a, float *k, int16_t p)
{
    if (!(r[0] > 0.0f))
        return -1.0f;
    float e = r[0];
    a[0] = 1.0f;
    for (int16_t i = 1; i <= p; i++)
        a[i] = 0.0f;
    for (int16_t m = 1; m <= p; m++) {
        /* reflection: km = -(r[m] + sum a[j] r[m - j]) / e */
        float acc = r[m];
        for (int16_t j = 1; j < m; j++)
            acc = a[j] * r[m - j] + acc;
        float km = -acc / e;
        if (k)
            k[m - 1] = km;
        /* a[j] += km a[m - j], symmetric pairs updated together */
        for (int16_t j = 1; j <= m / 2; j++) {
            float aj = a[j], amj = a[m - j];
            a[j] = km * amj + aj;
            if (j != m - j)
                a[m - j] = km * aj + amj;
        }
        a[m] = km;
        float t = km * km;
        t = 1.0f - t;
        e = e * t;
    }
    return e;
}

float dsp_firlat_f32(const float *k, float *g, int16_t m, float x)
{
    float f = x, gp = x;            /* f_0 and g_0 of this sample */
    for (int16_t j = 0; j < m; j++) {
        float gd = g[j];            /* g_j(n - 1) */
        float fn = k[j] * gd + f;
        float gn = k[j] * f + gd;
        g[j] = gp;                  /* store g_j(n) for the next sample */
        f = fn;
        gp = gn;
    }
    return f;
}

float dsp_iirlat_f32(const float *k, const float *v, float *g, int16_t m, float x)
{
    /* g[j] holds g_j(n-1). Downward: f_j = f_{j+1} - k_j g_j(n-1),
     * g_{j+1}(n) = k_j f_j + g_j(n-1); then g_0(n) = f_0, the output. */
    float f = x, gm = 0.0f;
    for (int16_t j = m - 1; j >= 0; j--) {
        float t = k[j] * g[j];
        f = f - t;
        float gn = k[j] * f + g[j];
        if (j + 1 < m)
            g[j + 1] = gn;
        else
            gm = gn;                /* g_m(n): only the ladder needs it */
    }
    g[0] = f;
    if (!v)
        return f;
    float y = 0.0f;
    for (int16_t j = 0; j < m; j++)
        y = v[j] * g[j] + y;
    return v[m] * gm + y;
}

float dsp_firsparse_f32(dsp_firsparse_f32_t *f, float x)
{
    f->buf[f->pos] = x;
    float y = 0.0f;
    for (int16_t j = 0; j < f->taps; j++) {
        int16_t i = f->pos - f->d[j];
        if (i < 0)
            i = i + f->len;
        y = f->h[j] * f->buf[i] + y;
    }
    if (++f->pos == f->len)
        f->pos = 0;
    return y;
}

float dsp_kf1_f32(dsp_kf1_f32_t *k, float z)
{
    float p = k->p + k->q;
    float s = p + k->r;
    float g = p / s;
    float e = z - k->x;
    k->x = g * e + k->x;
    float t = 1.0f - g;
    k->p = t * p;
    return k->x;
}

void dsp_kfcv_f32(dsp_kfcv_f32_t *k, float z)
{
    float ts = k->ts, t2 = ts * ts;
    float t3 = t2 * ts, t4 = t2 * t2;
    /* predict */
    k->x = ts * k->v + k->x;
    float q00 = 0.25f * t4;
    q00 = q00 * k->qa;
    float q01 = 0.5f * t3;
    q01 = q01 * k->qa;
    float q11 = t2 * k->qa;
    float tp = 2.0f * ts;
    float p00 = tp * k->p01 + k->p00;
    p00 = t2 * k->p11 + p00;
    p00 = p00 + q00;
    float p01 = ts * k->p11 + k->p01;
    p01 = p01 + q01;
    float p11 = k->p11 + q11;
    /* update */
    float s = p00 + k->r;
    float k0 = p00 / s, k1 = p01 / s;
    float e = z - k->x;
    k->x = k0 * e + k->x;
    k->v = k1 * e + k->v;
    float c = 1.0f - k0;
    k->p00 = c * p00;
    k->p11 = p11 - k1 * p01;
    k->p01 = c * p01;
}

void dsp_f32_to_q15(const float *a, int16_t *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++) {
        float v = a[i] * 32768.0f;
        v = clamp_(v, -32768.0f, 32767.0f);
        y[i] = (int16_t)(v + (v < 0.0f ? -0.5f : 0.5f));
    }
}

void dsp_q15_to_f32(const int16_t *a, float *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++)
        y[i] = (float)a[i] * (1.0f / 32768.0f);
}

void dsp_f32_to_q31(const float *a, int32_t *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++) {
        float v = a[i] * 2147483648.0f;
        /* the largest float below 2^31 is 2^31 - 128 */
        v = clamp_(v, -2147483648.0f, 2147483520.0f);
        y[i] = (int32_t)(v + (v < 0.0f ? -0.5f : 0.5f));
    }
}

void dsp_q31_to_f32(const int32_t *a, float *y, int16_t n)
{
    for (int16_t i = 0; i < n; i++)
        y[i] = (float)a[i] * (1.0f / 2147483648.0f);
}
