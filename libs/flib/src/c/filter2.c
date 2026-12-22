/* flib filters, batch 2 (flib_filter.h). Every operation rounds once, in
 * the order written. */
#include "flib_internal.h"

void dsp_firdec_f32(dsp_firdec_f32_t *f, const float *in, float *out, int16_t n)
{
    const float *h = f->h;
    float *z = f->z;
    int16_t m = f->taps - 1, d = f->m, p = f->p;
    for (int16_t k = 0; k < n; k++) {
        float x = in[k];
        if (++p == d) {
            p = 0;
            /* output at this input: h0 x + sum h[j+1] z[j] */
            float s = h[0] * x;
            for (int16_t j = 0; j < m; j++)
                s = h[j + 1] * z[j] + s;
            *out++ = s;
        }
        for (int16_t j = m - 1; j > 0; j--)
            z[j] = z[j - 1];
        if (m > 0)
            z[0] = x;
    }
    f->p = p;
}

void dsp_firint_f32(dsp_firint_f32_t *f, const float *in, float *out, int16_t n)
{
    const float *h = f->h;
    float *z = f->z;
    int16_t l = f->l, m = f->taps / l;
    for (int16_t k = 0; k < n; k++) {
        for (int16_t j = m - 1; j > 0; j--)
            z[j] = z[j - 1];
        z[0] = in[k];
        for (int16_t p = 0; p < l; p++) {
            float s = h[p] * z[0];
            for (int16_t j = 1; j < m; j++)
                s = h[p + j * l] * z[j] + s;
            *out++ = s;
        }
    }
}

void dsp_biquad1_f32(dsp_biquad1_f32_t *s, const float *in, float *out, int16_t n)
{
    for (int16_t k = 0; k < n; k++) {
        float x = in[k];
        const float *c = s->coef;
        float *z = s->state;
        for (int16_t j = 0; j < s->sections; j++, c += 5, z += 4) {
            float y = c[0] * x;
            y = c[1] * z[0] + y;
            y = c[2] * z[1] + y;
            float t = c[3] * z[2];
            y = y - t;
            t = c[4] * z[3];
            y = y - t;
            z[1] = z[0];
            z[0] = x;
            z[3] = z[2];
            z[2] = y;
            x = y;
        }
        out[k] = x;
    }
}

void dsp_biquad_design_f32(int16_t type, float f, float q, float gain_db, float *coef)
{
    f32_sincos_t sc;
    dsp_sincos_f32(2.0f * F32_PI * f, &sc);
    float alpha = sc.sin / (2.0f * q);
    /* A = 10^(gain / 40) */
    float A = dsp_exp_f32(gain_db * 0.0575646273f);     /* ln 10 / 40 */
    float b0, b1, b2, a0, a1, a2, c = sc.cos;
    switch (type) {
    case BQ_LPF:
        b1 = 1.0f - c;
        b0 = b2 = 0.5f * b1;
        a0 = 1.0f + alpha, a1 = -2.0f * c, a2 = 1.0f - alpha;
        break;
    case BQ_HPF:
        b1 = -(1.0f + c);
        b0 = b2 = -0.5f * b1;
        a0 = 1.0f + alpha, a1 = -2.0f * c, a2 = 1.0f - alpha;
        break;
    case BQ_BPF:                    /* constant 0 dB peak gain */
        b0 = alpha, b1 = 0.0f, b2 = -alpha;
        a0 = 1.0f + alpha, a1 = -2.0f * c, a2 = 1.0f - alpha;
        break;
    case BQ_NOTCH:
        b0 = 1.0f, b1 = -2.0f * c, b2 = 1.0f;
        a0 = 1.0f + alpha, a1 = -2.0f * c, a2 = 1.0f - alpha;
        break;
    case BQ_APF:
        b0 = 1.0f - alpha, b1 = -2.0f * c, b2 = 1.0f + alpha;
        a0 = 1.0f + alpha, a1 = -2.0f * c, a2 = 1.0f - alpha;
        break;
    case BQ_PEAK: {
        float aa = alpha * A, ad = alpha / A;
        b0 = 1.0f + aa, b1 = -2.0f * c, b2 = 1.0f - aa;
        a0 = 1.0f + ad, a1 = -2.0f * c, a2 = 1.0f - ad;
        break;
    }
    case BQ_LSHELF:
    case BQ_HSHELF: {
        float sa = 2.0f * dsp_sqrt_f32(A) * alpha;
        float ap = A + 1.0f, am = A - 1.0f;
        float apc = ap * c, amc = am * c;
        if (type == BQ_LSHELF) {
            b0 = A * (ap - amc + sa);
            b1 = 2.0f * A * (am - apc);
            b2 = A * (ap - amc - sa);
            a0 = ap + amc + sa;
            a1 = -2.0f * (am + apc);
            a2 = ap + amc - sa;
        } else {
            b0 = A * (ap + amc + sa);
            b1 = -2.0f * A * (am + apc);
            b2 = A * (ap + amc - sa);
            a0 = ap - amc + sa;
            a1 = 2.0f * (am - apc);
            a2 = ap - amc - sa;
        }
        break;
    }
    default:
        b0 = 1.0f, b1 = b2 = 0.0f, a0 = 1.0f, a1 = a2 = 0.0f;
        break;
    }
    float r = 1.0f / a0;
    coef[0] = b0 * r;
    coef[1] = b1 * r;
    coef[2] = b2 * r;
    coef[3] = a1 * r;
    coef[4] = a2 * r;
}

float dsp_nlms_f32(dsp_nlms_f32_t *f, float x, float d)
{
    float *w = f->w, *z = f->z;
    int16_t n = f->taps;
    for (int16_t j = n - 1; j > 0; j--)
        z[j] = z[j - 1];
    z[0] = x;
    float y = 0.0f, p = f->eps;
    for (int16_t j = 0; j < n; j++) {
        y = w[j] * z[j] + y;
        p = z[j] * z[j] + p;
    }
    float e = d - y;
    float g = f->mu * e / p;
    for (int16_t j = 0; j < n; j++)
        w[j] = g * z[j] + w[j];
    return e;
}

void dsp_conv_f32(const float *a, int16_t na, const float *b, int16_t nb, float *y)
{
    for (int16_t k = 0; k < na + nb - 1; k++) {
        int16_t i0 = k - (nb - 1) > 0 ? k - (nb - 1) : 0;
        int16_t i1 = k < na - 1 ? k : na - 1;
        float s = 0.0f;
        for (int16_t i = i0; i <= i1; i++)
            s = a[i] * b[k - i] + s;
        y[k] = s;
    }
}

void dsp_corr_f32(const float *a, int16_t na, const float *b, int16_t nb, float *r)
{
    for (int16_t k = -(nb - 1); k <= na - 1; k++) {
        int16_t i0 = k < 0 ? -k : 0;                 /* b index range: a[i + k] valid */
        int16_t i1 = na - 1 - k < nb - 1 ? na - 1 - k : nb - 1;
        float s = 0.0f;
        for (int16_t i = i0; i <= i1; i++)
            s = a[i + k] * b[i] + s;
        *r++ = s;
    }
}

void dsp_mavg_f32_init(dsp_mavg_f32_t *m, float *buf, int16_t len)
{
    m->buf = buf;
    m->len = len;
    m->pos = m->cnt = 0;
    m->sum = 0.0f;
    m->inv = 1.0f / (float)len;
    for (int16_t i = 0; i < len; i++)
        buf[i] = 0.0f;
}

float dsp_mavg_f32(dsp_mavg_f32_t *m, float x)
{
    float old = m->buf[m->pos];
    m->buf[m->pos] = x;
    if (++m->pos == m->len)
        m->pos = 0;
    if (++m->cnt == m->len) {
        /* the sum afresh from the buffer: no drift from the running sums */
        m->cnt = 0;
        float s = 0.0f;
        for (int16_t i = 0; i < m->len; i++)
            s = s + m->buf[i];
        m->sum = s;
    } else {
        float s = m->sum - old;
        m->sum = s + x;
    }
    return m->sum * m->inv;
}

static float med3(float a, float b, float c)
{
    return fmax_(fmin_(a, b), fmin_(fmax_(a, b), c));
}

float dsp_median3_f32(float *z, float x)
{
    float m = med3(x, z[0], z[1]);
    z[1] = z[0];
    z[0] = x;
    return m;
}

float dsp_median5_f32(float *z, float x)
{
    /* the middle of five by the 9-comparator sorting network (each
     * comparator a min / max pair) */
    float v[5] = {x, z[0], z[1], z[2], z[3]};
    static const int8_t net[9][2] = {{0, 1}, {3, 4}, {2, 4}, {2, 3}, {0, 3}, {0, 2}, {1, 4}, {1, 3}, {1, 2}};
    for (int16_t k = 0; k < 9; k++) {
        float a = v[net[k][0]], b = v[net[k][1]];
        v[net[k][0]] = fmin_(a, b);
        v[net[k][1]] = fmax_(a, b);
    }
    z[3] = z[2];
    z[2] = z[1];
    z[1] = z[0];
    z[0] = x;
    return v[2];
}

float dsp_iir1_f32(const float *coef, float *z, float x)
{
    float y = coef[0] * x;
    y = coef[1] * z[0] + y;
    float t = coef[2] * z[1];
    y = y - t;
    z[0] = x;
    z[1] = y;
    return y;
}

float dsp_dcblock_f32(float r, float *z, float x)
{
    float y = x - z[0];
    y = r * z[1] + y;
    z[0] = x;
    z[1] = y;
    return y;
}

void dsp_sdft_f32_init(dsp_sdft_f32_t *d, float *buf, int16_t n, int16_t k)
{
    f32_sincos_t sc;
    float w = 2.0f * F32_PI * (float)k / (float)n;
    if (w > F32_PI)
        w = w - 2.0f * F32_PI;
    dsp_sincos_f32(w, &sc);
    d->buf = buf;
    d->n = n;
    d->pos = 0;
    d->c = sc.cos;
    d->s = sc.sin;
    d->re = d->im = 0.0f;
    for (int16_t i = 0; i < n; i++)
        buf[i] = 0.0f;
}

void dsp_sdft_f32(dsp_sdft_f32_t *d, float x)
{
    float old = d->buf[d->pos];
    d->buf[d->pos] = x;
    if (++d->pos == d->n)
        d->pos = 0;
    float r = d->re + x;
    r = r - old;
    float i = d->im;
    /* (r + j i) (c + j s) */
    float t = i * d->s;
    float nr = r * d->c - t;
    float u = r * d->s;
    float ni = i * d->c + u;
    d->re = nr;
    d->im = ni;
}

void dsp_sdft_f32_reset(dsp_sdft_f32_t *d)
{
    /* X = sum over the window of x e^{j w (n - age)}: oldest first */
    float re = 0.0f, im = 0.0f;
    int16_t p = d->pos;
    for (int16_t i = 0; i < d->n; i++) {
        float x = d->buf[p];
        if (++p == d->n)
            p = 0;
        float r = re + x;
        float t = im * d->s;
        float nr = r * d->c - t;
        float u = r * d->s;
        float ni = im * d->c + u;
        re = nr;
        im = ni;
    }
    d->re = re;
    d->im = im;
}
