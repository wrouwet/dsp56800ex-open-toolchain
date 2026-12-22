/* flib filter design, DCT, least squares, Smith predictor, frequency meter
 * (flib_design.h). Every operation rounds once, in the order written. */
#include "flib_internal.h"

/* sin and cos of an angle of any size, folded into -pi .. pi first */
static void sincos_fold_(float ang, f32_sincos_t *sc)
{
    float t = ang * (0.5f / F32_PI);
    int16_t turns = (int16_t)(t + (t < 0.0f ? -0.5f : 0.5f));
    ang = ang - (float)turns * (2.0f * F32_PI);
    dsp_sincos_f32(ang, sc);
}

/* I0 by its power series sum ((x/2)^k / k!)^2, to a relative 1e-8 */
static float bessel_i0_(float x)
{
    float h = 0.5f * x;
    float q = h * h, term = 1.0f, s = 1.0f;
    for (int16_t k = 1; k < 60; k++) {
        float kk = (float)k * (float)k;
        term = term * q;
        term = term / kk;
        s = s + term;
        if (term < 1e-8f * s)
            break;
    }
    return s;
}

void dsp_kaiser_f32(float *w, int16_t n, float beta)
{
    if (n == 1) {
        w[0] = 1.0f;
        return;
    }
    float r = 1.0f / bessel_i0_(beta);
    float d = 2.0f / (float)(n - 1);
    for (int16_t i = 0; i < n; i++) {
        float t = (float)i * d - 1.0f;
        float u = t * t;
        u = 1.0f - u;
        u = dsp_sqrt_f32(fmax_(u, 0.0f));
        w[i] = bessel_i0_(beta * u) * r;
    }
}

void dsp_tukey_f32(float *w, int16_t n, float alpha)
{
    if (n == 1) {
        w[0] = 1.0f;
        return;
    }
    float d = 1.0f / (float)(n - 1);
    float h = 0.5f * alpha;
    for (int16_t i = 0; i < n; i++) {
        float x = (float)i * d;
        float y = 1.0f;
        if (alpha > 0.0f) {
            /* the tapers: 0.5 (1 + cos(2 pi / alpha (x - alpha / 2))) and
             * mirrored */
            float e = 0.0f;
            if (x < h)
                e = x - h;
            else if (x > 1.0f - h)
                e = x - (1.0f - h);
            if (e != 0.0f) {
                f32_sincos_t sc;
                float a = 2.0f * F32_PI * e;
                sincos_fold_(a / alpha, &sc);
                y = sc.cos + 1.0f;
                y = 0.5f * y;
            }
        }
        w[i] = y;
    }
}

void dsp_gauss_f32(float *w, int16_t n, float sigma)
{
    if (n == 1) {
        w[0] = 1.0f;
        return;
    }
    float c = 0.5f * (float)(n - 1);
    float s = sigma * c;
    for (int16_t i = 0; i < n; i++) {
        float t = (float)i - c;
        t = t / s;
        float e = t * t;
        e = -0.5f * e;
        w[i] = dsp_exp_f32(e);
    }
}

float dsp_kaiser_beta_f32(float att)
{
    if (att > 50.0f) {
        float t = att - 8.7f;
        return 0.1102f * t;
    }
    if (att >= 21.0f) {
        float t = att - 21.0f;
        float p = dsp_pow_f32(t, 0.4f);
        float l = 0.07886f * t;
        return 0.5842f * p + l;
    }
    return 0.0f;
}

int16_t dsp_kaiser_len_f32(float att, float dw)
{
    /* n - 1 = (att - 8) / (2.285 * 2 pi dw) */
    float t = att - 8.0f;
    float d = 14.357078f * dw;
    t = t / d;
    int16_t n = (int16_t)t;
    if ((float)n < t)
        n++;
    return n + 1;
}

/* the ideal low-pass at f (gain 1 at DC) times the window, unnormalized:
 * 2 f sinc(2 f m), m = i - (n - 1) / 2 */
static void lowpass_(float *h, int16_t n, float f, const float *w)
{
    float c = 0.5f * (float)(n - 1);
    for (int16_t i = 0; i < n; i++) {
        float m = (float)i - c;
        float v;
        if (m == 0.0f)
            v = 2.0f * f;
        else {
            f32_sincos_t sc;
            float a = 2.0f * F32_PI * f;
            sincos_fold_(a * m, &sc);
            float pm = F32_PI * m;
            v = sc.sin / pm;
        }
        float wi;
        if (w)
            wi = w[i];
        else {
            /* Hamming: 0.54 - 0.46 cos(2 pi i / (n - 1)) */
            f32_sincos_t sc;
            float a = 2.0f * F32_PI * (float)i;
            sincos_fold_(a / (float)(n - 1 > 0 ? n - 1 : 1), &sc);
            float t = 0.46f * sc.cos;
            wi = 0.54f - t;
        }
        h[i] = v * wi;
    }
}

/* the response of h at frequency f (magnitude of sum h e^(-j 2 pi f i)) */
static float gain_(const float *h, int16_t n, float f)
{
    float re = 0.0f, im = 0.0f;
    for (int16_t i = 0; i < n; i++) {
        f32_sincos_t sc;
        float a = 2.0f * F32_PI * f;
        sincos_fold_(a * (float)i, &sc);
        re = h[i] * sc.cos + re;
        im = h[i] * sc.sin + im;
    }
    float m = re * re;
    m = im * im + m;
    return dsp_sqrt_f32(m);
}

int16_t dsp_fir_design_f32(float *h, int16_t n, int16_t type, float f1, float f2, const float *w)
{
    if ((type == FIR_HP || type == FIR_BS) && !(n & 1))
        return -1;
    int16_t c = (n - 1) / 2;
    if (type == FIR_LP || type == FIR_HP) {
        lowpass_(h, n, f1, w);
        if (type == FIR_HP) {
            /* delta - low-pass: the window applied to the delta as well */
            for (int16_t i = 0; i < n; i++)
                h[i] = -h[i];
            float wc = w ? w[c] : 1.0f;
            h[c] = h[c] + wc;
        }
    } else {
        /* band-pass = lp(f2) - lp(f1); band-stop = delta - band-pass */
        lowpass_(h, n, f2, w);
        for (int16_t i = 0; i < n; i++) {
            float m = (float)i - 0.5f * (float)(n - 1), v;
            if (m == 0.0f)
                v = 2.0f * f1;
            else {
                f32_sincos_t sc;
                float a = 2.0f * F32_PI * f1;
                sincos_fold_(a * m, &sc);
                float pm = F32_PI * m;
                v = sc.sin / pm;
            }
            float wi;
            if (w)
                wi = w[i];
            else {
                f32_sincos_t sc;
                float a = 2.0f * F32_PI * (float)i;
                sincos_fold_(a / (float)(n - 1 > 0 ? n - 1 : 1), &sc);
                float t = 0.46f * sc.cos;
                wi = 0.54f - t;
            }
            float t = v * wi;
            h[i] = h[i] - t;
        }
        if (type == FIR_BS) {
            for (int16_t i = 0; i < n; i++)
                h[i] = -h[i];
            float wc = w ? w[c] : 1.0f;
            h[c] = h[c] + wc;
        }
    }
    /* exactly symmetric (linear phase): sin and cos of the mirrored
     * angles needn't round alike */
    for (int16_t i = 0; i < n / 2; i++)
        h[n - 1 - i] = h[i];
    /* normalize the pass band's gain */
    float g;
    if (type == FIR_LP || type == FIR_BS) {
        g = 0.0f;
        for (int16_t i = 0; i < n; i++)
            g = g + h[i];
    } else if (type == FIR_HP)
        g = gain_(h, n, 0.5f);
    else {
        float fc = f1 + f2;
        g = gain_(h, n, 0.5f * fc);
    }
    if (g != 0.0f) {
        float r = 1.0f / g;
        for (int16_t i = 0; i < n; i++)
            h[i] = h[i] * r;
    }
    return 0;
}

void dsp_dct_init_f32(float *tab, int16_t n)
{
    /* tab[j] = cos(pi j / 2n), j = 0 .. 2n */
    float d = F32_PI / (float)(2 * n);
    for (int16_t j = 0; j <= 2 * n; j++) {
        f32_sincos_t sc;
        sincos_fold_((float)j * d, &sc);
        tab[j] = sc.cos;
    }
    tab[n] = 0.0f;              /* cos(pi / 2) exactly */
}

/* cos(pi j / 2n) from the table, j in 0 .. 4n - 1: the mirror above 2n */
static float dct_cos_(const float *tab, int16_t j, int16_t n)
{
    return tab[j > 2 * n ? 4 * n - j : j];
}

/* j = k (2i + 1) mod 4n, stepped by 2k for each i (no division) */
void dsp_dct2_f32(const float *tab, const float *x, float *y, int16_t n)
{
    int16_t q = 4 * n;
    for (int16_t k = 0; k < n; k++) {
        int16_t st = (int16_t)((2 * k) % q), j = k;
        float s = 0.0f;
        for (int16_t i = 0; i < n; i++) {
            s = x[i] * dct_cos_(tab, j, n) + s;
            j += st;
            if (j >= q)
                j -= q;
        }
        y[k] = s;
    }
}

void dsp_idct2_f32(const float *tab, const float *y, float *x, int16_t n)
{
    float r = 1.0f / (float)n;
    float r2 = 2.0f * r;
    float y0 = y[0] * r;
    int16_t q = 4 * n;
    for (int16_t i = 0; i < n; i++) {
        /* j = k (2i + 1) mod 4n from k = 1, stepped by 2i + 1 */
        int16_t st = (int16_t)((2 * i + 1) % q), j = st;
        float s = 0.0f;
        for (int16_t k = 1; k < n; k++) {
            s = y[k] * dct_cos_(tab, j, n) + s;
            j += st;
            if (j >= q)
                j -= q;
        }
        x[i] = r2 * s + y0;
    }
}

int16_t dsp_lsq_f32(const float *a, const float *b, float *x, float *work, int16_t m, int16_t n)
{
    float *ata = work, *atb = work + n * n, *w2 = work + n * n + n;
    for (int16_t i = 0; i < n; i++) {
        for (int16_t j = 0; j <= i; j++) {
            float s = 0.0f;
            for (int16_t r = 0; r < m; r++)
                s = a[r * n + i] * a[r * n + j] + s;
            ata[i * n + j] = s;
            ata[j * n + i] = s;
        }
        float s = 0.0f;
        for (int16_t r = 0; r < m; r++)
            s = a[r * n + i] * b[r] + s;
        atb[i] = s;
    }
    return dsp_mat_solve_spd_f32(ata, atb, x, w2, n);
}

float ctl_smith_f32(ctl_smith_f32_t *s, float ref, float y)
{
    /* the model output d samples ago (the plant's delay), then this one in */
    float yd = s->ym;
    if (s->d > 0) {
        yd = s->buf[s->pos];
        s->buf[s->pos] = s->ym;
        if (++s->pos == s->d)
            s->pos = 0;
    }
    /* feedback: the plant output with the model's delayed part swapped
     * for its delay-free part */
    float fb = y + s->ym;
    fb = fb - yd;
    float u = mc_pi_f32(&s->pi, ref - fb);
    float g = 1.0f - s->a;
    g = g * s->k;
    float t = g * u;
    s->ym = s->a * s->ym + t;
    return u;
}

float pc_freqmeter_f32(pc_freqmeter_f32_t *m, float x)
{
    m->t = m->t + m->ts;
    if (m->prev < 0.0f && x >= 0.0f) {
        /* the crossing dt before this sample: ts x / (x - prev) */
        float d = x - m->prev;
        float dt = m->ts * x;
        dt = dt / d;
        if (m->n > 0) {
            float p = m->t - dt;
            m->f = 1.0f / p;
        }
        m->t = dt;
        m->n = 1;
    }
    m->prev = x;
    return m->f;
}
