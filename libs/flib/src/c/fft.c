/* flib transforms (flib_transform.h). Every operation rounds once, in the
 * order written. */
#include "flib_internal.h"

void dsp_cfft_init_f32(dsp_cfft_f32_t *f, float *tw, int16_t n)
{
    /* cos, sin(2 pi k / n): the angle folded to -pi .. pi for sincos */
    for (int16_t k = 0; k < n / 2; k++) {
        f32_sincos_t sc;
        float a = 2.0f * F32_PI * (float)k / (float)n;
        dsp_sincos_f32(a, &sc);
        tw[2 * k] = sc.cos;
        tw[2 * k + 1] = sc.sin;
    }
    f->n = n;
    f->tw = tw;
}

void dsp_bitrev_f32(float *x, int16_t n)
{
    int16_t j = 0;
    for (int16_t i = 0; i < n - 1; i++) {
        if (i < j) {
            float tr = x[2 * i], ti = x[2 * i + 1];
            x[2 * i] = x[2 * j];
            x[2 * i + 1] = x[2 * j + 1];
            x[2 * j] = tr;
            x[2 * j + 1] = ti;
        }
        int16_t m = n >> 1;
        while (m >= 1 && j >= m) {
            j -= m;
            m >>= 1;
        }
        j += m;
    }
}

void dsp_cfft_f32(const dsp_cfft_f32_t *f, float *x, int16_t inverse)
{
    int16_t n = f->n;
    const float *tw = f->tw;
    dsp_bitrev_f32(x, n);
    for (int16_t half = 1, step = n / 2; half < n; half <<= 1, step >>= 1) {
        for (int16_t i = 0; i < n; i += 2 * half) {
            float *p = x + 2 * i, *q = x + 2 * (i + half);
            const float *w = tw;
            for (int16_t j = 0; j < half; j++, p += 2, q += 2, w += 2 * step) {
                float c = w[0], s = w[1];
                float xr = q[0], xi = q[1], vr, vi;
                if (!inverse) {
                    /* (xr + j xi)(c - j s) */
                    float t = xi * s;
                    vr = xr * c + t;
                    float u = xr * s;
                    vi = xi * c - u;
                } else {
                    /* (xr + j xi)(c + j s) */
                    float t = xi * s;
                    vr = xr * c - t;
                    float u = xr * s;
                    vi = xi * c + u;
                }
                float ur = p[0], ui = p[1];
                p[0] = ur + vr;
                p[1] = ui + vi;
                q[0] = ur - vr;
                q[1] = ui - vi;
            }
        }
    }
    if (inverse) {
        float k = 1.0f / (float)n;
        for (int16_t i = 0; i < 2 * n; i++)
            x[i] = x[i] * k;
    }
}

void dsp_rfft_init_f32(dsp_rfft_f32_t *f, float *tw, int16_t n)
{
    f->n = n;
    dsp_cfft_init_f32(&f->half, tw, n / 2);
    float *sp = tw + n / 2;
    for (int16_t k = 0; k < n / 4; k++) {
        f32_sincos_t sc;
        float a = 2.0f * F32_PI * (float)k / (float)n;
        dsp_sincos_f32(a, &sc);
        sp[2 * k] = sc.cos;
        sp[2 * k + 1] = sc.sin;
    }
    f->split = sp;
}

void dsp_rfft_f32(const dsp_rfft_f32_t *f, float *x, int16_t inverse)
{
    int16_t N = f->n / 2;
    const float *sp = f->split;
    if (!inverse) {
        dsp_cfft_f32(&f->half, x, 0);
        /* X[0] = Zr + Zi, X[N] = Zr - Zi (both real) */
        float zr = x[0], zi = x[1];
        x[0] = zr + zi;
        x[1] = zr - zi;
        for (int16_t k = 1; k <= N / 2; k++) {
            float *a = x + 2 * k, *b = x + 2 * (N - k);
            float c, s;
            if (k < N / 2) {
                c = sp[2 * k], s = sp[2 * k + 1];
            } else {
                c = 0.0f, s = 1.0f;         /* k = n/4: e^{-j pi/2} */
            }
            /* E = (A + conj B) / 2, O = (A - conj B) / 2 */
            float er = a[0] + b[0], ei = a[1] - b[1];
            float or_ = a[0] - b[0], oi = a[1] + b[1];
            er = 0.5f * er;
            ei = 0.5f * ei;
            or_ = 0.5f * or_;
            oi = 0.5f * oi;
            /* X[k] = (Er + c Oi - s Or) + j (Ei - c Or - s Oi)
             * X[N-k] = (Er - c Oi + s Or) + j (-Ei - c Or - s Oi) */
            float p = c * oi;
            float q = s * or_;
            float r = p - q;                /* c Oi - s Or */
            float t = c * or_;
            float u = s * oi;
            float v = t + u;                /* c Or + s Oi */
            float xkr = er + r, xki = ei - v;
            float xnr = er - r, xni = -ei - v;
            a[0] = xkr;
            a[1] = xki;
            b[0] = xnr;
            b[1] = xni;
        }
    } else {
        /* back from the packing: Z[0] = (X0 + XN)/2 + j (X0 - XN)/2 */
        float x0 = x[0], xn = x[1];
        float zr = x0 + xn, zi = x0 - xn;
        x[0] = 0.5f * zr;
        x[1] = 0.5f * zi;
        for (int16_t k = 1; k <= N / 2; k++) {
            float *a = x + 2 * k, *b = x + 2 * (N - k);
            float c, s;
            if (k < N / 2) {
                c = sp[2 * k], s = sp[2 * k + 1];
            } else {
                c = 0.0f, s = 1.0f;
            }
            /* E = (X[k] + conj X[N-k]) / 2, D = (X[k] - conj X[N-k]) / 2,
             * O = j conj(W) D with W = c - j s: j (c + j s) D = (j c - s) D
             *   Or = -s Dr - c Di, Oi = c Dr - s Di;
             * Z[k] = E + O, Z[N-k] = conj(E - O) */
            float er = a[0] + b[0], ei = a[1] - b[1];
            float dr = a[0] - b[0], di = a[1] + b[1];
            er = 0.5f * er;
            ei = 0.5f * ei;
            dr = 0.5f * dr;
            di = 0.5f * di;
            float p = s * dr;
            float q = c * di;
            float or_ = -p - q;
            float t = c * dr;
            float u = s * di;
            float oi = t - u;
            float zkr = er + or_, zki = ei + oi;
            float znr = er - or_, zni = oi - ei;
            a[0] = zkr;
            a[1] = zki;
            b[0] = znr;
            b[1] = zni;
        }
        /* the half-size inverse (1/N) gives z = x[2m] + j x[2m+1] */
        dsp_cfft_f32(&f->half, x, 1);
    }
}

void dsp_window_f32(int16_t type, float *w, int16_t n)
{
    /* cosine sums a0 - a1 cos + a2 cos 2 - a3 cos 3 + a4 cos 4 at
     * 2 pi i / (n - 1) */
    static const float coef[6][5] = {
        {0.5f, 0.5f, 0.0f, 0.0f, 0.0f},                               /* Hann */
        {0.54f, 0.46f, 0.0f, 0.0f, 0.0f},                             /* Hamming */
        {0.42f, 0.5f, 0.08f, 0.0f, 0.0f},                             /* Blackman */
        {0.35875f, 0.48829f, 0.14128f, 0.01168f, 0.0f},               /* Blackman-Harris */
        {0.355768f, 0.487396f, 0.144232f, 0.012604f, 0.0f},           /* Nuttall */
        {0.21557895f, 0.41663158f, 0.277263158f, 0.083578947f, 0.006947368f},   /* flat top */
    };
    if (n == 1) {
        w[0] = 1.0f;
        return;
    }
    float d = 1.0f / (float)(n - 1);
    for (int16_t i = 0; i < n; i++) {
        if (type == WIN_BARTLETT) {
            float t = 2.0f * (float)i * d - 1.0f;
            w[i] = 1.0f - __builtin_fabsf(t);
            continue;
        }
        const float *a = coef[type < WIN_BARTLETT ? type : 0];
        float th = 2.0f * F32_PI * ((float)i * d);
        /* angles k th folded into -pi .. pi */
        float y = a[0];
        for (int16_t k = 1; k < 5; k++) {
            if (a[k] == 0.0f)
                break;
            float ang = (float)k * th;
            int16_t turns = (int16_t)(ang * (0.5f / F32_PI) + 0.5f);
            ang = ang - (float)turns * (2.0f * F32_PI);
            f32_sincos_t sc;
            dsp_sincos_f32(ang, &sc);
            float t = a[k] * sc.cos;
            y = (k & 1) ? y - t : y + t;
        }
        w[i] = y;
    }
}

void dsp_rfft_power_f32(const float *y, float *p, int16_t n)
{
    p[0] = y[0] * y[0];
    p[n / 2] = y[1] * y[1];
    for (int16_t k = 1; k < n / 2; k++) {
        float re = y[2 * k], im = y[2 * k + 1];
        float t = im * im;
        p[k] = re * re + t;
    }
}
