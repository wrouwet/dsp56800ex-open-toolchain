/* flib interpolation, look-up tables and control building blocks
 * (flib_util.h). Every operation rounds once, in the order written. */
#include "flib_internal.h"

float dsp_lut1_f32(const dsp_lut1_f32_t *t, float x)
{
    float p = x - t->x0;
    p = p * t->inv_dx;
    if (!(p > 0.0f))
        return t->y[0];
    float last = (float)(t->n - 1);
    if (p >= last)
        return t->y[t->n - 1];
    int16_t i = (int16_t)p;
    float f = p - (float)i;
    float a = t->y[i], d = t->y[i + 1] - a;
    return f * d + a;
}

float dsp_lutper_f32(const dsp_lut1_f32_t *t, float x)
{
    float p = x - t->x0;
    p = p * t->inv_dx;
    float n = (float)t->n;
    /* wrap into 0 .. n */
    float k = p / n;
    int16_t w = (int16_t)k;
    if (k < 0.0f && (float)w != k)
        w--;
    p = p - (float)w * n;
    if (p >= n)
        p = p - n;
    if (p < 0.0f)
        p = 0.0f;
    int16_t i = (int16_t)p;
    if (i >= t->n)
        i = t->n - 1;
    float f = p - (float)i;
    int16_t j = i + 1 == t->n ? 0 : i + 1;
    float a = t->y[i], d = t->y[j] - a;
    return f * d + a;
}

float dsp_pwl_f32(const float *xs, const float *ys, int16_t n, float x)
{
    if (!(x > xs[0]))
        return ys[0];
    if (x >= xs[n - 1])
        return ys[n - 1];
    int16_t lo = 0, hi = n - 1;           /* xs[lo] < x < xs[hi] */
    while (hi - lo > 1) {
        int16_t mid = (int16_t)((lo + hi) >> 1);
        if (xs[mid] <= x)
            lo = mid;
        else
            hi = mid;
    }
    float dx = xs[hi] - xs[lo], f = (x - xs[lo]) / dx;
    float d = ys[hi] - ys[lo];
    return f * d + ys[lo];
}

float dsp_lut2_f32(const dsp_lut2_f32_t *t, float x, float y)
{
    float px = x - t->x0, py = y - t->y0;
    px = px * t->inv_dx;
    py = py * t->inv_dy;
    float mx = (float)(t->nx - 1), my = (float)(t->ny - 1);
    px = clamp_(px, 0.0f, mx);
    py = clamp_(py, 0.0f, my);
    int16_t ix = (int16_t)px, iy = (int16_t)py;
    if (ix > t->nx - 2)
        ix = t->nx - 2;
    if (iy > t->ny - 2)
        iy = t->ny - 2;
    float fx = px - (float)ix, fy = py - (float)iy;
    const float *r0 = t->z + iy * t->nx + ix, *r1 = r0 + t->nx;
    float d0 = r0[1] - r0[0], d1 = r1[1] - r1[0];
    float a = fx * d0 + r0[0];
    float b = fx * d1 + r1[0];
    float d = b - a;
    return fy * d + a;
}

void dsp_spline_init_f32(const float *xs, const float *ys, int16_t n, float *m, float *work)
{
    /* natural spline: m[0] = m[n-1] = 0; tridiagonal system for the
     * interior second derivatives, solved by the Thomas algorithm */
    m[0] = 0.0f;
    m[n - 1] = 0.0f;
    if (n < 3)
        return;
    float *c = work;             /* modified upper diagonal */
    float prev_c = 0.0f, prev_d = 0.0f;
    for (int16_t i = 1; i < n - 1; i++) {
        float h0 = xs[i] - xs[i - 1], h1 = xs[i + 1] - xs[i];
        float s0 = (ys[i] - ys[i - 1]) / h0, s1 = (ys[i + 1] - ys[i]) / h1;
        float rhs = s1 - s0;
        rhs = 6.0f * rhs;
        float diag = h0 + h1;
        diag = 2.0f * diag;
        float t = h0 * prev_c;
        diag = diag - t;
        float k = 1.0f / diag;
        c[i] = h1 * k;
        t = h0 * prev_d;
        float d = rhs - t;
        d = d * k;
        m[i] = d;               /* the forward sweep's d, back-substituted below */
        prev_c = c[i];
        prev_d = d;
    }
    for (int16_t i = n - 3; i >= 1; i--) {
        float t = c[i] * m[i + 1];
        m[i] = m[i] - t;
    }
}

float dsp_spline_f32(const float *xs, const float *ys, const float *m, int16_t n, float x)
{
    int16_t lo = 0, hi = n - 1;
    if (x <= xs[0])
        hi = 1;
    else if (x >= xs[n - 1])
        lo = n - 2;
    else
        while (hi - lo > 1) {
            int16_t mid = (int16_t)((lo + hi) >> 1);
            if (xs[mid] <= x)
                lo = mid;
            else
                hi = mid;
        }
    hi = lo + 1;
    float h = xs[hi] - xs[lo];
    float a = (xs[hi] - x) / h, b = (x - xs[lo]) / h;
    /* y = a ylo + b yhi + ((a^3 - a) mlo + (b^3 - b) mhi) h^2 / 6 */
    float y = a * ys[lo];
    y = b * ys[hi] + y;
    float a3 = a * a;
    a3 = a3 * a;
    a3 = a3 - a;
    float b3 = b * b;
    b3 = b3 * b;
    b3 = b3 - b;
    float c = a3 * m[lo];
    c = b3 * m[hi] + c;
    float h2 = h * h;
    h2 = h2 * (1.0f / 6.0f);
    return c * h2 + y;
}

float dsp_poly_f32(const float *c, int16_t deg, float x)
{
    float y = c[deg];
    for (int16_t i = deg - 1; i >= 0; i--)
        y = y * x + c[i];
    return y;
}

float dsp_limit_f32(float x, float lo, float hi)
{
    return clamp_(x, lo, hi);
}

void dsp_vlimit_f32(float *x, float *y, float max)
{
    float s = *y * *y;
    s = *x * *x + s;
    float m2 = max * max;
    if (s > m2) {
        float k = max / dsp_sqrt_f32(s);
        *x = *x * k;
        *y = *y * k;
    }
}

float dsp_hyst_f32(float *state, float x, float on, float off, float lo_out, float hi_out)
{
    if (x >= on)
        *state = hi_out;
    else if (x <= off)
        *state = lo_out;
    return *state;
}

float dsp_deadband_f32(float x, float band)
{
    if (x > band)
        return x - band;
    if (x < -band)
        return x + band;
    return 0.0f;
}

float dsp_sign_f32(float x)
{
    return x > 0.0f ? 1.0f : x < 0.0f ? -1.0f : 0.0f;
}

float dsp_integ_f32(dsp_integ_f32_t *g, float x)
{
    float s = x + g->x1;
    s = 0.5f * s;
    float y = g->k * s + g->y;
    y = clamp_(y, g->lo, g->hi);
    g->y = y;
    g->x1 = x;
    return y;
}

float dsp_dramp_f32(dsp_dramp_f32_t *r, float target, float inst, int16_t sat)
{
    if (sat) {
        r->y = inst;
        return inst;
    }
    float y = r->y;
    if (target > y) {
        y = y + r->up;
        y = fmin_(y, target);
    } else if (target < y) {
        y = y - r->down;
        y = fmax_(y, target);
    }
    r->y = y;
    return y;
}

void dsp_flexramp_start_f32(dsp_flexramp_f32_t *r, float target, int16_t calls)
{
    r->target = target;
    if (calls < 1)
        calls = 1;
    float d = target - r->y;
    r->step = d / (float)calls;
    r->left = calls;
}

float dsp_flexramp_f32(dsp_flexramp_f32_t *r)
{
    if (r->left > 0) {
        if (--r->left == 0)
            r->y = r->target;           /* exactly on target at the end */
        else
            r->y = r->y + r->step;
    }
    return r->y;
}

float dsp_sramp_f32(dsp_sramp_f32_t *r, float target)
{
    float e = target - r->y, a = r->a, j = r->jmax;
    /* settled: within one jerk step of the target and nearly at rest */
    if (__builtin_fabsf(e) <= j && __builtin_fabsf(a) <= j) {
        r->y = target;
        r->a = 0.0f;
        return target;
    }
    /* the distance a takes to come to rest at jerk j: a |a| / (2 j) plus
     * half a step per call (the discrete sum) */
    float stop = a * __builtin_fabsf(a);
    stop = stop * (0.5f / j);
    float hs = 0.5f * a;
    stop = stop + hs;
    float rest = e - stop;
    float want = rest > 0.0f ? r->amax : rest < 0.0f ? -r->amax : 0.0f;
    if (want > a)
        a = fmin_(a + j, want);
    else if (want < a)
        a = fmax_(a - j, want);
    r->a = a;
    r->y = r->y + a;
    return r->y;
}
