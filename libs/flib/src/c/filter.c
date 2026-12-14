/* flib vectors and filters (see flib.h). */
#include "flib_internal.h"

float dsp_dot_f32(const float *x, const float *y, int16_t n)
{
    float s = 0.0f;
    for (int16_t i = 0; i < n; i++)
        s = x[i] * y[i] + s;
    return s;
}

void dsp_fir_f32(dsp_fir_f32_t *f, const float *in, float *out, int16_t n)
{
    const float *h = f->h;
    float *z = f->z;
    int16_t m = f->taps - 1;
    for (int16_t k = 0; k < n; k++) {
        float x = in[k];
        float s = h[0] * x;
        for (int16_t j = 0; j < m; j++)
            s = h[j + 1] * z[j] + s;
        /* shift the history: z[0] becomes x */
        for (int16_t j = m - 1; j > 0; j--)
            z[j] = z[j - 1];
        if (m > 0)
            z[0] = x;
        out[k] = s;
    }
}

void dsp_biquad_f32(dsp_biquad_f32_t *s, const float *in, float *out, int16_t n)
{
    for (int16_t k = 0; k < n; k++) {
        float x = in[k];
        const float *c = s->coef;
        float *z = s->state;
        for (int16_t j = 0; j < s->sections; j++, c += 5, z += 2) {
            float y = c[0] * x + z[0];
            z[0] = c[1] * x + z[1];
            z[0] = z[0] - c[3] * y;
            z[1] = c[2] * x;
            z[1] = z[1] - c[4] * y;
            x = y;
        }
        out[k] = x;
    }
}

float dsp_lpf1_f32(float *y, float k, float x)
{
    float d = x - *y;
    *y = k * d + *y;
    return *y;
}

float dsp_pid_f32(dsp_pid_f32_t *p, float e)
{
    float i = p->ki * e + p->i;
    i = clamp_(i, p->lo, p->hi);
    p->i = i;
    float dd = e - p->e1;
    p->e1 = e;
    float d = p->c * p->d;
    d = p->kd * dd + d;
    p->d = d;
    float u = p->kp * e + i;
    u = u + d;
    return clamp_(u, p->lo, p->hi);
}

float dsp_goertzel_f32(const float *x, int16_t n, float coef)
{
    float s1 = 0.0f, s2 = 0.0f;
    for (int16_t i = 0; i < n; i++) {
        float s = coef * s1 + x[i];
        s = s - s2;
        s2 = s1;
        s1 = s;
    }
    float p = s1 * s1;
    p = s2 * s2 + p;
    float c = coef * s1;
    return p - c * s2;
}

float dsp_lms_f32(dsp_lms_f32_t *s, float x, float d)
{
    float *w = s->w, *z = s->z;
    int16_t n = s->taps;
    for (int16_t j = n - 1; j > 0; j--)
        z[j] = z[j - 1];
    z[0] = x;
    float y = 0.0f;
    for (int16_t j = 0; j < n; j++)
        y = w[j] * z[j] + y;
    float e = d - y;
    float g = s->mu * e;
    for (int16_t j = 0; j < n; j++)
        w[j] = g * z[j] + w[j];
    return e;
}
