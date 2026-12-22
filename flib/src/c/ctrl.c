/* flib controllers (flib_ctrl.h). Every operation rounds once, in the
 * order written. */
#include "flib_internal.h"

float ctl_pis_f32(ctl_pis_f32_t *c, float r, float y)
{
    float e = r - y;
    float s = e + c->i;
    float v = c->kp * s;
    float u = clamp_(v, c->lo, c->hi);
    /* integrate unless the output is saturated in the error's direction */
    if (!((v > c->hi && e > 0.0f) || (v < c->lo && e < 0.0f)))
        c->i = c->ki * e + c->i;
    return u;
}

float ctl_pibc_f32(ctl_pibc_f32_t *c, float r, float y)
{
    float e = r - y;
    float v = c->kp * e + c->i;
    float u = clamp_(v, c->lo, c->hi);
    float i = c->ki * e + c->i;
    float w = u - v;
    c->i = c->kb * w + i;
    return u;
}

float ctl_pi2_f32(ctl_pi2_f32_t *c, float r, float y)
{
    float e = r - y;
    float i1 = c->ki * e + c->i1;
    float i2 = c->ki * i1 + c->i2;
    float v = c->kp * e + i2;
    float u = clamp_(v, c->lo, c->hi);
    if (u == v) {                   /* not saturated: keep the integrators' steps */
        c->i1 = i1;
        c->i2 = i2;
    }
    return u;
}

float ctl_pid2_f32(ctl_pid2_f32_t *c, float r, float y)
{
    float e = r - y;
    float ep = c->b * r - y;
    float ed = c->c * r - y;
    float i = c->ki * e + c->i;
    i = clamp_(i, c->lo, c->hi);
    c->i = i;
    float de = ed - c->ed1;
    c->ed1 = ed;
    /* d = a d + (1 - a) kd de */
    float g = 1.0f - c->a;
    g = g * c->kd;
    float d = c->a * c->d;
    d = g * de + d;
    c->d = d;
    float u = c->kp * ep + i;
    u = u + d;
    return clamp_(u, c->lo, c->hi);
}

float ctl_fal_f32(float e, float alpha, float delta)
{
    float a = __builtin_fabsf(e);
    if (a > delta) {
        float p = dsp_pow_f32(a, alpha);
        return e < 0.0f ? -p : p;
    }
    float k = dsp_pow_f32(delta, alpha - 1.0f);
    return e * k;
}

float ctl_nlpid_f32(ctl_nlpid_f32_t *c, float r, float y)
{
    float e = r - y;
    float de = e - c->e1;
    c->e1 = e;
    float fi = ctl_fal_f32(e, c->ai, c->delta);
    float i = c->ki * fi + c->i;
    i = clamp_(i, c->lo, c->hi);
    c->i = i;
    float fp = ctl_fal_f32(e, c->ap, c->delta);
    float fd = ctl_fal_f32(de, c->ad, c->delta);
    float u = c->kp * fp + i;
    u = c->kd * fd + u;
    return clamp_(u, c->lo, c->hi);
}

float ctl_df11_f32(ctl_df11_f32_t *c, float e)
{
    float u = c->b0 * e;
    u = c->b1 * c->e1 + u;
    float t = c->a1 * c->u1;
    u = u - t;
    c->e1 = e;
    c->u1 = u;
    return u;
}

void ctl_leadlag_f32(ctl_df11_f32_t *c, float t1, float t2, float ts)
{
    /* s = (2 / ts) (z - 1) / (z + 1): (k t1 + 1 + (1 - k t1) z^-1) /
     * (k t2 + 1 + (1 - k t2) z^-1), k = 2 / ts */
    float k = 2.0f / ts;
    float n0 = k * t1 + 1.0f, n1 = 1.0f - k * t1;
    float d0 = k * t2 + 1.0f, d1 = 1.0f - k * t2;
    float inv = 1.0f / d0;
    c->b0 = n0 * inv;
    c->b1 = n1 * inv;
    c->a1 = d1 * inv;
    c->e1 = c->u1 = 0.0f;
}

void ctl_pr_init_f32(ctl_pr_f32_t *c, float kp, float kr, float w0, float wc, float ts)
{
    float k = w0 / dsp_tan_f32(0.5f * w0 * ts);      /* pre-warped at w0 */
    float k2 = k * k, w2 = w0 * w0, wk = 2.0f * wc * k;
    float a0 = k2 + wk;
    a0 = a0 + w2;
    float inv = 1.0f / a0;
    float b0 = wk * inv;
    c->kp = kp;
    c->b0 = kr * b0;
    c->b2 = -c->b0;
    float t = w2 - k2;
    c->a1 = 2.0f * t * inv;
    t = k2 - wk;
    t = t + w2;
    c->a2 = t * inv;
    c->e1 = c->e2 = c->r1 = c->r2 = 0.0f;
}

float ctl_pr_f32(ctl_pr_f32_t *c, float e)
{
    float r = c->b0 * e;
    r = c->b2 * c->e2 + r;
    float t = c->a1 * c->r1;
    r = r - t;
    t = c->a2 * c->r2;
    r = r - t;
    c->e2 = c->e1;
    c->e1 = e;
    c->r2 = c->r1;
    c->r1 = r;
    return c->kp * e + r;
}

float ctl_betaip_f32(ctl_betaip_f32_t *c, float r, float y)
{
    float e = r - y;
    float i = c->ki * e + c->i;
    i = clamp_(i, c->lo, c->hi);
    c->i = i;
    float ep = c->beta * r - y;
    float u = c->kp * ep + i;
    return clamp_(u, c->lo, c->hi);
}

float ctl_pilp_f32(ctl_pilp_f32_t *c, float e)
{
    float i = c->ki * e + c->i;
    i = clamp_(i, c->lo, c->hi);
    c->i = i;
    float u = c->kp * e + i;
    u = clamp_(u, c->lo, c->hi);
    float d = u - c->y;
    c->y = c->k * d + c->y;
    return c->y;
}

void ctl_adrc_init_f32(ctl_adrc_f32_t *c, float b0, float wc, float wo, float ts, float lo, float hi)
{
    c->b0 = b0;
    c->kp = wc * wc;
    c->kd = 2.0f * wc;
    c->l1 = 3.0f * wo;
    float w2 = wo * wo;
    c->l2 = 3.0f * w2;
    c->l3 = w2 * wo;
    c->ts = ts;
    c->lo = lo;
    c->hi = hi;
    c->z1 = c->z2 = c->z3 = c->u = 0.0f;
}

float ctl_adrc_f32(ctl_adrc_f32_t *c, float r, float y)
{
    /* the observer, one Euler step with the last output */
    float e = y - c->z1;
    float d1 = c->l1 * e + c->z2;
    float d2 = c->l2 * e + c->z3;
    d2 = c->b0 * c->u + d2;
    float d3 = c->l3 * e;
    c->z1 = c->ts * d1 + c->z1;
    c->z2 = c->ts * d2 + c->z2;
    c->z3 = c->ts * d3 + c->z3;
    /* the control law */
    float ep = r - c->z1;
    float u0 = c->kp * ep;
    float t = c->kd * c->z2;
    u0 = u0 - t;
    u0 = u0 - c->z3;
    float u = u0 / c->b0;
    u = clamp_(u, c->lo, c->hi);
    c->u = u;
    return u;
}

float ctl_refgen_f32(ctl_refgen_f32_t *g)
{
    float p = g->phase, w;
    switch (g->type) {
    case REF_SINE: {
        /* sin(2 pi p) = -sin(2 pi (p - 1/2)), the angle in -pi .. pi */
        f32_sincos_t sc;
        float a = p - 0.5f;
        a = a * (2.0f * F32_PI);
        dsp_sincos_f32(a, &sc);
        w = -sc.sin;
        break;
    }
    case REF_SQUARE:
        w = p < 0.5f ? 1.0f : -1.0f;
        break;
    case REF_SAW:
        w = 2.0f * p - 1.0f;
        break;
    case REF_TRIANGLE: {
        float t = 4.0f * p;
        w = p < 0.5f ? t - 1.0f : 3.0f - t;
        break;
    }
    default:        /* REF_PULSE */
        w = p < g->duty ? 1.0f : 0.0f;
        break;
    }
    p = p + g->f;
    if (p >= 1.0f)
        p = p - 1.0f;
    g->phase = p;
    return g->amp * w + g->offset;
}

float ctl_ss_f32(ctl_ss_f32_t *s, float u)
{
    int16_t n = s->n;
    float y = s->d * u, xn[4];
    for (int16_t i = 0; i < n; i++)
        y = s->c[i] * s->x[i] + y;
    for (int16_t i = 0; i < n; i++) {
        float v = s->b[i] * u;
        for (int16_t j = 0; j < n; j++)
            v = s->a[i * n + j] * s->x[j] + v;
        xn[i] = v;
    }
    for (int16_t i = 0; i < n; i++)
        s->x[i] = xn[i];
    return y;
}
