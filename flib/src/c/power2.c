/* flib power conversion and grid, batch 8 (flib_power.h). Every operation
 * rounds once, in the order written. */
#include "flib_internal.h"

static float wrap_pi2_(float a)
{
    if (a > F32_PI)
        a = a - 2.0f * F32_PI;
    else if (a < -F32_PI)
        a = a + 2.0f * F32_PI;
    return a;
}

void pc_sogi_init_f32(pc_sogi_f32_t *s, float w, float k, float ts)
{
    float wt = w * ts;
    float x = 2.0f * k * wt;
    float y = wt * wt;
    float d = x + y;
    d = d + 4.0f;
    float t = 1.0f / d;
    s->b0 = x * t;
    float a = 4.0f - y;
    s->a1 = 2.0f * a * t;
    a = x - y;
    a = a - 4.0f;
    s->a2 = a * t;
    float ky = k * y;
    s->qb0 = ky * t;
    s->u1 = s->u2 = s->v1 = s->v2 = s->q1 = s->q2 = 0.0f;
}

void pc_sogi_f32(pc_sogi_f32_t *s, float u, float *v, float *q)
{
    float du = u - s->u2;
    float vv = s->b0 * du;
    vv = s->a1 * s->v1 + vv;
    vv = s->a2 * s->v2 + vv;
    float uu = u + s->u2;
    float u1x2 = 2.0f * s->u1;
    uu = uu + u1x2;
    float qq = s->qb0 * uu;
    qq = s->a1 * s->q1 + qq;
    qq = s->a2 * s->q2 + qq;
    s->u2 = s->u1;
    s->u1 = u;
    s->v2 = s->v1;
    s->v1 = vv;
    s->q2 = s->q1;
    s->q1 = qq;
    *v = vv;
    *q = qq;
}

void pc_spll1_init_f32(pc_spll1_f32_t *p, float w0, float ts, float kp, float ki)
{
    pc_sogi_init_f32(&p->sogi, w0, 1.41421356f, ts);
    p->pi.kp = kp;
    p->pi.ki = ki;
    p->pi.lo = -0.5f * w0;
    p->pi.hi = 0.5f * w0;
    p->pi.i = 0.0f;
    p->w0 = w0;
    p->ts = ts;
    p->th = p->w = p->vd = p->vq = 0.0f;
    p->w = w0;
}

/* the SOGI's coefficients for w (the states kept) */
static void sogi_tune_(pc_sogi_f32_t *s, float w, float k, float ts)
{
    float wt = w * ts;
    float x = 2.0f * k * wt;
    float y = wt * wt;
    float d = x + y;
    d = d + 4.0f;
    float t = 1.0f / d;
    s->b0 = x * t;
    float a = 4.0f - y;
    s->a1 = 2.0f * a * t;
    a = x - y;
    a = a - 4.0f;
    s->a2 = a * t;
    float ky = k * y;
    s->qb0 = ky * t;
}

float pc_spll1_f32(pc_spll1_f32_t *p, float v)
{
    float a, b;
    /* tuned to the estimated frequency (a fixed SOGI shifts the phase off
     * nominal: 0.03 rad at 51 Hz for 50) */
    sogi_tune_(&p->sogi, p->w, 1.41421356f, p->ts);
    pc_sogi_f32(&p->sogi, v, &a, &b);
    f32_sincos_t sc;
    dsp_sincos_f32(p->th, &sc);
    float t = b * sc.sin;
    p->vd = a * sc.cos + t;
    t = a * sc.sin;
    p->vq = b * sc.cos - t;
    float dw = mc_pi_f32(&p->pi, p->vq);
    p->w = p->w0 + dw;
    p->th = wrap_pi2_(p->w * p->ts + p->th);
    return p->th;
}

float pc_spll3_f32(pc_spll3_f32_t *p, const f32_3ph_t *v)
{
    f32_2ph_t ab;
    mc_clarke_f32(v, &ab);
    f32_sincos_t sc;
    dsp_sincos_f32(p->th, &sc);
    float t = ab.beta * sc.sin;
    p->vd = ab.alpha * sc.cos + t;
    t = ab.alpha * sc.sin;
    p->vq = ab.beta * sc.cos - t;
    float dw = mc_pi_f32(&p->pi, p->vq);
    p->w = p->w0 + dw;
    p->th = wrap_pi2_(p->w * p->ts + p->th);
    return p->th;
}

void pc_dsogi_init_f32(pc_dsogi_f32_t *d, float w, float k, float ts)
{
    pc_sogi_init_f32(&d->sa, w, k, ts);
    pc_sogi_init_f32(&d->sb, w, k, ts);
}

void pc_dsogi_f32(pc_dsogi_f32_t *d, const f32_2ph_t *v, f32_2ph_t *pos)
{
    float va, qa, vb, qb;
    pc_sogi_f32(&d->sa, v->alpha, &va, &qa);
    pc_sogi_f32(&d->sb, v->beta, &vb, &qb);
    /* q lags by 90 degrees: v+ = (v - j q v) / 2 per axis pair:
     * alpha = (va - qb) / 2, beta = (vb + qa) / 2 */
    float pa = va - qb, pb = vb + qa;
    pos->alpha = 0.5f * pa;
    pos->beta = 0.5f * pb;
}

void pc_spllnotch_init_f32(pc_spllnotch_f32_t *p, float w0, float ts, float kp, float ki)
{
    float c[5];
    float f = 2.0f * w0 * ts;
    f = f * (0.5f / F32_PI);
    dsp_biquad_design_f32(BQ_NOTCH, f, 0.5f, 0.0f, c);
    p->nb0 = c[0], p->nb1 = c[1], p->nb2 = c[2], p->na1 = c[3], p->na2 = c[4];
    p->x1 = p->x2 = p->y1 = p->y2 = 0.0f;
    p->pi.kp = kp;
    p->pi.ki = ki;
    p->pi.lo = -0.5f * w0;
    p->pi.hi = 0.5f * w0;
    p->pi.i = 0.0f;
    p->w0 = w0;
    p->ts = ts;
    p->th = 0.0f;
    p->w = w0;
}

float pc_spllnotch_f32(pc_spllnotch_f32_t *p, float v)
{
    f32_sincos_t sc;
    dsp_sincos_f32(p->th, &sc);
    /* -v sin(th) = V/2 (sin(thg - th) - sin(thg + th)): the second at 2 w */
    float e = -v * sc.sin;
    float y = p->nb0 * e;
    y = p->nb1 * p->x1 + y;
    y = p->nb2 * p->x2 + y;
    float t = p->na1 * p->y1;
    y = y - t;
    t = p->na2 * p->y2;
    y = y - t;
    p->x2 = p->x1;
    p->x1 = e;
    p->y2 = p->y1;
    p->y1 = y;
    float dw = mc_pi_f32(&p->pi, y);
    p->w = p->w0 + dw;
    p->th = wrap_pi2_(p->w * p->ts + p->th);
    return p->th;
}

void pc_pmeter_f32(const float *v, const float *i, int16_t n, pc_pmeter_f32_res_t *r)
{
    float sv = 0.0f, si = 0.0f, sp = 0.0f;
    for (int16_t k = 0; k < n; k++) {
        sv = v[k] * v[k] + sv;
        si = i[k] * i[k] + si;
        sp = v[k] * i[k] + sp;
    }
    float inv = 1.0f / (float)n;
    r->vrms = dsp_sqrt_f32(sv * inv);
    r->irms = dsp_sqrt_f32(si * inv);
    r->p = sp * inv;
    r->s = r->vrms * r->irms;
    float s2 = r->s * r->s;
    float p2 = r->p * r->p;
    r->q = dsp_sqrt_f32(fmax_(s2 - p2, 0.0f));
    r->pf = r->s > 0.0f ? r->p / r->s : 0.0f;
}

float pc_thd_f32(const float *x, int16_t n, int16_t k, int16_t h)
{
    f32_sincos_t sc;
    float fn = (float)n;
    float a = 2.0f * F32_PI * (float)k / fn;
    dsp_sincos_f32(a, &sc);
    float p1 = dsp_goertzel_f32(x, n, 2.0f * sc.cos);
    float ph = 0.0f;
    for (int16_t m = 2; m <= h; m++) {
        /* bin m k: angle 2 pi m k / n, folded into -pi .. pi */
        float b = 2.0f * F32_PI * (float)(m * k) / fn;
        int16_t turns = (int16_t)(b * (0.5f / F32_PI) + 0.5f);
        b = b - (float)turns * (2.0f * F32_PI);
        dsp_sincos_f32(b, &sc);
        ph = ph + dsp_goertzel_f32(x, n, 2.0f * sc.cos);
    }
    if (!(p1 > 0.0f))
        return 0.0f;
    return dsp_sqrt_f32(ph / p1);
}

void pc_droop_f32(pc_droop_f32_t *d, float p, float q, float *f, float *v)
{
    float e = p - d->p;
    d->p = d->k * e + d->p;
    e = q - d->q;
    d->q = d->k * e + d->q;
    float t = d->p - d->p0;
    *f = d->f0 - d->kp * t;
    t = d->q - d->q0;
    *v = d->v0 - d->kq * t;
}

float pc_vsg_f32(pc_vsg_f32_t *g, float pm, float pe)
{
    /* the deviation dw = w - w0 integrated (small: the absolute speed's
     * ulp would stall the small steps near steady state) */
    float a = pm - pe;
    float t = g->kd * g->dw;
    a = a - t;
    a = a / g->j;
    g->dw = g->ts * a + g->dw;
    g->w = g->w0 + g->dw;
    g->th = wrap_pi2_(g->ts * g->w + g->th);
    return g->w;
}

float pc_mpptic_f32(pc_mpptic_f32_t *m, float v, float i)
{
    float dv = v - m->vprev, di = i - m->iprev;
    float vref = m->vref;
    if (dv == 0.0f) {
        if (di > 0.0f)
            vref = vref + m->step;
        else if (di < 0.0f)
            vref = vref - m->step;
    } else {
        /* dP/dV = I + V dI/dV: right of the maximum when negative */
        float g = di / dv;
        float s = v * g + i;
        if (s > 0.0f)
            vref = vref + m->step;
        else if (s < 0.0f)
            vref = vref - m->step;
    }
    m->vref = clamp_(vref, m->vmin, m->vmax);
    m->vprev = v;
    m->iprev = i;
    return m->vref;
}

float pc_sfs_f32(float f, float f0, float cf0, float k, float cfmax)
{
    float d = f - f0;
    float cf = k * d + cf0;
    return clamp_(cf, -cfmax, cfmax);
}
