/* flib motor control (see flib.h). */
#include "flib_internal.h"

#define INV_SQRT3  0.577350269f
#define SQRT3_2    0.866025404f
#define TWO_PI     6.28318531f

void mc_clarke_f32(const f32_3ph_t *in, f32_2ph_t *out)
{
    float t = in->b + in->b;
    t = in->a + t;
    out->alpha = in->a;
    out->beta = t * INV_SQRT3;
}

void mc_park_f32(const f32_2ph_t *in, const f32_sincos_t *sc, f32_dq_t *out)
{
    float d = in->alpha * sc->cos;
    d = in->beta * sc->sin + d;
    float q = in->beta * sc->cos;
    q = q - in->alpha * sc->sin;
    out->d = d;
    out->q = q;
}

void mc_park_inv_f32(const f32_dq_t *in, const f32_sincos_t *sc, f32_2ph_t *out)
{
    float a = in->d * sc->cos;
    a = a - in->q * sc->sin;
    float b = in->d * sc->sin;
    b = in->q * sc->cos + b;
    out->alpha = a;
    out->beta = b;
}

void mc_svm_f32(const f32_2ph_t *v, f32_3ph_t *duty)
{
    float va = v->alpha;
    float h = -0.5f * va;
    float s = SQRT3_2 * v->beta;
    float vb = h + s, vc = h - s;
    float mx = fmax_(fmax_(va, vb), vc);
    float mn = fmin_(fmin_(va, vb), vc);
    float off = mx + mn;
    off = 0.5f - off * 0.5f;
    duty->a = clamp_(va + off, 0.0f, 1.0f);
    duty->b = clamp_(vb + off, 0.0f, 1.0f);
    duty->c = clamp_(vc + off, 0.0f, 1.0f);
}

float mc_pi_f32(mc_pi_f32_t *c, float e)
{
    float i = c->ki * e + c->i;
    i = clamp_(i, c->lo, c->hi);
    c->i = i;
    float u = c->kp * e + i;
    return clamp_(u, c->lo, c->hi);
}

float mc_ramp_f32(mc_ramp_f32_t *r, float target)
{
    float y = r->y;
    if (target > y) {
        y = y + r->up;
        if (y > target)
            y = target;
    } else if (target < y) {
        y = y - r->down;
        if (y < target)
            y = target;
    }
    r->y = y;
    return y;
}

void mc_pll_f32(mc_pll_f32_t *p, const f32_2ph_t *v)
{
    f32_sincos_t sc;
    dsp_sincos_f32(p->theta, &sc);
    float err = v->beta * sc.cos;
    err = err - v->alpha * sc.sin;
    float w = mc_pi_f32(&p->pi, err);
    p->w = w;
    float th = p->theta + w;
    if (th > F32_PI)
        th = th - TWO_PI;
    else if (th < -F32_PI)
        th = th + TWO_PI;
    p->theta = th;
}

void mc_foc_f32(mc_foc_f32_t *f, const f32_3ph_t *iabc, float theta, f32_3ph_t *duty)
{
    f32_2ph_t iab, vab;
    f32_sincos_t sc;
    mc_clarke_f32(iabc, &iab);
    dsp_sincos_f32(theta, &sc);
    mc_park_f32(&iab, &sc, &f->i);
    f->v.d = mc_pi_f32(&f->d, f->id_ref - f->i.d);
    f->v.q = mc_pi_f32(&f->q, f->iq_ref - f->i.q);
    /* circle limit, q priority: |v| <= 1/sqrt 3 */
    float lim2 = 1.0f / 3.0f;
    float d2 = f->v.d * f->v.d;
    float q2max = lim2 - d2;
    float q2 = f->v.q * f->v.q;
    if (q2 > q2max) {
        float qm = dsp_sqrt_f32(q2max);
        f->v.q = f->v.q < 0.0f ? -qm : qm;
    }
    mc_park_inv_f32(&f->v, &sc, &vab);
    mc_svm_f32(&vab, duty);
}

float mc_bemf_f32(mc_bemf_f32_t *o)
{
    o->e.d = mc_pi_f32(&o->pid, o->iest.d - o->i.d);
    o->e.q = mc_pi_f32(&o->piq, o->iest.q - o->i.q);
    float d = o->ki * o->iest.d;
    d = o->ku * (o->u.d - o->e.d) + d;
    d = o->w * o->iest.q + d;
    float q = o->ki * o->iest.q;
    q = o->ku * (o->u.q - o->e.q) + q;
    q = q - o->w * o->iest.d;
    o->iest.d = d;
    o->iest.q = q;
    return dsp_atan2_f32(-o->e.d, o->e.q);
}

float mc_mtpa_f32(float k, float iq)
{
    float t = k * k;
    t = iq * iq + t;
    return k - dsp_sqrt_f32(t);
}

float mc_fw_f32(mc_fw_f32_t *f, const f32_dq_t *u)
{
    float m = u->d * u->d;
    m = u->q * u->q + m;
    m = dsp_sqrt_f32(m);
    return mc_pi_f32(&f->pi, f->ulim - m);
}

static float smo_axis(float *iest, float *z, float *e, const mc_smo_f32_t *o, float v, float i)
{
    float d = *iest - i;
    float r = d / o->phi;
    r = clamp_(r, -1.0f, 1.0f);
    float zz = o->k * r;
    float n = o->kv * (v - zz);
    float m = o->kr * *iest;
    *iest = *iest + n;
    *iest = *iest - m;
    *z = zz;
    *e = o->kf * (zz - *e) + *e;
    return *e;
}

float mc_smo_f32(mc_smo_f32_t *o, const f32_2ph_t *v, const f32_2ph_t *i)
{
    float ea = smo_axis(&o->iest.alpha, &o->z.alpha, &o->e.alpha, o, v->alpha, i->alpha);
    float eb = smo_axis(&o->iest.beta, &o->z.beta, &o->e.beta, o, v->beta, i->beta);
    return dsp_atan2_f32(-ea, eb);
}

float mc_fid_f32(mc_fid_f32_t *f, float w, float t)
{
    int16_t s = 0;
    float p;
    if (w > f->wmin) {
        p = f->kb * w + f->tc;
        s = 1;
    } else if (w < -f->wmin) {
        p = f->kb * w - f->tc;
        s = -1;
    } else
        p = f->kb * w;
    float e = t - p;
    f->e = e;
    if (s) {
        float de = f->mc * e;
        f->tc = s > 0 ? f->tc + de : f->tc - de;
        float g = f->mk * e;
        f->kb = g * w + f->kb;
    }
    return e;
}

float mc_therm_f32(mc_therm_f32_t *t, const f32_dq_t *i, float w)
{
    float tw = t->tw, tf = t->tf;
    float isq = i->q * i->q + i->d * i->d;
    float g = t->kcu * isq;
    float p = (t->kfe * w) * w + ((g * t->alpha) * tw + g);
    float kc = t->kv * __builtin_fabsf(w) + t->kfa;
    float d = tw - tf;
    float nw = t->kw * p + tw;
    t->tw = nw - t->kwf * d;
    float nf = t->kfw * d + tf;
    t->tf = nf - kc * (tf - t->ta);
    if (t->tw >= t->tlim)
        t->trip = 1;
    else if (t->tw < t->thys)
        t->trip = 0;
    return t->tw;
}
