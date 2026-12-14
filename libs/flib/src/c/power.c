/* flib power conversion (see flib.h). */
#include "flib_internal.h"

float pc_2p2z_f32(pc_2p2z_f32_t *c, float e)
{
    float u = c->b0 * e;
    u = c->b1 * c->e1 + u;
    u = c->b2 * c->e2 + u;
    u = u - c->a1 * c->u1;
    u = u - c->a2 * c->u2;
    u = clamp_(u, c->lo, c->hi);
    c->e2 = c->e1;
    c->e1 = e;
    c->u2 = c->u1;
    c->u1 = u;
    return u;
}

float pc_3p3z_f32(pc_3p3z_f32_t *c, float e)
{
    float u = c->b0 * e;
    u = c->b1 * c->e1 + u;
    u = c->b2 * c->e2 + u;
    u = c->b3 * c->e3 + u;
    u = u - c->a1 * c->u1;
    u = u - c->a2 * c->u2;
    u = u - c->a3 * c->u3;
    u = clamp_(u, c->lo, c->hi);
    c->e3 = c->e2;
    c->e2 = c->e1;
    c->e1 = e;
    c->u3 = c->u2;
    c->u2 = c->u1;
    c->u1 = u;
    return u;
}

float pc_rms_f32(float *ms, float k, float x)
{
    float sq = x * x;
    float d = sq - *ms;
    *ms = k * d + *ms;
    return dsp_sqrt_f32(*ms);
}

float pc_pfc_iref_f32(float vpi, float vin, float vrms, float vmin)
{
    if (vrms < vmin)
        return 0.0f;
    float p = vpi * vin;
    float r2 = vrms * vrms;
    return p / r2;
}

float pc_mppt_po_f32(pc_mppt_f32_t *m, float v, float i)
{
    float p = v * i;
    float dp = p - m->pprev, dv = v - m->vprev;
    m->pprev = p;
    m->vprev = v;
    if (dp != 0.0f) {
        int16_t up = (dp > 0.0f) == (dv > 0.0f);
        m->vref = up ? m->vref + m->step : m->vref - m->step;
    }
    m->vref = clamp_(m->vref, m->vmin, m->vmax);
    return m->vref;
}

void pc_sfra_f32_start(pc_sfra_f32_t *f, float w, float amp, int16_t nskip, int16_t n)
{
    f32_sincos_t sc;
    dsp_sincos_f32(w, &sc);
    f->c = 1.0f;
    f->s = 0.0f;
    f->dc = sc.cos;
    f->ds = sc.sin;
    f->amp = amp;
    f->s1 = f->c1 = f->s2 = f->c2 = 0.0f;
    f->nskip = nskip;
    f->n = n;
    f->cnt = f->done = 0;
}

float pc_sfra_f32(pc_sfra_f32_t *f, float x1, float x2)
{
    if (f->done)
        return 0.0f;
    float c = f->c, s = f->s;
    float d = f->amp * s;
    if (f->cnt >= f->nskip) {
        f->s1 = x1 * s + f->s1;
        f->c1 = x1 * c + f->c1;
        f->s2 = x2 * s + f->s2;
        f->c2 = x2 * c + f->c2;
    }
    if (++f->cnt == f->nskip + f->n)
        f->done = 1;
    float sds = s * f->ds;
    float cn = c * f->dc - sds;
    float cds = c * f->ds;
    float sn = s * f->dc + cds;
    float cc = cn * cn;
    float r = sn * sn + cc;
    float hr = 0.5f * r;
    float g = 1.5f - hr;
    f->c = cn * g;
    f->s = sn * g;
    return d;
}

void pc_sfra_f32_get(const pc_sfra_f32_t *f, pc_sfra_f32_res_t *r)
{
    float m1 = dsp_sqrt_f32(f->s1 * f->s1 + f->c1 * f->c1);
    float m2 = dsp_sqrt_f32(f->s2 * f->s2 + f->c2 * f->c2);
    if (m1 == 0.0f) {
        r->gain = r->phase = 0.0f;
        return;
    }
    r->gain = m2 / m1;
    float ph = dsp_atan2_f32(f->c2, f->s2) - dsp_atan2_f32(f->c1, f->s1);
    if (ph > F32_PI)
        ph = ph - 2.0f * F32_PI;
    else if (ph < -F32_PI)
        ph = ph + 2.0f * F32_PI;
    r->phase = ph;
}

float pc_avp_f32(pc_avp_f32_t *a, float io)
{
    a->il = a->k * (io - a->il) + a->il;
    float dr = a->rll * a->il;
    float t = clamp_(a->vnom - dr, a->vmin, a->vmax);
    float d = clamp_(t - a->v, -a->slew, a->slew);
    a->v = a->v + d;
    return a->v;
}
