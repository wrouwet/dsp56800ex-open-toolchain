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
