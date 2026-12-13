/* mc_cog, mc_mff, mc_posctl, mc_egear, mc_blash, mc_lmc (see mclib.h). */
#include "dsp_internal.h"
#include "mclib.h"

static frac16 sat16a(int32_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

frac16 mc_cog(const mc_cog_t *c, uint16_t theta, frac16 e)
{
    int16_t n = c->n;
    uint16_t i = n ? theta >> (16 - n) : 0, i1 = (uint16_t)((i + 1u) & ((1u << n) - 1u));
    uint16_t f = (uint16_t)(theta << n);
    int32_t t = c->tab[i] + ((2 * (int32_t)c->g * e) >> 16);
    c->tab[i] = t > 32767 ? 32767 : t < -32768 ? -32768 : (frac16)t;
    int32_t t0 = c->tab[i], t1 = c->tab[i1];
    return (frac16)(t0 + (((int64_t)(t1 - t0) * f) >> 16));
}

frac16 mc_mff(mc_mff_t *f, frac16 w)
{
    int32_t z = dsp_mul(f->kz, w) >> f->shz;
    z = z > 32767 ? 32767 : z < -32767 ? -32767 : z;
    frac16 dw = sat16a((int32_t)w - f->wprev);
    f->wprev = w;
    int32_t t = (dsp_mul(f->kj, dw) >> f->shj) + (dsp_mul(f->kb, w) >> 15) + (((int32_t)f->tc * z) >> 15);
    return sat16a(t);
}

frac16 mc_posctl(mc_posctl_t *c, const frac32 *p, frac16 vff)
{
    if (c->fault)
        return 0;
    int32_t e = (int32_t)((uint32_t)p[0] - (uint32_t)p[1]);
    if ((e < 0 ? -(int64_t)e : e) > c->emax) {
        c->fault = 1;
        return 0;
    }
    int32_t x = e >> c->esh;
    int32_t e16 = x > 32767 ? 32767 : x < -32768 ? -32768 : x;
    if ((e16 < 0 ? (e16 == -32768 ? 32767 : -e16) : e16) <= c->db)
        e16 = 0;
    int64_t v = 2 * (int64_t)c->kp * e16;
    v = v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : v;
    for (int16_t k = 0; k < c->sh; k++) {
        v *= 2;
        v = v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : v;
    }
    int32_t w = vff + (int32_t)(v >> 16);
    return (frac16)(w > c->wmax ? c->wmax : w < -c->wmax ? -c->wmax : w);
}

int16_t mc_egear(mc_egear_t *c, uint16_t m)
{
    int16_t dm = (int16_t)(uint16_t)(m - c->last);
    c->last = m;
    int32_t t = (int32_t)dm * c->num + c->rem;
    uint32_t a = t < 0 ? 0UL - (uint32_t)t : (uint32_t)t;
    uint32_t q = a / (uint16_t)c->den, r = a % (uint16_t)c->den;
    if (t < 0) {
        if (r) {                                /* floor below a negative t */
            q++;
            r = (uint16_t)c->den - r;
        }
        q = 0UL - q;
    }
    c->rem = (int16_t)r;
    c->pos = (int32_t)((uint32_t)c->pos + q);
    return (int16_t)c->pos;
}

frac16 mc_blash(mc_blash_t *c, frac16 v)
{
    if (v > c->vdb)
        c->dir = 1;
    else if (v < -(int32_t)c->vdb)
        c->dir = -1;
    int32_t tgt = c->dir > 0 ? c->b : c->dir < 0 ? -(int32_t)c->b : 0, d = tgt - c->off, o;
    d = d > c->rate ? c->rate : d;
    d = d < -(int32_t)c->rate ? -(int32_t)c->rate : d;
    o = c->off + d;
    c->off = o > 32767 ? 32767 : o < -32768 ? -32768 : (frac16)o;
    return c->off;
}

frac16 mc_lmc(mc_lmc_t *c, frac16 p, frac16 tq)
{
    int32_t dt = (int32_t)tq - c->tq0;
    if ((dt < 0 ? -dt : dt) > c->tqthr) {
        c->tq0 = tq;
        c->flux = c->fmax;
        c->cnt = 0;
        c->pacc = 0;
        c->have = 0;
        c->dir = -1;
        return c->flux;
    }
    if (c->cnt >= c->nskip)
        c->pacc = (int32_t)((uint32_t)c->pacc + (uint32_t)(int32_t)p);
    if (++c->cnt >= c->nwin) {
        if (c->have && c->pacc > c->pprev)
            c->dir = -c->dir;
        c->pprev = c->pacc;
        c->have = 1;
        int32_t f = (int32_t)c->flux + (c->dir > 0 ? c->step : -(int32_t)c->step);
        f = f > c->fmax ? c->fmax : f;
        f = f < c->fmin ? c->fmin : f;
        c->flux = (frac16)f;
        c->pacc = 0;
        c->cnt = 0;
    }
    return c->flux;
}
