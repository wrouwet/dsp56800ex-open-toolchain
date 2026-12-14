/* mc_hall, mc_enc, mc_sinenc, mc_bldc, mc_srm, mc_ustep (see mclib.h). */
#include "dsp_internal.h"
#include "mclib.h"

frac16 mc_hall(mc_hall_t *h, int16_t code)
{
    if (h->cnt < 32767)
        h->cnt++;
    if (code != h->prev) {
        frac16 d = (frac16)(uint16_t)((uint16_t)h->tab[code] - (uint16_t)h->tab[h->prev]);
        h->base = (frac16)(uint16_t)((uint16_t)h->tab[h->prev] + (uint16_t)(d >> 1));
        frac16 q = (frac16)(10923 / h->cnt);
        h->w = d < 0 ? (frac16)-q : q;
        h->cnt = 0;
        h->prev = code;
    } else if (h->cnt > h->maxcnt) {
        h->w = 0;
    }
    int32_t ext = (int32_t)h->w * h->cnt;
    ext = ext > 10923 ? 10923 : ext < -10923 ? -10923 : ext;
    h->theta = (frac16)(uint16_t)((uint16_t)h->base + (uint16_t)ext);
    return h->theta;
}

frac16 mc_enc(mc_enc_t *e, uint16_t cnt)
{
    int16_t d = (int16_t)(uint16_t)(cnt - e->prev);
    e->prev = cnt;
    int32_t p = (int32_t)e->pos + d;
    if (p < 0)
        p += e->cpr;
    else if (p >= e->cpr)
        p -= e->cpr;
    e->pos = (int16_t)p;
    e->w = (frac16)(uint16_t)(((int64_t)d * e->kth) >> 16);
    return (frac16)(uint16_t)(((uint32_t)p * e->kth) >> 16);
}

static frac16 sat16(int32_t x)
{
    return x > 32767 ? 32767 : x < -32768 ? -32768 : (frac16)x;
}

int16_t mc_sinenc(mc_sinenc_t *e, frac16 s, frac16 c, uint16_t cnt)
{
    frac16 ds = sat16((int32_t)s - e->sofs), dc = sat16((int32_t)c - e->cofs);
    frac16 ss = sat16(((int32_t)ds * e->sgain) >> 14);
    frac16 cc = sat16(((int32_t)dc * e->cgain) >> 14);
    uint32_t a2 = ((uint32_t)((int32_t)ss * ss) + (uint32_t)((int32_t)cc * cc)) >> 15;
    e->amp2 = a2 > 32767 ? 32767 : (frac16)a2;
    frac16 phi = dsp_atan2(ss, cc);
    e->phi = phi;
    int16_t d = (int16_t)(((uint16_t)phi >> 14) - cnt) & 3;
    if (d >= 2)
        d -= 4;
    e->cnt = (uint16_t)(cnt + d);
    return e->amp2 < e->amin2;
}

/* floating phase of each step (0 a, 1 b, 2 c); its BEMF rises in even steps */
const int16_t mc_bldc_float[6] = {0, 2, 1, 0, 2, 1};

int16_t mc_bldc(mc_bldc_t *b, const dsp_3ph_t *v, frac16 vn)
{
    if (b->since < 32767)
        b->since++;
    if (b->cnt < 32767)
        b->cnt++;
    if (!b->zc) {
        if (b->cnt > b->blank) {
            int16_t f = mc_bldc_float[b->step];
            int32_t e = (int32_t)(f == 0 ? v->a : f == 1 ? v->b : v->c) - vn;
            if ((b->step & 1) ? e <= 0 : e >= 0) {
                b->t60 = b->since;
                b->since = 0;
                b->zc = 1;
            }
        }
        if (!b->zc) {
            if (b->cnt < b->tmax)
                return 0;
            goto comm;                  /* no crossing: forced commutation */
        }
    }
    if (b->since < (b->t60 >> 1))
        return 0;
comm:
    b->step = b->step == 5 ? 0 : (int16_t)(b->step + 1);
    b->cnt = 0;
    b->zc = 0;
    return 1;
}

int16_t mc_srm(mc_srm_t *c, const dsp_3ph_t *i, frac16 theta, frac16 iref)
{
    static const uint16_t sh3[3] = {0, 21845, 43690};
    const frac16 ik[3] = {i->a, i->b, i->c};
    uint16_t w = (uint16_t)((uint16_t)c->off - (uint16_t)c->on);
    int16_t g = 0;
    for (int16_t k = 0; k < 3; k++) {
        uint16_t d = (uint16_t)((uint16_t)theta - sh3[k] - (uint16_t)c->on);
        int16_t on = (c->g >> k) & 1;
        if (d >= w)
            on = 0;
        else if (ik[k] < (int32_t)iref - c->h)
            on = 1;
        else if (ik[k] > (int32_t)iref + c->h)
            on = 0;
        g |= on << k;
    }
    c->g = g;
    return g;
}

frac16 mc_ustep(mc_ustep_t *c, int16_t steps)
{
    if (steps == 0) {
        if (c->idle < 32767)
            c->idle++;
    } else {
        c->idle = 0;
        c->pos = (uint16_t)(c->pos + ((uint32_t)(uint16_t)steps << (14 - c->msh)));
    }
    c->i = c->idle >= c->nidle ? c->ihold : c->irun;
    dsp_sincos((frac16)(uint16_t)(c->pos + 8192u), &c->sc);
    c->ib = (frac16)(dsp_mul(c->i, c->sc.sin) >> 15);
    return (frac16)(dsp_mul(c->i, c->sc.cos) >> 15);
}
