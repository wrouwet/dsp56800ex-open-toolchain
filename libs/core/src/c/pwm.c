/* dsp_dither, dsp_npbal, dsp_minpulse, dsp_hcc (see dsp.h). */
#include "dsp_internal.h"

static frac16 sat16(int32_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

int16_t dsp_dither(dsp_dither_t *d, frac16 duty)
{
    int32_t t = (int32_t)d->tri + d->step;
    if (t > 32767) {
        t = 65534 - t;
        d->step = (frac16)-d->step;
    } else if (t < -32767) {
        t = -65534 - t;
        d->step = (frac16)-d->step;
    }
    d->tri = (frac16)t;
    uint16_t l = d->lfsr;
    l = (uint16_t)((l >> 1) ^ (l & 1 ? 0xB400u : 0));
    d->lfsr = l;
    int64_t s = (int64_t)d->tri * d->tspan + (int64_t)(int16_t)l * d->rspan;
    d->period = sat16(d->pnom + (int32_t)((s + 0x4000) >> 15));
    d->cmp = (int16_t)(dsp_mul(duty, d->period) >> 15);
    return d->period;
}

frac16 dsp_npbal(const dsp_npbal_t *c, dsp_3ph_t *d, const dsp_3ph_t *i, frac16 dv)
{
    int32_t s = (int32_t)(d->a < 0 ? -i->a : i->a) + (d->b < 0 ? -i->b : i->b) + (d->c < 0 ? -i->c : i->c);
    int32_t v0 = 0;
    if (s > c->smin || s < -c->smin) {
        int32_t p = sat16((int32_t)((((int64_t)c->kp * dv) << (c->sh + 1)) >> 16));
        if (p < -32767)
            p = -32767;
        v0 = s > 0 ? p : -p;
    }
    frac16 mx = d->a, mn = d->a;
    if (d->b > mx) mx = d->b;
    if (d->b < mn) mn = d->b;
    if (d->c > mx) mx = d->c;
    if (d->c < mn) mn = d->c;
    if (v0 > (int32_t)c->dmax - mx)
        v0 = (int32_t)c->dmax - mx;
    if (v0 < -(int32_t)c->dmax - mn)
        v0 = -(int32_t)c->dmax - mn;
    d->a = (frac16)(d->a + v0), d->b = (frac16)(d->b + v0), d->c = (frac16)(d->c + v0);
    return (frac16)v0;
}

int16_t dsp_minpulse(dsp_minp_t *m, dsp_3ph_t *duty)
{
    frac16 *p = &duty->a;
    int32_t dmin = m->dmin, h = dmin >> 1;
    int16_t n = 0;
    for (int k = 0; k < 3; k++) {
        int32_t x = (int32_t)p[k] + m->e[k];
        int32_t o = x < h ? 0 : x < dmin ? dmin : x > 32767 - h ? 32767 : x > 32767 - dmin ? 32767 - dmin : x;
        m->e[k] = (frac16)(x - o);
        p[k] = (frac16)o;
        n += o != x;
    }
    return n;
}

int16_t dsp_hcc(dsp_hcc_t *c, frac16 iref, frac16 i)
{
    int32_t e = (int32_t)iref - i;
    e = e > 32767 ? 32767 : e < -32768 ? -32768 : e;
    if (!c->s) {
        if (e > c->hb) {
            c->s = 1;
            c->cnt = c->cnt < 32767 ? c->cnt + 1 : 32767;
        }
    } else if (e < -(int32_t)c->hb)
        c->s = 0;
    int16_t n = c->n + 1;
    if (n >= c->nwin) {
        int32_t d = (int32_t)c->cnt - c->ntgt;
        d = d > 32767 ? 32767 : d < -32768 ? -32768 : d;
        int64_t h = ((int64_t)c->hb << 16) + 2 * (int64_t)c->k * d, hi = (int64_t)c->hmax << 16, lo = (int64_t)c->hmin << 16;
        h = h > hi ? hi : h;
        h = h < lo ? lo : h;
        c->hb = (frac16)(h >> 16);
        c->cnt = 0;
        n = 0;
    }
    c->n = n;
    return c->s;
}
