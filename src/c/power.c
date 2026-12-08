/* Power measurement (see mclib.h). */
#include "mc_internal.h"

static frac32 avg(frac32 acc, int32_t x, int16_t sh)
{
    int64_t d = (int64_t)x - acc;               /* up to 2^31: 33 bits */
    return (frac32)(acc + (d >> sh));
}

void mc_pmeas(mc_pmeas_t *m, frac16 v, frac16 i)
{
    m->vv = avg(m->vv, mc_mul(v, v), m->sh);    /* Q30 */
    m->ii = avg(m->ii, mc_mul(i, i), m->sh);
    m->vi = avg(m->vi, mc_mul(v, i), m->sh);
}

static frac16 rms(frac32 ms)
{
    int64_t x = (int64_t)ms * 2;                /* Q30 -> Q31, saturated */
    return mc_sqrt(x > 2147483647 ? 2147483647 : (frac32)x);
}

void mc_pmeas_get(const mc_pmeas_t *m, mc_power_t *out)
{
    out->vrms = rms(m->vv);
    out->irms = rms(m->ii);
    out->p = mc_q30_to_q15(m->vi);
}

static frac16 droop_one(frac32 *acc, frac16 x, int16_t sh, frac16 x0, frac16 k)
{
    int64_t d = (int64_t)x * 65536 - *acc;
    *acc += (frac32)(d >> sh);
    frac16 m = (frac16)(*acc >> 16);
    return mc_q30_to_q15(x0 * 32768L - mc_mul(k, m));
}

void mc_droop(mc_droop_t *d, frac16 p, frac16 q)
{
    d->f = droop_one(&d->pf, p, d->sh, d->f0, d->kp);
    d->v = droop_one(&d->qf, q, d->sh, d->v0, d->kq);
}

frac16 mc_cccv(mc_cccv_t *c, frac16 ev, frac16 ei)
{
    frac16 uv = mc_pi(&c->piv, ev), ui = mc_pi(&c->pii, ei);
    if (uv < ui) {
        c->pii.integ = (frac32)uv * 65536;
        return uv;
    }
    c->piv.integ = (frac32)ui * 65536;
    return ui;
}

int16_t mc_i2t(mc_i2t_t *p, frac16 i)
{
    frac16 i2 = mc_q30_to_q15(mc_mul(i, i));
    frac16 th = (frac16)(p->t >> 16);
    p->t += 2 * (int32_t)p->k * (frac16)(i2 - th);     /* stays in 0 .. 2^31 - 1 */
    th = (frac16)(p->t >> 16);
    if (th >= p->lim)
        p->trip = 1;
    else if (th < p->hys)
        p->trip = 0;
    return p->trip;
}
