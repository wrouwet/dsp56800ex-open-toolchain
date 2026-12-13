/* mc_cur3sh, mc_deadtime, mc_ofs, mc_1sh_pwm, mc_1sh_cur, mc_pwmin (see
 * mclib.h). */
#include "dsp_internal.h"
#include "mclib.h"

static frac16 neg_sum(frac16 x, frac16 y)
{
    int32_t v = -((int32_t)x + y);
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

void mc_cur3sh(const dsp_3ph_t *meas, const dsp_3ph_t *duty, dsp_3ph_t *out)
{
    *out = *meas;
    if (duty->b > duty->a) {
        if (duty->c > duty->b)
            out->c = neg_sum(meas->a, meas->b);
        else
            out->b = neg_sum(meas->a, meas->c);
    } else {
        if (duty->c > duty->a)
            out->c = neg_sum(meas->a, meas->b);
        else
            out->a = neg_sum(meas->b, meas->c);
    }
}

static frac16 dtc_one(const mc_dtc_t *c, frac16 i, frac16 d)
{
    int64_t lin = ((int64_t)dsp_mul(c->kz, i) << c->zsh) >> 15;
    int32_t comp = (int32_t)(lin > c->vdt ? c->vdt : lin < -c->vdt ? -c->vdt : lin);
    int32_t v = d + comp;
    return v < 0 ? 0 : v > 32767 ? 32767 : (frac16)v;
}

void mc_deadtime(const mc_dtc_t *c, const dsp_3ph_t *i, dsp_3ph_t *duty)
{
    duty->a = dtc_one(c, i->a, duty->a);
    duty->b = dtc_one(c, i->b, duty->b);
    duty->c = dtc_one(c, i->c, duty->c);
}

static frac16 sat16(int32_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

int16_t mc_ofs(mc_ofs_t *o, const dsp_3ph_t *raw, dsp_3ph_t *out)
{
    frac16 r[3] = {raw->a, raw->b, raw->c}, y[3];
    if (o->st == 0) {
        for (int16_t k = 0; k < 3; k++)
            o->sum[k] += r[k];
        if (++o->cnt >= (int16_t)(1 << o->sh)) {
            o->st = 1;
            for (int16_t k = 0; k < 3; k++) {
                frac16 off = (frac16)((o->sum[k] + ((int32_t)1 << o->sh >> 1)) >> o->sh);
                o->off[k] = off;
                if (off > o->omax || off < -o->omax)
                    o->st = 2;
            }
        }
    }
    for (int16_t k = 0; k < 3; k++)
        y[k] = o->st ? sat16((int32_t)r[k] - o->off[k]) : 0;
    out->a = y[0];
    out->b = y[1];
    out->c = y[2];
    return o->st;
}

void mc_1sh_pwm(const dsp_3ph_t *duty, frac16 tmin, frac16 toff, mc_1sh_t *o)
{
    const frac16 *d = &duty->a;
    int16_t hi = 0, lo = 2;
    for (int16_t k = 0; k < 3; k++) {
        o->rise[k] = (frac16)-d[k];
        o->fall[k] = d[k];
    }
    if (d[1] > d[hi]) hi = 1;
    if (d[2] > d[hi]) hi = 2;
    if (d[1] < d[lo]) lo = 1;
    if (d[0] < d[lo]) lo = 0;
    int16_t mid = 3 - hi - lo;
    int32_t sh = (int32_t)tmin - (d[hi] - d[mid]);
    if (sh > 0) {
        o->rise[hi] = sat16(-(int32_t)d[hi] - sh);
        o->fall[hi] = (frac16)(o->rise[hi] + 2 * d[hi]);
    }
    int32_t sl = (int32_t)tmin - (d[mid] - d[lo]);
    if (sl > 0) {
        o->fall[lo] = sat16((int32_t)d[lo] + sl);
        o->rise[lo] = (frac16)(o->fall[lo] - 2 * d[lo]);
    }
    o->t1 = sat16(-(int32_t)d[mid] - toff);
    o->t2 = sat16((int32_t)o->rise[lo] - toff);
    o->imax = hi;
    o->imin = lo;
    int32_t w1 = (o->rise[mid] < o->fall[hi] ? o->rise[mid] : o->fall[hi]) - o->rise[hi];
    int32_t e2 = o->rise[lo] < o->fall[mid] ? o->rise[lo] : o->fall[mid];
    if (o->fall[hi] < e2)
        e2 = o->fall[hi];
    o->ok = w1 >= tmin && e2 - o->rise[mid] >= tmin;
}

void mc_1sh_cur(const mc_1sh_t *o, frac16 s1, frac16 s2, dsp_3ph_t *i)
{
    frac16 *p = &i->a;
    p[o->imax] = s1;
    p[o->imin] = sat16(-(int32_t)s2);
    p[3 - o->imax - o->imin] = sat16((int32_t)s2 - s1);
}

frac16 mc_pwmin(mc_pwmin_t *c, int16_t hi, int16_t per)
{
    if (per < c->pmin || per > c->pmax || hi < 0) {
        if (c->miss < c->nmiss)
            c->miss++;
        if (c->miss >= c->nmiss) {
            c->on = 0;
            return c->sloss;
        }
    } else {
        c->miss = 0;
        c->d = hi >= per ? 32767 : (frac16)(((int32_t)hi << 15) / per);
    }
    c->on = c->d >= (c->on ? c->doff : c->don);
    if (!c->on)
        return 0;
    int32_t e = (int32_t)c->d - c->doff;
    if (e > 32767)
        e = 32767;
    int64_t v = ((int64_t)dsp_mul(c->k, (frac16)e) << c->sh >> 15) + c->smin;
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}
