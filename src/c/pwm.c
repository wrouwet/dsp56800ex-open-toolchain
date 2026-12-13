/* Three-shunt current reconstruction, current offset calibration,
 * dead-time compensation, three-level neutral-point balancing, minimum
 * pulse elimination, single-shunt sensing, PWM frequency dithering,
 * Vienna rectifier modulation, PWM speed-command input, hybrid LED dimming,
 * sigma-delta duty dithering, triac phase-angle control, adaptive-band
 * hysteresis current control, coil economiser (see mclib.h). */
#include "mc_internal.h"

static frac16 neg_sum(frac16 x, frac16 y)
{
    int32_t v = -((int32_t)x + y);
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

void mc_cur3sh(const mc_3ph_t *meas, const mc_3ph_t *duty, mc_3ph_t *out)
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
    int64_t lin = ((int64_t)mc_mul(c->kz, i) << c->zsh) >> 15;
    int32_t comp = (int32_t)(lin > c->vdt ? c->vdt : lin < -c->vdt ? -c->vdt : lin);
    int32_t v = d + comp;
    return v < 0 ? 0 : v > 32767 ? 32767 : (frac16)v;
}

void mc_deadtime(const mc_dtc_t *c, const mc_3ph_t *i, mc_3ph_t *duty)
{
    duty->a = dtc_one(c, i->a, duty->a);
    duty->b = dtc_one(c, i->b, duty->b);
    duty->c = dtc_one(c, i->c, duty->c);
}

static frac16 sat16(int32_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

int16_t mc_ofs(mc_ofs_t *o, const mc_3ph_t *raw, mc_3ph_t *out)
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

void mc_1sh_pwm(const mc_3ph_t *duty, frac16 tmin, frac16 toff, mc_1sh_t *o)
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

void mc_1sh_cur(const mc_1sh_t *o, frac16 s1, frac16 s2, mc_3ph_t *i)
{
    frac16 *p = &i->a;
    p[o->imax] = s1;
    p[o->imin] = sat16(-(int32_t)s2);
    p[3 - o->imax - o->imin] = sat16((int32_t)s2 - s1);
}

int16_t mc_dither(mc_dither_t *d, frac16 duty)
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
    d->cmp = (int16_t)(mc_mul(duty, d->period) >> 15);
    return d->period;
}

frac16 mc_npbal(const mc_npbal_t *c, mc_3ph_t *d, const mc_3ph_t *i, frac16 dv)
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

int16_t mc_minpulse(mc_minp_t *m, mc_3ph_t *duty)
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

static frac16 vienna_one(frac16 v, frac16 vz, frac16 i)
{
    frac16 u = sat16((int32_t)v + vz);
    if ((u >= 0) != (i >= 0))
        return 32767;
    int32_t d = 32767 - (u < 0 ? -(int32_t)u : u);
    return d < 0 ? 0 : (frac16)d;
}

frac16 mc_vienna(const mc_3ph_t *v, const mc_3ph_t *i, frac16 v0, mc_3ph_t *d)
{
    frac16 mx = v->a, mn = v->a;
    mx = v->b > mx ? v->b : mx, mn = v->b < mn ? v->b : mn;
    mx = v->c > mx ? v->c : mx, mn = v->c < mn ? v->c : mn;
    frac16 vz = sat16((int32_t)v0 - (((int32_t)mx + mn) >> 1));
    d->a = vienna_one(v->a, vz, i->a);
    d->b = vienna_one(v->b, vz, i->b);
    d->c = vienna_one(v->c, vz, i->c);
    int64_t s = (int64_t)mc_mul(d->a, i->a) + mc_mul(d->b, i->b) + mc_mul(d->c, i->c);
    s >>= 15;
    return s > 32767 ? 32767 : s < -32768 ? -32768 : (frac16)s;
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
    int64_t v = ((int64_t)mc_mul(c->k, (frac16)e) << c->sh >> 15) + c->smin;
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

static frac16 led_gain(frac16 k, frac16 y, int16_t sh)
{
    int64_t v = 2 * (int64_t)k * y;
    v = v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : v;
    for (int16_t n = 0; n < sh; n++) {
        v *= 2;
        v = v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : v;
    }
    return (frac16)(v >> 16);
}

frac16 mc_leddim(const mc_leddim_t *c, frac16 b, frac16 *duty)
{
    if (b < 0)
        b = 0;
    frac16 y = c->g ? (frac16)(((int32_t)b * b) >> 15) : b;
    if (y >= c->bt) {
        *duty = 32767;
        return y;
    }
    frac16 d = led_gain(c->kd, y, c->sd);
    if (d >= c->dmin) {
        *duty = d;
        return c->bt;
    }
    *duty = c->dmin;
    return led_gain(c->ki, y, c->si);
}

int16_t mc_hrduty(mc_hrduty_t *c, frac16 duty)
{
    if (duty < 0)
        duty = 0;
    int32_t y = (int32_t)c->per * duty + c->e1;
    if (c->ord)
        y += (int32_t)c->e1 - c->e2;
    int32_t n = y >> 15;
    if (n > c->cmax || n < c->cmin) {
        c->e1 = c->e2 = 0;
        return n > c->cmax ? c->cmax : c->cmin;
    }
    c->e2 = c->e1;
    c->e1 = (int16_t)(y & 0x7fff);
    return (int16_t)n;
}

int16_t mc_triac(mc_triac_t *t, frac16 v)
{
    int16_t cnt = t->cnt < 32767 ? t->cnt + 1 : 32767;
    if (t->sgn ? v < -(int32_t)t->vh : v > t->vh) {
        t->sgn = !t->sgn;
        t->thalf = cnt;
        cnt = 0;
        int32_t d = (int32_t)t->cref - t->c, c;
        d = d > t->step ? t->step : d;
        d = d < -(int32_t)t->step ? -(int32_t)t->step : d;
        c = t->c + d;
        t->c = c > 32767 ? 32767 : c < -32768 ? -32768 : (frac16)c;
        int64_t a = 2 * (int64_t)t->thalf * (32767 - (int32_t)t->c);
        a = a > 2147483647 ? 2147483647 : a < -2147483647 - 1 ? -2147483647 - 1 : a;
        t->tfire = (int16_t)(a >> 16);
    }
    t->cnt = cnt;
    int32_t e = (int32_t)t->tfire + t->tg;
    t->g = cnt >= t->tfire && cnt < e && t->thalf > e;
    return t->g;
}

int16_t mc_hcc(mc_hcc_t *c, frac16 iref, frac16 i)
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

frac16 mc_coil(mc_coil_t *c, int16_t cmd, frac16 vsup)
{
    if (!cmd) {
        c->st = 0;
        c->cnt = 0;
        return 0;
    }
    if (vsup < c->vdip) {                       /* a dip: pull in again */
        c->st = 1;
        c->cnt = 0;
        return mc_div(c->vpull, vsup);
    }
    if (c->st == 2)
        return mc_div(c->vhold, vsup);
    c->st = 1;
    if (c->cnt < 32767)
        c->cnt++;
    if (c->cnt >= c->tpull)
        c->st = 2;
    return mc_div(c->vpull, vsup);
}
