/* pc_vienna, pc_leddim, pc_hrduty, pc_triac, pc_coil (see pclib.h). */
#include "dsp_internal.h"
#include "pclib.h"

static frac16 sat16(int32_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

static frac16 vienna_one(frac16 v, frac16 vz, frac16 i)
{
    frac16 u = sat16((int32_t)v + vz);
    if ((u >= 0) != (i >= 0))
        return 32767;
    int32_t d = 32767 - (u < 0 ? -(int32_t)u : u);
    return d < 0 ? 0 : (frac16)d;
}

frac16 pc_vienna(const dsp_3ph_t *v, const dsp_3ph_t *i, frac16 v0, dsp_3ph_t *d)
{
    frac16 mx = v->a, mn = v->a;
    mx = v->b > mx ? v->b : mx, mn = v->b < mn ? v->b : mn;
    mx = v->c > mx ? v->c : mx, mn = v->c < mn ? v->c : mn;
    frac16 vz = sat16((int32_t)v0 - (((int32_t)mx + mn) >> 1));
    d->a = vienna_one(v->a, vz, i->a);
    d->b = vienna_one(v->b, vz, i->b);
    d->c = vienna_one(v->c, vz, i->c);
    int64_t s = (int64_t)dsp_mul(d->a, i->a) + dsp_mul(d->b, i->b) + dsp_mul(d->c, i->c);
    s >>= 15;
    return s > 32767 ? 32767 : s < -32768 ? -32768 : (frac16)s;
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

frac16 pc_leddim(const pc_leddim_t *c, frac16 b, frac16 *duty)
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

int16_t pc_hrduty(pc_hrduty_t *c, frac16 duty)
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

int16_t pc_triac(pc_triac_t *t, frac16 v)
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

frac16 pc_coil(pc_coil_t *c, int16_t cmd, frac16 vsup)
{
    if (!cmd) {
        c->st = 0;
        c->cnt = 0;
        return 0;
    }
    if (vsup < c->vdip) {                       /* a dip: pull in again */
        c->st = 1;
        c->cnt = 0;
        return dsp_div(c->vpull, vsup);
    }
    if (c->st == 2)
        return dsp_div(c->vhold, vsup);
    c->st = 1;
    if (c->cnt < 32767)
        c->cnt++;
    if (c->cnt >= c->tpull)
        c->st = 2;
    return dsp_div(c->vpull, vsup);
}
