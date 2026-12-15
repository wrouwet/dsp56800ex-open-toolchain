/* mc_i2t, mc_brake, mc_therm (see mclib.h). */
#include "dsp_internal.h"
#include "mclib.h"

int16_t mc_i2t(mc_i2t_t *p, frac16 i)
{
    frac16 i2 = dsp_q30_to_q15(dsp_mul(i, i));
    frac16 th = (frac16)(p->t >> 16);
    p->t += 2 * (int32_t)p->k * (frac16)(i2 - th);     /* stays in 0 .. 2^31 - 1 */
    th = (frac16)(p->t >> 16);
    if (th >= p->lim)
        p->trip = 1;
    else if (th < p->hys)
        p->trip = 0;
    return p->trip;
}

frac16 mc_brake(mc_brake_t *b, frac16 vdc)
{
    frac16 hh = (frac16)(b->heat >> 16);
    if (b->hot && hh < b->thcool)
        b->hot = 0;
    else if (!b->hot && hh >= b->thmax)
        b->hot = 1;
    if (vdc > b->von)
        b->on = 1;
    else if (vdc < b->voff)
        b->on = 0;
    frac16 d = 0;
    if (b->on && !b->hot) {
        int32_t dd = (int32_t)vdc - b->voff;
        dd = dd > 32767 ? 32767 : dd < -32768 ? -32768 : dd;
        int64_t v = 2 * (int64_t)b->kp * dd;
        for (int16_t k = 0; k < b->sh; k++) {
            v *= 2;
            v = v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : v;
        }
        int32_t x = (int32_t)(v >> 16);
        d = (frac16)(x < 0 ? 0 : x > b->dmax ? b->dmax : x);
    }
    b->d = d;
    frac16 p = dsp_q30_to_q15(dsp_mul(d, dsp_q30_to_q15(dsp_mul(vdc, vdc))));
    b->heat = (frac32)((uint32_t)b->heat + (uint32_t)(2 * (int64_t)b->kth * (frac16)(p - hh)));
    return d;
}

static frac16 th_sat16(int64_t v)
{
    return (frac16)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
}

static frac32 th_sat32(int64_t v)
{
    return (frac32)(v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : v);
}

frac16 mc_therm(mc_therm_t *t, frac16 id, frac16 iq, frac16 w)
{
    frac16 dw = (frac16)(t->rw >> 16), df = (frac16)(t->rf >> 16);
    frac16 tt = th_sat16((int32_t)t->ta + dw);
    frac16 isq = th_sat16((2 * (int64_t)id * id + 2 * (int64_t)iq * iq) >> 16);
    frac16 g = th_sat16((2 * (int64_t)t->kcu * isq) >> 16);
    frac16 h = th_sat16((2 * (int64_t)g * t->alpha) >> 16);
    frac16 pcu = th_sat16((2 * (int64_t)h * tt + (int64_t)g * 65536) >> 16);
    frac16 w2 = th_sat16((2 * (int64_t)w * w) >> 16);
    frac16 pfe = th_sat16((2 * (int64_t)t->kfe * w2) >> 16);
    frac16 p = th_sat16((int32_t)pcu + pfe);
    frac16 aw = th_sat16(w < 0 ? -(int32_t)w : w);
    frac16 kc = th_sat16((2 * (int64_t)t->kv * aw + (int64_t)t->kfa * 65536) >> 16);
    frac16 d = th_sat16((int32_t)dw - df);
    t->rw = th_sat32((int64_t)t->rw + 2 * (int64_t)t->kw * p - 2 * (int64_t)t->kwf * d);
    t->rf = th_sat32((int64_t)t->rf + 2 * (int64_t)t->kfw * d - 2 * (int64_t)kc * df);
    t->tw = th_sat16((int32_t)t->ta + (t->rw >> 16));
    t->tf = th_sat16((int32_t)t->ta + (t->rf >> 16));
    if (t->tw >= t->tlim)
        t->trip = 1;
    else if (t->tw < t->thys)
        t->trip = 0;
    return t->tw;
}
