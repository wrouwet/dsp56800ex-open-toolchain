/* mc_revup, mc_amerge, mc_speed, mc_vhz, mc_jid, mc_zvd, mc_vfcomp, mc_keb
 * (see mclib.h). */
#include "dsp_internal.h"
#include "mclib.h"

frac16 mc_revup(mc_revup_t *r)
{
    int64_t w = r->w, W = (int64_t)r->wtarget * 65536;
    if (w < W) {
        w += r->acc;
        if (w > W)
            w = W;
    } else {
        w -= r->acc;
        if (w < W)
            w = W;
    }
    r->w = (frac32)w;
    r->theta = (frac32)((uint32_t)r->theta + (uint32_t)r->w);             /* wraps */
    return (frac16)(r->theta >> 16);
}

frac16 mc_amerge(frac16 a, frac16 b, frac16 lam)
{
    frac16 d = (frac16)(uint16_t)((uint16_t)b - (uint16_t)a);               /* wraps */
    return (frac16)(uint16_t)((uint16_t)a + (uint16_t)(((int32_t)lam * d) >> 15));
}

frac16 mc_speed(mc_speed_t *s, frac16 theta)
{
    frac16 d = (frac16)(uint16_t)((uint16_t)theta - (uint16_t)s->prev);   /* wraps */
    s->prev = theta;
    int64_t e = (int64_t)d * 65536 - s->acc;
    s->acc += (frac32)(e >> s->sh);
    int64_t v = ((int64_t)s->acc << s->gsh) >> 16;
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

frac16 mc_vhz(mc_vhz_t *c, frac16 f)
{
    c->theta = (frac16)(c->theta + (dsp_mul(c->kth, f) >> 15));
    frac16 af = f >= 0 ? f : f == -32768 ? 32767 : (frac16)-f;
    if (af <= c->flo)
        return c->vmin;
    if (af >= c->fhi)
        return c->vmax;
    int64_t v = ((int64_t)dsp_mul(c->slope, (frac16)(af - c->flo)) << c->sh >> 15) + c->vmin;
    return v > c->vmax ? c->vmax : (frac16)v;
}

static int32_t jid_sat32(int64_t v)
{
    return v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : (int32_t)v;
}

frac16 mc_jid(mc_jid_t *j, frac16 w)
{
    int16_t wt = (int16_t)(2 * j->k - j->n + 1);
    uint32_t p = (uint32_t)((int32_t)wt * w);
    if (j->ph)
        j->s1 = (int32_t)((uint32_t)j->s1 + p);
    else
        j->s0 = (int32_t)((uint32_t)j->s0 + p);
    int16_t k = (int16_t)(j->k + 1);
    if (k < j->n) {
        j->k = k;
    } else {
        j->k = 0;
        if (j->ph) {
            int32_t d = jid_sat32((int64_t)j->s0 - j->s1);
            for (int16_t i = 0; i < j->sh; i++)
                d = jid_sat32(2 * (int64_t)d);
            j->da = (frac16)(d >> 16);
            j->jest = j->da > 0 ? dsp_div(j->tq, j->da) : 32767;
            j->s0 = j->s1 = 0;
            j->cnt = (int16_t)(j->cnt + 1);
            j->ph = 0;
        } else {
            j->ph = 1;
        }
    }
    int32_t te = (int32_t)j->tb + (j->ph ? -(int32_t)j->tq : j->tq);
    j->te = te > 32767 ? 32767 : te < -32768 ? -32768 : (frac16)te;
    return j->te;
}

frac16 mc_zvd(mc_zvd_t *c, frac16 *buf, frac16 x)
{
    int16_t n2 = 2 * c->d, i1 = c->idx + c->d;
    if (i1 >= n2)
        i1 -= n2;
    frac16 x2 = buf[c->idx], x1 = buf[i1];
    buf[c->idx] = x;
    c->idx = c->idx + 1 >= n2 ? 0 : c->idx + 1;
    int64_t s = 2 * ((int64_t)dsp_mul(c->a0, x) + dsp_mul(c->a1, x1) + dsp_mul(c->a2, x2)) >> 16;
    return (frac16)(s > 32767 ? 32767 : s < -32768 ? -32768 : s);
}

frac16 mc_vfcomp(mc_vfcomp_t *c, frac16 fref, frac16 iact, frac16 imag)
{
    int64_t d = ((int64_t)iact << 16) - c->ilf;
    c->ilf = (frac32)(c->ilf + (d >> c->sh));
    frac16 ia = (frac16)(c->ilf >> 16);
    int32_t e = (int32_t)imag - c->ilim;
    e = e > 32767 ? 32767 : e < -32768 ? -32768 : e;
    int64_t r = (int64_t)c->fred + 2 * (int64_t)c->ki * e;
    c->fred = (frac32)(r > 2147483647 ? 2147483647 : r < 0 ? 0 : r);
    int64_t f = ((int64_t)fref << 16) + 2 * (int64_t)c->ks * ia - c->fred;
    f = f > 2147483647 ? 2147483647 : f < 0 ? 0 : f;
    int64_t v = 2 * (int64_t)c->kir * ia;
    v = v > 2147483647 ? 2147483647 : v;
    c->dv = (frac16)(v >> 16);
    return (frac16)(f >> 16);
}

static int64_t keb_clamp(int64_t v)              /* 0 .. 2^31 - 1 */
{
    return v > 2147483647 ? 2147483647 : v < 0 ? 0 : v;
}

frac16 mc_keb(mc_keb_t *c, frac16 wref, frac16 vdc)
{
    if (!c->act) {
        if (vdc >= c->von) {
            c->w = wref;
            return wref;
        }
        c->act = 1;
        c->integ = 0;
        c->w = wref;
    } else if (vdc > c->voff) {
        c->act = 0;
        c->w = wref;
        return wref;
    }
    int32_t e = (int32_t)c->vset - vdc;
    e = e > 32767 ? 32767 : e < -32768 ? -32768 : e;
    c->integ = (frac32)keb_clamp((int64_t)c->integ + 2 * (int64_t)c->ki * e);
    int32_t dw = (int32_t)(keb_clamp((int64_t)c->integ + 2 * (int64_t)c->kp * e) >> 16);
    int32_t w = (int32_t)c->w - dw;
    c->w = (frac16)(w < 0 ? 0 : w);
    return c->w;
}
