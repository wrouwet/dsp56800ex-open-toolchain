/* Grid PLL, DSOGI sequence calculation, SOGI-FLL, zero-crossing frequency meter, grid
 * protection, slip-mode frequency shift, virtual synchronous generator,
 * angle tracking observer, sin/cos signal calibration, the grid-code
 * response curve, the alpha-beta-gamma tracking filter and the grid
 * synchronizing check (see mclib.h). */
#include "mc_internal.h"

frac16 mc_spll3(mc_spll3_t *s, frac16 alpha, frac16 beta)
{
    mc_2ph_t ab = {alpha, beta};
    mc_dq_t dq;
    mc_sincos(s->theta, &s->sc);
    mc_park(&ab, &s->sc, &dq);
    int32_t w = (int32_t)s->wff + mc_pi(&s->pi, dq.q);
    s->w = w > 32767 ? 32767 : w < -32768 ? -32768 : (frac16)w;
    s->theta = (frac16)(uint16_t)((uint16_t)s->theta + (uint16_t)s->w);     /* wraps */
    return s->theta;
}

static frac16 sat16(int64_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

static frac32 sat32(int64_t v)
{
    return v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : (frac32)v;
}

frac16 mc_spll1(mc_spll1_t *s, frac16 v)
{
    frac16 wt = sat16(((int32_t)s->w * 25736) >> 13);
    frac16 ah = (frac16)(s->al >> 16), bh = (frac16)(s->be >> 16);
    frac16 d = sat16((int32_t)v - ah);
    frac16 err = sat16(((4 * (int64_t)s->k * d) >> 16) - bh);
    s->al = sat32((int64_t)s->al + 2 * (int64_t)wt * err);
    ah = (frac16)(s->al >> 16);
    int64_t be0 = s->be;
    s->be = sat32(be0 + 2 * (int64_t)wt * ah);
    bh = (frac16)((be0 + s->be) >> 17);         /* half a sample back */
    s->theta = (frac16)(uint16_t)((uint16_t)s->theta + (uint16_t)s->w);     /* wraps */
    mc_sincos(s->theta, &s->sc);
    frac16 q = mc_q30_to_q15(mc_mul(bh, s->sc.cos) - mc_mul(ah, s->sc.sin));
    s->w = sat16((int32_t)s->wff + mc_pi(&s->pi, q));
    return s->theta;
}

/* One SOGI step, as in mc_spll1: f in phase, q 90 degrees behind. */
static void sogi(frac32 *al, frac32 *be, frac16 v, frac16 k, frac16 wt, frac16 *f, frac16 *q)
{
    frac16 ah = (frac16)(*al >> 16), bh = (frac16)(*be >> 16);
    frac16 d = sat16((int32_t)v - ah);
    frac16 err = sat16(((4 * (int64_t)k * d) >> 16) - bh);
    *al = sat32((int64_t)*al + 2 * (int64_t)wt * err);
    ah = (frac16)(*al >> 16);
    int64_t be0 = *be;
    *be = sat32(be0 + 2 * (int64_t)wt * ah);
    *f = ah;
    *q = (frac16)((be0 + *be) >> 17);
}

void mc_dsogi(mc_dsogi_t *d, frac16 alpha, frac16 beta)
{
    frac16 wt = sat16(((int32_t)d->w * 25736) >> 13);
    sogi(&d->al_a, &d->be_a, alpha, d->k, wt, &d->f.alpha, &d->q.alpha);
    sogi(&d->al_b, &d->be_b, beta, d->k, wt, &d->f.beta, &d->q.beta);
    d->pos.alpha = (frac16)(((int32_t)d->f.alpha - d->q.beta) >> 1);
    d->pos.beta = (frac16)(((int32_t)d->q.alpha + d->f.beta) >> 1);
    d->neg.alpha = (frac16)(((int32_t)d->f.alpha + d->q.beta) >> 1);
    d->neg.beta = (frac16)(((int32_t)d->f.beta - d->q.alpha) >> 1);
}

frac16 mc_fll(mc_fll_t *s, frac16 v)
{
    frac16 wt = sat16(((int32_t)s->w * 25736) >> 13);
    frac16 d = sat16((int32_t)v - (frac16)(s->al >> 16));
    sogi(&s->al, &s->be, v, s->k, wt, &s->f, &s->q);
    frac16 e = mc_q30_to_q15(mc_mul(d, s->q));
    int64_t a = ((int64_t)s->f * s->f + (int64_t)s->q * s->q) >> 15;
    frac16 a2 = a > 32767 ? 32767 : (frac16)a;
    if (a2 < s->amin)
        a2 = s->amin;
    s->wi = sat32((int64_t)s->wi - ((2 * (int64_t)s->g * mc_div(e, a2)) >> s->sh));
    int32_t w = (int32_t)s->wff + (frac16)(s->wi >> 16);
    w = w > s->wmax ? s->wmax : w;
    w = w < s->wmin ? s->wmin : w;
    s->w = (frac16)w;
    return s->w;
}

/* One channel of mc_sccal: envelopes, offset o and amplitude a. */
static void sc_env(frac32 *mx, frac32 *mn, frac16 x, frac16 dec, frac16 *o, frac16 *a)
{
    frac32 xx = (frac32)x * 65536L;
    *mx = sat32((int64_t)*mx - dec);
    if (xx > *mx)
        *mx = xx;
    *mn = sat32((int64_t)*mn + dec);
    if (xx < *mn)
        *mn = xx;
    frac16 hi = (frac16)(*mx >> 16), lo = (frac16)(*mn >> 16);
    *o = (frac16)(((int32_t)hi + lo) >> 1);
    *a = (frac16)(((int32_t)hi - lo) >> 1);
}

frac16 mc_sccal(mc_sccal_t *e, frac16 s, frac16 c)
{
    sc_env(&e->mxs, &e->mns, s, e->dec, &e->os, &e->as);
    sc_env(&e->mxc, &e->mnc, c, e->dec, &e->oc, &e->ac);
    frac16 ds = sat16((int32_t)s - e->os), dc = sat16((int32_t)c - e->oc);
    e->theta = mc_atan2((frac16)(((int32_t)ds * e->ac) >> 15), (frac16)(((int32_t)dc * e->as) >> 15));
    return e->theta;
}

frac16 mc_ato(mc_ato_t *o, frac16 sin_m, frac16 cos_m)
{
    mc_sincos(o->theta, &o->sc);
    frac16 e = mc_q30_to_q15(mc_mul(sin_m, o->sc.cos) - mc_mul(cos_m, o->sc.sin));
    o->w = mc_pi(&o->pi, e);
    frac16 step = (frac16)(mc_mul(o->w, o->kth) >> 15);      /* wraps for -1 * -1 */
    o->theta = (frac16)(uint16_t)((uint16_t)o->theta + (uint16_t)step);
    return o->theta;
}

static frac16 zcd_q(uint32_t k, int16_t p)
{
    if (p < 2 || k >= (uint32_t)p << 15)
        return 32767;
    return (frac16)(k / (uint16_t)p);
}

int16_t mc_zcd(mc_zcd_t *z, frac16 x)
{
    int16_t fire = 0;
    frac16 xp = z->xp;
    z->xp = x;
    z->c = z->c > 32767 - 16 ? 32767 : (int16_t)(z->c + 16);
    if (!z->armed) {
        if (x < -(int32_t)z->hyst)
            z->armed = 1;
    } else if (x >= 0) {
        /* crossing fr / 16 of a sample after the previous one */
        int32_t num = -(int32_t)xp, den = (int32_t)x - xp;
        if (den > 32767) {
            num >>= 1;
            den >>= 1;
        }
        int16_t fr = den < 2 ? 16 : (int16_t)(num * 16 / den);
        if (z->c != 32767) {
            z->period = (int16_t)(z->c - 16 + fr);
            frac16 f = zcd_q(z->k, z->period);
            int32_t r = (int32_t)f - z->f;
            z->rocof = r > 32767 ? 32767 : r < -32768 ? -32768 : (frac16)r;
            z->f = f;
        }
        z->c = (int16_t)(16 - fr);
        z->armed = 0;
        fire = 1;
    }
    if (z->c == 32767)
        z->f = z->rocof = 0;
    return fire;
}

int16_t mc_gprot(mc_gprot_t *p, frac16 v, frac16 f)
{
    for (int16_t k = 0; k < 8; k++) {
        mc_glim_t *l = &p->l[k];
        frac16 x = k < 4 ? v : f;
        int16_t out = (k & 2) ? x < l->thr : x > l->thr;
        if (out) {
            if (l->cnt < 32767)
                l->cnt++;
            if (l->cnt >= l->time)
                p->trip |= (int16_t)(1 << k);
        } else {
            l->cnt = 0;
        }
    }
    return p->trip;
}

frac16 mc_sms(mc_sms_t *s, frac16 theta, frac16 f)
{
    int32_t e = (int32_t)f - s->fg;
    e = e > 32767 ? 32767 : e < -32768 ? -32768 : e;
    int64_t v = 2 * (int64_t)s->kf * e;
    for (int16_t k = 0; k < s->sh; k++) {
        v *= 2;
        v = v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : v;
    }
    int32_t x = (int32_t)(v >> 16);
    s->x = (frac16)(x > 16384 ? 16384 : x < -16384 ? -16384 : x);
    s->dth = (frac16)(mc_mul(s->thm, mc_sin_q15(s->x)) >> 15);
    return (frac16)(theta + s->dth);
}

frac16 mc_vsg(mc_vsg_t *g, frac16 p, frac16 q)
{
    int32_t dq = (int32_t)g->qref - q;
    dq = dq > 32767 ? 32767 : dq < -32768 ? -32768 : dq;
    g->e = (frac16)(sat32(((int64_t)g->e0 << 16) + 2 * (int64_t)g->kq * dq) >> 16);
    int32_t a = (int32_t)g->pref - p;
    a = a > 32767 ? 32767 : a < -32768 ? -32768 : a;
    frac16 dwh = (frac16)(g->dw32 >> 16);
    frac16 t = (frac16)(sat32(((int64_t)a << 16) - 2 * (int64_t)g->kd * dwh) >> 16);
    g->dw32 = sat32((int64_t)g->dw32 + 2 * (int64_t)g->kj * t);
    g->th32 = (frac32)((uint32_t)g->th32 + ((uint32_t)(uint16_t)g->wg << 16)
                       + (uint32_t)(g->dw32 >> g->sh));                 /* wraps */
    return (frac16)(g->th32 >> 16);
}

frac16 mc_gcurve(mc_gcurve_t *g, frac16 x)
{
    frac16 q;
    if (x <= g->x[0]) {
        q = g->y[0];
    } else if (x >= g->x[3]) {
        q = g->y[3];
    } else {
        int16_t k = x < g->x[1] ? 0 : x < g->x[2] ? 1 : 2;
        frac16 f = mc_div(sat16((int32_t)x - g->x[k]), sat16((int32_t)g->x[k + 1] - g->x[k]));
        frac16 dy = sat16((int32_t)g->y[k + 1] - g->y[k]);
        q = sat16((int32_t)g->y[k] + (mc_mul(dy, f) >> 15));
    }
    g->acc += (frac32)((((int64_t)q << 16) - g->acc) >> g->sh);
    return (frac16)(g->acc >> 16);
}

frac16 mc_abg(mc_abg_t *f, frac16 m)
{
    uint32_t th = (uint32_t)f->th + (uint32_t)f->w + (uint32_t)(f->a >> 1);
    uint32_t w = (uint32_t)f->w + (uint32_t)f->a;
    int16_t e = (int16_t)(uint16_t)((uint16_t)m - (uint16_t)(th >> 16));
    th += (uint32_t)(2 * ((int32_t)f->ka * e));
    f->a = (frac32)((uint32_t)f->a + (uint32_t)((2 * ((int32_t)f->kg * e)) >> f->sg));
    w += (uint32_t)((2 * ((int32_t)f->kb * e)) >> f->sb);
    f->th = (frac32)th;
    f->w = (frac32)w;
    return (frac16)(f->w >> 16);
}

static int32_t sync_abs(int32_t d)
{
    d = d < 0 ? -d : d;
    return d > 32767 ? 32767 : d;
}

int16_t mc_sync(mc_sync_t *c, const frac16 *m)
{
    frac16 eth = (frac16)(m[2] - m[5]);                     /* wraps */
    int32_t t = ((int32_t)c->kth * eth) >> 15;
    c->trim = (frac16)(t > c->fmax ? c->fmax : t < -c->fmax ? -c->fmax : t);
    int16_t in = sync_abs((int32_t)m[0] - m[3]) <= c->dv && sync_abs((int32_t)m[1] - m[4]) <= c->df &&
                 sync_abs(eth) <= c->dth;
    c->cnt = in ? (c->cnt < 32767 ? c->cnt + 1 : 32767) : 0;
    return c->cnt >= c->n;
}
