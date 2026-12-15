/* mc_bemfdq, mc_smo, mc_flux, mc_curmod, mc_hfi, mc_rsv, mc_ltob,
 * mc_ophase, mc_mras, mc_rse, mc_catch, mc_stall, mc_ipd, mc_lid, mc_rid,
 * mc_keid, mc_dtid, mc_ripcnt, mc_angchk, mc_ctune, mc_fid, mc_gfd,
 * mc_spdlim, mc_dcbrake, mc_hbrake (see mclib.h). */
#include "dsp_internal.h"
#include "mclib.h"

static frac16 sat16(int32_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

static frac16 sat_q30(int64_t s)
{
    s >>= 15;
    return s > 32767 ? 32767 : s < -32768 ? -32768 : (frac16)s;
}

frac16 mc_bemfdq(mc_bemfdq_t *o)
{
    /* correction: the BEMF estimate from the current errors */
    o->e.d = dsp_pi(&o->pid, sat16((int32_t)o->iest.d - o->i.d));
    o->e.q = dsp_pi(&o->piq, sat16((int32_t)o->iest.q - o->i.q));
    /* prediction of the currents at the next sample (four Q30 terms) */
    frac16 wk = (frac16)(dsp_mul(o->w, o->kw) >> 15);
    frac16 id = o->iest.d, iq = o->iest.q;
    o->iest.d = sat_q30((int64_t)dsp_mul(o->ki, id) + dsp_mul(wk, iq) +
                        dsp_mul(o->ku, o->u.d) - dsp_mul(o->ku, o->e.d));
    o->iest.q = sat_q30((int64_t)dsp_mul(o->ki, iq) - dsp_mul(wk, id) +
                        dsp_mul(o->ku, o->u.q) - dsp_mul(o->ku, o->e.q));
    return dsp_atan2(o->e.d == -32768 ? 32767 : (frac16)-o->e.d, o->e.q);
}

static void smo_axis(const mc_smo_t *o, frac16 i, frac16 v, frac16 *iest, frac16 *z, frac16 *e)
{
    frac16 err = sat16((int32_t)*iest - i);
    int64_t lin = ((int64_t)dsp_mul(o->kz, err) << o->zsh) >> 15;
    *z = (frac16)(lin > o->kslide ? o->kslide : lin < -o->kslide ? -o->kslide : lin);
    *iest = sat_q30((int64_t)dsp_mul(o->f, *iest) + dsp_mul(o->g, v) - dsp_mul(o->g, *z) -
                    dsp_mul(o->g, *e));
    *e = sat_q30((int64_t)*e * 32768 + dsp_mul(o->kslf, *z) - dsp_mul(o->kslf, *e));
}

frac16 mc_smo(mc_smo_t *o)
{
    smo_axis(o, o->i.alpha, o->v.alpha, &o->iest.alpha, &o->z.alpha, &o->e.alpha);
    smo_axis(o, o->i.beta, o->v.beta, &o->iest.beta, &o->z.beta, &o->e.beta);
    return dsp_atan2(o->e.alpha == -32768 ? 32767 : (frac16)-o->e.alpha, o->e.beta);
}

static frac16 flux_axis(const mc_flux_t *o, frac16 v, frac16 i, frac32 *lam)
{
    frac16 u = sat_q30((int64_t)v * 32768 - dsp_mul(o->r, i) + 16384);      /* rounded */
    int64_t l = (int64_t)*lam - (*lam >> o->sh) + 2 * (int64_t)dsp_mul(o->kt, u);
    *lam = (frac32)(uint32_t)l;                             /* wraps */
    int64_t p = ((int64_t)*lam - 2 * (int64_t)dsp_mul(o->l, i)) >> 16;
    return p > 32767 ? 32767 : p < -32768 ? -32768 : (frac16)p;
}

frac16 mc_flux(mc_flux_t *o)
{
    o->psi.alpha = flux_axis(o, o->v.alpha, o->i.alpha, &o->lam_alpha);
    o->psi.beta = flux_axis(o, o->v.beta, o->i.beta, &o->lam_beta);
    return dsp_atan2(o->psi.beta, o->psi.alpha);
}

frac16 mc_curmod(mc_curmod_t *c, frac16 id, frac16 iq, frac16 wr)
{
    int32_t h = c->imr >> 16;
    c->imr = (frac32)(c->imr + 2 * (int64_t)c->kr * id - 2 * (int64_t)c->kr * h);   /* stays in Q31 */
    int32_t d = c->imr >> 16, n = ((int32_t)c->kt * iq) >> c->sh, ws;
    if (d < 2)
        ws = 0;
    else {
        uint32_t m = n < 0 ? 0u - (uint32_t)n : (uint32_t)n;
        if (m >= (uint32_t)d << 15)
            ws = n < 0 ? -32768 : 32767;
        else
            ws = n < 0 ? -(int32_t)(m / (uint32_t)d) : (int32_t)(m / (uint32_t)d);
    }
    c->ws = (frac16)ws;
    int32_t we = wr + ws;
    c->we = we > 32767 ? 32767 : we < -32768 ? -32768 : (frac16)we;
    c->theta = (frac16)(uint16_t)((uint16_t)c->theta + (uint16_t)c->we);
    return c->theta;
}

frac16 mc_hfi(mc_hfi_t *h, const dsp_dq_t *i)
{
    int32_t dd = (int32_t)i->d - h->prev.d, dq = (int32_t)i->q - h->prev.q;
    h->ifund.d = (frac16)(((int32_t)i->d + h->prev.d) >> 1);
    h->ifund.q = (frac16)(((int32_t)i->q + h->prev.q) >> 1);
    h->dmag = sat16(h->sgn >= 0 ? dd : -dd);
    h->err = sat16(h->sgn >= 0 ? dq : -dq);
    h->prev = *i;
    h->sgn = (int16_t)-h->sgn;
    return h->sgn >= 0 ? h->vh : (frac16)-h->vh;
}

static int32_t rsv_lp(int32_t s, frac16 v, frac16 ref, int16_t sh)
{
    int64_t x = 2 * (int64_t)v * ref;
    return (int32_t)(s + ((x - s) >> sh));
}

frac16 mc_rsv(mc_rsv_t *r, frac16 vs, frac16 vc, frac16 ref)
{
    r->s = rsv_lp(r->s, vs, ref, r->sh);
    r->c = rsv_lp(r->c, vc, ref, r->sh);
    r->ys = (frac16)(r->s >> 16);
    r->yc = (frac16)(r->c >> 16);
    int64_t m = (2 * (int64_t)r->ys * r->ys + 2 * (int64_t)r->yc * r->yc) >> 16;
    r->mag = m > 32767 ? 32767 : (frac16)m;
    return r->mag;
}

static frac16 sat16l(int64_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

static int32_t sat32l(int64_t v)
{
    return v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : (int32_t)v;
}

frac16 mc_ltob(mc_ltob_t *o, frac16 w, frac16 iq)
{
    frac16 e = sat16l((int32_t)w - (frac16)(o->W >> 16));
    o->W = sat32l((int64_t)o->W + 2 * (int64_t)o->kt * iq - o->T + 2 * (int64_t)o->l1 * e);
    o->T = sat32l((int64_t)o->T - 2 * (int64_t)o->l2 * e);
    o->wh = (frac16)(o->W >> 16);
    o->tl = sat16l(o->T >> (16 - o->sh));
    return o->tl;
}

uint16_t mc_ophase(mc_ophase_t *o, const dsp_3ph_t *i)
{
    frac16 in[3] = {i->a, i->b, i->c}, m[3];
    for (int16_t k = 0; k < 3; k++) {
        frac16 ax = in[k] == -32768 ? 32767 : (frac16)(in[k] < 0 ? -in[k] : in[k]);
        o->M[k] = (frac32)(o->M[k] + ((((int64_t)ax << 16) - o->M[k]) >> o->sh));
        m[k] = (frac16)(o->M[k] >> 16);
    }
    int32_t s = ((int32_t)m[0] + m[1] + m[2]) >> 2;
    if (s < o->imin) {
        o->cnt[0] = o->cnt[1] = o->cnt[2] = 0;
        return o->fault;
    }
    int32_t thr = ((int32_t)o->kr * s) >> 15;
    for (int16_t k = 0; k < 3; k++) {
        if (m[k] < thr) {
            if (o->cnt[k] < 32767)
                o->cnt[k]++;
            if (o->cnt[k] >= o->n)
                o->fault |= (uint16_t)(1u << k);
        } else {
            o->cnt[k] = 0;
        }
    }
    return o->fault;
}

frac16 mc_mras(mc_mras_t *m)
{
    frac16 pa = (frac16)(m->lam_alpha >> 16), pb = (frac16)(m->lam_beta >> 16);
    int64_t x = 2 * ((int64_t)m->psi.beta * pa - (int64_t)m->psi.alpha * pb);
    m->err = sat16l((x << m->sh) >> 16);
    m->integ = sat32l((int64_t)m->integ + 2 * (int64_t)m->ki * m->err);
    m->w = sat16l(((int64_t)m->integ + 2 * (int64_t)m->kp * m->err) >> 16);
    frac16 wpa = sat16l((2 * (int64_t)m->w * pa) >> 16);
    frac16 wpb = sat16l((2 * (int64_t)m->w * pb) >> 16);
    m->lam_alpha = sat32l(m->lam_alpha + 2 * ((int64_t)m->km * m->i.alpha
                                              - (int64_t)m->kr * pa - (int64_t)m->kw * wpb));
    m->lam_beta = sat32l(m->lam_beta + 2 * ((int64_t)m->km * m->i.beta
                                            - (int64_t)m->kr * pb + (int64_t)m->kw * wpa));
    m->p.alpha = (frac16)(m->lam_alpha >> 16);
    m->p.beta = (frac16)(m->lam_beta >> 16);
    return m->w;
}

static frac16 sat16_hi(int64_t a)
{
    a = a > INT32_MAX ? INT32_MAX : a < INT32_MIN ? INT32_MIN : a;
    return (frac16)(a >> 16);
}

frac16 mc_rse(mc_rse_t *e, frac16 vd, frac16 id, frac16 iq)
{
    frac16 wl = (frac16)(dsp_mul(e->lq, e->w) >> 15);
    frac16 r = (frac16)(e->rs32 >> 16);
    e->vdh = sat16_hi(2 * (int64_t)r * id - 2 * (int64_t)wl * iq);
    int32_t d = (int32_t)vd - e->vdh;
    e->err = (frac16)(d > 32767 ? 32767 : d < -32768 ? -32768 : d);
    frac16 g = (frac16)((2 * (int64_t)dsp_mul(e->err, id) + 32768) >> 16);
    int64_t v = (int64_t)e->rs32 + 2 * (int64_t)e->mu * g;
    v = v > INT32_MAX ? INT32_MAX : v < 0 ? 0 : v;
    e->rs32 = (frac32)v;
    return (frac16)(e->rs32 >> 16);
}

int16_t mc_catch(mc_catch_t *c, frac16 va, frac16 vb)
{
    int big = (uint32_t)dsp_mul(va, va) + (uint32_t)dsp_mul(vb, vb) >= (uint32_t)dsp_mul(c->emin, c->emin);
    frac16 th = dsp_atan2(vb, va);
    c->dth = (frac16)((uint16_t)th - (uint16_t)c->th);
    c->th = th;
    if (c->st != 0)
        return c->st;
    if (big) {
        if (c->cnt < 0)
            c->cnt = 0;
        if (c->cnt < 32767)
            c->cnt++;
        if (c->cnt == 2)
            c->w32 = (frac32)c->dth * 65536;
        else if (c->cnt > 2)
            c->w32 += (frac32)(((int64_t)c->dth * 65536 - c->w32) >> c->sh);
        if (c->cnt >= c->ncnt)
            c->st = 1;
    } else {
        if (c->cnt > 0)
            c->cnt = 0;
        if (c->cnt > -32767)
            c->cnt--;
        if (c->cnt <= -c->ncnt)
            c->st = 2;
    }
    return c->st;
}

int16_t mc_stall(mc_stall_t *s, frac16 ea, frac16 eb, frac16 w)
{
    if ((w < 0 ? -(int32_t)w : w) < s->wmin)
        return s->fault;
    int32_t x = dsp_mul(s->kemf, w) >> 15;
    x = x < 0 ? -x : x;
    uint32_t ax = x > 32767 ? 32767 : (uint32_t)x;
    uint32_t lo = (uint32_t)(dsp_mul(s->klo, (frac16)ax) >> 15);
    uint32_t hi = ax + (uint32_t)(dsp_mul(s->khm, (frac16)ax) >> 15);
    hi = hi > 32767 ? 32767 : hi;
    uint32_t e2 = (uint32_t)dsp_mul(ea, ea) + (uint32_t)dsp_mul(eb, eb);
    if (e2 < lo * lo || e2 > hi * hi) {
        if (s->cnt < 32767)
            s->cnt++;
        if (s->cnt >= s->nmax)
            s->fault = 1;
    } else if (s->cnt > 0)
        s->cnt--;
    return s->fault;
}

static frac16 ipd_ang(int32_t c, int32_t s)
{
    if (c == 0 && s == 0)
        return 0;
    while (c > 16383 || c < -16383 || s > 16383 || s < -16383) {
        c >>= 1;
        s >>= 1;
    }
    while (c <= 8191 && c >= -8191 && s <= 8191 && s >= -8191) {
        c *= 2;
        s *= 2;
    }
    return dsp_atan2((frac16)s, (frac16)c);
}

frac16 mc_ipd(const frac16 *ip)
{
    int32_t p03 = (int32_t)ip[0] + ip[3], p14 = (int32_t)ip[1] + ip[4], p25 = (int32_t)ip[2] + ip[5];
    int32_t m03 = (int32_t)ip[0] - ip[3], m14 = (int32_t)ip[1] - ip[4], m25 = (int32_t)ip[2] - ip[5];
    frac16 t2 = ipd_ang(2 * p03 - p14 - p25, (int32_t)(((int64_t)28378 * (p14 - p25)) >> 14));
    frac16 ta = t2 >> 1;
    frac16 t1 = ipd_ang(2 * m03 + m14 - m25, (int32_t)(((int64_t)28378 * (m14 + m25)) >> 14));
    int16_t d = (int16_t)((uint16_t)ta - (uint16_t)t1);
    if (d > 16384 || d < -16384)
        ta = (frac16)((uint16_t)ta ^ 0x8000u);
    return ta;
}

frac16 mc_lid(mc_lid_t *m, frac16 i)
{
    if (m->done)
        return 0;
    if (++m->cnt >= m->nh) {
        m->cnt = 0;
        int32_t d = (int32_t)i - m->iprev;
        m->iprev = i;
        if (m->k >= m->nskip)
            m->sum += d < 0 ? -d : d;
        m->k++;
        m->neg ^= 1;
        if (m->k - m->nskip == (1 << m->sh)) {
            int32_t avg = m->sum >> m->sh;
            m->l = dsp_div(m->cl, avg > 32767 ? 32767 : (frac16)avg);
            m->done = 1;
            return 0;
        }
    }
    return m->neg ? (frac16)-m->u : m->u;
}

frac16 mc_rid(mc_rid_t *m, frac16 i)
{
    if (m->st >= 2)
        return 0;
    int32_t e = (int32_t)(m->st ? m->i2 : m->i1) - i;
    e = e > 32767 ? 32767 : e < -32768 ? -32768 : e;
    int64_t v = (int64_t)m->v + 2 * (int32_t)m->ki * e, lim = (int64_t)m->vmax * 65536;
    m->v = (frac32)(v > lim ? lim : v < -lim ? -lim : v);
    frac16 vo = (frac16)(m->v >> 16);
    m->cnt++;
    if (m->cnt > m->nskip)
        m->sv += vo, m->si += i;
    if (m->cnt - m->nskip == (1 << m->sh)) {
        int32_t va = m->sv >> m->sh, ia = m->si >> m->sh;
        if (m->st == 0)
            m->va0 = (frac16)va, m->ia0 = (frac16)ia;
        else {
            int32_t dv = va - m->va0, di = ia - m->ia0;
            m->r = dsp_div(dv > 32767 ? 32767 : dv < -32768 ? -32768 : (frac16)dv,
                          di > 32767 ? 32767 : di < -32768 ? -32768 : (frac16)di);
        }
        m->st++, m->cnt = 0, m->sv = 0, m->si = 0;
        if (m->st == 2)
            return 0;
    }
    return vo;
}

static frac16 ke_sat16(int64_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

frac16 mc_keid(mc_keid_t *k, const dsp_dq_t *v, const dsp_dq_t *i, frac16 w)
{
    if (k->done || ++k->cnt <= k->nskip)
        return k->psi;
    int32_t tq = (int32_t)((2 * (int64_t)w * k->lq) >> 16), td = (int32_t)((2 * (int64_t)w * k->ld) >> 16);
    k->sd += ke_sat16(((int64_t)v->d * 65536 - 2 * (int64_t)k->rs * i->d + 2 * (int64_t)tq * i->q) >> 16);
    k->sq += ke_sat16(((int64_t)v->q * 65536 - 2 * (int64_t)k->rs * i->q - 2 * (int64_t)td * i->d) >> 16);
    k->sw += w;
    if (k->cnt - k->nskip == (1 << k->sh)) {
        int32_t ad = k->sd >> k->sh, aq = k->sq >> k->sh, aw = k->sw >> k->sh;
        int64_t m2 = 2 * ((int64_t)ad * ad + (int64_t)aq * aq);
        frac16 mag = dsp_sqrt(m2 > INT32_MAX ? INT32_MAX : (frac32)m2);
        aw = aw < 0 ? -aw : aw;
        k->psi = dsp_div(mag, aw > 32767 ? 32767 : (frac16)aw);
        k->done = 1;
    }
    return k->psi;
}

frac16 mc_dtid(mc_dtid_t *m, frac16 i)
{
    if (m->done)
        return 0;
    int64_t v = (int64_t)m->v + 2 * (int32_t)m->ki * ke_sat16((int32_t)m->ir - i), lim = (int64_t)m->vmax * 65536;
    m->v = (frac32)(v > lim ? lim : v < -lim ? -lim : v);
    frac16 vo = (frac16)(m->v >> 16);
    m->cnt++;
    if (m->cnt > m->nskip)
        m->sv += vo;
    if (m->cnt - m->nskip == (1 << m->sh)) {
        m->tab[m->p] = (frac16)(m->sv >> m->sh);
        m->sv = 0, m->cnt = 0;
        m->p++;
        m->ir = (frac16)(m->ir + m->step);
        if (m->p == m->np) {
            int32_t d = ((int32_t)m->tab[m->np - 1] - m->tab[0]) >> 1;
            m->vdt = ke_sat16(d - (int32_t)((2 * (int64_t)m->rs * m->imax) >> 16));
            m->done = 1;
            return 0;
        }
    }
    return vo;
}

int16_t mc_ripcnt(mc_ripcnt_t *c, frac16 i, int16_t dir)
{
    int64_t d = ((int64_t)i << 16) - c->m;      /* 33 bits */
    c->m = (frac32)(c->m + (d >> c->sh));
    int32_t x = (int32_t)i - (c->m >> 16);
    x = x > 32767 ? 32767 : x < -32768 ? -32768 : x;
    int16_t since = c->since < 32767 ? c->since + 1 : 32767, step = 0;
    if (!c->st) {
        if (x > c->h) {
            c->st = 1;
            if (since >= c->tmin && since >= c->tlast >> 2) {
                c->tlast = since > c->tmax ? 0 : since;
                since = 0;
                c->nseq = 0;
                step = 1;
            }
        }
    } else if (x < -c->h)
        c->st = 0;
    if (!step && c->tlast > 0 && c->nseq < c->nmax && since > (int32_t)c->tlast + (c->tlast >> 1)) {
        since -= c->tlast;                      /* a missed pulse */
        c->nseq++;
        c->nins = c->nins < 32767 ? c->nins + 1 : 32767;
        step = 1;
    }
    if (step)
        c->pos = (int16_t)(uint16_t)((uint16_t)c->pos + (uint16_t)dir);
    c->since = since;
    return c->pos;
}

int16_t mc_angchk(mc_angchk_t *c, uint16_t th1, uint16_t th2, frac16 w)
{
    c->d = (frac16)(uint16_t)(th1 - th2);
    if ((w < 0 ? -(int32_t)w : w) < c->wmin) {
        c->cnt = 0;
        return c->fault;
    }
    c->o = (frac32)(c->o + ((((int64_t)c->d << 16) - c->o) >> c->sh));
    if ((c->d < 0 ? -(int32_t)c->d : c->d) > c->tol) {
        if (c->cnt < 32767)
            c->cnt++;
    } else if (c->cnt > 0)
        c->cnt--;
    if (c->cnt >= c->nmax)
        c->fault = 1;
    return c->fault;
}

int16_t mc_ctune(const mc_ctune_t *t, dsp_pi_t *pi)
{
    int32_t kp = ((int32_t)t->l * t->wc * 2) >> (16 - t->lsh);
    int32_t ki = ((int32_t)t->r * t->wc * 2) >> 16;
    int16_t sh = 0;
    while (kp > 32767 && sh < 3) {
        kp >>= 1;
        ki >>= 1;
        sh++;
    }
    int16_t ret = sh;
    if (kp > 32767) {
        kp = 32767;
        ret = -1;
    }
    pi->kp = (frac16)kp;
    pi->ki = (frac16)ki;
    pi->sh = sh;
    return ret;
}

frac16 mc_fid(mc_fid_t *f, frac16 w, frac16 t)
{
    int16_t s = w > f->wmin ? 1 : w < -f->wmin ? -1 : 0;
    frac16 tc = (frac16)(f->tcl >> 16), kb = (frac16)(f->kbl >> 16);
    frac16 p = sat16((int32_t)tc * s + (((int32_t)kb * w) >> 15));
    frac16 e = sat16((int32_t)t - p);
    f->e = e;
    if (s) {
        int32_t de = ((int32_t)e * 65536) >> f->shc;
        f->tcl = sat32l((int64_t)f->tcl + (s > 0 ? de : -(int64_t)de));
        f->kbl = sat32l((int64_t)f->kbl + ((2 * (int64_t)e * w) >> f->shb));
    }
    return e;
}

int16_t mc_gfd(mc_gfd_t *g, const dsp_3ph_t *i)
{
    frac16 i0 = sat16((int32_t)i->a + i->b + i->c);
    int32_t a0 = i0 < 0 ? -(int32_t)i0 : i0;
    if (a0 > 32767)
        a0 = 32767;
    g->i0 = i0;
    g->m = g->m + ((a0 * 65536 - g->m) >> g->sh);
    if (a0 > g->ihi) {
        if (g->chi < 32767)
            g->chi++;
    } else
        g->chi = 0;
    if ((g->m >> 16) > g->ilo) {
        if (g->clo < 32767)
            g->clo++;
    } else
        g->clo = 0;
    if (g->chi >= g->nhi)
        g->trip |= 1;
    if (g->clo >= g->nlo)
        g->trip |= 2;
    return g->trip;
}

frac16 mc_spdlim(mc_spdlim_t *l, frac16 tref, frac16 w)
{
    int32_t aw = w < 0 ? -(int32_t)w : w;
    frac16 e = sat16(l->wlim - aw);
    frac16 lim = sat16(((int32_t)l->kp * e) >> (15 - l->sh));
    l->lim = lim;
    int32_t a = w < 0 ? -(int32_t)tref : tref;
    frac16 out = tref;
    if (a > lim)
        out = w < 0 ? sat16(-(int32_t)lim) : lim;
    if (aw > l->wtrip) {
        if (l->cnt < 32767)
            l->cnt++;
    } else
        l->cnt = 0;
    if (l->cnt >= l->n)
        l->trip = 1;
    return out;
}

frac16 mc_dcbrake(mc_dcbrake_t *b, int16_t cmd, frac16 w)
{
    if (!cmd) {
        b->st = b->cnt = b->i = 0;
        return 0;
    }
    if (b->st == 0) {
        b->st = 1;
        b->cnt = b->i = 0;
    }
    if (b->st == 1) {
        if (++b->cnt >= b->td) {
            b->st = 2;
            b->cnt = 0;
        }
    } else if (b->st == 2) {
        int32_t i = (int32_t)b->i + b->step;
        if (i >= b->idc) {
            i = b->idc;
            b->st = 3;
        }
        b->i = (frac16)i;
    } else if (b->st == 3) {
        int32_t aw = w < 0 ? -(int32_t)w : w;
        if (aw <= b->wstop) {
            if (++b->cnt >= b->tb) {
                b->st = 4;
                b->i = b->ihold;
            }
        } else
            b->cnt = 0;
    }
    return b->i;
}

int16_t mc_hbrake(mc_hbrake_t *b, int16_t in, frac16 w)
{
    int16_t cmd = in & 1, fb = (in >> 1) & 1;
    if (fb != b->rel) {
        if (b->fcnt < 32767)
            b->fcnt++;
    } else
        b->fcnt = 0;
    if (b->fcnt >= b->nfb)
        b->fault = 1;
    if (b->fault && b->st >= 1 && b->st <= 4) {
        b->st = 5;
        b->rel = 0;
        b->cnt = 0;
    } else
        switch (b->st) {
        case 0:
            b->rel = 0;
            if (cmd && !b->fault) {
                b->st = 1;
                b->cnt = 0;
            }
            break;
        case 1:
            if (!cmd)
                b->st = 0;
            else if (++b->cnt >= b->tmag) {
                b->rel = 1;
                b->st = 2;
                b->cnt = 0;
            }
            break;
        case 2:
            if (!cmd) {
                b->rel = 0;
                b->st = 5;
                b->cnt = 0;
            } else if (++b->cnt >= b->topen)
                b->st = 3;
            break;
        case 3:
            if (!cmd) {
                b->st = 4;
                b->cnt = 0;
            }
            break;
        case 4:
            if (cmd)
                b->st = 3;
            else if ((w < 0 ? -(int32_t)w : w) <= b->wstop) {
                if (++b->cnt >= b->nstop) {
                    b->rel = 0;
                    b->st = 5;
                    b->cnt = 0;
                }
            } else
                b->cnt = 0;
            break;
        case 5:
            if (++b->cnt >= b->tclose)
                b->st = 0;
            break;
        }
    int16_t st = b->st;
    return (int16_t)(b->rel | (st != 0) << 1 | (st == 1 || st == 2 || st == 5) << 2 | b->fault << 3);
}
