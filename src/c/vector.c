/* Square root, dq vector limit, decoupling, field weakening, MTPA, MTPV,
 * deadbeat and model-predictive current control, torque estimate, power
 * limit, direct torque control, virtual impedance (see mclib.h). */
#include "mc_internal.h"

frac16 mc_sqrt(frac32 x)
{
    /* sqrt of a Q31 value in Q15 is floor(sqrt(x * 2^-31) * 2^15)
     * = floor(sqrt(x / 2)): restoring square root, one bit per step. */
    if (x <= 0)
        return 0;
    uint32_t v = (uint32_t)x >> 1, r = 0;
    for (int16_t b = 14; b >= 0; b--) {
        uint32_t t = r | (1UL << b);
        if (t * t <= v)
            r = t;
    }
    return (frac16)r;
}

void mc_dqlimit(mc_dq_t *v, frac16 max)
{
    frac16 d = v->d > max ? max : v->d < -max ? (frac16)-max : v->d;
    /* q limit = sqrt(max^2 - d^2): both products Q30, the difference >= 0 */
    int32_t room = mc_mul(max, max) - mc_mul(d, d);
    frac16 qmax = mc_sqrt(room * 2);            /* Q30 -> Q31 */
    v->d = d;
    v->q = v->q > qmax ? qmax : v->q < -qmax ? (frac16)-qmax : v->q;
}

static frac16 sat_q30(int64_t s)
{
    s >>= 15;
    return s > 32767 ? 32767 : s < -32768 ? -32768 : (frac16)s;
}

void mc_decouple(const mc_decoup_t *k, mc_dq_t *u)
{
    /* the upper word of the fractional product (wraps for -1 * -1) */
    frac16 wlq = (frac16)(mc_mul(k->w, k->lq) >> 15);
    frac16 wld = (frac16)(mc_mul(k->w, k->ld) >> 15);
    /* sums in the 36-bit accumulator: up to three Q30 terms */
    u->d = sat_q30((int64_t)u->d * 32768 - mc_mul(wlq, k->i.q));
    u->q = sat_q30((int64_t)u->q * 32768 + mc_mul(wld, k->i.d) + mc_mul(k->w, k->psi));
}

frac16 mc_vimp(const mc_vimp_t *z, const mc_dq_t *i, mc_dq_t *v)
{
    int64_t s = 2 * ((int64_t)mc_mul(i->d, i->d) + mc_mul(i->q, i->q));
    frac16 mag = mc_sqrt((frac32)(s > INT32_MAX ? INT32_MAX : s));
    int32_t e = (int32_t)mag - z->ith;
    if (e < 0)
        e = 0;
    frac16 r = sat_q30(((int64_t)z->rv << 15) + mc_mul(z->kr, (frac16)e));
    frac16 x = sat_q30(((int64_t)z->xv << 15) + mc_mul(z->kx, (frac16)e));
    frac16 vd = sat_q30(((int64_t)v->d << 15) - mc_mul(r, i->d) + mc_mul(x, i->q));
    v->q = sat_q30(((int64_t)v->q << 15) - mc_mul(r, i->q) - mc_mul(x, i->d));
    v->d = vd;
    return mag;
}

frac16 mc_fw(mc_fw_t *f, const mc_dq_t *u)
{
    int64_t m = 2 * ((int64_t)mc_mul(u->d, u->d) + mc_mul(u->q, u->q));
    frac16 mag = mc_sqrt(m > 0x7fffffff ? 0x7fffffff : (frac32)m);
    int32_t e = (int32_t)f->ulim - mag;
    return mc_pi(&f->pi, e > 32767 ? 32767 : e < -32768 ? -32768 : (frac16)e);
}

frac16 mc_mtpa(frac16 k, frac16 iq)
{
    int64_t x = 2 * ((int64_t)mc_mul(k, k) + mc_mul(iq, iq));
    frac16 r = mc_sqrt(x > 0x7fffffff ? 0x7fffffff : (frac32)x);
    int32_t id = (int32_t)k - r;
    return id < -32768 ? -32768 : id > 32767 ? 32767 : (frac16)id;
}

frac16 mc_fwff(mc_fwff_t *f, frac16 w, frac16 iq)
{
    int32_t q = mc_div(f->vmax, w);
    q = q < 0 ? -q : q;
    f->r = (frac16)(q > 32767 ? 32767 : q);
    frac16 lt = (frac16)(mc_mul(f->lq, iq) >> 15);
    int64_t s = 2 * ((int64_t)mc_mul(f->r, f->r) - mc_mul(lt, lt));     /* >= -2^31 */
    frac16 sq = mc_sqrt((frac32)s);
    int32_t dv = (int32_t)sq - f->psi;
    dv = dv > 32767 ? 32767 : dv < -32768 ? -32768 : dv;
    int64_t v = 2 * (int64_t)f->kd * dv;
    for (int16_t k = 0; k < f->sh; k++) {
        v *= 2;
        v = v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : v;
    }
    int32_t id = (int32_t)(v >> 16);
    f->id = (frac16)(id > 0 ? 0 : id < f->idmin ? f->idmin : id);
    return f->id;
}

frac16 mc_dbeat(mc_dbeat_t *c, frac16 iref, frac16 i, frac16 e)
{
    /* current at the next sample, under the voltage applied now */
    frac16 v = sat_q30(((int64_t)c->up - e) * 32768 - mc_mul(c->r, i));
    frac16 ip = sat_q30((int64_t)i * 32768 + mc_mul(c->a, v));
    int32_t d = (int32_t)iref - ip;
    d = d > 32767 ? 32767 : d < -32768 ? -32768 : d;
    /* the voltage that brings it to iref one sample later */
    int64_t s = ((int64_t)mc_mul(c->g, (frac16)d) << c->sh) + mc_mul(c->r, ip) + (int64_t)e * 32768;
    return c->up = sat_q30(s);
}

frac16 mc_torque(const mc_torque_t *k, const mc_dq_t *i)
{
    frac16 f = sat_q30((int64_t)k->psi * 32768 + mc_mul(k->dl, i->d));
    return sat_q30((int64_t)mc_mul(f, i->q) << k->sh);
}

frac16 mc_plim(mc_plim_t *l, const mc_dq_t *v, frac16 id, frac16 iq)
{
    int32_t a = mc_mul(v->d, id);
    int64_t s = (int64_t)a + mc_mul(v->q, iq);
    l->p = sat_q30(s);
    if (v->q == 0)
        return iq;
    frac16 lim;
    int up;
    if (s > (int32_t)l->pmot * 32768) {
        lim = l->pmot;
        up = v->q > 0;
    } else if (s < -(int32_t)l->pgen * 32768) {
        lim = (frac16)-l->pgen;
        up = v->q < 0;
    } else {
        return iq;
    }
    frac16 q = mc_div(sat_q30((int64_t)lim * 32768 - a), v->q);
    return up ? (iq < q ? iq : q) : (iq > q ? iq : q);
}

static int32_t gain_sh(frac16 g, frac16 x, int16_t sh)
{
    int64_t v = 2 * (int64_t)g * x;
    for (int16_t k = 0; k < sh; k++) {
        v *= 2;
        v = v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : v;
    }
    return (int32_t)(v >> 16);
}

frac16 mc_mtpv(mc_mtpv_t *m, frac16 w)
{
    int32_t q = mc_div(m->vmax, w);
    q = q < 0 ? -q : q;
    frac16 f = (frac16)(q > 32767 ? 32767 : q);
    m->f = f;
    frac16 kf = (frac16)(mc_mul(m->k, f) >> 15);
    frac16 h = mc_sqrt((mc_mul(m->psi, m->psi) >> 3) + mc_mul(kf, kf));
    frac16 den = (frac16)((m->psi >> 2) + h);
    m->psid = (frac16)-mc_div((frac16)(mc_mul(kf, f) >> 16), den);
    m->psiq = mc_sqrt(2 * (mc_mul(f, f) - mc_mul(m->psid, m->psid)));
    int32_t dv = (int32_t)m->psid - m->psi;
    dv = dv < -32768 ? -32768 : dv;
    int32_t id = gain_sh(m->kd, (frac16)dv, m->sh);
    m->id = (frac16)(id > 0 ? 0 : id < m->idmin ? m->idmin : id);
    m->iqmax = (frac16)gain_sh(m->kq, m->psiq, m->sh);
    return m->id;
}

/* 0..7 zero vector after vector v, 8..15 switch states of v, 16..19 the
 * vector offset for cf 2 + (ct > 0) */
const int16_t mc_dtq_tab[20] = {0, 0, 7, 0, 7, 0, 7, 7, 0, 1, 3, 2, 6, 4, 5, 7, 4, 2, 5, 1};

int16_t mc_dtq(mc_dtq_t *d, frac16 pa, frac16 pb, frac16 et)
{
    uint32_t m = (uint32_t)((int32_t)pa * pa) + (uint32_t)((int32_t)pb * pb);
    int32_t hi = (int32_t)d->psir + d->hf, lo = (int32_t)d->psir - d->hf;
    if (hi > 32767)
        hi = 32767;
    if (lo < 0)
        lo = 0;
    if (m > (uint32_t)(hi * hi))
        d->cf = 0;
    else if (m < (uint32_t)(lo * lo))
        d->cf = 1;
    int32_t u = 56756L * pb, p = 32768L * pa;
    int16_t sec;
    if (u >= p)
        sec = pa > 0 ? 1 : u > -p ? 2 : 3;
    else
        sec = pa < 0 ? 4 : u < -p ? 5 : 0;
    if (et > d->ht)
        d->ct = 1;
    else if (et < -d->ht)
        d->ct = -1;
    else if ((d->ct == 1 && et <= 0) || (d->ct == -1 && et >= 0))
        d->ct = 0;
    if (d->ct == 0)
        d->v = mc_dtq_tab[d->v];
    else {
        int16_t k = sec + mc_dtq_tab[16 + 2 * d->cf + (d->ct > 0)];
        if (k >= 6)
            k -= 6;
        d->v = k + 1;
    }
    d->sw = mc_dtq_tab[8 + d->v];
    return d->v;
}

static frac16 mpc_sat(int32_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

int16_t mc_mpc(mc_mpc_t *m, frac16 ia, frac16 ib)
{
    frac16 d = (frac16)(((int32_t)m->vdc * 21845) >> 15);
    frac16 h = d >> 1, s = (frac16)(((int32_t)d * 28378) >> 15);
    m->gd = (frac16)(((int32_t)m->kv * d) >> 15);
    m->gh = (frac16)(((int32_t)m->kv * h) >> 15);
    m->gs = (frac16)(((int32_t)m->kv * s) >> 15);
    const int32_t ca[7] = {0, m->gd, m->gh, -m->gh, -m->gd, -m->gh, m->gh};
    const int32_t cb[7] = {0, 0, m->gs, m->gs, 0, -m->gs, -m->gs};
    int32_t fa = ((int32_t)m->kv * m->ea) >> 15, fb = ((int32_t)m->kv * m->eb) >> 15;
    m->i1a = mpc_sat(ia - (((int32_t)m->kr * ia) >> 15) - fa + ca[m->v]);
    m->i1b = mpc_sat(ib - (((int32_t)m->kr * ib) >> 15) - fb + cb[m->v]);
    int32_t xa = mpc_sat(m->ra - (m->i1a - (((int32_t)m->kr * m->i1a) >> 15) - fa));
    int32_t xb = mpc_sat(m->rb - (m->i1b - (((int32_t)m->kr * m->i1b) >> 15) - fb));
    int16_t best = 0;
    for (int16_t k = 0; k < 7; k++) {
        int32_t ea = xa - ca[k], eb = xb - cb[k];
        int32_t c = (ea < 0 ? -ea : ea) + (eb < 0 ? -eb : eb);
        if (k == 0 || c < m->cost) {
            m->cost = c;
            best = k;
        }
    }
    m->v = best;
    return best;
}
