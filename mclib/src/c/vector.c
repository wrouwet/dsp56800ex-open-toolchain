/* mc_decouple, mc_fw, mc_mtpa, mc_fwff, mc_torque, mc_plim, mc_mtpv,
 * mc_dtq (see mclib.h). */
#include "dsp_internal.h"
#include "mclib.h"

static frac16 sat_q30(int64_t s)
{
    s >>= 15;
    return s > 32767 ? 32767 : s < -32768 ? -32768 : (frac16)s;
}

void mc_decouple(const mc_decoup_t *k, dsp_dq_t *u)
{
    /* the upper word of the fractional product (wraps for -1 * -1) */
    frac16 wlq = (frac16)(dsp_mul(k->w, k->lq) >> 15);
    frac16 wld = (frac16)(dsp_mul(k->w, k->ld) >> 15);
    /* sums in the 36-bit accumulator: up to three Q30 terms */
    u->d = sat_q30((int64_t)u->d * 32768 - dsp_mul(wlq, k->i.q));
    u->q = sat_q30((int64_t)u->q * 32768 + dsp_mul(wld, k->i.d) + dsp_mul(k->w, k->psi));
}

frac16 mc_fw(mc_fw_t *f, const dsp_dq_t *u)
{
    int64_t m = 2 * ((int64_t)dsp_mul(u->d, u->d) + dsp_mul(u->q, u->q));
    frac16 mag = dsp_sqrt(m > 0x7fffffff ? 0x7fffffff : (frac32)m);
    int32_t e = (int32_t)f->ulim - mag;
    return dsp_pi(&f->pi, e > 32767 ? 32767 : e < -32768 ? -32768 : (frac16)e);
}

frac16 mc_mtpa(frac16 k, frac16 iq)
{
    int64_t x = 2 * ((int64_t)dsp_mul(k, k) + dsp_mul(iq, iq));
    frac16 r = dsp_sqrt(x > 0x7fffffff ? 0x7fffffff : (frac32)x);
    int32_t id = (int32_t)k - r;
    return id < -32768 ? -32768 : id > 32767 ? 32767 : (frac16)id;
}

frac16 mc_fwff(mc_fwff_t *f, frac16 w, frac16 iq)
{
    int32_t q = dsp_div(f->vmax, w);
    q = q < 0 ? -q : q;
    f->r = (frac16)(q > 32767 ? 32767 : q);
    frac16 lt = (frac16)(dsp_mul(f->lq, iq) >> 15);
    int64_t s = 2 * ((int64_t)dsp_mul(f->r, f->r) - dsp_mul(lt, lt));     /* >= -2^31 */
    frac16 sq = dsp_sqrt((frac32)s);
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

frac16 mc_torque(const mc_torque_t *k, const dsp_dq_t *i)
{
    frac16 f = sat_q30((int64_t)k->psi * 32768 + dsp_mul(k->dl, i->d));
    return sat_q30((int64_t)dsp_mul(f, i->q) << k->sh);
}

frac16 mc_plim(mc_plim_t *l, const dsp_dq_t *v, frac16 id, frac16 iq)
{
    int32_t a = dsp_mul(v->d, id);
    int64_t s = (int64_t)a + dsp_mul(v->q, iq);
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
    frac16 q = dsp_div(sat_q30((int64_t)lim * 32768 - a), v->q);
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
    int32_t q = dsp_div(m->vmax, w);
    q = q < 0 ? -q : q;
    frac16 f = (frac16)(q > 32767 ? 32767 : q);
    m->f = f;
    frac16 kf = (frac16)(dsp_mul(m->k, f) >> 15);
    frac16 h = dsp_sqrt((dsp_mul(m->psi, m->psi) >> 3) + dsp_mul(kf, kf));
    frac16 den = (frac16)((m->psi >> 2) + h);
    m->psid = (frac16)-dsp_div((frac16)(dsp_mul(kf, f) >> 16), den);
    m->psiq = dsp_sqrt(2 * (dsp_mul(f, f) - dsp_mul(m->psid, m->psid)));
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
