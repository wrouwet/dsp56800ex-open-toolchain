/* DC-bus ripple elimination, PFC current reference, DAB phase, LLC frequency,
 * DAB extended phase shift, interleaved current balance, PSFB phase and
 * dead times, peak current mode
 * duty, burst mode, QR valley switching, phase shedding, LLC synchronous
 * rectifier timing, PFC duty feedforward (CCM and mixed conduction mode),
 * PFC input capacitor current compensation, CrM PFC timing, four-switch
 * buck-boost duties, flying capacitor balancing, CLLLC PFM / phase shift,
 * flyback PSR knee sampling (see mclib.h). */
#include "mc_internal.h"

static frac16 scale(frac16 x, frac16 mod, frac16 udc)
{
    int32_t p = mc_mul(x, mod);                 /* Q30 */
    uint32_t m = p < 0 ? 0UL - (uint32_t)p : (uint32_t)p;
    if (m == 0)
        return 0;
    uint32_t q;
    if (udc < 2 || m >= (uint32_t)udc << 15)
        q = 32768;                              /* saturates below */
    else
        q = m / (uint16_t)udc;                  /* < 2^15 */
    if (p < 0)
        return (frac16)(-(int32_t)q);           /* -32768 when saturated */
    return q > 32767 ? 32767 : (frac16)q;
}

void mc_ripple(const mc_2ph_t *in, frac16 mod, frac16 udc, mc_2ph_t *out)
{
    out->alpha = scale(in->alpha, mod, udc);
    out->beta = scale(in->beta, mod, udc);
}

frac16 mc_pfc_iref(frac16 vpi, frac16 vin, frac16 vrms)
{
    frac16 den = (frac16)(mc_mul(vrms, vrms) >> 15);       /* wraps for -1 * -1 */
    return scale(vin, vpi, den);
}

frac16 mc_dab_phase(frac16 p)
{
    int32_t a = p < 0 ? -(int32_t)p : p;
    int64_t x = (int64_t)(32768 - a) * 65536;               /* (1 - |p|) in Q31 */
    frac16 s = mc_sqrt(x > 0x7fffffff ? 0x7fffffff : (frac32)x);
    frac16 ph = (frac16)((32768 - s) >> 1);
    return p < 0 ? (frac16)-ph : ph;
}

frac16 mc_dabeps(frac16 *d1o, frac16 p, frac16 m)
{
    int32_t a = p < 0 ? -(int32_t)p : p;
    if (a > 32767)
        a = 32767;
    int32_t d1 = 32768 - (int32_t)m;
    if (2 * (int64_t)d1 * d1 + (int64_t)a * 65536 > ((int64_t)1 << 31))
        d1 = mc_sqrt((frac32)((32768 - a) * 65536L));
    *d1o = (frac16)d1;
    int32_t q = 32768 - d1;
    int32_t e = (d1 * q) >> 15;
    int32_t d2;
    if (a >= 2 * e) {
        int64_t t = ((int64_t)1 << 31) - 2 * (int64_t)d1 * d1 - (int64_t)a * 65536;
        d2 = (32768 + d1 - mc_sqrt(t > 0x7fffffff ? 0x7fffffff : t < 0 ? 0 : (frac32)t)) >> 1;
    } else {
        d2 = mc_div((frac16)((a + 2 * e) >> 2), (frac16)q);
    }
    return (frac16)(p < 0 ? -d2 : d2);
}

frac16 mc_ttpfc(mc_ttpfc_t *t, frac16 vac, frac16 d)
{
    int16_t p = t->pol;
    int32_t h = t->vth >> 1;
    if (p > 0 && vac < h)
        p = 0;
    else if (p < 0 && vac > -h)
        p = 0;
    if (p == 0) {
        if (vac > t->vth)
            p = 1;
        else if (vac < -t->vth)
            p = -1;
    }
    if (p != t->pol) {
        t->pol = p;
        t->lim = 0;
    }
    if (p == 0)
        return 0;
    int32_t lim = (int32_t)t->lim + t->step;
    t->lim = lim > 32767 ? 32767 : lim < -32768 ? -32768 : (frac16)lim;
    int32_t u = d > t->lim ? t->lim : d;
    if (u < 0)
        u = 0;
    return (frac16)(p > 0 ? 32767 - u : u);
}

int16_t mc_llc(mc_llc_t *c, frac16 u)
{
    if (c->en && u < c->uoff)
        c->en = 0;
    else if (!c->en && u > c->uon)
        c->en = 1;
    frac16 uu = u < 0 ? 0 : u;
    c->period = (int16_t)(c->pmin + (mc_mul(uu, c->pspan) >> 15));
    return c->en;
}

static int16_t lerp0(int16_t base, int16_t span, frac16 x)
{
    return (int16_t)(base + (mc_mul(x < 0 ? 0 : x, span) >> 15));
}

int16_t mc_psfb(mc_psfb_t *p, frac16 u, frac16 il)
{
    p->phase = lerp0(p->phmin, p->phspan, u);
    p->dta = lerp0(p->dal, p->das, il);
    p->dtb = lerp0(p->dbl, p->dbs, il);
    frac16 ic = il < 0 ? 0 : il;
    if (p->sren && ic < p->sroff)
        p->sren = 0;
    else if (!p->sren && ic > p->sron)
        p->sren = 1;
    return p->phase;
}

static frac16 sat32_hi(int64_t a)
{
    a = a > INT32_MAX ? INT32_MAX : a < INT32_MIN ? INT32_MIN : a;
    return (frac16)(a >> 16);
}

frac16 mc_pcmc(mc_pcmc_t *c, frac16 iref, frac16 i0)
{
    int32_t ma = mc_mul(c->ka, c->m2) >> 15;    /* floor(2 ka m2 / 2^16) */
    int32_t den = c->m1 + ma, num = (int32_t)iref - i0;
    den = den > 32767 ? 32767 : den;
    num = num > 32767 ? 32767 : num < -32768 ? -32768 : num;
    frac16 d = mc_div((frac16)num, (frac16)den);
    d = d < c->dmin ? c->dmin : d > c->dmax ? c->dmax : d;
    c->d = d;
    int64_t a = ((int64_t)i0 << 16) + 2 * (int64_t)c->m1 * d;
    c->ipk = sat32_hi(a);
    a += 2 * (int64_t)c->m2 * d - ((int64_t)c->m2 << 16);
    c->inext = sat32_hi(a);
    return d;
}

void mc_ilbal(mc_ilbal_t *c)
{
    int16_t n = (int16_t)(1 << c->ln);
    int32_t sum = 0;
    for (int16_t k = 0; k < n; k++)
        sum += c->i[k];
    c->avg = (frac16)(sum >> c->ln);
    for (int16_t k = 0; k < n; k++) {
        int32_t e = (int32_t)c->avg - c->i[k];
        e = e > 32767 ? 32767 : e < -32768 ? -32768 : e;
        int64_t v = (((int64_t)mc_mul(c->kb, (frac16)e) << c->sh) >> 15) + c->d;
        c->dk[k] = v > c->dmax ? c->dmax : v < 0 ? 0 : (frac16)v;
    }
}

frac16 mc_burst(mc_burst_t *b, frac16 u)
{
    if (b->cnt < 32767)
        b->cnt++;
    if (b->en) {
        if (u < b->uoff && b->cnt >= b->minon)
            b->en = 0, b->cnt = 0;
    } else if (u > b->uon && b->cnt >= b->minoff) {
        b->en = 1, b->cnt = 0;
        b->nb = (int16_t)(b->nb + 1);
    }
    b->d = b->en ? (u > b->umin ? u : b->umin) : 0;
    return b->d;
}

static int32_t valley(int16_t v, int16_t tdem, int16_t tring)
{
    return (int32_t)tdem + (tring >> 1) + (int32_t)(v - 1) * tring;
}

int16_t mc_qrv(mc_qrv_t *q, int16_t treq, int16_t tdem, int16_t tring)
{
    int16_t n = q->n < 1 ? 1 : q->n > q->nmax ? q->nmax : q->n, k = 1;
    while (k < q->nmax && valley(k, tdem, tring) < treq)
        k++;
    if (k > n || (k < n && (int32_t)treq + q->h <= valley(n - 1, tdem, tring)))
        n = k;
    q->n = n;
    int32_t t = valley(n, tdem, tring);
    q->toff = t > 32767 ? 32767 : (int16_t)t;
    return q->toff;
}

/* floor(65536 / n), n = 2..8 */
const uint16_t mc_shed_tab[9] = {0, 0, 32768, 21845, 16384, 13107, 10922, 9362, 8192};

int16_t mc_shed(mc_shed_t *s, frac16 i, uint16_t *ph)
{
    int32_t nion = (int32_t)s->n * s->ion;
    if (s->n < s->nmax && i > nion) {
        s->n++;
        s->cnt = 0;
    } else if (s->n > 1 && i < nion - s->ion - s->hyst) {
        if (s->cnt < 32767)
            s->cnt++;
        if (s->cnt >= s->dwell) {
            s->n--;
            s->cnt = 0;
        }
    } else
        s->cnt = 0;
    uint16_t per = mc_shed_tab[s->n], a = 0;
    int16_t k;
    for (k = 0; k < s->n; k++) {
        ph[k] = a;
        a += per;
    }
    for (; k < s->nmax; k++)
        ph[k] = 0;
    return s->n;
}

int16_t mc_srllc(mc_srllc_t *s, uint16_t per, int16_t tbd, frac16 i)
{
    if (i > s->ion)
        s->en = 1;
    else if (i < s->ioff)
        s->en = 0;
    if (!s->en) {
        s->ton = s->tmin;
        return 0;
    }
    int32_t t = s->ton, tmax = (int32_t)(per >> 1) - s->tdead;
    if (tbd < 0)
        t -= s->kdn;
    else if (tbd > s->tgt)
        t += s->kup;
    if (t > tmax)
        t = tmax;
    if (t < s->tmin)
        t = s->tmin;
    s->ton = (int16_t)t;
    return s->ton;
}

static frac16 sat16(int32_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

frac16 mc_pffd(mc_pffd_t *p, frac16 vac, frac16 vbus, frac16 iref)
{
    int32_t a = vac < 0 ? -(int32_t)vac : vac;
    frac16 di = sat16((int32_t)iref - p->iprev);
    p->iprev = iref;
    int32_t vl = ((int32_t)p->kl * di) >> 15;
    frac16 r = mc_div(sat16(a - vl), vbus);
    frac16 dff = sat16(32767 - (int32_t)r);
    int32_t d = (((int32_t)p->kff * dff) >> 15) + p->dpi;
    if (d > p->dmax)
        d = p->dmax;
    if (d < p->dmin)
        d = p->dmin;
    return (frac16)d;
}

frac16 mc_pfccap(mc_pfccap_t *c, frac16 vac, frac16 iref)
{
    frac16 d = sat16((int32_t)vac - c->vprev);
    c->vprev = vac;
    int32_t ic = ((int32_t)c->kc * d) >> c->sh;
    int32_t o = vac < 0 ? (int32_t)iref + ic : (int32_t)iref - ic;
    return o < 0 ? 0 : o > 32767 ? 32767 : (frac16)o;
}

frac16 mc_pfcmcm(const mc_pfcmcm_t *c, frac16 vin, frac16 vo, frac16 i)
{
    frac16 dc = (frac16)(32767 - mc_div(vin, vo));
    frac16 g = (frac16)(mc_mul(c->k, i) >> 15);
    int64_t x = (int64_t)2 * mc_mul(mc_div(g, vin), dc) << c->sh;
    frac16 dd = mc_sqrt(x < 0 ? 0 : x > 0x7fffffff ? 0x7fffffff : (frac32)x);
    return dd < dc ? dd : dc;
}

int16_t mc_crm(mc_crm_t *c, frac16 vin, frac16 vo)
{
    int32_t dv = (int32_t)vo - vin, n = (int32_t)c->ton * vin, q = 32767;
    if (dv > 0 && n < dv * 32768)
        q = n / dv;
    int32_t toff = q + c->tzvs;
    c->toff = (int16_t)(toff > 32767 ? 32767 : toff);
    int32_t t = (int32_t)c->ton + c->toff;
    return (int16_t)(t > c->tmax ? c->tmax : t < c->tmin ? c->tmin : t);
}

frac16 mc_fsbb(mc_fsbb_t *c, frac16 vin, frac16 vo)
{
    frac16 a = (frac16)(mc_mul(vo, (frac16)(32767 - c->dmin)) >> 15);
    frac16 b = (frac16)(mc_mul(c->dmax, vin) >> 15);
    if (vin <= 0 || a <= b) {
        c->dboost = c->dmin;
        frac16 d = vin <= 0 ? 0 : mc_div(a, vin);
        return d < 0 ? 0 : d;
    }
    c->dboost = (frac16)(32767 - mc_div(b, vo));
    return c->dmax;
}

static frac16 clamp_duty(int32_t v)
{
    return (frac16)(v < 0 ? 0 : v > 32767 ? 32767 : v);
}

frac16 mc_fcbal(mc_fcbal_t *c, frac16 d, frac16 vfc, frac16 vo)
{
    frac16 e = sat16((int32_t)vfc - (vo >> 1));
    int32_t p = ((int32_t)c->kb * e) >> c->sh;
    p = p > c->dlim ? c->dlim : p < -c->dlim ? -c->dlim : p;
    if (c->i < 0)
        p = -p;
    c->db = clamp_duty((int32_t)d - p);
    return clamp_duty((int32_t)d + p);
}

int16_t mc_clllc(mc_clllc_t *c, frac16 u, frac16 dir)
{
    const mc_clllc_dir_t *p = &c->d[dir < 0];
    c->act = dir < 0;
    int32_t e = (int32_t)u - p->ups;
    if (e >= 0) {
        c->per = sat16(p->pmin + (mc_mul(sat16(e), p->kf) >> 15));
        c->ps = 0;
    } else {
        int32_t ps = mc_mul(sat16(-e), p->kps) >> 15;
        c->ps = (int16_t)(ps > p->psmax ? p->psmax : ps);
        c->per = p->pmin;
    }
    return c->per;
}

int16_t mc_psr(mc_psr_t *c, frac16 v)
{
    if (c->k < 32767)
        c->k++;
    if (c->done)
        return 0;
    if (c->k > c->blank && (int32_t)c->vp - v > c->dth) {
        c->vknee = c->vp;
        c->done = 1;
        return 1;
    }
    c->vp = v;
    return 0;
}
