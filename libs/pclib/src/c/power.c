/* pc_pmeas, pc_pmeas_get, pc_thd, pc_droop, pc_cccv, pc_prechg, pc_lclad, pc_soc,
 * pc_qi_ce, pc_qi, pc_brown, pc_rcmu, pc_riso, pc_hiccup, pc_lshare,
 * pc_lvrt, pc_apf, pc_cellbal, pc_vshift, pc_dcir, pc_epulse, pc_jeita,
 * pc_chg, pc_pqref, pc_secres, pc_vuf, pc_scap, pc_arcdet, pc_dcinj, pc_soh,
 * pc_sfra, pc_avp, pc_sremu, pc_rocof, pc_sop, pc_sagdet, pc_fan,
 * pc_sstart
 * (see pclib.h). */
#include "dsp_internal.h"
#include "pclib.h"

static frac32 avg(frac32 acc, int32_t x, int16_t sh)
{
    int64_t d = (int64_t)x - acc;               /* up to 2^31: 33 bits */
    return (frac32)(acc + (d >> sh));
}

void pc_pmeas(pc_pmeas_t *m, frac16 v, frac16 i)
{
    m->vv = avg(m->vv, dsp_mul(v, v), m->sh);    /* Q30 */
    m->ii = avg(m->ii, dsp_mul(i, i), m->sh);
    m->vi = avg(m->vi, dsp_mul(v, i), m->sh);
}

static frac16 rms(frac32 ms)
{
    int64_t x = (int64_t)ms * 2;                /* Q30 -> Q31, saturated */
    return dsp_sqrt(x > 2147483647 ? 2147483647 : (frac32)x);
}

void pc_pmeas_get(const pc_pmeas_t *m, pc_power_t *out)
{
    out->vrms = rms(m->vv);
    out->irms = rms(m->ii);
    out->p = dsp_q30_to_q15(m->vi);
}

static int32_t mulr31(int32_t a, int32_t b)
{
    return (int32_t)(((int64_t)a * b + (1LL << 30)) >> 31);
}

static frac16 rms64(int64_t ms)
{
    int64_t x = ms * 2;                         /* Q30 -> Q31, saturated */
    return dsp_sqrt(x > 2147483647 ? 2147483647 : (frac32)x);
}

int16_t pc_thd(pc_thd_t *t, frac16 x, const dsp_sincos_t *sc)
{
    t->sa += dsp_mul(x, sc->sin) >> t->m;
    t->sb += dsp_mul(x, sc->cos) >> t->m;
    t->sq += dsp_mul(x, x) >> t->m;
    if (++t->k < (1 << t->m))
        return 0;
    t->k = 0;
    /* 2 (A^2 + B^2) in Q30 from the Q30 sums: rounded Q31 squares (MPY32 /
     * MAC32 with OMR.R set) times 4 */
    int64_t f2 = 4 * ((int64_t)mulr31(t->sa, t->sa) + mulr31(t->sb, t->sb));
    int64_t h2 = (int64_t)t->sq - f2;
    t->frms = rms64(f2);
    t->rms = rms64(t->sq);
    t->thd = dsp_div(rms64(h2 > 0 ? h2 : 0), t->frms);
    t->sa = t->sb = t->sq = 0;
    return 1;
}

static frac16 droop_one(frac32 *acc, frac16 x, int16_t sh, frac16 x0, frac16 k)
{
    int64_t d = (int64_t)x * 65536 - *acc;
    *acc += (frac32)(d >> sh);
    frac16 m = (frac16)(*acc >> 16);
    return dsp_q30_to_q15(x0 * 32768L - dsp_mul(k, m));
}

void pc_droop(pc_droop_t *d, frac16 p, frac16 q)
{
    d->f = droop_one(&d->pf, p, d->sh, d->f0, d->kp);
    d->v = droop_one(&d->qf, q, d->sh, d->v0, d->kq);
}

frac16 pc_cccv(pc_cccv_t *c, frac16 ev, frac16 ei)
{
    frac16 uv = dsp_pi(&c->piv, ev), ui = dsp_pi(&c->pii, ei);
    if (uv < ui) {
        c->pii.integ = (frac32)uv * 65536;
        return uv;
    }
    c->piv.integ = (frac32)ui * 65536;
    return ui;
}

int16_t pc_prechg(pc_prechg_t *p, frac16 vdc)
{
    int32_t dv = (int32_t)vdc - p->vlast;
    dv = dv > 32767 ? 32767 : dv < -32768 ? -32768 : dv;
    p->vlast = vdc;
    if (p->cnt < 32767)
        p->cnt++;
    if (p->st == 0) {
        if (vdc >= p->vok && dv < p->dvmin)
            p->st = 1, p->cnt = 0;
        else if (p->cnt >= p->tmax)
            p->st = 3;
    } else if (p->st == 1) {
        if (p->cnt >= p->tset)
            p->st = 2;
    } else if (p->st == 2) {
        if (vdc < p->vmin)
            p->st = 0, p->cnt = 0;
    }
    return p->st == 1 || p->st == 2;
}

static frac16 lcl_sat(int32_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

frac16 pc_lclad(pc_lclad_t *a, frac16 uref, frac16 vc)
{
    frac16 dv = lcl_sat((int32_t)vc - a->vprev);
    a->vprev = vc;
    frac16 icr = lcl_sat(((int32_t)a->kc * dv) >> 12);
    a->icf += (frac32)((((int64_t)icr << 16) - a->icf) >> a->sh);
    frac16 ic = (frac16)(a->icf >> 16);
    return lcl_sat((int32_t)uref - (((int32_t)a->kd * ic) >> 12));
}

static int64_t soc_clamp(int64_t q)
{
    return q < 0 ? 0 : q > 0x7fffffffL ? 0x7fffffffL : q;
}

frac16 pc_soc(pc_soc_t *s, frac16 i, frac16 v)
{
    int64_t q = soc_clamp((int64_t)s->soc + 2 * (int64_t)s->k * i);
    int32_t ai = i < 0 ? -(int32_t)i : i;
    if (ai < s->irest) {
        if (s->cnt < 32767)
            s->cnt++;
    } else
        s->cnt = 0;
    if (s->cnt >= s->nrest) {
        frac16 so = dsp_lut1d(s->tab, v, s->n);
        frac16 e = lcl_sat((int32_t)so - (frac16)(q >> 16));
        q = soc_clamp(q + 2 * (int32_t)s->kocv * e);
    }
    s->soc = (frac32)q;
    return (frac16)(q >> 16);
}

static int32_t qi_sat16(int32_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : v;
}

void pc_qi_ce(pc_qi_t *c, int16_t ce, frac16 ia)
{
    c->id = (frac16)qi_sat16(ia + (((int32_t)ia * ce) >> 7));
    c->ip = 0;
    c->ep = (frac16)qi_sat16((int32_t)c->id - ia);
}

frac16 pc_qi(pc_qi_t *c, frac16 ia)
{
    int32_t e = qi_sat16((int32_t)c->id - ia), de = qi_sat16(e - c->ep);
    c->ep = (frac16)e;
    int64_t v = 2 * (int64_t)c->kp * e + 2 * (int64_t)c->kd * de;
    v = v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : v;
    for (int16_t k = 0; k < c->sh; k++) {
        v *= 2;
        v = v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : v;
    }
    int64_t i = (int64_t)c->ip + 2 * (int64_t)c->ki * e, im = (int64_t)c->mi << 16;
    c->ip = (frac32)(i > im ? im : i < -im ? -im : i);
    int32_t pid = (int32_t)(v >> 16) + (c->ip >> 16);
    pid = pid > c->mpid ? c->mpid : pid < -c->mpid ? -c->mpid : pid;
    int32_t o = c->op + ((-(int32_t)c->sv * pid) >> 15);
    c->op = (frac16)(o > c->opmax ? c->opmax : o < c->opmin ? c->opmin : o);
    return c->op;
}

int16_t pc_brown(pc_brown_t *c, frac16 v)
{
    frac16 a = v < 0 ? (v == -32768 ? 32767 : (frac16)-v) : v;
    if (c->cnt < 32767)
        c->cnt++;
    if (a > c->pk)
        c->pk = a;
    int16_t s = c->sgn;
    if (v > c->vz)
        s = 1;
    else if ((int32_t)v < -(int32_t)c->vz)
        s = 0;
    if (s != c->sgn) {
        c->sgn = s;
        c->vpk = c->pk;
        c->pk = 0;
        c->cnt = 0;
        if (!(c->ok ? c->vpk < c->voff : c->vpk >= c->von))
            c->hc = 0;
        else if (++c->hc >= c->nh) {
            c->ok = !c->ok;
            c->hc = 0;
        }
    }
    c->low = a < c->vlow ? (c->low < 32767 ? c->low + 1 : 32767) : 0;
    if (c->cnt >= c->tmax) {
        c->ok = 0;
        c->hc = 0;
    }
    return c->ok | (c->low >= c->tdrop) << 1;
}

int16_t pc_rcmu(pc_rcmu_t *c, frac16 i)
{
    frac16 ref = 32767;
    for (int16_t k = 0; k <= c->m; k++)
        if (c->ring[k] < ref)
            ref = c->ring[k];
    c->ring[c->idx] = i;
    c->idx = (c->idx + 1) & c->m;
    int32_t jump = (int32_t)i - ref;
    jump = jump > 32767 ? 32767 : jump < -32768 ? -32768 : jump;
    for (int16_t j = 0; j < 4; j++) {
        int32_t x = j < 3 ? jump : i;
        c->cnt[j] = x > c->thr[j] ? (c->cnt[j] < 32767 ? c->cnt[j] + 1 : 32767) : 0;
        if (c->cnt[j] >= c->nt[j])
            c->trip |= 1 << j;
    }
    return c->trip;
}

static frac16 riso_q(int64_t n, int64_t d, int16_t rsh)
{
    if (n <= 0)
        return 0;
    d <<= rsh;
    return n >= d ? 32767 : (frac16)((n << 15) / d);
}

frac16 pc_riso(const frac16 *v, int16_t rsh, frac16 *r)
{
    int64_t det2 = 2 * ((int64_t)v[1] * v[2] - (int64_t)v[0] * v[3]);
    int32_t u1 = (int32_t)v[0] + v[1], u2 = (int32_t)v[2] + v[3];
    u1 = u1 > 32767 ? 32767 : u1;
    u2 = u2 > 32767 ? 32767 : u2;
    r[0] = riso_q(det2, 2 * (int64_t)v[3] * u1, rsh);
    r[1] = riso_q(det2, 2 * (int64_t)v[0] * u2, rsh);
    return r[0] < r[1] ? r[0] : r[1];
}

frac16 pc_hiccup(pc_hiccup_t *c, frac16 i, frac16 vref)
{
    if (c->st == 1) {
        if (++c->cnt >= c->toff) {
            c->st = 0;
            c->cnt = c->oc = 0;
        }
        c->ref = 0;
        return 0;
    }
    if (c->st != 0)
        return 0;
    if (i > c->ilim) {
        if (++c->oc >= c->nocp) {
            c->st = ++c->ntry > c->nretry ? 2 : 1;
            c->cnt = c->oc = 0;
            c->ref = 0;
            return 0;
        }
    } else
        c->oc = 0;
    if (c->cnt < 32767)
        c->cnt++;
    if (c->cnt >= c->tok)
        c->ntry = 0;
    int32_t r = (int32_t)c->ref + c->step;
    c->ref = (frac16)(r > vref ? vref : r);
    return c->ref;
}

frac16 pc_lshare(pc_lshare_t *c, frac16 iown, frac16 ibus)
{
    int32_t e = (int32_t)ibus - iown;
    e = e > 32767 ? 32767 : e < -32768 ? -32768 : e;
    int32_t a = e < 0 ? -e : e;
    a = a > 32767 ? 32767 : a;
    c->cnt = a > c->ef ? (c->cnt < 32767 ? c->cnt + 1 : 32767) : 0;
    if (c->cnt >= c->nf)
        c->fault = 1;
    if (a <= c->db)
        e = 0;
    int64_t t = (int64_t)c->t + 2 * (int64_t)c->ki * e, hi = (int64_t)c->tmax << 16, lo = (int64_t)c->tmin << 16;
    t = t > hi ? hi : t;
    t = t < lo ? lo : t;
    c->t = (frac32)t;
    return (frac16)(c->t >> 16);
}

int16_t pc_lvrt(pc_lvrt_t *c, frac16 u, dsp_dq_t *i)
{
    int32_t dv = (int32_t)u - c->un;
    dv = dv > 32767 ? 32767 : dv < -32768 ? -32768 : dv;
    int32_t a = dv < 0 ? -dv : dv;
    if ((a > 32767 ? 32767 : a) > c->db) {
        int32_t e = dv > 0 ? dv - c->db : dv + c->db;
        int64_t v = 2 * (int64_t)c->k * e;      /* 2^31 for -1 * -1 */
        for (int16_t n = 0; n < c->sh; n++) {
            v *= 2;
            v = v > 2147483647 ? 2147483647 : v < -2147483647 - 1 ? -2147483647 - 1 : v;
        }
        v = ((int64_t)i->q << 16) - v;
        v = v > 2147483647 ? 2147483647 : v < -2147483647 - 1 ? -2147483647 - 1 : v;
        dsp_dq_t s = {(frac16)(v >> 16), i->d};  /* q first: q priority */
        dsp_dqlimit(&s, c->imax);
        i->q = s.d;
        i->d = s.q;
        c->ilim = i->d < 0 ? (frac16)-i->d : i->d;
        c->fault = 1;
    } else {
        int32_t l = (int32_t)c->ilim + c->rr;
        c->ilim = l > c->imax ? c->imax : (frac16)l;
        i->d = i->d > c->ilim ? c->ilim : i->d < -c->ilim ? (frac16)-c->ilim : i->d;
        dsp_dqlimit(i, c->imax);
        c->fault = 0;
    }
    return c->fault;
}

static frac16 apf_hi(int64_t a)                /* sat16(sat32(a) >> 16) */
{
    a = a > 2147483647 ? 2147483647 : a < -2147483647 - 1 ? -2147483647 - 1 : a;
    return (frac16)(a >> 16);
}

static frac16 apf_div(int64_t n, frac16 d)      /* n Q30 / d Q15 as dsp_ripple */
{
    uint64_t m = n < 0 ? (uint64_t)-n : (uint64_t)n;
    if (m == 0)
        return 0;
    uint32_t q = d < 2 || m >= (uint64_t)d << 15 ? 32768 : (uint32_t)(m / (uint16_t)d);
    if (n < 0)
        return (frac16)(-(int32_t)q);
    return q > 32767 ? 32767 : (frac16)q;
}

void pc_apf(pc_apf_t *c, const frac16 *x, dsp_2ph_t *ic)
{
    int64_t va = x[0], vb = x[1], ia = x[2], ib = x[3];
    c->p = apf_hi(2 * (va * ia + vb * ib));
    c->q = apf_hi(2 * (vb * ia - va * ib));
    int64_t d = ((int64_t)c->p << 16) - c->pbar;
    c->pbar = (frac32)(c->pbar + (d >> c->sh));
    int32_t pc = (int32_t)c->pdc - c->p + (c->pbar >> 16);
    pc = pc > 32767 ? 32767 : pc < -32768 ? -32768 : pc;
    int32_t qc = c->q == -32768 ? 32767 : -c->q;
    c->d = apf_hi(2 * (va * va + vb * vb));
    ic->alpha = apf_div(va * pc + vb * qc, c->d);
    ic->beta = apf_div(vb * pc - va * qc, c->d);
}

uint16_t pc_cellbal(pc_cellbal_t *c, const frac16 *v)
{
    frac16 vmin = v[0];
    for (int16_t k = 1; k < c->n; k++)
        vmin = v[k] < vmin ? v[k] : vmin;
    c->vmin = vmin;
    uint16_t want = 0, bit = 1;
    if (vmin >= c->vlow)
        for (int16_t k = 0; k < c->n; k++, bit <<= 1)
            if ((int32_t)v[k] - vmin > (c->mask & bit ? c->thoff : c->thon))
                want |= bit;
    c->mask = 0;
    c->nsel = 0;
    while (want && c->nsel < c->nmax) {
        int32_t bd = -32768;
        uint16_t bb = 0;
        bit = 1;
        for (int16_t k = 0; k < c->n; k++, bit <<= 1)
            if ((want & bit) && (int32_t)v[k] - vmin > bd) {
                bd = (int32_t)v[k] - vmin;
                bb = bit;
            }
        c->mask |= bb;
        want &= (uint16_t)~(bb | (uint16_t)(bb << 1) | bb >> 1);
        c->nsel++;
    }
    return c->mask;
}

int16_t pc_vshift(pc_vshift_t *c, int16_t p)
{
    if (p <= 0 || p >= 32767) {
        c->cnt = 0;
        c->dth = 0;
        return c->trip;
    }
    if (!c->cnt) {
        c->pref = (frac32)((int32_t)p * 65536);
        c->cnt = 1;
        c->dth = 0;
        return c->trip;
    }
    frac16 pr = (frac16)(c->pref >> 16);
    c->dth = apf_div(((int64_t)p - pr) * 65536, pr);
    if (c->cnt >= c->narm && (c->dth < 0 ? -(int32_t)c->dth : c->dth) > c->thr)
        c->trip = 1;
    if (c->cnt < 32767)
        c->cnt++;
    int64_t d = (int64_t)p * 65536 - c->pref;
    c->pref = (frac32)(c->pref + (d >> c->sh));
    return c->trip;
}

frac16 pc_dcir(pc_dcir_t *c, frac16 v, frac16 i)
{
    int32_t dv = (int32_t)v - c->vp, di = (int32_t)i - c->ip;
    dv = dv > 32767 ? 32767 : dv < -32768 ? -32768 : dv;
    di = di > 32767 ? 32767 : di < -32768 ? -32768 : di;
    c->vp = v;
    c->ip = i;
    if ((di < 0 ? -di : di) >= c->dimin) {
        frac16 r1 = dsp_div((frac16)dv, (frac16)di);
        if (r1 >= 0 && r1 <= c->rmax) {
            int64_t d = ((int64_t)r1 << 16) - c->r;
            c->r = (frac32)(c->r + (d >> c->sh));
            if (c->n < 32767)
                c->n++;
        }
    }
    return (frac16)(c->r >> 16);
}

int16_t pc_epulse(pc_epulse_t *c, frac16 p)
{
    if ((p < 0 ? -(int32_t)p : p) > c->pcreep)
        c->acc += p;
    if (c->acc >= c->eq) {
        c->acc -= c->eq;
        c->out = 1;
        c->cnt = c->tw;
    } else if (c->acc <= -c->eq) {
        c->acc += c->eq;
        c->out = -1;
        c->cnt = c->tw;
    } else if (c->cnt > 0 && --c->cnt == 0)
        c->out = 0;
    return c->out;
}

frac16 pc_jeita(pc_jeita_t *c, frac16 t)
{
    int16_t z = c->z;
    while (z < 4 && t > (int32_t)c->th[z] + c->h)
        z++;
    while (z > 0 && t < (int32_t)c->th[z - 1] - c->h)
        z--;
    c->z = z;
    c->vlim = c->v[z];
    return c->i[z];
}

frac16 pc_chg(pc_chg_t *c, frac16 v, frac16 i)
{
    if (c->st == 2) {
        if (v >= c->vrch)
            return 0;
        c->st = 1;                              /* recharge */
        c->cnt = 0;
        c->t = 0;
    }
    if (c->st == 3)
        return 0;
    if (c->t < 32767)
        c->t++;
    if (c->t > c->tmax) {
        c->st = 3;
        return 0;
    }
    if (c->st == 0) {
        if (v < c->vpre)
            return c->ipre;
        c->st = 1;
        c->cnt = 0;
    }
    if (v < c->vpre) {
        c->st = 0;
        return c->ipre;
    }
    if (i < c->iterm) {
        if (++c->cnt >= c->nterm) {
            c->st = 2;
            return 0;
        }
    } else
        c->cnt = 0;
    return c->ichg;
}

void pc_pqref(const pc_pqref_t *c, const dsp_dq_t *v, dsp_dq_t *i)
{
    int64_t vd = v->d, vq = v->q, d2 = 2 * (vd * vd + vq * vq);
    frac16 d = (frac16)((d2 > 2147483647 ? 2147483647 : d2) >> 16);
    i->d = apf_div(vd * c->p + vq * c->q, d);
    i->q = apf_div(vq * c->p - vd * c->q, d);
    if (c->qprio) {
        dsp_dq_t s = {i->q, i->d};
        dsp_dqlimit(&s, c->imax);
        i->d = s.q;
        i->q = s.d;
    } else
        dsp_dqlimit(i, c->imax);
}

static frac32 sec_int(frac32 x, frac16 k, frac16 nom, frac16 meas, frac16 lim)
{
    int32_t e = (int32_t)nom - meas;
    e = e > 32767 ? 32767 : e < -32768 ? -32768 : e;
    int64_t y = (int64_t)x + 2 * (int64_t)k * e, hi = (int64_t)lim * 65536;
    y = y > hi ? hi : y;
    y = y < -hi ? -hi : y;
    return (frac32)y;
}

frac16 pc_secres(pc_secres_t *c, frac16 f, frac16 v)
{
    if (c->en) {
        c->df = sec_int(c->df, c->kf, c->fn, f, c->lim);
        c->dv = sec_int(c->dv, c->kv, c->vn, v, c->lim);
    } else
        c->df = c->dv = 0;
    c->dvo = (frac16)(c->dv >> 16);
    return (frac16)(c->df >> 16);
}

static frac16 vuf_mag(const dsp_2ph_t *x)
{
    int64_t s = 2 * ((int64_t)x->alpha * x->alpha + (int64_t)x->beta * x->beta);
    return dsp_sqrt((frac32)(s > 2147483647 ? 2147483647 : s));
}

frac16 pc_vuf(pc_vuf_t *c, const dsp_2ph_t *pos, const dsp_2ph_t *neg)
{
    frac16 mp = vuf_mag(pos), mn = vuf_mag(neg), u = dsp_div(mn, mp);
    int64_t d = ((int64_t)u << 16) - c->uf;
    c->uf = (frac32)(c->uf + (d >> c->sh));
    frac16 uf = (frac16)(c->uf >> 16);
    if (uf > c->thr) {
        if (c->cnt < 32767)
            c->cnt++;
        if (c->cnt >= c->n)
            c->trip = 1;
    } else
        c->cnt = 0;
    return uf;
}

static frac16 sat_hi(int64_t a)                 /* sat16(sat32(a) >> 16) */
{
    a = a > 2147483647 ? 2147483647 : a < -2147483647 - 1 ? -2147483647 - 1 : a;
    return (frac16)(a >> 16);
}

frac16 pc_scap(pc_scap_t *c, frac16 v)
{
    frac16 v2 = sat_hi(2 * (int64_t)v * v);
    int32_t e = (int32_t)v2 - c->vmin2;
    e = e > 32767 ? 32767 : e < -32768 ? -32768 : e;
    int64_t s = 2 * (int64_t)c->k * e * (1 << c->sh);
    s = s > 2147483647 ? 2147483647 : s;
    s = s < 0 ? 0 : s;
    c->plim = sat_hi(2 * (int64_t)v * c->imax);
    return (frac16)(s >> 16);
}

int16_t pc_arcdet(pc_arcdet_t *c, frac16 x)
{
    int32_t a = x < 0 ? -(int32_t)x : x;
    c->acc = (int32_t)((uint32_t)c->acc + (uint32_t)(a > 32767 ? 32767 : a));
    if (++c->n < c->nf)
        return c->trip;
    c->n = 0;
    int32_t e = c->acc >> c->sh;
    c->e = (frac16)(e > 32767 ? 32767 : e < -32768 ? -32768 : e);
    c->acc = 0;
    int64_t t = ((int64_t)c->floor << 16) + 2 * (int64_t)c->k * (frac16)(c->base >> 16) * (1 << c->ks);
    t = t > 2147483647 ? 2147483647 : t < -2147483647 - 1 ? -2147483647 - 1 : t;
    if (c->e > (frac16)(t >> 16)) {
        if (c->cnt < 32767)
            c->cnt++;
    } else {
        if (c->cnt > 0)
            c->cnt--;
        int64_t d = ((int64_t)c->e << 16) - c->base;
        c->base = (frac32)(c->base + (d >> c->shb));
    }
    if (c->cnt >= c->ntrip)
        c->trip = 1;
    return c->trip;
}

frac16 pc_dcinj(pc_dcinj_t *d, frac16 x)
{
    d->acc += x;
    if (++d->k < (int32_t)1 << d->m)
        return (frac16)(d->u >> 16);
    d->k = 0;
    d->dc = (frac16)(d->acc >> d->m);
    d->acc = 0;
    int64_t u = (int64_t)d->u - 2 * (int64_t)d->ki * d->dc;
    int64_t lim = (int64_t)d->umax << 16;
    d->u = (frac32)(u > lim ? lim : u < -lim ? -lim : u);
    int32_t a = d->dc < 0 ? -(int32_t)d->dc : d->dc;
    if (a > d->dclim) {
        if (d->cnt < 32767)
            d->cnt++;
    } else
        d->cnt = 0;
    if (d->cnt >= d->ntrip)
        d->trip = 1;
    return (frac16)(d->u >> 16);
}

frac16 pc_soh(pc_soh_t *h, frac16 i, int16_t rest, frac16 s)
{
    h->q = (int32_t)((uint32_t)h->q + (uint32_t)(int32_t)i);
    if (!rest)
        return h->soh;
    if (!h->valid) {
        h->s0 = s;
        h->valid = 1;
        h->q = 0;
        return h->soh;
    }
    int32_t ds = (int32_t)s - h->s0;
    if ((ds < 0 ? -ds : ds) < h->dsmin)
        return h->soh;
    h->s0 = s;
    int32_t qh = h->q >> h->sh;
    qh = qh > 32767 ? 32767 : qh < -32768 ? -32768 : qh;
    frac16 est = dsp_div((frac16)qh, (frac16)ds);
    h->est = est;
    if (est > 0) {
        h->soh = (frac16)(h->soh + ((est - h->soh) >> h->kf));
        if (h->n < 32767)
            h->n++;
    }
    h->q = 0;
    return h->soh;
}

static frac32 sfra_acc(frac32 acc, frac16 x, frac16 w, int16_t sh)
{
    int64_t v = (int64_t)acc + ((2 * (int64_t)x * w) >> sh);
    return (frac32)(v > 2147483647 ? 2147483647 : v < -2147483647 - 1 ? -2147483647 - 1 : v);
}

frac16 pc_sfra(pc_sfra_t *s, frac16 x1, frac16 x2)
{
    if (s->done)
        return 0;
    dsp_sincos(s->th, &s->sc);
    frac16 d = (frac16)(((int32_t)s->amp * s->sc.sin) >> 15);
    if (s->cnt >= s->nskip) {
        s->s1 = sfra_acc(s->s1, x1, s->sc.sin, s->sh);
        s->c1 = sfra_acc(s->c1, x1, s->sc.cos, s->sh);
        s->s2 = sfra_acc(s->s2, x2, s->sc.sin, s->sh);
        s->c2 = sfra_acc(s->c2, x2, s->sc.cos, s->sh);
    }
    if (++s->cnt == s->nskip + s->n)
        s->done = 1;
    s->th = (frac16)(uint16_t)((uint16_t)s->th + (uint16_t)s->dth);
    return d;
}

static frac16 sfra_hi(frac32 v, int16_t k)
{
    int32_t w = k >= 0 ? (int32_t)((uint32_t)v << k) : v >> -k;
    return (frac16)(w >> 16);
}

void pc_sfra_get(const pc_sfra_t *s, pc_sfra_res_t *r)
{
    const frac32 v[4] = {s->s1, s->c1, s->s2, s->c2};
    uint32_t m = 0;
    for (int16_t i = 0; i < 4; i++) {
        uint32_t a = v[i] < 0 ? 0u - (uint32_t)v[i] : (uint32_t)v[i];
        if (a > m)
            m = a;
    }
    int16_t k = 0;
    if (m == 0) {
        r->m1 = r->m2 = r->ph = r->k = 0;
        return;
    }
    while (m >= (uint32_t)1 << 30) {
        m >>= 1;
        k--;
    }
    while (m < (uint32_t)1 << 29) {
        m <<= 1;
        k++;
    }
    frac16 hs1 = sfra_hi(v[0], k), hc1 = sfra_hi(v[1], k), hs2 = sfra_hi(v[2], k), hc2 = sfra_hi(v[3], k);
    r->m1 = dsp_sqrt(2 * ((int32_t)hs1 * hs1 + (int32_t)hc1 * hc1));
    r->m2 = dsp_sqrt(2 * ((int32_t)hs2 * hs2 + (int32_t)hc2 * hc2));
    r->ph = (frac16)(uint16_t)((uint16_t)dsp_atan2(hc2, hs2) - (uint16_t)dsp_atan2(hc1, hs1));
    r->k = k;
}

frac16 pc_avp(pc_avp_t *a, frac16 io)
{
    a->il = (frac32)(a->il + (((int64_t)io * 65536 - a->il) >> a->sh));
    int32_t t = a->vnom - (((int32_t)a->rll * (frac16)(a->il >> 16)) >> 15);
    t = t > a->vmax ? a->vmax : t < a->vmin ? a->vmin : t;
    int32_t d = t - a->v;
    d = d > a->slew ? a->slew : d < -a->slew ? -a->slew : d;
    a->v = (frac16)(a->v + d);
    return a->v;
}

static frac16 sre_sat16(int32_t v)
{
    return (frac16)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
}

int16_t pc_sremu(pc_sremu_t *s, int16_t ton, frac16 vin, frac16 vout)
{
    int32_t tmax = (int32_t)s->period - ton - s->tdt;
    if (tmax < 0)
        tmax = 0;
    frac16 vup = s->mode ? vin : sre_sat16((int32_t)vin - vout);
    frac16 vdn = s->mode ? sre_sat16((int32_t)vout - vin) : vout;
    int32_t t;
    if (vdn < 2)
        t = tmax;
    else if (vup <= 0 || ton <= 0)
        t = 0;
    else {
        int32_t m = (int32_t)ton * vup;
        int32_t q = m >= (int32_t)vdn * 32768 ? 32767 : m / vdn;
        t = ((int32_t)s->k * q) >> 15;
    }
    s->dcm = t < tmax;
    s->tsr = (int16_t)(t < tmax ? t : tmax);
    return s->tsr;
}

frac16 pc_rocof(pc_rocof_t *r, frac16 f)
{
    int64_t x = (int64_t)f * 65536;
    r->fl = (frac32)(r->fl + ((x - r->fl) >> r->sh));
    frac16 d = sre_sat16((int32_t)((x - r->fl) >> 16));
    r->d = d;
    int32_t a = d < 0 ? -(int32_t)d : d;
    if (a > r->thr) {
        if (r->cnt < 32767)
            r->cnt++;
    } else
        r->cnt = 0;
    if (r->cnt >= r->n)
        r->trip = 1;
    return d;
}

static int16_t sop_q(frac16 dv, frac16 r)
{
    if (dv <= 0)
        return 0;
    if (r < 2 || dv >= r)
        return 32767;
    return (int16_t)(((int32_t)dv << 15) / r);
}

frac16 pc_sop(pc_sop_t *s, frac16 ocv, frac16 r)
{
    int16_t qd = sop_q(sre_sat16((int32_t)ocv - s->vmin), r);
    int16_t qc = sop_q(sre_sat16((int32_t)s->vmax - ocv), r);
    s->idis = qd < s->idmax ? qd : s->idmax;
    s->ichg = qc < s->icmax ? qc : s->icmax;
    frac16 vd = sre_sat16((int32_t)ocv - (((int32_t)s->idis * r) >> 15));
    frac16 vc = sre_sat16((int32_t)ocv + (((int32_t)s->ichg * r) >> 15));
    s->pdis = (frac16)(((int32_t)s->idis * vd) >> 15);
    s->pchg = (frac16)(((int32_t)s->ichg * vc) >> 15);
    return s->idis;
}

int16_t pc_sagdet(pc_sagdet_t *d, frac16 v, frac16 vexp)
{
    int32_t dev = (int32_t)v - vexp;
    if (dev < 0)
        dev = -dev;
    if (dev > d->dmax) {
        if (d->cf < 32767)
            d->cf++;
    } else
        d->cf = 0;
    if (d->cf >= d->nf)
        d->trip |= 1;
    int64_t p = 2 * (int64_t)v * v;
    if (p > 2147483647)
        p = 2147483647;
    d->ms = (int32_t)(d->ms + ((p - d->ms) >> d->sh));
    int16_t m = (int16_t)(d->ms >> 16);
    int16_t lq = (int16_t)((2 * (int32_t)d->lo * d->lo) >> 16);
    int16_t hq = (int16_t)((2 * (int32_t)d->hi * d->hi) >> 16);
    int16_t out = m < lq ? 2 : m > hq ? 4 : 0;
    if (out) {
        if (d->cs < 32767)
            d->cs++;
    } else
        d->cs = 0;
    if (d->cs >= d->ns)
        d->trip |= out;
    return d->trip;
}

frac16 pc_fan(pc_fan_t *f, frac16 t, frac16 spd)
{
    if (!f->on) {
        if (t >= f->ton) {
            f->on = 1;
            f->kc = f->nkick;
        }
    } else if (t < f->toff) {
        f->on = 0;
        f->kc = 0;
    }
    if (!f->on) {
        f->cnt = 0;
        f->d = 0;
        return 0;
    }
    frac16 x = (frac16)qi_sat16((int32_t)t - f->tlo);
    int64_t pv = ((int64_t)f->kp * x * 2 * ((int64_t)1 << f->sh)) >> 16;
    frac16 v = (frac16)(pv > 32767 ? 32767 : pv < -32768 ? -32768 : pv);
    int32_t tgt = qi_sat16((int32_t)f->dmin + v);
    if (tgt < f->dmin)
        tgt = f->dmin;
    if (f->kc > 0) {
        f->kc--;
        f->cnt = 0;
        f->d = f->dkick;
        return f->d;
    }
    int32_t e = tgt - f->d;
    if (e > f->step)
        e = f->step;
    else if (e < -(int32_t)f->step)
        e = -(int32_t)f->step;
    f->d = (frac16)qi_sat16((int32_t)f->d + e);
    if (spd < f->smin) {
        if (f->cnt < 32767)
            f->cnt++;
    } else
        f->cnt = 0;
    if (f->cnt >= f->nst)
        f->fault = 1;
    return f->d;
}

frac16 pc_sstart(pc_sstart_t *s, int16_t en, frac16 vo)
{
    if (!en) {
        s->st = s->ref = s->cnt = s->pg = s->sr = s->fault = 0;
        return 0;
    }
    if (vo > s->vov && s->st != 3) {
        s->st = 3;
        s->fault = 1;
    }
    switch (s->st) {
    case 0:
        s->ref = vo < 0 ? 0 : vo > s->vref ? s->vref : vo;
        s->st = 1;
        s->cnt = s->ucnt = 0;
        break;
    case 1: {
        int32_t r = (int32_t)s->ref + s->step;
        if (r >= s->vref) {
            r = s->vref;
            s->st = 2;
            s->cnt = 0;
        }
        s->ref = (frac16)r;
        break;
    }
    case 2: {
        int32_t d = (int32_t)vo - s->vref;
        if ((d < 0 ? -d : d) <= s->win) {
            if (s->cnt < s->npg)
                s->cnt++;
        } else
            s->cnt = 0;
        if (vo < s->vuv) {
            if (s->ucnt < 32767)
                s->ucnt++;
            if (s->ucnt >= s->nuv) {
                s->st = 3;
                s->fault = 2;
            }
        } else
            s->ucnt = 0;
        break;
    }
    }
    if (s->st == 3)
        s->ref = s->cnt = 0;
    s->pg = s->st == 2 && s->cnt >= s->npg;
    s->sr = s->st == 2 || (s->st == 1 && s->ref > vo);
    return s->ref;
}
