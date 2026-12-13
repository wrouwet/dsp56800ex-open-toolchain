/* dsp_sqrt, dsp_dqlimit, dsp_dbeat, dsp_mpc (see dsp.h). */
#include "dsp_internal.h"

frac16 dsp_sqrt(frac32 x)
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

void dsp_dqlimit(dsp_dq_t *v, frac16 max)
{
    frac16 d = v->d > max ? max : v->d < -max ? (frac16)-max : v->d;
    /* q limit = sqrt(max^2 - d^2): both products Q30, the difference >= 0 */
    int32_t room = dsp_mul(max, max) - dsp_mul(d, d);
    frac16 qmax = dsp_sqrt(room * 2);            /* Q30 -> Q31 */
    v->d = d;
    v->q = v->q > qmax ? qmax : v->q < -qmax ? (frac16)-qmax : v->q;
}

static frac16 sat_q30(int64_t s)
{
    s >>= 15;
    return s > 32767 ? 32767 : s < -32768 ? -32768 : (frac16)s;
}

frac16 dsp_dbeat(dsp_dbeat_t *c, frac16 iref, frac16 i, frac16 e)
{
    /* current at the next sample, under the voltage applied now */
    frac16 v = sat_q30(((int64_t)c->up - e) * 32768 - dsp_mul(c->r, i));
    frac16 ip = sat_q30((int64_t)i * 32768 + dsp_mul(c->a, v));
    int32_t d = (int32_t)iref - ip;
    d = d > 32767 ? 32767 : d < -32768 ? -32768 : d;
    /* the voltage that brings it to iref one sample later */
    int64_t s = ((int64_t)dsp_mul(c->g, (frac16)d) << c->sh) + dsp_mul(c->r, ip) + (int64_t)e * 32768;
    return c->up = sat_q30(s);
}

static frac16 mpc_sat(int32_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

int16_t dsp_mpc(dsp_mpc_t *m, frac16 ia, frac16 ib)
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
