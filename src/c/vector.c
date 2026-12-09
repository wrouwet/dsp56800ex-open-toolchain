/* Square root, dq vector limit and dq decoupling (see mclib.h). */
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
