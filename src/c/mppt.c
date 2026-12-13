/* Maximum power point tracking, global scan (see mclib.h). */
#include "mc_internal.h"

frac16 mc_mppt_po(mc_mppt_t *m, frac16 v, frac16 i)
{
    frac16 p = mc_q30_to_q15(mc_mul(v, i));
    int32_t vref = m->vref;
    if (p != m->pprev) {
        int32_t s = p > m->pprev ? m->step : -m->step;
        if (!(v > m->vprev))
            s = -s;
        vref += s;
    }
    vref = vref > m->vmax ? m->vmax : vref < m->vmin ? m->vmin : vref;
    m->vref = (frac16)vref;
    m->pprev = p;
    m->vprev = v;
    return m->vref;
}

frac16 mc_mppt_ic(mc_mppt_t *m, frac16 v, frac16 i)
{
    frac16 ip = m->pprev, vp = m->vprev;        /* pprev holds the previous I */
    int32_t vref = m->vref;
    if (v == vp) {
        if (i != ip)
            vref += i > ip ? m->step : -m->step;
    } else {
        int64_t s = 2 * (int64_t)i * v - (int64_t)ip * v - (int64_t)i * vp;
        if (v < vp)
            s = -s;
        if (s > 0)
            vref += m->step;
        else if (s < 0)
            vref -= m->step;
    }
    vref = vref > m->vmax ? m->vmax : vref < m->vmin ? m->vmin : vref;
    m->vref = (frac16)vref;
    m->pprev = i;
    m->vprev = v;
    return m->vref;
}

frac16 mc_gscan(mc_gscan_t *c, frac16 v, frac16 i, frac16 vtrk)
{
    int64_t pp = 2 * (int64_t)v * i;
    frac32 p = (frac32)(pp > 2147483647 ? 2147483647 : pp);
    if (!c->st) {
        if (++c->tcnt < c->tper)
            return vtrk;
        c->st = 1;
        c->tcnt = 0;
        c->pbest = p;
        c->vbest = vtrk;
        c->vs = c->vstart;
        return c->vs;
    }
    if (p > c->pbest) {
        c->pbest = p;
        c->vbest = c->vs;
    }
    int32_t n = (int32_t)c->vs - c->vstep;
    if (n < c->vstop) {
        c->st = 0;
        c->tcnt = 0;
        return c->vbest;
    }
    c->vs = (frac16)n;
    return c->vs;
}
