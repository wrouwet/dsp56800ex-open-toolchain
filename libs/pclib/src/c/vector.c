/* pc_vimp (see pclib.h). */
#include "dsp_internal.h"
#include "pclib.h"

static frac16 sat_q30(int64_t s)
{
    s >>= 15;
    return s > 32767 ? 32767 : s < -32768 ? -32768 : (frac16)s;
}

frac16 pc_vimp(const pc_vimp_t *z, const dsp_dq_t *i, dsp_dq_t *v)
{
    int64_t s = 2 * ((int64_t)dsp_mul(i->d, i->d) + dsp_mul(i->q, i->q));
    frac16 mag = dsp_sqrt((frac32)(s > INT32_MAX ? INT32_MAX : s));
    int32_t e = (int32_t)mag - z->ith;
    if (e < 0)
        e = 0;
    frac16 r = sat_q30(((int64_t)z->rv << 15) + dsp_mul(z->kr, (frac16)e));
    frac16 x = sat_q30(((int64_t)z->xv << 15) + dsp_mul(z->kx, (frac16)e));
    frac16 vd = sat_q30(((int64_t)v->d << 15) - dsp_mul(r, i->d) + dsp_mul(x, i->q));
    v->q = sat_q30(((int64_t)v->q << 15) - dsp_mul(r, i->q) - dsp_mul(x, i->d));
    v->d = vd;
    return mag;
}
