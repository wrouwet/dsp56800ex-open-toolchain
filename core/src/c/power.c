/* dsp_tj (see dsp.h). */
#include "dsp_internal.h"

static frac16 tj_sat16(int64_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

frac16 dsp_tj(dsp_tj_t *s, frac16 i)
{
    frac16 ia = i == -32768 ? 32767 : (frac16)(i < 0 ? -i : i);
    frac16 i2 = (frac16)(dsp_mul(ia, ia) >> 15);
    int64_t pc = ((int64_t)dsp_mul(s->vce0, ia) + dsp_mul(s->r, i2)) >> 15;
    frac16 p = tj_sat16((int32_t)tj_sat16(pc) + (dsp_mul(s->ksw, ia) >> 15));
    int32_t sum = s->tc;
    s->p = p;
    for (int16_t k = 0; k < 4; k++) {
        frac16 tgt = dsp_q30_to_q15(dsp_mul(s->rth[k], p));
        frac16 d = tj_sat16((int32_t)tgt - (frac16)(s->t[k] >> 16));
        int64_t t = (int64_t)s->t[k] + 2 * (int64_t)s->a[k] * d;
        s->t[k] = t > INT32_MAX ? INT32_MAX : t < INT32_MIN ? INT32_MIN : (frac32)t;
        sum += (frac16)(s->t[k] >> 16);
    }
    s->tj = tj_sat16(sum);
    return s->tj;
}
