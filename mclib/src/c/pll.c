/* mc_sccal, mc_ato, mc_abg (see mclib.h). */
#include "dsp_internal.h"
#include "mclib.h"

static frac16 sat16(int64_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

static frac32 sat32(int64_t v)
{
    return v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : (frac32)v;
}

/* One channel of mc_sccal: envelopes, offset o and amplitude a. */
static void sc_env(frac32 *mx, frac32 *mn, frac16 x, frac16 dec, frac16 *o, frac16 *a)
{
    frac32 xx = (frac32)x * 65536L;
    *mx = sat32((int64_t)*mx - dec);
    if (xx > *mx)
        *mx = xx;
    *mn = sat32((int64_t)*mn + dec);
    if (xx < *mn)
        *mn = xx;
    frac16 hi = (frac16)(*mx >> 16), lo = (frac16)(*mn >> 16);
    *o = (frac16)(((int32_t)hi + lo) >> 1);
    *a = (frac16)(((int32_t)hi - lo) >> 1);
}

frac16 mc_sccal(mc_sccal_t *e, frac16 s, frac16 c)
{
    sc_env(&e->mxs, &e->mns, s, e->dec, &e->os, &e->as);
    sc_env(&e->mxc, &e->mnc, c, e->dec, &e->oc, &e->ac);
    frac16 ds = sat16((int32_t)s - e->os), dc = sat16((int32_t)c - e->oc);
    e->theta = dsp_atan2((frac16)(((int32_t)ds * e->ac) >> 15), (frac16)(((int32_t)dc * e->as) >> 15));
    return e->theta;
}

frac16 mc_ato(mc_ato_t *o, frac16 sin_m, frac16 cos_m)
{
    dsp_sincos(o->theta, &o->sc);
    frac16 e = dsp_q30_to_q15(dsp_mul(sin_m, o->sc.cos) - dsp_mul(cos_m, o->sc.sin));
    o->w = dsp_pi(&o->pi, e);
    frac16 step = (frac16)(dsp_mul(o->w, o->kth) >> 15);      /* wraps for -1 * -1 */
    o->theta = (frac16)(uint16_t)((uint16_t)o->theta + (uint16_t)step);
    return o->theta;
}

frac16 mc_abg(mc_abg_t *f, frac16 m)
{
    uint32_t th = (uint32_t)f->th + (uint32_t)f->w + (uint32_t)(f->a >> 1);
    uint32_t w = (uint32_t)f->w + (uint32_t)f->a;
    int16_t e = (int16_t)(uint16_t)((uint16_t)m - (uint16_t)(th >> 16));
    th += (uint32_t)(2 * ((int32_t)f->ka * e));
    f->a = (frac32)((uint32_t)f->a + (uint32_t)((2 * ((int32_t)f->kg * e)) >> f->sg));
    w += (uint32_t)((2 * ((int32_t)f->kb * e)) >> f->sb);
    f->th = (frac32)th;
    f->w = (frac32)w;
    return (frac16)(f->w >> 16);
}
