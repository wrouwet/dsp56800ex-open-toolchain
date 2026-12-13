/* dsp_capmon (see dsp.h). */
#include "dsp_internal.h"

static int32_t sat32l(int64_t v)
{
    return v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : (int32_t)v;
}

static frac16 sat16_hi(int64_t a)
{
    a = a > INT32_MAX ? INT32_MAX : a < INT32_MIN ? INT32_MIN : a;
    return (frac16)(a >> 16);
}

static frac16 clamp16l(int64_t v)
{
    return (frac16)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
}

frac16 dsp_capmon(dsp_capmon_t *c, frac16 v, frac16 ic)
{
    frac16 d = clamp16l((int64_t)clamp16l((int32_t)v - c->vp) << c->sh);
    c->vp = v;
    frac16 s1 = (frac16)(((int32_t)ic + c->ip) >> 1), s2 = clamp16l((int32_t)ic - c->ip);
    c->ip = ic;
    frac16 p = sat16_hi(2 * (int64_t)(c->a >> 16) * s1 + 2 * (int64_t)(c->b >> 16) * s2);
    frac16 e = clamp16l((int32_t)d - p);
    frac16 g = (frac16)((2 * (int32_t)c->mu * e + 32768) >> 16);
    c->a = sat32l((int64_t)c->a + 2 * (int32_t)g * s1);
    c->b = sat32l((int64_t)c->b + 2 * (int32_t)g * s2);
    return e;
}
