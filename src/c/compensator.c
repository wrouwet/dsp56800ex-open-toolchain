/* 2P2Z and 3P3Z compensators (see mclib.h). The sum is kept in 64 bits:
 * on the 56800EX it fits the 36-bit accumulator (up to 7 terms of 2^30). */
#include "mc_internal.h"

static frac16 finish(int64_t s, frac16 upper, frac16 lower)
{
    s >>= 14;                                   /* Q29 -> Q15 */
    frac16 y = s > 32767 ? 32767 : s < -32768 ? -32768 : (frac16)s;
    return y > upper ? upper : y < lower ? lower : y;
}

frac16 mc_df22(mc_df22_t *f, frac16 x)
{
    int64_t s = (int64_t)f->b0 * x + (int64_t)f->b1 * f->x1 + (int64_t)f->b2 * f->x2 +
                (int64_t)f->a1 * f->y1 + (int64_t)f->a2 * f->y2;
    frac16 y = finish(s, f->upper, f->lower);
    f->x2 = f->x1;
    f->x1 = x;
    f->y2 = f->y1;
    f->y1 = y;
    return y;
}

frac16 mc_df23(mc_df23_t *f, frac16 x)
{
    int64_t s = (int64_t)f->b0 * x + (int64_t)f->b1 * f->x1 + (int64_t)f->b2 * f->x2 +
                (int64_t)f->b3 * f->x3 + (int64_t)f->a1 * f->y1 + (int64_t)f->a2 * f->y2 +
                (int64_t)f->a3 * f->y3;
    frac16 y = finish(s, f->upper, f->lower);
    f->x3 = f->x2;
    f->x2 = f->x1;
    f->x1 = x;
    f->y3 = f->y2;
    f->y2 = f->y1;
    f->y1 = y;
    return y;
}

void mc_notch(frac16 w0, frac16 r, mc_df22_t *f)
{
    mc_sincos_t sc;
    mc_sincos(w0, &sc);
    f->b0 = 16384;
    f->b1 = sc.cos == -32768 ? 32767 : (frac16)-sc.cos;     /* -2 cos in Q14 */
    f->b2 = 16384;
    f->a1 = (frac16)(mc_mul(r, sc.cos) >> 15);              /* 2 r cos in Q14 */
    f->a2 = (frac16)-(mc_mul(r, r) >> 16);                  /* -r^2 in Q14 */
}

static int64_t gz_m(frac32 c, int32_t s)
{
    return ((int64_t)c * s) >> 31;                     /* floor */
}

void mc_goertzel(mc_goertzel_t *g, frac16 x)
{
    int64_t s0 = (((int32_t)x * 65536) >> g->sh) + 2 * gz_m(g->c, g->s1) - g->s2;
    g->s2 = g->s1;
    g->s1 = s0 > INT32_MAX ? INT32_MAX : s0 < INT32_MIN ? INT32_MIN : (frac32)s0;
}

void mc_goertzel_get(const mc_goertzel_t *g, mc_2ph_t *out)
{
    int64_t re = ((int64_t)g->s1 - gz_m(g->c, g->s2)) >> 16;
    out->alpha = re > 32767 ? 32767 : re < -32768 ? -32768 : (frac16)re;
    out->beta = (frac16)(gz_m(g->sn, g->s2) >> 16);    /* c, sn < 1: fits */
}
