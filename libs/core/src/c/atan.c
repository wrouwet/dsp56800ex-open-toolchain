/* dsp_atan2, dsp_lut1d, dsp_lut2d, dsp_integ, dsp_div, dsp_asin (see
 * dsp.h). */
#include "dsp_internal.h"

/* atan(2^-i) / pi in Q31, rounded */
const int32_t dsp_atan_tab[16] = {
    536870912, 316933406, 167458907, 85004756, 42667331, 21354465, 10679838, 5340245,
    2670163, 1335087, 667544, 333772, 166886, 83443, 41722, 20861,
};

frac16 dsp_atan2(frac16 y, frac16 x)
{
    /* CORDIC vectoring: rotate (x, y) onto the positive x axis and add up
     * the rotation angles. x and y start in Q29 so that the growth by the
     * CORDIC gain (1.65) times sqrt(2) stays within 32 bits. */
    int32_t xv = (int32_t)x * 16384, yv = (int32_t)y * 16384;
    uint32_t z = 0;
    if (xv < 0) {
        xv = -xv;
        yv = -yv;
        z = 0x80000000u;                        /* pi */
    }
    for (int16_t i = 0; i < 16; i++) {
        int32_t xs = xv >> i, ys = yv >> i;
        if (yv >= 0) {
            xv += ys;
            yv -= xs;
            z += (uint32_t)dsp_atan_tab[i];
        } else {
            xv -= ys;
            yv += xs;
            z -= (uint32_t)dsp_atan_tab[i];
        }
    }
    return (frac16)((z + 0x8000u) >> 16);
}

frac16 dsp_lut1d(const frac16 *tab, frac16 x, int16_t n)
{
    uint16_t u = (uint16_t)x ^ 0x8000u;
    uint16_t i = (uint16_t)((uint32_t)u >> (16 - n));      /* n = 0: shift by 16 */
    uint16_t f = (uint16_t)(u << n);
    int32_t d = (int32_t)tab[i + 1] - tab[i];
    return (frac16)(tab[i] + (int32_t)(((int64_t)d * f) >> 16));
}

static frac16 lerp(frac16 t0, frac16 t1, uint16_t f)
{
    return (frac16)(t0 + (int32_t)(((int64_t)((int32_t)t1 - t0) * f) >> 16));
}

frac16 dsp_lut2d(const dsp_lut2d_t *l, frac16 x, frac16 y)
{
    uint16_t ux = (uint16_t)x ^ 0x8000u, uy = (uint16_t)y ^ 0x8000u;
    uint16_t ix = (uint16_t)((uint32_t)ux >> (16 - l->nx)), fx = (uint16_t)(ux << l->nx);
    uint16_t iy = (uint16_t)((uint32_t)uy >> (16 - l->ny)), fy = (uint16_t)(uy << l->ny);
    uint16_t w = (uint16_t)((1u << l->nx) + 1);
    const frac16 *p = l->tab + (uint16_t)(iy * w + ix);
    frac16 r0 = lerp(p[0], p[1], fx), r1 = lerp(p[w], p[w + 1], fx);
    return lerp(r0, r1, fy);
}

frac16 dsp_integ(dsp_integ_t *g, frac16 x)
{
    int64_t a = (int64_t)g->acc + dsp_mul(g->k, x) + dsp_mul(g->k, g->x1);
    g->acc = (frac32)(uint32_t)a;                           /* wraps */
    g->x1 = x;
    return (frac16)(g->acc >> 16);
}

frac16 dsp_div(frac16 x, frac16 y)
{
    if (x == 0)
        return 0;
    int32_t m = x < 0 ? -(int32_t)x : x, d = y < 0 ? -(int32_t)y : y;
    int32_t q = m >= d ? 32768 : (m << 15) / d;
    if ((x < 0) != (y < 0))
        q = -q;
    return q > 32767 ? 32767 : (frac16)q;
}

frac16 dsp_asin(frac16 x)
{
    return dsp_atan2(x, dsp_sqrt((frac32)(2147483647 - 2 * (int64_t)dsp_mul(x, x))));
}
