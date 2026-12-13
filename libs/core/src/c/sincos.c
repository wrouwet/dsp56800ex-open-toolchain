/* dsp_sincos, dsp_sin_q15 (see dsp.h). */
#include "dsp_internal.h"

static const frac16 coef[5] = {25736, -10583, 1308, -77, 2};

static frac16 sin_q15(frac16 x)
{
    if (x > 16384)
        x = (frac16)(32768 - x);
    else if (x < -16384)
        x = (frac16)(-32768 - x);
    /* t = 2x and u = t^2 saturate like the accumulator moves (t = 32768
     * becomes 32767; u only saturates at t = -32768) */
    int32_t t = (int32_t)x * 2;
    if (t > 32767)
        t = 32767;
    int32_t u = (t * t) >> 15;
    if (u > 32767)
        u = 32767;
    int32_t p = coef[4];
    for (int16_t k = 3; k >= 0; k--)
        p = coef[k] + ((p * u) >> 15);
    return dsp_q30_to_q15(p * t * 2);            /* p t / 2^14 */
}

void dsp_sincos(frac16 angle, dsp_sincos_t *out)
{
    out->sin = sin_q15(angle);
    out->cos = sin_q15((frac16)(angle + 16384));
}

frac16 dsp_sin_q15(frac16 x)
{
    return sin_q15(x);
}
