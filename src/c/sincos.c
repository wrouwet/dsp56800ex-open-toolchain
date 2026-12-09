/* sin and cos of a Q15 angle (1.0 = pi), see mclib.h.
 *
 * sin(pi x): reduce to |x| <= 1/2 with sin(pi - th) = sin(th), let
 * t = 2x (|t| <= 1); then sin(pi t / 2) = t P(t^2) with P of degree 4.
 * The coefficients are least-squares values (halved, Q15) tuned for the
 * truncating Horner evaluation below: at most 3.5 LSB error over all
 * 65536 angles. cos(pi x) = sin(pi (x + 1/2)). */
#include "mc_internal.h"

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
    return mc_q30_to_q15(p * t * 2);            /* p t / 2^14 */
}

void mc_sincos(frac16 angle, mc_sincos_t *out)
{
    out->sin = sin_q15(angle);
    out->cos = sin_q15((frac16)(angle + 16384));
}

frac16 mc_sin_q15(frac16 x)
{
    return sin_q15(x);
}
