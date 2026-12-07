/* Space-vector modulation with min-max injection (see mclib.h). */
#include "mc_internal.h"

static int32_t sat16(int32_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : v;
}

static frac16 clip_duty(int32_t d)
{
    return d < 0 ? 0 : d > 32767 ? 32767 : (frac16)d;
}

void mc_svm(const mc_2ph_t *in, mc_3ph_t *duty)
{
    /* phase voltages, Q15 of Udc / sqrt 3 */
    int32_t a = in->alpha;
    int32_t h = -(int32_t)in->alpha * 16384;
    int32_t k = (int32_t)in->beta * 28378;      /* sqrt 3 / 2 */
    /* phase voltages saturate to Q15 (they never do inside the hexagon) */
    int32_t b = sat16((h + k) >> 15), c = sat16((h - k) >> 15);
    int32_t mx = a > b ? a : b, mn = a < b ? a : b;
    if (c > mx)
        mx = c;
    if (c < mn)
        mn = c;
    int32_t off = (mx + mn) >> 1;
    /* duty = 1/2 + (u - off) / sqrt 3 */
    duty->a = clip_duty(16384 + ((sat16(a - off) * 18919) >> 15));
    duty->b = clip_duty(16384 + ((sat16(b - off) * 18919) >> 15));
    duty->c = clip_duty(16384 + ((sat16(c - off) * 18919) >> 15));
}
