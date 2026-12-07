/* PI controller and first-order IIR filter (see mclib.h). 64-bit sums
 * where the 56800EX accumulator (36 bits) can exceed 32. */
#include "mc_internal.h"

static int64_t clamp64(int64_t v, int64_t lo, int64_t hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

frac16 mc_pi(mc_pi_t *p, frac16 err)
{
    int64_t lo = (int64_t)p->lower * 65536, hi = (int64_t)p->upper * 65536;
    int64_t prop = (int64_t)(2 * (int32_t)p->kp * err) * (1 << p->sh);  /* Q31 */
    int64_t in = (int64_t)(2 * (int32_t)p->ki * err) * (1 << p->sh);
    int64_t i = clamp64((int64_t)p->integ + in, lo, hi);
    p->integ = (frac32)i;
    int64_t u = clamp64(prop + i, lo, hi);
    return (frac16)(u >> 16);
}

frac16 mc_iir1(mc_iir1_t *f, frac16 x)
{
    int64_t s = (int64_t)f->b0 * x + (int64_t)f->b1 * f->x1 + (int64_t)f->a1 * f->y1;  /* Q29 */
    s >>= 14;
    frac16 y = s > 32767 ? 32767 : s < -32768 ? -32768 : (frac16)s;
    f->x1 = x;
    f->y1 = y;
    return y;
}
