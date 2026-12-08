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

static int64_t pr_m(frac16 wt, int32_t x)
{
    return ((int64_t)wt * x) >> 15;             /* floor */
}

frac16 mc_pr(mc_pr_t *p, frac16 e)
{
    int64_t L = (int64_t)p->lim * 65536;
    p->v1 = (frac32)clamp64((int64_t)p->v1 + 2 * (int64_t)p->krt * e - pr_m(p->wt, p->v2), -L, L);
    p->v2 = (frac32)clamp64((int64_t)p->v2 + pr_m(p->wt, p->v1), -L, L);
    int64_t u = clamp64(2 * (int64_t)p->kp * e + p->v1, -L, L);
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

frac16 mc_pid(mc_pid_t *p, frac16 err)
{
    int64_t lo = (int64_t)p->lower * 65536, hi = (int64_t)p->upper * 65536;
    int64_t prop = (int64_t)(2 * (int32_t)p->kp * err) * (1 << p->sh);  /* Q31 */
    int64_t in = (int64_t)(2 * (int32_t)p->ki * err) * (1 << p->sh);
    int64_t i = clamp64((int64_t)p->integ + in, lo, hi);
    p->integ = (frac32)i;
    /* derivative: Q30 sum, then shift and saturate like a saturating move */
    int64_t ds = (int64_t)p->c * p->d1 + (int64_t)p->kd * err - (int64_t)p->kd * p->e1;
    ds >>= 15;
    frac16 d = ds > 32767 ? 32767 : ds < -32768 ? -32768 : (frac16)ds;
    p->e1 = err;
    p->d1 = d;
    int64_t u = clamp64(prop + i + (int64_t)d * 65536, lo, hi);
    return (frac16)(u >> 16);
}
