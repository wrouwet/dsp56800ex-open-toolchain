/* Ramp, exponential and plain moving average (see mclib.h). */
#include "mc_internal.h"

frac16 mc_ramp(mc_ramp_t *r, frac16 target)
{
    int32_t s = r->state;
    if (target > s) {
        s += r->up;
        if (s > target)
            s = target;
    } else {
        s -= r->down;
        if (s < target)
            s = target;
    }
    r->state = (frac16)s;
    return (frac16)s;
}

frac16 mc_ema(mc_ema_t *f, frac16 x)
{
    /* (x - acc) needs 33 bits; floor division by 2^sh, as repeated
     * arithmetic shifts of the 36-bit accumulator give */
    int64_t d = (int64_t)x * 65536 - f->acc;
    f->acc += (frac32)(d >> f->sh);
    return (frac16)(f->acc >> 16);
}

frac16 mc_mavg(mc_mavg_t *f, frac16 x)
{
    frac16 old = f->buf[f->idx];
    f->buf[f->idx] = x;
    f->idx = (f->idx + 1) & ((1u << f->sh) - 1);
    f->sum += (int32_t)x - old;
    return (frac16)(f->sum >> f->sh);
}
