/* dsp_speedpr (see dsp.h). */
#include "dsp_internal.h"

static frac16 period_q(uint32_t k, uint16_t p)
{
    if (p < 2 || k >= (uint32_t)p << 15)
        return 32767;
    return (frac16)(k / p);
}

frac16 dsp_speedpr(dsp_speedpr_t *s, uint16_t cap, int16_t edge)
{
    uint16_t el = (uint16_t)(cap - s->prev);
    if (edge) {
        s->prev = cap;
        if (s->stall) {
            s->stall = 0;
            s->w = 0;
        } else
            s->w = period_q(s->k, el > 32767 ? 32767 : el);
    } else if (!s->stall) {
        if (el > 32767) {
            s->stall = 1;
            s->w = 0;
        } else {
            frac16 r = period_q(s->k, el);
            if (r < s->w)
                s->w = r;
        }
    }
    return s->w;
}
