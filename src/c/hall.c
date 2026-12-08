/* Hall sensor angle and speed (see mclib.h). */
#include "mc_internal.h"

frac16 mc_hall(mc_hall_t *h, int16_t code)
{
    if (h->cnt < 32767)
        h->cnt++;
    if (code != h->prev) {
        frac16 d = (frac16)(uint16_t)((uint16_t)h->tab[code] - (uint16_t)h->tab[h->prev]);
        h->base = (frac16)(uint16_t)((uint16_t)h->tab[h->prev] + (uint16_t)(d >> 1));
        frac16 q = (frac16)(10923 / h->cnt);
        h->w = d < 0 ? (frac16)-q : q;
        h->cnt = 0;
        h->prev = code;
    } else if (h->cnt > h->maxcnt) {
        h->w = 0;
    }
    int32_t ext = (int32_t)h->w * h->cnt;
    ext = ext > 10923 ? 10923 : ext < -10923 ? -10923 : ext;
    h->theta = (frac16)(uint16_t)((uint16_t)h->base + (uint16_t)ext);
    return h->theta;
}

frac16 mc_enc(mc_enc_t *e, uint16_t cnt)
{
    int16_t d = (int16_t)(uint16_t)(cnt - e->prev);
    e->prev = cnt;
    int32_t p = (int32_t)e->pos + d;
    if (p < 0)
        p += e->cpr;
    else if (p >= e->cpr)
        p -= e->cpr;
    e->pos = (int16_t)p;
    e->w = (frac16)(uint16_t)(((int64_t)d * e->kth) >> 16);
    return (frac16)(uint16_t)(((uint32_t)p * e->kth) >> 16);
}

static frac16 period_q(uint32_t k, uint16_t p)
{
    if (p < 2 || k >= (uint32_t)p << 15)
        return 32767;
    return (frac16)(k / p);
}

frac16 mc_speedpr(mc_speedpr_t *s, uint16_t cap, int16_t edge)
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
