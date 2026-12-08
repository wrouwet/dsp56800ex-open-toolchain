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
