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
