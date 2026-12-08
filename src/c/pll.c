/* Grid PLL and angle tracking observer (see mclib.h). */
#include "mc_internal.h"

frac16 mc_spll3(mc_spll3_t *s, frac16 alpha, frac16 beta)
{
    mc_2ph_t ab = {alpha, beta};
    mc_dq_t dq;
    mc_sincos(s->theta, &s->sc);
    mc_park(&ab, &s->sc, &dq);
    int32_t w = (int32_t)s->wff + mc_pi(&s->pi, dq.q);
    s->w = w > 32767 ? 32767 : w < -32768 ? -32768 : (frac16)w;
    s->theta = (frac16)(uint16_t)((uint16_t)s->theta + (uint16_t)s->w);     /* wraps */
    return s->theta;
}

frac16 mc_ato(mc_ato_t *o, frac16 sin_m, frac16 cos_m)
{
    mc_sincos(o->theta, &o->sc);
    frac16 e = mc_q30_to_q15(mc_mul(sin_m, o->sc.cos) - mc_mul(cos_m, o->sc.sin));
    o->w = mc_pi(&o->pi, e);
    frac16 step = (frac16)(mc_mul(o->w, o->kth) >> 15);      /* wraps for -1 * -1 */
    o->theta = (frac16)(uint16_t)((uint16_t)o->theta + (uint16_t)step);
    return o->theta;
}
