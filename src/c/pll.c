/* Grid PLL (see mclib.h). */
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
