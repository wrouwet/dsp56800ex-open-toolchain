/* Clarke, inverse Clarke, Park, inverse Park (see mclib.h). */
#include "mc_internal.h"

#define INV_SQRT3   18919                       /* 1/sqrt 3, Q15 */
#define SQRT3_2     28378                       /* sqrt 3 / 2, Q15 */

void mc_clarke(const mc_3ph_t *in, mc_2ph_t *out)
{
    out->alpha = in->a;
    /* (a + 2b) / sqrt 3; |a + 2b| < 3 so the Q30 sum fits 32 bits */
    out->beta = mc_q30_to_q15(((int32_t)in->a + 2 * (int32_t)in->b) * INV_SQRT3);
}

void mc_clarke_inv(const mc_2ph_t *in, mc_3ph_t *out)
{
    int32_t h = -(int32_t)in->alpha * 16384;    /* -alpha / 2, Q30 */
    int32_t k = mc_mul(in->beta, SQRT3_2);
    out->a = in->alpha;
    out->b = mc_q30_to_q15(h + k);
    out->c = mc_q30_to_q15(h - k);
}

void mc_park(const mc_2ph_t *in, const mc_sincos_t *sc, mc_dq_t *out)
{
    out->d = mc_q30_to_q15(mc_mul(in->alpha, sc->cos) + mc_mul(in->beta, sc->sin));
    out->q = mc_q30_to_q15(mc_mul(in->beta, sc->cos) - mc_mul(in->alpha, sc->sin));
}

void mc_park_inv(const mc_dq_t *in, const mc_sincos_t *sc, mc_2ph_t *out)
{
    out->alpha = mc_q30_to_q15(mc_mul(in->d, sc->cos) - mc_mul(in->q, sc->sin));
    out->beta = mc_q30_to_q15(mc_mul(in->d, sc->sin) + mc_mul(in->q, sc->cos));
}
