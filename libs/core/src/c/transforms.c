/* dsp_clarke, dsp_clarke_inv, dsp_park, dsp_park_inv (see dsp.h). */
#include "dsp_internal.h"

#define INV_SQRT3   18919                       /* 1/sqrt 3, Q15 */
#define SQRT3_2     28378                       /* sqrt 3 / 2, Q15 */

void dsp_clarke(const dsp_3ph_t *in, dsp_2ph_t *out)
{
    out->alpha = in->a;
    /* (a + 2b) / sqrt 3; |a + 2b| < 3 so the Q30 sum fits 32 bits */
    out->beta = dsp_q30_to_q15(((int32_t)in->a + 2 * (int32_t)in->b) * INV_SQRT3);
}

void dsp_clarke_inv(const dsp_2ph_t *in, dsp_3ph_t *out)
{
    int32_t h = -(int32_t)in->alpha * 16384;    /* -alpha / 2, Q30 */
    int32_t k = dsp_mul(in->beta, SQRT3_2);
    out->a = in->alpha;
    out->b = dsp_q30_to_q15(h + k);
    out->c = dsp_q30_to_q15(h - k);
}

void dsp_park(const dsp_2ph_t *in, const dsp_sincos_t *sc, dsp_dq_t *out)
{
    out->d = dsp_q30_to_q15(dsp_mul(in->alpha, sc->cos) + dsp_mul(in->beta, sc->sin));
    out->q = dsp_q30_to_q15(dsp_mul(in->beta, sc->cos) - dsp_mul(in->alpha, sc->sin));
}

void dsp_park_inv(const dsp_dq_t *in, const dsp_sincos_t *sc, dsp_2ph_t *out)
{
    out->alpha = dsp_q30_to_q15(dsp_mul(in->d, sc->cos) - dsp_mul(in->q, sc->sin));
    out->beta = dsp_q30_to_q15(dsp_mul(in->d, sc->sin) + dsp_mul(in->q, sc->cos));
}
