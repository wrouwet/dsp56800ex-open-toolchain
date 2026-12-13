/* Clarke, inverse Clarke, Park, inverse Park, six-phase vector space
 * decomposition (see mclib.h). */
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

static const int32_t vsd_f[6][6] = {
    {10923, -5461, -5461, 9459, -9459, 0},
    {0, 9459, -9459, 5461, 5461, -10923},
    {10923, -5461, -5461, -9459, 9459, 0},
    {0, -9459, 9459, 5461, 5461, -10923},
    {10923, 10923, 10923, 0, 0, 0},
    {0, 0, 0, 10923, 10923, 10923},
};
static const int32_t vsd_i[6][6] = {           /* 32768: the input itself */
    {32768, 0, 32768, 0, 32768, 0},
    {-16384, 28378, -16384, -28378, 32768, 0},
    {-16384, -28378, -16384, 28378, 32768, 0},
    {28378, 16384, -28378, 16384, 0, 32768},
    {-28378, 16384, 28378, 16384, 0, 32768},
    {0, -32768, 0, -32768, 0, 32768},
};

static void vsd(const int32_t t[6][6], const frac16 *in, frac16 *out)
{
    for (int16_t o = 0; o < 6; o++) {
        int64_t s = 0;
        for (int16_t i = 0; i < 6; i++)
            s += (int64_t)t[o][i] * in[i];
        s *= 2;                                 /* the 36-bit MAC sum */
        s = s > 2147483647 ? 2147483647 : s < -2147483647 - 1 ? -2147483647 - 1 : s;
        out[o] = (frac16)(s >> 16);
    }
}

void mc_vsd6(const frac16 *in, frac16 *out)
{
    vsd(vsd_f, in, out);
}

void mc_vsd6_inv(const frac16 *in, frac16 *out)
{
    vsd(vsd_i, in, out);
}
