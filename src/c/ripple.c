/* DC-bus ripple elimination (see mclib.h). */
#include "mc_internal.h"

static frac16 scale(frac16 x, frac16 mod, frac16 udc)
{
    int32_t p = mc_mul(x, mod);                 /* Q30 */
    uint32_t m = p < 0 ? 0UL - (uint32_t)p : (uint32_t)p;
    if (m == 0)
        return 0;
    uint32_t q;
    if (udc < 2 || m >= (uint32_t)udc << 15)
        q = 32768;                              /* saturates below */
    else
        q = m / (uint16_t)udc;                  /* < 2^15 */
    if (p < 0)
        return (frac16)(-(int32_t)q);           /* -32768 when saturated */
    return q > 32767 ? 32767 : (frac16)q;
}

void mc_ripple(const mc_2ph_t *in, frac16 mod, frac16 udc, mc_2ph_t *out)
{
    out->alpha = scale(in->alpha, mod, udc);
    out->beta = scale(in->beta, mod, udc);
}
