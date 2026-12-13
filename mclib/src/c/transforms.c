/* mc_vsd6, mc_vsd6_inv (see mclib.h). */
#include "dsp_internal.h"
#include "mclib.h"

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
