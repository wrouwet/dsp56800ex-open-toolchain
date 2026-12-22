/* dsp_cfft_f32_asm on the 56800EF: the bit reversal and the inverse's 1/n
 * in C (as dsp_cfft_f32), the butterfly stages in EFPU assembly
 * (src/asm/flib_fft_ef.asm). Bit-exact with dsp_cfft_f32. */
#include "flib_internal.h"

#ifdef __DSP56800EF__
void flib_cfft_stages_ef(float *x, const float *tw, int16_t n, int16_t inverse);

void dsp_cfft_f32_asm(const dsp_cfft_f32_t *f, float *x, int16_t inverse)
{
    int16_t n = f->n;
    dsp_bitrev_f32(x, n);
    flib_cfft_stages_ef(x, f->tw, n, inverse);
    if (inverse) {
        float k = 1.0f / (float)n;
        for (int16_t i = 0; i < 2 * n; i++)
            x[i] = x[i] * k;
    }
}
#endif
