/* dsp_cfft_f32_asm on the 56800EF: the bit reversal (dsp_bitrev_f32_asm)
 * and the butterfly stages in assembly (src/asm/flib_fft_ef.asm), the
 * inverse's 1/n in C. dsp_rfft_f32_asm: the split's pairs in assembly too.
 * Bit-exact with dsp_cfft_f32 and dsp_rfft_f32. */
#include "flib_internal.h"

#ifdef __DSP56800EF__
void flib_cfft_stages_ef(float *x, const float *tw, int16_t n, int16_t inverse, int16_t odd);
void flib_rfft_split_ef(float *x, const float *sp, int16_t n2, int16_t inverse);

void dsp_cfft_f32_asm(const dsp_cfft_f32_t *f, float *x, int16_t inverse)
{
    int16_t n = f->n;
    dsp_bitrev_f32_asm(x, n);
    flib_cfft_stages_ef(x, f->tw, n, inverse, FFT_LOG2_ODD(n));
    if (inverse) {
        float k = 1.0f / (float)n;
        for (int16_t i = 0; i < 2 * n; i++)
            x[i] = x[i] * k;
    }
}

void dsp_rfft_f32_asm(const dsp_rfft_f32_t *f, float *x, int16_t inverse)
{
    /* the pairs k, N - k for k = 1 .. N/2 - 1 in assembly */
    int16_t N = f->n / 2;
    if (!inverse) {
        dsp_cfft_f32_asm(&f->half, x, 0);
        if (N >= 4)
            flib_rfft_split_ef(x, f->split, N, 0);
        flib_rfft_split_f32(f, x, 0, N / 2);
    } else {
        if (N >= 4)
            flib_rfft_split_ef(x, f->split, N, 1);
        flib_rfft_split_f32(f, x, 1, N / 2);
        dsp_cfft_f32_asm(&f->half, x, 1);
    }
}
#endif
