/* Helpers that mirror the 56800EX arithmetic exactly (see dsp.h). */
#ifndef DSP_INTERNAL_H
#define DSP_INTERNAL_H
#include "dsp.h"

/* Q30 sum (products of Q15 values) to Q15: shift and saturate, as a
 * saturating move of the accumulator (which holds 2x the sum) does. */
static inline frac16 dsp_q30_to_q15(int32_t s)
{
    s >>= 15;
    return s > 32767 ? 32767 : s < -32768 ? -32768 : (frac16)s;
}

static inline int32_t dsp_mul(frac16 a, frac16 b)
{
    return (int32_t)a * b;                      /* exact, Q30 */
}
/* sin(pi x), Q15, as dsp_sincos's sin (core/src/c/sincos.c) */
frac16 dsp_sin_q15(frac16 x);
#endif
