/* flib internals: min, max and clamp. On the 56800EF they are FSMAX and
 * FSMIN (the assembly uses the same instructions); elsewhere compares.
 * The two only differ for a +0 / -0 pair, which compare equal: FSMAX
 * gives +0, FSMIN -0, the compares the first operand. */
#ifndef FLIB_INTERNAL_H
#define FLIB_INTERNAL_H
#include "flib.h"

#ifdef __DSP56800EF__
static inline float fmax_(float a, float b) { return __builtin_elementwise_maxnum(a, b); }
static inline float fmin_(float a, float b) { return __builtin_elementwise_minnum(a, b); }
#else
static inline float fmax_(float a, float b) { return a < b ? b : a; }
static inline float fmin_(float a, float b) { return b < a ? b : a; }
#endif

/* lo <= hi */
static inline float clamp_(float x, float lo, float hi) { return fmin_(fmax_(x, lo), hi); }

/* n a power of two with log2 n odd: the FFT's first stage is radix 2 */
#define FFT_LOG2_ODD(n) (((n) & 0x2AAA) != 0)
void flib_rfft_split_f32(const dsp_rfft_f32_t *f, float *x, int16_t inverse, int16_t k1);

#endif
