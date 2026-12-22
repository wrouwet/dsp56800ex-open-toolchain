/* flib: vector arithmetic, statistics and complex vectors (included by
 * flib.h). The set of CMSIS-DSP's basic math, statistics and complex math,
 * TI's DSP library vector functions and NXP MLIB's: n elements (n >= 1
 * unless stated; n <= 0 does nothing / returns 0), every result rounded
 * once per operation, in index order, so the C, the EFPU assembly and a
 * host build agree bit for bit. In-place use (y == a) is allowed where the
 * output has the input's shape. Complex vectors are interleaved re, im. */
#ifndef FLIB_VECTOR_H
#define FLIB_VECTOR_H
#include <stdint.h>

/* ---- element-wise ---- */
void dsp_vadd_f32(const float *a, const float *b, float *y, int16_t n);     /* y = a + b */
void dsp_vsub_f32(const float *a, const float *b, float *y, int16_t n);     /* y = a - b */
void dsp_vmul_f32(const float *a, const float *b, float *y, int16_t n);     /* y = a b */
void dsp_vscale_f32(const float *a, float k, float *y, int16_t n);          /* y = k a */
void dsp_voffset_f32(const float *a, float k, float *y, int16_t n);         /* y = a + k */
void dsp_vaxpy_f32(float k, const float *x, float *y, int16_t n);           /* y = k x + y */
void dsp_vabs_f32(const float *a, float *y, int16_t n);
void dsp_vneg_f32(const float *a, float *y, int16_t n);
void dsp_vclip_f32(const float *a, float lo, float hi, float *y, int16_t n); /* lo <= hi */
void dsp_vfill_f32(float v, float *y, int16_t n);
void dsp_vcopy_f32(const float *a, float *y, int16_t n);
void dsp_vadd_f32_asm(const float *a, const float *b, float *y, int16_t n);
void dsp_vsub_f32_asm(const float *a, const float *b, float *y, int16_t n);
void dsp_vmul_f32_asm(const float *a, const float *b, float *y, int16_t n);
void dsp_vscale_f32_asm(const float *a, float k, float *y, int16_t n);
void dsp_vaxpy_f32_asm(float k, const float *x, float *y, int16_t n);
void dsp_vclip_f32_asm(const float *a, float lo, float hi, float *y, int16_t n);

/* ---- reductions (in index order) ---- */
float dsp_vsum_f32(const float *a, int16_t n);
float dsp_vmean_f32(const float *a, int16_t n);         /* sum / n */
float dsp_vpower_f32(const float *a, int16_t n);        /* sum of a^2 */
float dsp_vrms_f32(const float *a, int16_t n);          /* sqrt(power / n) */
/* sample variance (divisor n - 1, two passes: the mean first), and its
 * square root; n < 2 gives 0 */
float dsp_vvar_f32(const float *a, int16_t n);
float dsp_vstd_f32(const float *a, int16_t n);
/* the largest / smallest value (by value / by magnitude) and the index of
 * its first occurrence in *idx (if idx is not null) */
float dsp_vmax_f32(const float *a, int16_t n, int16_t *idx);
float dsp_vmin_f32(const float *a, int16_t n, int16_t *idx);
float dsp_vabsmax_f32(const float *a, int16_t n, int16_t *idx);
float dsp_vsum_f32_asm(const float *a, int16_t n);
float dsp_vpower_f32_asm(const float *a, int16_t n);
float dsp_vmax_f32_asm(const float *a, int16_t n, int16_t *idx);

/* ---- complex vectors (re, im interleaved; n complex elements) ---- */
void dsp_cmag_f32(const float *z, float *y, int16_t n);        /* |z|, FSSQRT of re^2 + im^2 */
void dsp_cmagsq_f32(const float *z, float *y, int16_t n);      /* re^2 + im^2 */
void dsp_cmul_f32(const float *a, const float *b, float *y, int16_t n);    /* a b */
void dsp_cmulconj_f32(const float *a, const float *b, float *y, int16_t n); /* a conj(b) */
void dsp_cmulreal_f32(const float *a, const float *r, float *y, int16_t n); /* a r, r real */
void dsp_cconj_f32(const float *a, float *y, int16_t n);
/* sum a[i] b[i] (complex): re and im in out[0], out[1] */
void dsp_cdot_f32(const float *a, const float *b, int16_t n, float *out);
void dsp_cmagsq_f32_asm(const float *z, float *y, int16_t n);
void dsp_cmul_f32_asm(const float *a, const float *b, float *y, int16_t n);
#endif
