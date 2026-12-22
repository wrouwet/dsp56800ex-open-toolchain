/* flib: matrices and quaternions (included by flib.h): CMSIS-DSP's matrix
 * and quaternion functions, Microchip's matrix library. Matrices are
 * row-major float arrays with their sizes passed alongside; results may
 * not overlap the inputs unless stated. Sums run in increasing index. */
#ifndef FLIB_MATRIX_H
#define FLIB_MATRIX_H
#include <stdint.h>

/* y = a + b, a - b, k a (r x c, y may be a), y = a^T (c x r) */
void dsp_mat_add_f32(const float *a, const float *b, float *y, int16_t r, int16_t c);
void dsp_mat_sub_f32(const float *a, const float *b, float *y, int16_t r, int16_t c);
void dsp_mat_scale_f32(const float *a, float k, float *y, int16_t r, int16_t c);
void dsp_mat_trans_f32(const float *a, float *y, int16_t r, int16_t c);
/* y (r x c) = a (r x n) b (n x c) */
void dsp_mat_mult_f32(const float *a, const float *b, float *y, int16_t r, int16_t n, int16_t c);
void dsp_mat_mult_f32_asm(const float *a, const float *b, float *y, int16_t r, int16_t n, int16_t c);  /* n, c >= 1 */
/* y (r) = a (r x c) x (c) */
void dsp_mat_vec_f32(const float *a, const float *x, float *y, int16_t r, int16_t c);

/* closed-form 2 x 2 and 3 x 3: the determinant, and the inverse (returns
 * the determinant; y untouched if it is 0) */
float dsp_mat_det2_f32(const float *a);
float dsp_mat_det3_f32(const float *a);
float dsp_mat_inv2_f32(const float *a, float *y);
float dsp_mat_inv3_f32(const float *a, float *y);
/* n x n inverse by Gauss-Jordan elimination with partial pivoting: a is
 * destroyed (reduced to the identity), y gets the inverse. Returns 0, or
 * -1 if a pivot is below eps times the largest |a[i][j]| (singular). */
int16_t dsp_mat_inv_f32(float *a, float *y, int16_t n, float eps);
/* Cholesky: a (n x n, symmetric positive definite) = l l^T, l lower
 * triangular (the upper part zeroed). Returns 0, or -1 if a is not
 * positive definite. */
int16_t dsp_mat_chol_f32(const float *a, float *l, int16_t n);
/* LDL^T without pivoting: a = l d l^T, l unit lower triangular (the
 * diagonal and upper part of l hold d on the diagonal, 0 above). Returns
 * 0, or -1 on a zero pivot. */
int16_t dsp_mat_ldlt_f32(const float *a, float *ld, int16_t n);
/* triangular solves for one right-hand side: l x = b (forward), u x = b
 * (backward); x may be b. Returns -1 on a zero diagonal element. */
int16_t dsp_mat_solve_lower_f32(const float *l, const float *b, float *x, int16_t n);
int16_t dsp_mat_solve_upper_f32(const float *u, const float *b, float *x, int16_t n);
/* a x = b for a symmetric positive definite a (Cholesky, then the two
 * solves); work: n x n floats. Returns 0 or -1. */
int16_t dsp_mat_solve_spd_f32(const float *a, const float *b, float *x, float *work, int16_t n);

/* quaternions w, x, y, z */
typedef struct { float w, x, y, z; } f32_quat_t;
float dsp_quat_norm_f32(const f32_quat_t *q);
void dsp_quat_normalize_f32(const f32_quat_t *q, f32_quat_t *y);
void dsp_quat_conj_f32(const f32_quat_t *q, f32_quat_t *y);
void dsp_quat_inv_f32(const f32_quat_t *q, f32_quat_t *y);
void dsp_quat_mul_f32(const f32_quat_t *a, const f32_quat_t *b, f32_quat_t *y);   /* a b */
/* rotation matrix (3 x 3 row-major) of a unit quaternion, and back */
void dsp_quat_to_rot_f32(const f32_quat_t *q, float *m);
void dsp_rot_to_quat_f32(const float *m, f32_quat_t *q);
/* v rotated by the unit quaternion q: q v q* */
void dsp_quat_rotate_f32(const f32_quat_t *q, const float *v, float *y);
#endif
