/* flib matrices and quaternions (flib_matrix.h). Every operation rounds
 * once, in the order written. */
#include "flib_internal.h"

void dsp_mat_add_f32(const float *a, const float *b, float *y, int16_t r, int16_t c)
{
    int16_t n = r * c;
    for (int16_t i = 0; i < n; i++)
        y[i] = a[i] + b[i];
}

void dsp_mat_sub_f32(const float *a, const float *b, float *y, int16_t r, int16_t c)
{
    int16_t n = r * c;
    for (int16_t i = 0; i < n; i++)
        y[i] = a[i] - b[i];
}

void dsp_mat_scale_f32(const float *a, float k, float *y, int16_t r, int16_t c)
{
    int16_t n = r * c;
    for (int16_t i = 0; i < n; i++)
        y[i] = a[i] * k;
}

void dsp_mat_trans_f32(const float *a, float *y, int16_t r, int16_t c)
{
    for (int16_t i = 0; i < r; i++)
        for (int16_t j = 0; j < c; j++)
            y[j * r + i] = a[i * c + j];
}

void dsp_mat_mult_f32(const float *a, const float *b, float *y, int16_t r, int16_t n, int16_t c)
{
    for (int16_t i = 0; i < r; i++)
        for (int16_t j = 0; j < c; j++) {
            const float *p = a + i * n, *q = b + j;
            float s = 0.0f;
            for (int16_t k = 0; k < n; k++, q += c)
                s = p[k] * *q + s;
            y[i * c + j] = s;
        }
}

void dsp_mat_vec_f32(const float *a, const float *x, float *y, int16_t r, int16_t c)
{
    for (int16_t i = 0; i < r; i++) {
        const float *p = a + i * c;
        float s = 0.0f;
        for (int16_t k = 0; k < c; k++)
            s = p[k] * x[k] + s;
        y[i] = s;
    }
}

float dsp_mat_det2_f32(const float *a)
{
    float t = a[1] * a[2];
    return a[0] * a[3] - t;
}

float dsp_mat_det3_f32(const float *a)
{
    /* expansion along the first row */
    float t = a[5] * a[7];
    float c0 = a[4] * a[8] - t;
    t = a[5] * a[6];
    float c1 = a[3] * a[8] - t;
    t = a[4] * a[6];
    float c2 = a[3] * a[7] - t;
    float d = a[0] * c0;
    t = a[1] * c1;
    d = d - t;
    return a[2] * c2 + d;
}

float dsp_mat_inv2_f32(const float *a, float *y)
{
    float d = dsp_mat_det2_f32(a);
    if (d == 0.0f)
        return d;
    float k = 1.0f / d;
    float y0 = a[3] * k, y1 = -a[1] * k, y2 = -a[2] * k, y3 = a[0] * k;
    y[0] = y0, y[1] = y1, y[2] = y2, y[3] = y3;
    return d;
}

float dsp_mat_inv3_f32(const float *a, float *y)
{
    /* the adjugate over the determinant */
    float c[9], t;
    t = a[5] * a[7], c[0] = a[4] * a[8] - t;
    t = a[3] * a[8], c[1] = a[5] * a[6] - t;
    t = a[4] * a[6], c[2] = a[3] * a[7] - t;
    t = a[1] * a[8], c[3] = a[2] * a[7] - t;
    t = a[2] * a[6], c[4] = a[0] * a[8] - t;
    t = a[0] * a[7], c[5] = a[1] * a[6] - t;
    t = a[2] * a[4], c[6] = a[1] * a[5] - t;
    t = a[0] * a[5], c[7] = a[2] * a[3] - t;
    t = a[1] * a[3], c[8] = a[0] * a[4] - t;
    float d = a[0] * c[0];
    d = a[1] * c[1] + d;
    d = a[2] * c[2] + d;
    if (d == 0.0f)
        return d;
    float k = 1.0f / d;
    /* inverse = transpose of the cofactors over d */
    y[0] = c[0] * k, y[1] = c[3] * k, y[2] = c[6] * k;
    y[3] = c[1] * k, y[4] = c[4] * k, y[5] = c[7] * k;
    y[6] = c[2] * k, y[7] = c[5] * k, y[8] = c[8] * k;
    return d;
}

int16_t dsp_mat_inv_f32(float *a, float *y, int16_t n, float eps)
{
    float amax = 0.0f;
    for (int16_t i = 0; i < n * n; i++)
        amax = fmax_(amax, __builtin_fabsf(a[i]));
    float tiny = eps * amax;
    for (int16_t i = 0; i < n; i++)
        for (int16_t j = 0; j < n; j++)
            y[i * n + j] = i == j ? 1.0f : 0.0f;
    for (int16_t col = 0; col < n; col++) {
        /* partial pivoting: the largest |a[r][col]|, r >= col (the first) */
        int16_t p = col;
        float best = __builtin_fabsf(a[col * n + col]);
        for (int16_t r = col + 1; r < n; r++) {
            float v = __builtin_fabsf(a[r * n + col]);
            if (v > best)
                best = v, p = r;
        }
        if (!(best > tiny))
            return -1;
        if (p != col)
            for (int16_t j = 0; j < n; j++) {
                float t = a[col * n + j];
                a[col * n + j] = a[p * n + j];
                a[p * n + j] = t;
                t = y[col * n + j];
                y[col * n + j] = y[p * n + j];
                y[p * n + j] = t;
            }
        float k = 1.0f / a[col * n + col];
        for (int16_t j = 0; j < n; j++) {
            a[col * n + j] = a[col * n + j] * k;
            y[col * n + j] = y[col * n + j] * k;
        }
        for (int16_t r = 0; r < n; r++) {
            if (r == col)
                continue;
            float f = a[r * n + col];
            if (f == 0.0f)
                continue;
            for (int16_t j = 0; j < n; j++) {
                float t = f * a[col * n + j];
                a[r * n + j] = a[r * n + j] - t;
                t = f * y[col * n + j];
                y[r * n + j] = y[r * n + j] - t;
            }
        }
    }
    return 0;
}

int16_t dsp_mat_chol_f32(const float *a, float *l, int16_t n)
{
    for (int16_t i = 0; i < n * n; i++)
        l[i] = 0.0f;
    for (int16_t j = 0; j < n; j++) {
        float s = a[j * n + j];
        for (int16_t k = 0; k < j; k++) {
            float t = l[j * n + k] * l[j * n + k];
            s = s - t;
        }
        if (!(s > 0.0f))
            return -1;
        float d = dsp_sqrt_f32(s);
        l[j * n + j] = d;
        float inv = 1.0f / d;
        for (int16_t i = j + 1; i < n; i++) {
            float v = a[i * n + j];
            for (int16_t k = 0; k < j; k++) {
                float t = l[i * n + k] * l[j * n + k];
                v = v - t;
            }
            l[i * n + j] = v * inv;
        }
    }
    return 0;
}

int16_t dsp_mat_ldlt_f32(const float *a, float *ld, int16_t n)
{
    for (int16_t i = 0; i < n * n; i++)
        ld[i] = 0.0f;
    for (int16_t j = 0; j < n; j++) {
        float d = a[j * n + j];
        for (int16_t k = 0; k < j; k++) {
            float t = ld[j * n + k] * ld[j * n + k];
            t = t * ld[k * n + k];
            d = d - t;
        }
        if (d == 0.0f)
            return -1;
        ld[j * n + j] = d;
        float inv = 1.0f / d;
        for (int16_t i = j + 1; i < n; i++) {
            float v = a[i * n + j];
            for (int16_t k = 0; k < j; k++) {
                float t = ld[i * n + k] * ld[j * n + k];
                t = t * ld[k * n + k];
                v = v - t;
            }
            ld[i * n + j] = v * inv;
        }
    }
    return 0;
}

int16_t dsp_mat_solve_lower_f32(const float *l, const float *b, float *x, int16_t n)
{
    for (int16_t i = 0; i < n; i++) {
        float s = b[i];
        for (int16_t k = 0; k < i; k++) {
            float t = l[i * n + k] * x[k];
            s = s - t;
        }
        float d = l[i * n + i];
        if (d == 0.0f)
            return -1;
        x[i] = s / d;
    }
    return 0;
}

int16_t dsp_mat_solve_upper_f32(const float *u, const float *b, float *x, int16_t n)
{
    for (int16_t i = n - 1; i >= 0; i--) {
        float s = b[i];
        for (int16_t k = i + 1; k < n; k++) {
            float t = u[i * n + k] * x[k];
            s = s - t;
        }
        float d = u[i * n + i];
        if (d == 0.0f)
            return -1;
        x[i] = s / d;
    }
    return 0;
}

int16_t dsp_mat_solve_spd_f32(const float *a, const float *b, float *x, float *work, int16_t n)
{
    if (dsp_mat_chol_f32(a, work, n))
        return -1;
    dsp_mat_solve_lower_f32(work, b, x, n);
    /* l^T x = y: backward with the transpose read in place */
    for (int16_t i = n - 1; i >= 0; i--) {
        float s = x[i];
        for (int16_t k = i + 1; k < n; k++) {
            float t = work[k * n + i] * x[k];
            s = s - t;
        }
        x[i] = s / work[i * n + i];
    }
    return 0;
}

float dsp_quat_norm_f32(const f32_quat_t *q)
{
    float s = q->w * q->w;
    s = q->x * q->x + s;
    s = q->y * q->y + s;
    s = q->z * q->z + s;
    return dsp_sqrt_f32(s);
}

void dsp_quat_normalize_f32(const f32_quat_t *q, f32_quat_t *y)
{
    float k = 1.0f / dsp_quat_norm_f32(q);
    y->w = q->w * k, y->x = q->x * k, y->y = q->y * k, y->z = q->z * k;
}

void dsp_quat_conj_f32(const f32_quat_t *q, f32_quat_t *y)
{
    y->w = q->w, y->x = -q->x, y->y = -q->y, y->z = -q->z;
}

void dsp_quat_inv_f32(const f32_quat_t *q, f32_quat_t *y)
{
    float s = q->w * q->w;
    s = q->x * q->x + s;
    s = q->y * q->y + s;
    s = q->z * q->z + s;
    float k = 1.0f / s;
    float w = q->w * k, x = -q->x * k, yy = -q->y * k, z = -q->z * k;
    y->w = w, y->x = x, y->y = yy, y->z = z;
}

void dsp_quat_mul_f32(const f32_quat_t *a, const f32_quat_t *b, f32_quat_t *y)
{
    float t;
    float w = a->w * b->w;
    t = a->x * b->x, w = w - t;
    t = a->y * b->y, w = w - t;
    t = a->z * b->z, w = w - t;
    float x = a->w * b->x;
    x = a->x * b->w + x;
    x = a->y * b->z + x;
    t = a->z * b->y, x = x - t;
    float yy = a->w * b->y;
    t = a->x * b->z, yy = yy - t;
    yy = a->y * b->w + yy;
    yy = a->z * b->x + yy;
    float z = a->w * b->z;
    z = a->x * b->y + z;
    t = a->y * b->x, z = z - t;
    z = a->z * b->w + z;
    y->w = w, y->x = x, y->y = yy, y->z = z;
}

void dsp_quat_to_rot_f32(const f32_quat_t *q, float *m)
{
    float w = q->w, x = q->x, y = q->y, z = q->z;
    float xx = x * x, yy = y * y, zz = z * z;
    float xy = x * y, xz = x * z, yz = y * z, wx = w * x, wy = w * y, wz = w * z;
    float t;
    t = yy + zz, m[0] = 1.0f - 2.0f * t;
    t = xy - wz, m[1] = 2.0f * t;
    t = xz + wy, m[2] = 2.0f * t;
    t = xy + wz, m[3] = 2.0f * t;
    t = xx + zz, m[4] = 1.0f - 2.0f * t;
    t = yz - wx, m[5] = 2.0f * t;
    t = xz - wy, m[6] = 2.0f * t;
    t = yz + wx, m[7] = 2.0f * t;
    t = xx + yy, m[8] = 1.0f - 2.0f * t;
}

void dsp_rot_to_quat_f32(const float *m, f32_quat_t *q)
{
    /* Shepperd's method: the largest of w, x, y, z first */
    float tr = m[0] + m[4];
    tr = tr + m[8];
    float s, w, x, y, z;
    if (tr > 0.0f) {
        s = 2.0f * dsp_sqrt_f32(tr + 1.0f);     /* 4 w */
        float k = 1.0f / s;
        w = 0.25f * s;
        x = (m[7] - m[5]) * k;
        y = (m[2] - m[6]) * k;
        z = (m[3] - m[1]) * k;
    } else if (m[0] > m[4] && m[0] > m[8]) {
        float t = m[0] - m[4];
        t = t - m[8];
        s = 2.0f * dsp_sqrt_f32(t + 1.0f);      /* 4 x */
        float k = 1.0f / s;
        w = (m[7] - m[5]) * k;
        x = 0.25f * s;
        y = (m[1] + m[3]) * k;
        z = (m[2] + m[6]) * k;
    } else if (m[4] > m[8]) {
        float t = m[4] - m[0];
        t = t - m[8];
        s = 2.0f * dsp_sqrt_f32(t + 1.0f);      /* 4 y */
        float k = 1.0f / s;
        w = (m[2] - m[6]) * k;
        x = (m[1] + m[3]) * k;
        y = 0.25f * s;
        z = (m[5] + m[7]) * k;
    } else {
        float t = m[8] - m[0];
        t = t - m[4];
        s = 2.0f * dsp_sqrt_f32(t + 1.0f);      /* 4 z */
        float k = 1.0f / s;
        w = (m[3] - m[1]) * k;
        x = (m[2] + m[6]) * k;
        y = (m[5] + m[7]) * k;
        z = 0.25f * s;
    }
    q->w = w, q->x = x, q->y = y, q->z = z;
}

void dsp_quat_rotate_f32(const f32_quat_t *q, const float *v, float *y)
{
    float m[9];
    dsp_quat_to_rot_f32(q, m);
    float r0 = m[0] * v[0];
    r0 = m[1] * v[1] + r0;
    r0 = m[2] * v[2] + r0;
    float r1 = m[3] * v[0];
    r1 = m[4] * v[1] + r1;
    r1 = m[5] * v[2] + r1;
    float r2 = m[6] * v[0];
    r2 = m[7] * v[1] + r2;
    r2 = m[8] * v[2] + r2;
    y[0] = r0, y[1] = r1, y[2] = r2;
}
