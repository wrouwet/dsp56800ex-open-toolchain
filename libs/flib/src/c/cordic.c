/* flib CORDIC kernels (see flib.h): the DSP56800EF CORDIC engine's
 * algorithm in C, as the instruction-set simulator models it
 * (tools/isa/cordic.py in the toolchain): Q5.27, circular coordinates,
 * angles in units of pi, 24 iterations. */
#include "flib.h"

#define ONE     ((int32_t)1 << 27)
#define INV_KN  0x04DBA76DL             /* 1 / circular gain, Q5.27 */
#define ITERS   24
#define K_IN    0x1.45f306p+25f        /* 2^27 / pi */
#define K_OUT   0x1.921fb6p-26f        /* pi / 2^27 */
#define K_MAG   0x1.36e9dcp-28f        /* 1 / (Kn 2^27), Kn the gain of 24 iterations */
#define Q27F    0x1p27f
#define INV_Q27 0x1p-27f

static const int32_t atan_pi[ITERS] = {
    33554432, 19808338, 10466182, 5312797, 2666708, 1334654, 667490, 333765, 166885, 83443, 41722,
    20861, 10430, 5215, 2608, 1304, 652, 326, 163, 81, 41, 20, 10, 5};

/* one run: rotation (vec = 0) drives z to 0, vectoring drives y to 0 */
static void crd_circ(int32_t *px, int32_t *py, int32_t *pz, int16_t vec)
{
    int32_t x = *px, y = *py, z = *pz;
    for (int16_t i = 0; i < ITERS; i++) {
        int16_t up = vec ? y < 0 : z >= 0;
        int32_t xs = x >> i, ys = y >> i;
        x = (int32_t)(up ? (uint32_t)x - (uint32_t)ys : (uint32_t)x + (uint32_t)ys);
        y = (int32_t)(up ? (uint32_t)y + (uint32_t)xs : (uint32_t)y - (uint32_t)xs);
        z = (int32_t)(up ? (uint32_t)z - (uint32_t)atan_pi[i] : (uint32_t)z + (uint32_t)atan_pi[i]);
    }
    *px = x, *py = y, *pz = z;
}

static uint32_t fbits(float f)
{
    union { float f; uint32_t u; } v = {f};
    return v.u;
}

static float bitsf(uint32_t u)
{
    union { uint32_t u; float f; } v = {u};
    return v.f;
}

void dsp_sincos_crd_f32(float theta, f32_sincos_t *out)
{
    int32_t z = (int32_t)(theta * K_IN), x = INV_KN, y = 0;
    int16_t neg = 0;
    /* fold to -pi/2 .. pi/2: sin(pi - a) = sin a, cos(pi - a) = -cos a */
    if (z > ONE / 2) {
        z = ONE - z;
        neg = 1;
    } else if (z < -ONE / 2) {
        z = -ONE - z;
        neg = 1;
    }
    crd_circ(&x, &y, &z, 0);
    out->sin = (float)y * INV_Q27;
    out->cos = (float)(neg ? -x : x) * INV_Q27;
}

float dsp_atan2_crd_f32(float y, float x, float *mag)
{
    uint32_t bx = fbits(x) & 0x7FFFFFFFu, by = fbits(y) & 0x7FFFFFFFu;
    uint32_t m = (bx > by ? bx : by) & 0x7F800000u;     /* the larger exponent */
    if (m == 0) {
        if (mag)
            *mag = 0.0f;
        return 0.0f;
    }
    float s = bitsf(0x7E800000u - m);   /* 2^(126 - e): the larger in 0.5 .. 1 */
    int32_t cx = (int32_t)(x * s * Q27F), cy = (int32_t)(y * s * Q27F), z = 0;
    /* fold the left half plane: atan2(y, -x) = +-pi - atan2(y, x) */
    int16_t left = cx < 0, below = cy < 0;
    if (left)
        cx = -cx;
    crd_circ(&cx, &cy, &z, 1);
    if (left)
        z = (below ? -ONE : ONE) - z;
    if (mag)
        *mag = (float)cx * K_MAG * bitsf(m + 0x00800000u);
    return (float)z * K_OUT;
}
