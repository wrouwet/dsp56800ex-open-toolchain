/* 32-bit multiplies in context: 4x4 int32 matrix product, Horner
 * polynomials, multiply-shift-add mixes, signed/unsigned and widening
 * conversions around multiplies, multiply by constants. */
#include "harness.h"

static void matmul(const int32_t a[4][4], const int32_t b[4][4], int32_t c[4][4])
{
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) {
            int32_t s = 0;
            for (int k = 0; k < 4; k++)
                s += a[i][k] * b[k][j];
            c[i][j] = s;
        }
}

static int32_t horner(const int32_t *c, int n, int32_t x)
{
    int32_t r = 0;
    for (int i = n - 1; i >= 0; i--)
        r = r * x + c[i];
    return r;
}

static uint32_t mix(uint32_t a, uint32_t b)
{
    return (a * 2654435761u) ^ ((b * 40503u) >> 7) ^ (a * b * 3u);
}

void run_tests(void)
{
    int32_t a[4][4], b[4][4], c[4][4];
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) {
            a[i][j] = s32v[(i * 4 + j) & 15] >> 8;
            b[i][j] = (int32_t)(i - j) * 1000 + s16v[(i + j) & 15];
        }
    matmul((const int32_t (*)[4])a, (const int32_t (*)[4])b, c);
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            R32(c[i][j]);
    static const int32_t poly[6] = {7, -3, 11, 0, -5, 2};
    for (int32_t x = -40; x <= 40; x += 13)
        R32(horner(poly, 6, x));
    for (unsigned i = 0; i < N_ELEMS(s32v); i++) {
        uint32_t u = (uint32_t)s32v[i];
        R32(mix(u, (uint32_t)s32v[(i + 5) & 15]));
        R32(u * 1000u);
        R32((uint32_t)((int32_t)u * -7));
        R32((uint32_t)((int32_t)(int16_t)u * (int32_t)(int16_t)(u >> 16)));   /* widening */
        R16((uint16_t)((uint16_t)u * (uint16_t)(u >> 3)));
    }
}
