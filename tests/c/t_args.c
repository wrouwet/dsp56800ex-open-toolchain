/* Many arguments (registers and stack, mixed sizes), large struct returns,
 * pointers mixed with integers, callee-saved register pressure. */
#include "harness.h"

__attribute__((noinline)) static int32_t many(int16_t a, int32_t b, int16_t c, int16_t d,
                                              int32_t e, int16_t f, int8_t g, int32_t h,
                                              int16_t i)
{
    /* int is 16 bits on the DSC: do the arithmetic in 32 bits */
    return a + b * 2 + (int32_t)c * 3 + (int32_t)d * 4 + e * 5 + (int32_t)f * 6 +
           (int32_t)g * 7 + h * 8 + (int32_t)i * 9;
}

__attribute__((noinline)) static int32_t ptrs(int16_t *p, int32_t x, int16_t *q, char *r,
                                              int16_t y)
{
    return *p + x + *q + *r + y;
}

struct big { int16_t v[12]; int32_t sum; };

__attribute__((noinline)) static struct big fill(int16_t k)
{
    struct big b;
    b.sum = 0;
    for (int i = 0; i < 12; i++) {
        b.v[i] = (int16_t)(k * i - 50);
        b.sum += b.v[i];
    }
    return b;
}

__attribute__((noinline)) static int32_t pressure(int32_t a, int32_t b)
{
    int32_t x1 = a * 3, x2 = b * 5, x3 = a ^ b, x4 = a - b, x5 = a + b;
    int32_t x6 = x1 * x2, x7 = x3 + x4, x8 = x5 - x1;
    return x1 + x2 + x3 + x4 + x5 + x6 + x7 + x8 + (x6 ^ x7) + (x8 * x3);
}

void run_tests(void)
{
    for (unsigned k = 0; k + 8 < N_ELEMS(s16v); k++)
        R32(many(s16v[k], s32v[k], s16v[k + 1], s16v[k + 2], s32v[k + 3], s16v[k + 4],
                 (int8_t)s16v[k + 5], s32v[k + 6], s16v[k + 7]));
    int16_t p = 11, q = -22;
    char r = 'A';
    R32(ptrs(&p, 100000, &q, &r, -7));
    struct big b = fill(7);
    for (int i = 0; i < 12; i += 4)
        RS16(b.v[i]);
    R32(b.sum);
    for (unsigned k = 0; k + 1 < N_ELEMS(s32v); k += 2)
        R32(pressure(s32v[k], s32v[k + 1]));
}
