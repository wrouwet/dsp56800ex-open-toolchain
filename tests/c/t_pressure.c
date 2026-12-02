/* Register pressure: many simultaneously live 16- and 32-bit values,
 * long expressions, values that must survive calls. */
#include "harness.h"

static int32_t __attribute__((noinline)) id32(int32_t x) { return x; }
static int16_t __attribute__((noinline)) id16(int16_t x) { return x; }

static int32_t mix(const int16_t *a, const int32_t *b)
{
    int16_t a0 = a[0], a1 = a[1], a2 = a[2], a3 = a[3], a4 = a[4], a5 = a[5], a6 = a[6], a7 = a[7];
    int32_t b0 = b[0], b1 = b[1], b2 = b[2], b3 = b[3], b4 = b[4], b5 = b[5];
    /* int is 16 bits on the DSC: do the arithmetic in 32 bits explicitly */
    int32_t r = (a0 + (int32_t)a1 * a2) ^ (b0 - b1);
    r += ((int32_t)a3 - a4) * ((int32_t)a5 + a6) - a7;
    r ^= b2 + (b3 >> 3) - (b4 << 2) + b5;
    int32_t keep = r + a0 + a7 + b0 + b5;       /* all live across the calls */
    r += id32(b3) + id16(a4);
    r -= id32(b1 ^ b2) + id16((int16_t)(a1 - a2));
    return r + keep + a1 + a2 + a3 + a5 + a6 + b2 + b3 + b4;
}

static uint32_t poly(uint32_t x)
{
    uint32_t x2 = x * x, x3 = x2 * x, x4 = x3 * x, x5 = x4 * x;
    return 7 * x5 + 3 * x4 - 11 * x3 + 13 * x2 - 17 * x + 19 + (x5 ^ x3) - (x4 | x2);
}

void run_tests(void)
{
    int16_t a[8];
    int32_t b[6];
    for (int r = 0; r < 8; r++) {
        for (int i = 0; i < 8; i++)
            a[i] = s16v[(i + r) & 15];
        for (int i = 0; i < 6; i++)
            b[i] = s32v[(i * 3 + r) & 15];
        R32(mix(a, b));
    }
    for (unsigned i = 0; i < N_ELEMS(s32v); i++)
        R32(poly((uint32_t)s32v[i]));
}
