/* 16-bit multiplies with operands in awkward registers: arguments arrive
 * in Y0, Y1, A1, B1, and only some register pairs encode IMPY.W, so the
 * compiler sometimes has to save Y0/X0 on the stack (see
 * DSCInstrInfo::expandPostRAPseudo). 32-bit multiplies too. */
#include "harness.h"

__attribute__((noinline)) static int16_t cd(int16_t a, int16_t b, int16_t c, int16_t d)
{
    int16_t p = (int16_t)(c * d);                /* A1 * B1: not encodable */
    return (int16_t)(p + a - b);                 /* a, b stay live in Y0, Y1 */
}

__attribute__((noinline)) static int16_t mix(int16_t a, int16_t b, int16_t c, int16_t d)
{
    int16_t p = (int16_t)(c * c), q = (int16_t)(d * d), r = (int16_t)(c * d);
    return (int16_t)(p - q + r + a * b);
}

__attribute__((noinline)) static int32_t m32(int32_t a, int32_t b, int32_t c)
{
    return a * b - c * c + (a + 1) * (b - 1);
}

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(s16v); i++) {
        int16_t a = s16v[i], b = s16v[(i + 1) & 15], c = s16v[(i + 6) & 15], d = s16v[(i + 11) & 15];
        RS16(cd(a, b, c, d));
        RS16(mix(a, b, c, d));
    }
    for (unsigned i = 0; i < N_ELEMS(s32v); i += 2)
        R32(m32(s32v[i], s32v[(i + 3) & 15], s32v[(i + 7) & 15]));
}
