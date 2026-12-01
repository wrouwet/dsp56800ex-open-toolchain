/* Comparisons, signed and unsigned, 16 and 32 bits, as values and branches. */
#include "harness.h"

static uint16_t branchy16(int16_t a, int16_t b)
{
    uint16_t r = 0;
    if (a < b) r |= 1;
    if (a <= b) r |= 2;
    if (a > b) r |= 4;
    if (a >= b) r |= 8;
    if (a == b) r |= 16;
    if (a != b) r |= 32;
    if ((uint16_t)a < (uint16_t)b) r |= 64;
    if ((uint16_t)a <= (uint16_t)b) r |= 128;
    if ((uint16_t)a > (uint16_t)b) r |= 256;
    if ((uint16_t)a >= (uint16_t)b) r |= 512;
    return r;
}

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(s16v); i++)
        for (unsigned j = 0; j < N_ELEMS(s16v); j++) {
            int16_t a = s16v[i], b = s16v[j];
            R16(branchy16(a, b));
            R16((a < b) + 2 * (a > b) + 4 * ((uint16_t)a < (uint16_t)b));
            RS16(a < b ? a : b);
            RS16(a > b ? a - b : b - a);
        }
    for (unsigned i = 0; i < N_ELEMS(s32v); i++)
        for (unsigned j = 0; j < N_ELEMS(s32v); j += 2) {
            int32_t a = s32v[i], b = s32v[j];
            R16((a < b) | (a <= b) << 1 | (a > b) << 2 | (a >= b) << 3 | (a == b) << 4 |
                ((uint32_t)a < (uint32_t)b) << 5 | ((uint32_t)a > (uint32_t)b) << 6);
            R32(a > b ? a : b);
        }
    for (unsigned i = 0; i < N_ELEMS(s16v); i++) {
        int16_t a = s16v[i];
        R16((a < 0) + 2 * (a == 0) + 4 * (a > 100) + 8 * (a <= -7) + 16 * (a != 255));
    }
}
