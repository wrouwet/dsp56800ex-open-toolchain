/* 32-bit arithmetic and logic. */
#include "harness.h"

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(u32v); i++)
        for (unsigned j = 0; j < N_ELEMS(u32v); j += 3) {
            uint32_t a = u32v[i], b = u32v[j];
            R32(a + b);
            R32(a - b);
            R32(a & b);
            R32(a | b);
            R32(a ^ b);
            R32(a * b);
        }
    for (unsigned i = 0; i < N_ELEMS(s32v); i++) {
        int32_t a = s32v[i];
        R32(-a);
        R32(~a);
        R32(a + 100000);
        R32(a - 1);
        R32(a * 10);
        R32((int16_t)a);
        R32((uint16_t)a);
        R32((int8_t)a);
        R32(a >> 16);
    }
}
