/* Widening multiplies: 16x16->32 and 32x32->64 (LLVM's MULHU/UMUL_LOHI). */
#include "harness.h"

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(u32v); i++)
        for (unsigned j = 0; j < N_ELEMS(u32v); j += 3) {
            uint32_t a = u32v[i], b = u32v[j];
            uint64_t p = (uint64_t)a * b;
            R32(p);
            R32(p >> 32);
            int64_t sp = (int64_t)(int32_t)a * (int32_t)b;
            R32(sp >> 32);
        }
    for (unsigned i = 0; i < N_ELEMS(u16v); i++)
        for (unsigned j = 0; j < N_ELEMS(u16v); j += 3) {
            uint16_t a = u16v[i], b = u16v[j];
            R32((uint32_t)a * b);
            R16(((uint32_t)a * b) >> 16);
            R32((int32_t)(int16_t)a * (int16_t)b);
        }
}
