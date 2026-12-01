/* Division and remainder, 16 and 32 bits (runtime/libgcc.c helpers). */
#include "harness.h"

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(u16v); i++)
        for (unsigned j = 1; j < N_ELEMS(u16v); j++) {
            uint16_t a = u16v[i], b = u16v[j];
            int16_t sa = s16v[i], sb = s16v[j];
            R16(a / b);
            R16(a % b);
            if (sb && !(sa == -32768 && sb == -1)) {
                RS16(sa / sb);
                RS16(sa % sb);
            }
        }
    for (unsigned i = 0; i < N_ELEMS(u32v); i++)
        for (unsigned j = 1; j < N_ELEMS(u32v); j++) {
            uint32_t a = u32v[i], b = u32v[j];
            int32_t sa = s32v[i], sb = s32v[j];
            R32(a / b);
            R32(a % b);
            if (sb && !(sa == INT32_MIN && sb == -1)) {
                R32(sa / sb);
                R32(sa % sb);
            }
        }
}
