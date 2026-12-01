/* Bit operations LLVM expands: clz/ctz/popcount, rotates, byte swaps. */
#include "harness.h"

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(u32v); i++) {
        uint32_t a = u32v[i];
        if (a) {
            R16(__builtin_clzl(a) - (sizeof(long) * 8 - 32));
            R16(__builtin_ctzl(a));
        }
        R16(__builtin_popcountl(a));
        R32((a << 7) | (a >> 25));
        R32(__builtin_bswap32(a));
    }
    for (unsigned i = 0; i < N_ELEMS(u16v); i++) {
        uint16_t a = u16v[i];
        if (a) {
            R16(__builtin_clz(a) - (sizeof(int) * 8 - 16));
            R16(__builtin_ctz(a));
        }
        R16(__builtin_popcount(a));
        R16((uint16_t)(a << 3) | (a >> 13));
        R16(__builtin_bswap16(a));
    }
}
