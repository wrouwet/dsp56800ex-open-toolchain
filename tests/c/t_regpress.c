/* Register allocation around IMPYUU (16x16 unsigned multiply, one factor
 * in A0 or C0) and the word moves into A0/B0: MachineCSE used to narrow a
 * zero-extended value that is also a call argument to A alone, and
 * ((uint32_t)(hz / 10 + 1) * 10000) / hz failed with "ran out of
 * registers". */
#include "harness.h"

__attribute__((noinline)) static uint32_t cycles_len(uint16_t hz)
{
    int32_t cyc = hz / 10 + 1;
    return ((uint32_t)cyc * 10000L) / hz;
}

__attribute__((noinline)) static uint32_t mix(uint16_t a, uint16_t b, uint16_t c)
{
    uint32_t x = (uint32_t)(a / 7 + 1) * b;
    uint32_t y = (uint32_t)(b / 13 + 3) * c;
    return (x + y) / (uint16_t)(c | 1) + x / (uint16_t)(a | 1);
}

void run_tests(void)
{
    static volatile const uint16_t hz[] = {1, 7, 10, 50, 99, 100, 333, 1000, 4500, 9999, 65535};
    for (unsigned i = 0; i < N_ELEMS(hz); i++)
        R32(cycles_len(hz[i]));
    for (unsigned i = 0; i < N_ELEMS(u16v); i++)
        R32(mix(u16v[i], u16v[(i + 3) & 15], u16v[(i + 7) & 15]));
}
