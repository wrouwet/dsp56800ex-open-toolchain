/* Shifts by constants and by variables. */
#include "harness.h"

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(u16v); i++) {
        uint16_t a = u16v[i];
        int16_t s = (int16_t)a;
        R16(a << 1);
        R16(a << 4);
        R16(a << 15);
        R16(a >> 1);
        R16(a >> 7);
        R16(a >> 15);
        RS16(s >> 1);
        RS16(s >> 9);
        RS16(s >> 15);
        for (volatile unsigned n = 0; n < 16; n += 5) {
            R16(a << n);
            R16(a >> n);
            RS16(s >> n);
        }
    }
    for (unsigned i = 0; i < N_ELEMS(u32v); i++) {
        uint32_t a = u32v[i];
        int32_t s = (int32_t)a;
        R32(a << 1);
        R32(a << 16);
        R32(a << 31);
        R32(a >> 3);
        R32(a >> 16);
        R32(a >> 31);
        R32(s >> 5);
        R32(s >> 16);
        R32(s >> 31);
        for (volatile unsigned n = 0; n < 32; n += 7) {
            R32(a << n);
            R32(a >> n);
            R32(s >> n);
        }
    }
}
