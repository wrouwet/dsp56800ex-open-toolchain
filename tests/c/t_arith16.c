/* 16-bit arithmetic and logic over all pairs of interesting values. */
#include "harness.h"

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(u16v); i++)
        for (unsigned j = 0; j < N_ELEMS(u16v); j++) {
            uint16_t a = u16v[i], b = u16v[j];
            R16(a + b);
            R16(a - b);
            R16(a & b);
            R16(a | b);
            R16(a ^ b);
            R16(a * b);
        }
    for (unsigned i = 0; i < N_ELEMS(s16v); i++) {
        int16_t a = s16v[i];
        RS16(-a);
        RS16(~a);
        RS16(a + 1000);
        RS16(a - 3);
        RS16(a & 0x0ff0);
        RS16(a | 0x8001);
        RS16(a ^ 0x5555);
        RS16(a * 3);
        RS16(a * -7);
        R16(!a);
    }
}
