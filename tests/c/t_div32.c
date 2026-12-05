/* 32-bit division and remainder through the runtime: divisors 2..0x7FFF
 * take three DIV runs, 16-bit operands the 16-bit path, the rest a loop.
 * Divisors on both sides of each boundary (1, 2, 0x7FFF, 0x8000, 0xFFFF,
 * 0x10000, large), dividends small and large, every sign combination and
 * a pseudo-random sweep; volatile operands so nothing is folded. */
#include "harness.h"

static volatile uint32_t vu;
static volatile int32_t vs;
static uint32_t U(uint32_t x) { vu = x; return vu; }
static int32_t S(int32_t x) { vs = x; return vs; }

void run_tests(void)
{
    static const uint32_t un[] = {0, 1, 2, 0x7fff, 0xffff, 0x10000, 0x12345678, 0x7fffffff,
                                  0x80000000, 0xdeadbeef, 0xfffffffe, 0xffffffff, 1000000,
                                  0x00ff00ff};
    static const uint32_t ud[] = {1, 2, 3, 7, 10, 255, 256, 1000, 0x1234, 0x7ffe, 0x7fff,
                                  0x8000, 0x8001, 0xffff, 0x10000, 0x10001, 0x12345678,
                                  0x7fffffff, 0x80000000, 0xffffffff};
    for (unsigned i = 0; i < N_ELEMS(un); i++)
        for (unsigned j = 0; j < N_ELEMS(ud); j++) {
            uint32_t n = U(un[i]), d = U(ud[j]);
            R32(n / d);
            R32(n % d);
        }
    static const int32_t sn[] = {0, 1, -1, 7, -7, 100000, -100000, 0x7fffffff,
                                 -0x7fffffff, (int32_t)0x80000000, 0x12345678, -0x12345678};
    /* -0x8000L: with a 16-bit int, -0x8000 is +32768 (0x8000 is unsigned). */
    static const int32_t sd[] = {1, -1, 2, -2, 3, -3, 10, -10, 0x7fff, -0x7fff, 0x8000,
                                 -0x8000L, 65536, -65536, 0x7fffffff, (int32_t)0x80000000};
    for (unsigned i = 0; i < N_ELEMS(sn); i++)
        for (unsigned j = 0; j < N_ELEMS(sd); j++) {
            int32_t n = S(sn[i]), d = S(sd[j]);
            if (n == (int32_t)0x80000000 && d == -1)
                continue;                         /* overflows: undefined in C */
            R32(n / d);
            R32(n % d);
        }
    uint32_t x = 1, h = 0;
    for (int16_t i = 0; i < 300; i++) {
        x = x * 1664525u + 1013904223u;
        uint32_t d = (x >> (i & 31)) | 1u;
        if ((i & 3) == 0)
            d &= 0x7fff;
        if (!d)
            d = 3;
        h = h * 33u + U(x) / d + U(x) % d;
        int32_t sx = (int32_t)x, sdv = (int32_t)(d == 0xffffffffu ? 5 : d);
        if (i & 1)
            sdv = -sdv;
        h ^= (uint32_t)(S(sx) / sdv) + ((uint32_t)(S(sx) % sdv) << 5);
    }
    R32(h);
}
