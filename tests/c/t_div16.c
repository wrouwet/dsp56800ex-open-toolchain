/* 16-bit division and remainder through the runtime (DIV-based
 * __udivhi3/__umodhi3/__divhi3/__modhi3): divisors 1 and >= 0x8000 (the
 * cases DIV can't take), dividends >= 0x8000, every sign combination, a
 * sweep of divisors 2..300 against a few dividends, and a pseudo-random
 * walk. Operands come through volatile helpers so nothing is folded. */
#include "harness.h"

static volatile uint16_t vu;
static volatile int16_t vs;
static uint16_t U(uint16_t x) { vu = x; return vu; }
static int16_t S(int16_t x) { vs = x; return vs; }

void run_tests(void)
{
    static const uint16_t un[] = {0, 1, 2, 3, 7, 100, 255, 256, 1000, 0x1234, 0x7ffe, 0x7fff,
                                  0x8000, 0x8001, 0x9999, 0xbeef, 0xfffe, 0xffff};
    static const uint16_t ud[] = {1, 2, 3, 5, 7, 10, 16, 255, 256, 1000, 0x1234, 0x7fff,
                                  0x8000, 0x8001, 0xc000, 0xfffe, 0xffff};
    for (unsigned i = 0; i < N_ELEMS(un); i++)
        for (unsigned j = 0; j < N_ELEMS(ud); j++) {
            uint16_t n = U(un[i]), d = U(ud[j]);
            R16(n / d);
            R16(n % d);
        }
    static const int16_t sn[] = {0, 1, -1, 2, -2, 7, -7, 100, -100, 12345, -12345, 32767, -32767,
                                 -32768};
    static const int16_t sd[] = {1, -1, 2, -2, 3, -3, 7, -7, 10, -10, 255, -256, 32767, -32767,
                                 -32768};
    for (unsigned i = 0; i < N_ELEMS(sn); i++)
        for (unsigned j = 0; j < N_ELEMS(sd); j++) {
            int16_t n = S(sn[i]), d = S(sd[j]);
            if (n == -32768 && d == -1)
                continue;                         /* overflows: undefined in C */
            RS16(n / d);
            RS16(n % d);
        }
    uint16_t acc = 0;
    for (uint16_t d = 2; d <= 300; d++) {
        uint16_t a = U(0xffff), b = U(0x8000), c = U(12345);
        acc = (uint16_t)(acc * 31 + a / d + (a % d) * 7 + b / d + (b % d) * 3 + c / d + c % d);
    }
    R16(acc);
    uint16_t x = 1;
    uint16_t h = 0;
    for (int16_t i = 0; i < 500; i++) {
        x = (uint16_t)(x * 25173u + 13849u);
        uint16_t y = (uint16_t)(x * 3u + 7u);
        uint16_t d = (uint16_t)((y >> (i & 15)) | 1u);
        h = (uint16_t)(h * 33 + U(x) / d + U(x) % d);
        int16_t sx = (int16_t)x, sdv = (int16_t)(d == 0xffff ? 3 : d);
        h = (uint16_t)(h ^ (uint16_t)(S(sx) / sdv) ^ (uint16_t)(S(sx) % sdv << 3));
    }
    R16(h);
}
