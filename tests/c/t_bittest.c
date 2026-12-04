/* Bit tests, which the compiler turns into BFTSTL ((x & m) == 0) and
 * BFTSTH ((x & m) == m) plus a carry branch: single bits, multi-bit masks
 * (all set, all clear, some set), the top bit, on registers, globals,
 * struct fields through a pointer and volatile words (tested in memory),
 * in branches, selects and a polling-style loop. */
#include "harness.h"

struct dev { uint16_t ctrl, stat, data; };
static volatile uint16_t vreg;
uint16_t gflags;

#define T(name, expr) __attribute__((noinline)) static int16_t name(uint16_t x) \
    { if (expr) return 1; return 0; }
T(b_bit10, x & 0x0400)
T(b_nbit10, !(x & 0x0400))
T(b_all, (x & 0x0c00) == 0x0c00)
T(b_notall, (x & 0x0c00) != 0x0c00)
T(b_none, (x & 0x8001) == 0)
T(b_top, x & 0x8000)
T(b_ffff, (x & 0xffff) == 0xffff)
T(b_low, (x & 0x00ff) != 0)

__attribute__((noinline)) static int16_t g_test(void)
{
    return (int16_t)(((gflags & 2) ? 1 : 0) + ((gflags & 0x30) == 0x30 ? 2 : 0) +
                     (!(gflags & 0x8000) ? 4 : 0));
}
__attribute__((noinline)) static int16_t s_test(const struct dev *d)
{
    int16_t r = 0;
    if (d->stat & 0x0001)
        r += 1;
    if ((d->stat & 0x0300) == 0x0300)
        r += 2;
    if (!(d->ctrl & 0x0080))
        r += 4;
    return r;
}
__attribute__((noinline)) static int16_t v_test(void)
{
    return (int16_t)((vreg & 0x0040) ? 3 : 5);
}
/* Polling: count reads until bit 6 of the "register" comes up. */
__attribute__((noinline)) static int16_t poll(uint16_t start)
{
    int16_t n = 0;
    vreg = start;
    while (!(vreg & 0x0040)) {
        vreg = (uint16_t)(vreg + 3);
        n++;
    }
    return n;
}
__attribute__((noinline)) static int16_t sel(uint16_t x, int16_t a, int16_t b)
{
    return (x & 0x0102) == 0x0102 ? a : b;
}

void run_tests(void)
{
    static const uint16_t v[] = {0, 1, 0x0400, 0x0800, 0x0c00, 0x0c01, 0x8000, 0x8001, 0x7fff,
                                 0xffff, 0x00ff, 0x0100, 0xfbff, 0xf3ff, 0x1234, 0xedcb};
    for (unsigned i = 0; i < N_ELEMS(v); i++) {
        uint16_t x = v[i];
        R16(b_bit10(x) | b_nbit10(x) << 1 | b_all(x) << 2 | b_notall(x) << 3 |
            b_none(x) << 4 | b_top(x) << 5 | b_ffff(x) << 6 | b_low(x) << 7);
        gflags = x;
        RS16(g_test());
        struct dev d = {x, (uint16_t)(x ^ 0x0301), (uint16_t)i};
        RS16(s_test(&d));
        vreg = x;
        RS16(v_test());
        RS16(sel(x, (int16_t)i, (int16_t)-i));
    }
    RS16(poll(0));
    RS16(poll(0x0040));
    RS16(poll(0x1000));
}
