/* 64-bit add / subtract carries (ADC / SBC): halves that come straight from
 * 32-bit arithmetic which overflowed (so the accumulator's extension bits
 * are not the sign of bit 31), every carry/borrow combination, chains of
 * sums, and multiply-accumulate into 64 bits. */
#include "harness.h"

__attribute__((noinline)) static int64_t add64(int64_t a, int64_t b) { return a + b; }
__attribute__((noinline)) static uint64_t sub64(uint64_t a, uint64_t b) { return a - b; }

/* Halves built from 32-bit adds that wrap: lo = x + y, hi = x - y. */
__attribute__((noinline)) static uint64_t join_add(uint32_t x, uint32_t y, uint64_t acc)
{
    uint32_t lo = x + y, hi = x - y;
    return acc + (((uint64_t)hi << 32) | lo);
}

__attribute__((noinline)) static uint64_t join_sub(uint32_t x, uint32_t y, uint64_t acc)
{
    uint32_t lo = x + y;
    return acc - lo;
}

static void r64(uint64_t v)
{
    R32((uint32_t)v);
    R32((uint32_t)(v >> 32));
}

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(u32v); i++)
        for (unsigned j = 0; j < N_ELEMS(u32v); j++) {
            uint64_t a = ((uint64_t)u32v[(i + 3) & 15] << 32) | u32v[i];
            uint64_t b = ((uint64_t)u32v[(j + 7) & 15] << 32) | u32v[j];
            r64((uint64_t)add64((int64_t)a, (int64_t)b));
            r64(sub64(a, b));
            r64(join_add(u32v[i], u32v[j], a));
            r64(join_sub(u32v[i], u32v[j], b));
        }
    /* Running sums: carries out of the low half many times. */
    uint64_t s = 0, d = ~0ull;
    int64_t m = 0;
    for (unsigned k = 0; k < 64; k++) {
        uint32_t v = u32v[k & 15] ^ (k * 0x9e3779b9u);
        s += v;
        d -= (uint64_t)v << (k & 31);
        m += (int64_t)s32v[k & 15] * s32v[(k * 5) & 15];
        if ((k & 7) == 7) {
            r64(s);
            r64(d);
            r64((uint64_t)m);
        }
    }
}
