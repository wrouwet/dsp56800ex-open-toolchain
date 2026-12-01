/* Calls: argument registers, mixed sizes, pointers, recursion, results. */
#include "harness.h"

__attribute__((noinline)) static int16_t f4(int16_t a, int16_t b, int16_t c, int16_t d)
{
    return (int16_t)(a - 2 * b + 3 * c - 4 * d);
}

__attribute__((noinline)) static int32_t fl(int32_t a, int32_t b)
{
    return a - b;
}

__attribute__((noinline)) static int32_t fmix(int16_t a, int32_t b, int16_t c)
{
    return b + a * (int32_t)c;
}

__attribute__((noinline)) static int16_t *fptr(int16_t *p, int16_t *q)
{
    return *p > *q ? p : q;
}

__attribute__((noinline)) static uint16_t fib(uint16_t n)
{
    return n < 2 ? n : (uint16_t)(fib(n - 1) + fib(n - 2));
}

__attribute__((noinline)) static uint32_t fact(uint16_t n)
{
    return n ? n * fact(n - 1) : 1;
}

static int16_t (*volatile fp)(int16_t, int16_t, int16_t, int16_t) = f4;

void run_tests(void)
{
    for (unsigned i = 0; i + 3 < N_ELEMS(s16v); i++)
        RS16(f4(s16v[i], s16v[i + 1], s16v[i + 2], s16v[i + 3]));
    for (unsigned i = 0; i + 1 < N_ELEMS(s32v); i++)
        R32(fl(s32v[i], s32v[i + 1]));
    for (unsigned i = 0; i + 2 < N_ELEMS(s16v); i++)
        R32(fmix(s16v[i], s32v[i], s16v[i + 2]));
    int16_t x = 5, y = -9;
    R16(*fptr(&x, &y));
    R16(fptr(&x, &y) == &x);
    R16(fib(15));
    R32(fact(10));
    RS16(fp(1, 2, 3, 4));
}
