/* Loop shapes for the hardware DO / REP loops (DSCHWLoops): constant counts
 * (1, 2, large), counts from a 16-bit variable with steps 1, 2 and 4,
 * counting down, the counter also used in the body, zero and negative
 * bounds (the body must not run), a call in the body (stays a software
 * loop), and nests where only the inner loop is a hardware loop. */
#include "harness.h"

static int16_t buf[300];
static int32_t lbuf[40];
static volatile int16_t vn[] = {0, 1, 2, 7, 64, -3, 255};

__attribute__((noinline)) static int32_t sum_n(const int16_t *p, int16_t n)
{
    int32_t s = 0;
    for (int16_t i = 0; i < n; i++)
        s += p[i];
    return s;
}

__attribute__((noinline)) static int32_t sum_step2(const int16_t *p, int16_t n)
{
    int32_t s = 0;
    for (int16_t i = 0; i < n; i += 2)
        s = s * 3 + p[i];
    return s;
}

__attribute__((noinline)) static int32_t sum_long_n(const int32_t *p, int16_t n)
{
    int32_t s = 0;
    for (int16_t i = 0; i < n; i++)
        s ^= p[i] + i;          /* counter used in the body */
    return s;
}

__attribute__((noinline)) static int32_t count_down(const int16_t *p, int16_t n)
{
    int32_t s = 0;
    for (int16_t i = n; i > 0; i--)
        s += p[i - 1] * (int32_t)i;
    return s;
}

__attribute__((noinline)) static void fill(int16_t *p, int16_t n, int16_t v)
{
    for (int16_t i = 0; i < n; i++)
        p[i] = v;
}

__attribute__((noinline)) static int16_t once(void)
{
    int16_t s = 5;
    for (int i = 0; i < 1; i++)
        s += buf[i];
    return s;
}

__attribute__((noinline)) static int32_t big(void)
{
    int32_t s = 0;
    for (int i = 0; i < 300; i++)
        s += buf[i];
    return s;
}

static int16_t calls;
__attribute__((noinline)) static int16_t tick(int16_t x) { calls++; return x + 1; }

__attribute__((noinline)) static int16_t with_call(int16_t n)
{
    int16_t s = 0;
    for (int16_t i = 0; i < n; i++)
        s = tick(s);
    return s;
}

__attribute__((noinline)) static int32_t nest(int16_t rows, int16_t cols)
{
    int32_t s = 0;
    for (int16_t r = 0; r < rows; r++)
        for (int16_t c = 0; c < cols; c++)
            s += buf[r * cols + c] ^ r;
    return s;
}

void run_tests(void)
{
    for (int i = 0; i < 300; i++)
        buf[i] = (int16_t)(s16v[i & 15] + i * 7);
    for (int i = 0; i < 40; i++)
        lbuf[i] = s32v[i & 15] >> (i & 7);
    for (unsigned k = 0; k < N_ELEMS(vn); k++) {
        int16_t n = vn[k];
        int16_t m = n > 40 ? 40 : n;
        R32(sum_n(buf, n));
        R32(sum_step2(buf + 1, n));
        R32(sum_long_n(lbuf, m));
        R32(count_down(buf, n));
        calls = 0;
        RS16(with_call(n));
        R16(calls);
    }
    RS16(once());
    R32(big());
    fill(buf + 10, 5, -9);
    fill(buf + 20, 0, 1234);
    fill(buf + 30, -2, 1234);
    R32(sum_n(buf, 40));
    R32(nest(3, 4));
    R32(nest(5, 1));
    R32(nest(0, 9));
    R32(nest(4, 0));
}
