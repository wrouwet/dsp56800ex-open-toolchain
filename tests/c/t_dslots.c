/* Code shapes the assembler's delay-slot filling rewrites (RTS -> RTSD,
 * BRA -> BRAD, instructions moved into the slots): functions ending in
 * stores, register moves, constant loads and 32-bit results; early returns
 * from several branches; a multiply-accumulate loop (REP) right before the
 * return; if/else chains and loops with break/continue (unconditional
 * branches); and calls whose results are used right after returning. */
#include "harness.h"

static int16_t g16;
static int32_t g32;
static int16_t arr[16];

__attribute__((noinline)) static void store_last(int16_t a, int16_t b) { g16 = a; arr[3] = b; }
__attribute__((noinline)) static int16_t move_last(int16_t a, int16_t b) { return (int16_t)(a + b); }
__attribute__((noinline)) static int16_t const_last(int16_t a) { g16 = a; return 42; }
__attribute__((noinline)) static int32_t long_last(int32_t a) { g32 = a; return a + 0x10001; }
__attribute__((noinline)) static int16_t early(int16_t x)
{
    if (x < 0)
        return -1;
    if (x == 0)
        return 0;
    if (x > 100) {
        g16 = x;
        return 2;
    }
    return 1;
}
__attribute__((noinline)) static int32_t mac_last(const int16_t *a, const int16_t *b, int16_t n)
{
    int32_t s = 0;
    for (int16_t i = 0; i < n; i++)
        s += (int32_t)a[i] * b[i];
    return s;
}
__attribute__((noinline)) static int16_t chain(int16_t x)
{
    int16_t r;
    if (x & 1)
        r = 10;
    else if (x & 2)
        r = 20;
    else if (x & 4)
        r = 30;
    else
        r = 40;
    g16 = r;
    return (int16_t)(r + x);
}
__attribute__((noinline)) static int16_t loopy(int16_t n)
{
    int16_t s = 0, i = 0;
    for (;;) {
        i++;
        if (i > n)
            break;
        if (i % 3 == 0)
            continue;
        s = (int16_t)(s + i);
        if (s > 500)
            break;
    }
    return s;
}
__attribute__((noinline)) static int16_t nested(int16_t a, int16_t b)
{
    int16_t s = 0;
    for (int16_t i = 0; i < a; i++) {
        int16_t j = 0;
        while (j < b) {
            if ((i ^ j) & 1)
                s++;
            else
                s = (int16_t)(s - 2);
            j++;
        }
    }
    return s;
}
__attribute__((noinline)) static int32_t calls(int16_t x)
{
    int16_t a = move_last(x, 3);
    int32_t b = long_last(a);
    int16_t c = early(a) + chain(x);
    return b + c;
}

void run_tests(void)
{
    static const int16_t v[] = {-5, -1, 0, 1, 2, 3, 4, 7, 8, 100, 101, 1000};
    for (unsigned i = 0; i < N_ELEMS(v); i++) {
        store_last(v[i], (int16_t)(v[i] * 2));
        RS16(g16);
        RS16(arr[3]);
        RS16(move_last(v[i], 9));
        RS16(const_last(v[i]));
        RS16(g16);
        R32(long_last((int32_t)v[i] * 1000));
        R32(g32);
        RS16(early(v[i]));
        RS16(chain(v[i]));
        RS16(loopy(v[i]));
        RS16(nested((int16_t)(v[i] & 7), 5));
        R32(calls(v[i]));
    }
    int16_t a[16], b[16];
    for (int16_t i = 0; i < 16; i++) {
        a[i] = (int16_t)(i * 123 - 900);
        b[i] = (int16_t)(700 - i * 77);
    }
    for (int16_t n = 0; n <= 16; n += 4)
        R32(mac_last(a, b, n));
}
