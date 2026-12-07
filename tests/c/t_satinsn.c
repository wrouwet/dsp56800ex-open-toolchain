/* Saturating arithmetic in plain C, which the compiler maps onto SAT:
 * 16-bit saturating add and subtract (move.w, add/sub, sat), clamps of
 * sums of 16-bit values (sxt.l, asl16, sat), and a full-range 32-bit clamp
 * that must stay a compare (it doesn't fit in 20 bits); edge values, a
 * saturating accumulation loop and a saturating Q15 mix; and abs() on 32
 * bits (SXT.L, ABS). */
#include "harness.h"

static int16_t clamp16(int32_t s) { return (int16_t)(s > 32767 ? 32767 : s < -32768 ? -32768 : s); }
__attribute__((noinline)) static int16_t sadd(int16_t a, int16_t b) { return clamp16((int32_t)a + b); }
__attribute__((noinline)) static int16_t ssub(int16_t a, int16_t b)
{
    int32_t s = (int32_t)a - b;
    if (s > 32767)
        s = 32767;
    if (s < -32768)
        s = -32768;
    return (int16_t)s;
}
__attribute__((noinline)) static int16_t sum3(int16_t a, int16_t b, int16_t c)
{
    return clamp16((int32_t)a + b + c);
}
__attribute__((noinline)) static int16_t sat32(int32_t x) { return clamp16(x); }
__attribute__((noinline)) static int16_t sacc(const int16_t *v, int16_t n)
{
    int16_t s = 0;
    for (int16_t i = 0; i < n; i++)
        s = sadd(s, v[i]);
    return s;
}
/* Mix two Q15 signals at gains, saturating: clamp(a*g + b*h >> 15). */
__attribute__((noinline)) static int16_t mix(int16_t a, int16_t b, int16_t g, int16_t h)
{
    int32_t s = (((int32_t)a * g) >> 15) + (((int32_t)b * h) >> 15);
    return clamp16(s);
}

/* abs() on 32 bits: SXT.L + ABS (INT_MIN wraps, as -fwrapv defines). */
__attribute__((noinline)) static int32_t abs32(int32_t x) { return x < 0 ? -x : x; }

void run_tests(void)
{
    static const int32_t av[] = {0, 1, -1, 32767, -32768, 65535, -65536, 0x7fffffff,
                                 -0x7fffffff, (int32_t)0x80000000, 0x12345678, -0x12345678};
    for (unsigned i = 0; i < N_ELEMS(av); i++)
        R32(abs32(av[i]));
    static const int16_t e[] = {0, 1, -1, 2, -2, 100, -100, 16384, -16384, 32766, -32767, 32767,
                                -32768, 20000, -20000, 0x1234};
    for (unsigned i = 0; i < N_ELEMS(e); i++)
        for (unsigned j = 0; j < N_ELEMS(e); j++) {
            RS16(sadd(e[i], e[j]));
            RS16(ssub(e[i], e[j]));
            RS16(sum3(e[i], e[j], e[(i + j) % N_ELEMS(e)]));
        }
    static const int32_t w[] = {0, 32767, 32768, -32768, -32769, 65535, -65536, 0x7fffffff,
                                (int32_t)0x80000000, 0x00080000, -0x00080000, 0x12345678,
                                524287, -524288, 1000000, -1000000};
    for (unsigned i = 0; i < N_ELEMS(w); i++)
        RS16(sat32(w[i]));
    int16_t v[40];
    for (int16_t i = 0; i < 40; i++)
        v[i] = (int16_t)(e[i % N_ELEMS(e)] ^ (i * 517));
    RS16(sacc(v, 40));
    for (unsigned i = 0; i < 16; i++)
        RS16(mix(e[i], e[15 - i], 23170, -32768));
}
