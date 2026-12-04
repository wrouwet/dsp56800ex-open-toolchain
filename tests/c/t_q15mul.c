/* Q15 multiplies written in plain C, which the compiler maps onto MPY
 * (truncated high half of 2ab) and MPYR (rounded half up; crt0 sets OMR.R),
 * and 32-bit multiply-adds, which become IMAC32: edge values, rounding ties,
 * -1 * -1 (wraps to -1, as the C expression does), constants, a Q15 FIR, and
 * look-alikes that must keep their own meaning; and unsigned 16 x 16 -> 32
 * products (IMPYUU), alone and accumulated. */
#include "harness.h"

static int16_t q15_t(int16_t a, int16_t b) { return (int16_t)(((int32_t)a * b) >> 15); }
static int16_t q15_r(int16_t a, int16_t b) { return (int16_t)(((int32_t)a * b + 0x4000) >> 15); }

__attribute__((noinline)) static int16_t f_t(int16_t a, int16_t b) { return q15_t(a, b); }
__attribute__((noinline)) static int16_t f_r(int16_t a, int16_t b) { return q15_r(a, b); }
__attribute__((noinline)) static int16_t f_const(int16_t x)
{
    return (int16_t)(q15_r(x, 23170) + q15_t(x, -13107) + q15_r(-16384, x));
}
__attribute__((noinline)) static int16_t f_fir(const int16_t *x, const int16_t *h, int16_t n)
{
    int16_t s = 0;
    for (int16_t i = 0; i < n; i++)
        s = (int16_t)(s + q15_r(x[i], h[i]));
    return s;
}
/* Look-alikes. */
__attribute__((noinline)) static int16_t f_shift14(int16_t a, int16_t b)
{
    return (int16_t)(((int32_t)a * b) >> 14);
}
__attribute__((noinline)) static int16_t f_round13(int16_t a, int16_t b)
{
    return (int16_t)(((int32_t)a * b + 0x2000) >> 15);
}
__attribute__((noinline)) static int16_t f_wide(int32_t a, int16_t b)
{
    return (int16_t)((int32_t)((uint32_t)a * (uint32_t)(int32_t)b) >> 15); /* a wider */
}
__attribute__((noinline)) static int32_t f_hi32(int16_t a, int16_t b)
{
    return ((int32_t)a * b) >> 15;                    /* 32-bit result kept */
}
/* IMAC32: 32-bit acc + a * b. */
__attribute__((noinline)) static int32_t f_imac(int32_t acc, int32_t a, int32_t b)
{
    return (int32_t)((uint32_t)acc + (uint32_t)a * (uint32_t)b);
}
__attribute__((noinline)) static int32_t f_poly(int32_t x)
{
    /* Horner: each step is acc * x + c. */
    uint32_t r = 3;
    r = r * (uint32_t)x + 7;
    r = r * (uint32_t)x + 0x12345;
    r = r * (uint32_t)x + (uint32_t)-99;
    return (int32_t)r;
}
__attribute__((noinline)) static int32_t f_dot32(const int32_t *a, const int32_t *b, int16_t n)
{
    uint32_t s = 0;
    for (int16_t i = 0; i < n; i++)
        s += (uint32_t)a[i] * (uint32_t)b[i];
    return (int32_t)s;
}

__attribute__((noinline)) static uint32_t f_muu(uint16_t a, uint16_t b) { return (uint32_t)a * b; }
__attribute__((noinline)) static uint32_t f_macuu(uint32_t c, uint16_t a, uint16_t b)
{
    return c + (uint32_t)a * b;
}
__attribute__((noinline)) static uint32_t f_dotuu(const uint16_t *a, const uint16_t *b, int16_t n)
{
    uint32_t s = 0;
    for (int16_t i = 0; i < n; i++)
        s += (uint32_t)a[i] * b[i];
    return s;
}

void run_tests(void)
{
    static const uint16_t uu[] = {0, 1, 2, 0x7fff, 0x8000, 0x8001, 0xfffe, 0xffff, 0x1234, 0xabcd};
    for (unsigned i = 0; i < N_ELEMS(uu); i++)
        for (unsigned j = 0; j < N_ELEMS(uu); j++) {
            R32(f_muu(uu[i], uu[j]));
            R32(f_macuu(u32v[(i + j) % N_ELEMS(u32v)], uu[i], uu[j]));
        }
    uint16_t ua[16], ub[16];
    for (int16_t i = 0; i < 16; i++) {
        ua[i] = (uint16_t)(0xffff - i * 4097);
        ub[i] = (uint16_t)(i * 3001 + 7);
    }
    R32(f_dotuu(ua, ub, 16));
    static const int16_t e[] = {0, 1, -1, 2, -2, 0x4000, -0x4000, 0x7fff, -0x7fff, -0x8000,
                                0x2aaa, -0x5555, 0x0101, 0x1234, -0x1234, 181, 0x0080, -0x0080};
    for (unsigned i = 0; i < N_ELEMS(e); i++)
        for (unsigned j = i; j < N_ELEMS(e); j++) {
            RS16(f_t(e[i], e[j]));
            RS16(f_r(e[i], e[j]));
            RS16(f_round13(e[i], e[j]));
        }
    for (unsigned i = 0; i < N_ELEMS(s16v); i++) {
        int16_t a = s16v[i], b = s16v[(i + 3) % N_ELEMS(s16v)];
        RS16(f_t(a, b));
        RS16(f_r(a, b));
        RS16(f_const(a));
        RS16(f_shift14(a, b));
        RS16(f_wide((int32_t)a * 3 + 70000, b));
        R32(f_hi32(a, b));
    }
    /* Exact rounding ties: a * b = k * 2^15 + 2^14. */
    RS16(f_r(0x4000, 1));
    RS16(f_r(0x4000, -1));
    RS16(f_r(0x4000, 3));
    RS16(f_r(-0x4000, 3));
    RS16(f_r(-0x8000, -0x8000));
    RS16(f_t(-0x8000, -0x8000));
    int16_t x[20], h[20];
    for (int16_t i = 0; i < 20; i++) {
        x[i] = (int16_t)(s16v[i % N_ELEMS(s16v)] ^ (i * 1111));
        h[i] = (int16_t)(3000 - i * 517);
    }
    RS16(f_fir(x, h, 20));
    for (unsigned i = 0; i < N_ELEMS(s32v); i++) {
        int32_t a = s32v[i], b = s32v[(i + 5) % N_ELEMS(s32v)];
        R32(f_imac(a, b, (int32_t)u32v[i]));
        R32(f_poly(a));
    }
    int32_t va[12], vb[12];
    for (int16_t i = 0; i < 12; i++) {
        va[i] = s32v[i % N_ELEMS(s32v)];
        vb[i] = (int32_t)u32v[(i * 3) % N_ELEMS(u32v)];
    }
    R32(f_dot32(va, vb, 12));
}
