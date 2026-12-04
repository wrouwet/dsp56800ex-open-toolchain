/* IEEE 754 special values with the soft-float runtime: infinities, NaN
 * (comparisons only: NaN bit patterns legitimately differ between
 * implementations), signed zero, subnormals, overflow and underflow,
 * round-to-nearest-even ties, conversions at 2^24 / 2^53, and in-range
 * float -> integer truncation. Single and double precision. */
#include "harness.h"

static uint32_t fb(float f) { union { float f; uint32_t u; } u = {f}; return u.u; }
/* Through volatile memory, so that the operations below run in the soft-
 * float runtime on the chip instead of being folded by the compiler. */
__attribute__((noinline)) static float bf(uint32_t b)
{
    volatile union { uint32_t u; float f; } u;
    u.u = b;
    return u.f;
}
static uint32_t dlo(double d) { union { double d; uint32_t u[2]; } u = {d}; return u.u[0]; }
static uint32_t dhi(double d) { union { double d; uint32_t u[2]; } u = {d}; return u.u[1]; }
__attribute__((noinline)) static double bd(uint32_t hi, uint32_t lo)
{
    volatile union { uint32_t u[2]; double d; } u;
    u.u[0] = lo;
    u.u[1] = hi;
    return u.d;
}
static volatile int32_t vi[] = {16777217L, 16777219L, 0x7fffffffL};
static volatile uint32_t vu = 0xffffffffUL;
static volatile float vc[] = {-2147483648.0f, -0.99f, -1.5f, 0.99f, -32768.9f, 65535.9f, 2.0f};
static volatile double vd2 = 9007199254740993.0;

static volatile float vf[] = {0.0f, 1.0f, -1.0f, 3.0f, 1e30f, -1e30f, 1e-30f, 16777216.0f};
#define RF(x) R32(fb(x))
#define RD(x) do { double d_ = (x); R32(dlo(d_)); R32(dhi(d_)); } while (0)

static uint16_t cmps(float a, float b)
{
    return (uint16_t)((a < b) | (a <= b) << 1 | (a > b) << 2 | (a >= b) << 3 |
                      (a == b) << 4 | (a != b) << 5);
}

static uint16_t dcmps(double a, double b)
{
    return (uint16_t)((a < b) | (a <= b) << 1 | (a > b) << 2 | (a >= b) << 3 |
                      (a == b) << 4 | (a != b) << 5);
}

void run_tests(void)
{
    float inf = bf(0x7f800000u), ninf = bf(0xff800000u), nan = bf(0x7fc00000u);
    float zero = vf[0], nzero = -vf[0], one = vf[1];

    /* Infinities. */
    RF(inf + one);
    RF(inf * -vf[3]);
    RF(one / zero);
    RF(-one / zero);
    RF(one / nzero);
    RF(vf[4] * vf[4]);                    /* overflow -> inf */
    RF(vf[5] * vf[4]);
    RF(one / inf);
    RF(-vf[3] / inf);                     /* -0 */
    R16(cmps(inf, vf[4]) | cmps(ninf, vf[5]) << 6);
    R16(cmps(inf, inf));

    /* NaN: only != is true; produced NaNs are NaNs. */
    R16(cmps(nan, one) | cmps(one, nan) << 6);
    R16(cmps(nan, nan));
    float n1 = inf - inf, n2 = zero * inf, n3 = zero / zero;
    R16((n1 != n1) | (n2 != n2) << 1 | (n3 != n3) << 2 | (nan + one != nan + one) << 3);

    /* Signed zero. */
    RF(nzero);
    RF(zero * -one);
    RF(nzero + nzero);
    RF(nzero + zero);
    RF(zero - zero);
    R16((nzero == zero) | (fb(nzero) != fb(zero)) << 1);

    /* Subnormals and underflow. */
    float tiny = bf(0x00000001u), sub = bf(0x00400000u), minn = bf(0x00800000u);
    RF(tiny + tiny);
    RF(sub * vc[6]);
    RF(minn / vc[6]);                     /* normal -> subnormal */
    RF(minn - bf(0x00000001u));
    RF(tiny / vc[6]);                     /* ties to even: 0 */
    RF(bf(0x00000003u) / vc[6]);          /* 1.5 ulp -> 2 ulp */
    RF(vf[6] * vf[6]);                    /* 1e-60 underflows to 0 */
    RF(sub + minn);
    R16(cmps(tiny, zero));

    /* Round to nearest, ties to even. */
    RF(one + bf(0x33800000u));            /* 1 + 2^-24: tie, stays 1 */
    RF(one + bf(0x33800001u));            /* just above the tie: rounds up */
    RF(bf(0x3f800001u) + bf(0x33800000u));/* odd + tie: rounds to even (up) */
    RF(vf[7] + one);                      /* 2^24 + 1: tie, stays 2^24 */
    RF(vf[7] + vf[3]);                    /* 2^24 + 3 -> 2^24 + 4 */
    RF(one / vf[3]);

    /* Conversions. */
    R32(fb((float)vi[0]));                /* 2^24 + 1 -> 2^24 */
    R32(fb((float)vi[1]));                /* -> 2^24 + 4 (ties to even) */
    R32(fb((float)vi[2]));
    R32(fb((float)vu));
    R32((int32_t)bf(0x4effffffu));        /* largest float below 2^31 */
    R32((int32_t)vc[0]);
    R32((uint32_t)bf(0x4f7fffffu));       /* largest float below 2^32 */
    R32((int32_t)vc[1]);
    R32((int32_t)vc[2]);
    R32((uint32_t)vc[3]);
    RS16((int16_t)vc[4]);
    R16((uint16_t)vc[5]);

    /* Double precision. */
    double dinf = bd(0x7ff00000u, 0), dnan = bd(0x7ff80000u, 0);
    double done = vf[1], dzero = vf[0];
    RD(done / dzero);
    RD(-done / dzero);
    RD(done / -dzero);
    RD(dinf * -(double)vc[6]);
    RD(1e300 * (double)vf[4]);            /* overflow */
    RD(bd(0x00000000u, 1) / vc[6]);       /* smallest subnormal / 2 -> 0 */
    RD(bd(0x00100000u, 0) / vc[6]);       /* normal -> subnormal */
    RD(done + bd(0x3ca00000u, 0));        /* 1 + 2^-53: tie, stays 1 */
    RD(done + bd(0x3ca00000u, 1));
    RD(vd2);                              /* 2^53 + 1 */
    RD(-dzero);
    R16(dcmps(dnan, done) | dcmps(dinf, 1e308) << 6);
    double dn = dinf - dinf;
    R16((dn != dn) | (dnan == dnan) << 1);
    RF((float)bd(0x47efffffu, 0xe0000000u));  /* rounds to FLT_MAX */
    RF((float)bd(0x47efffffu, 0xf0000000u));  /* rounds to inf */
    RF((float)bd(0x36a00000u, 0));            /* 2^-149: smallest float subnormal */
    RD((double)bf(0x00000001u));
    RD((double)nzero);
    R32((int32_t)bd(0xc1e00000u, 0));     /* -2^31 */
    R32((uint32_t)bd(0x41efffffu, 0xffe00000u));  /* 2^32 - 1 */
}
