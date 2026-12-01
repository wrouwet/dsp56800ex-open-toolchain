/* Integer math: isqrt (16/32-bit), ilog2, gcd/lcm, modular exponentiation,
 * integer cube root, binomial coefficients, saturating 32-bit ops. */
#include "harness.h"

static uint16_t isqrt32(uint32_t x)
{
    uint32_t r = 0, bit = 1ul << 30;
    while (bit > x)
        bit >>= 2;
    while (bit) {
        if (x >= r + bit) {
            x -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    return (uint16_t)r;
}

static int ilog2(uint32_t x)
{
    int n = -1;
    while (x) {
        x >>= 1;
        n++;
    }
    return n;
}

static uint32_t gcd(uint32_t a, uint32_t b)
{
    while (b) {
        uint32_t t = a % b;
        a = b;
        b = t;
    }
    return a;
}

static uint32_t powmod(uint32_t b, uint32_t e, uint32_t m)
{
    uint32_t r = 1 % m;
    b %= m;
    while (e) {
        if (e & 1)
            r = (uint32_t)((uint64_t)r * b % m);
        b = (uint32_t)((uint64_t)b * b % m);
        e >>= 1;
    }
    return r;
}

static uint16_t icbrt(uint32_t x)
{
    uint16_t r = 0;
    for (int s = 30; s >= 0; s -= 3) {
        r = (uint16_t)(r * 2);
        uint32_t b = ((uint32_t)3 * r * (r + 1u) + 1u) << s;   /* 32-bit: int is 16 bits here */
        if (x >= b) {
            x -= b;
            r++;
        }
    }
    return r;
}

static uint32_t binom(unsigned n, unsigned k)
{
    uint32_t r = 1;
    if (k > n - k)
        k = n - k;
    for (unsigned i = 1; i <= k; i++)
        r = r * (n - k + i) / i;
    return r;
}

static int32_t sat_add(int32_t a, int32_t b)
{
    int32_t r;
    if (__builtin_add_overflow(a, b, &r))
        return a < 0 ? INT32_MIN : INT32_MAX;
    return r;
}

void run_tests(void)
{
    static const uint32_t xs[] = {0, 1, 2, 3, 15, 16, 17, 255, 65535, 65536, 1000000,
                                  123456789, 0x7FFFFFFF, 0xFFFFFFFF};
    for (unsigned i = 0; i < N_ELEMS(xs); i++) {
        R16(isqrt32(xs[i]));
        RS16(ilog2(xs[i]));
        R16(icbrt(xs[i]));
    }
    R32(gcd(1071, 462));
    R32(gcd(0xFFFFFFFF, 0x10001));
    R32(gcd(2147483646, 1073741823));
    R32(1071u / gcd(1071, 462) * 462u);
    R32(powmod(2, 100, 1000000007u));
    R32(powmod(3, 0xFFFFFFFF, 65537));
    R32(powmod(12345, 6789, 99991));
    for (unsigned n = 0; n <= 30; n += 6)
        for (unsigned k = 0; k <= n; k += 4)
            R32(binom(n, k));
    for (unsigned i = 0; i < N_ELEMS(s32v); i++)
        R32(sat_add(s32v[i], s32v[(i + 9) & 15]));
}
