/* Q31 multiplies written in plain C, which the compiler maps onto MPY64
 * (truncated high half), MPY32 (rounded half up; crt0 sets OMR.R) and MAC32
 * (accumulate), checked bit for bit against the host: edge values, exact
 * rounding ties, -1 * -1, constant coefficients, sums and differences, and
 * look-alikes that must not be mapped (operands wider than 32 bits, other
 * shifts and rounding constants). */
#include "harness.h"

static int32_t mul_t(int32_t a, int32_t b) { return (int32_t)(((int64_t)a * b) >> 31); }
static int32_t mul_r(int32_t a, int32_t b)
{
    return (int32_t)(((int64_t)a * b + ((int64_t)1 << 30)) >> 31);
}

__attribute__((noinline)) static int32_t f_t(int32_t a, int32_t b) { return mul_t(a, b); }
__attribute__((noinline)) static int32_t f_r(int32_t a, int32_t b) { return mul_r(a, b); }
__attribute__((noinline)) static int32_t f_mac(int32_t acc, int32_t a, int32_t b)
{
    return (int32_t)((uint32_t)acc + (uint32_t)mul_r(a, b));
}
__attribute__((noinline)) static int32_t f_msub(int32_t acc, int32_t a, int32_t b)
{
    return (int32_t)((uint32_t)acc - (uint32_t)mul_r(a, b));
}
__attribute__((noinline)) static int32_t f_const(int32_t x)
{
    return mul_r(x, 1518500250) + mul_t(x, -858993459) + mul_r(-1073741824, x);
}
__attribute__((noinline)) static int32_t f_dot(const int32_t *a, const int32_t *b, int16_t n)
{
    uint32_t s = 0;
    for (int16_t i = 0; i < n; i++)
        s += (uint32_t)mul_r(a[i], b[i]);
    return (int32_t)s;
}
/* Look-alikes: must keep their own semantics. */
__attribute__((noinline)) static int32_t f_wide(int64_t a, int32_t b)
{
    return (int32_t)((a * b) >> 31);                 /* a wider than 32 bits */
}
__attribute__((noinline)) static int32_t f_sh30(int32_t a, int32_t b)
{
    return (int32_t)(((int64_t)a * b) >> 30);
}
__attribute__((noinline)) static int32_t f_rnd29(int32_t a, int32_t b)
{
    return (int32_t)(((int64_t)a * b + ((int64_t)1 << 29)) >> 31);
}
__attribute__((noinline)) static uint32_t f_hi64(int32_t a, int32_t b)
{
    return (uint32_t)(((int64_t)a * b) >> 31 >> 32);  /* the bits above */
}

static volatile const int32_t qv[] = {
    0, 1, -1, 2, 3, -3, 0x40000000, -0x40000000, 0x7fffffff, (int32_t)0x80000000,
    0x12345678, -0x12345678, 0x5a827999, -0x5a827999, 0x00008000, 0x7ffffffe};

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(qv); i++)
        for (unsigned j = i; j < N_ELEMS(qv); j += 2) {
            int32_t a = qv[i], b = qv[j];
            R32(f_t(a, b));
            R32(f_r(a, b));
            R32(f_mac(qv[(i + j) & 15], a, b));
            R32(f_msub(qv[(i + 3) & 15], a, b));
            R32(f_sh30(a, b));
            R32(f_rnd29(a, b));
            R32(f_hi64(a, b));
        }
    /* Exact ties for the rounding: odd a times 0.5 (2^30). */
    for (int32_t a = -7; a <= 7; a += 2) {
        R32(f_r(a, 0x40000000));
        R32(f_mac(100, a, 0x40000000));
    }
    for (unsigned i = 0; i < N_ELEMS(qv); i++)
        R32(f_const(qv[i]));
    int32_t va[12], vb[12];
    for (unsigned i = 0; i < 12; i++) {
        va[i] = qv[i] ^ (int32_t)(i * 0x01234567);
        vb[i] = qv[(i * 5) & 15];
    }
    R32(f_dot(va, vb, 12));
    R32(f_dot(va + 3, vb, 7));
    R32(f_wide((int64_t)0x123456789ll, 0x40000000));
    R32(f_wide(-((int64_t)1 << 40), 3));
}
