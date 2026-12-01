/* Double precision (64-bit soft float): arithmetic, compares, conversions,
 * double arguments and results through calls. */
#include "harness.h"

static volatile const double dv[] = {0.0, 1.0, -1.0, 0.1, 3.141592653589793,
                                     -2.718281828459045, 1e100, -1e-100, 123456789.125,
                                     1.0 / 3.0};
static volatile const int32_t iv[] = {0, 1, -1, 1000000, -123456, 2147483647};

static void rd(double d)
{
    union { double d; uint64_t u; } u = {d};
    R32(u.u);
    R32(u.u >> 32);
}

__attribute__((noinline)) static double poly(double x, double a, double b, double c)
{
    return (a * x + b) * x + c;
}

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(dv); i++)
        for (unsigned j = 0; j < N_ELEMS(dv); j += 2) {
            double a = dv[i], b = dv[j];
            rd(a + b);
            rd(a - b);
            rd(a * b);
            if (b != 0.0)
                rd(a / b);
            R16((a < b) | (a <= b) << 1 | (a == b) << 2 | (a > b) << 3);
        }
    for (unsigned i = 0; i < N_ELEMS(dv); i++) {
        double d = dv[i];
        if (d > -2e9 && d < 2e9)
            R32((int32_t)d);
        rd((double)(float)d);
        union { float f; uint32_t u; } f = {(float)d};
        if (d > -3e38 && d < 3e38)
            R32(f.u);
    }
    for (unsigned i = 0; i < N_ELEMS(iv); i++) {
        rd((double)iv[i]);
        rd((double)(uint32_t)iv[i]);
        rd((double)((int64_t)iv[i] * 1000003));
    }
    rd(poly(dv[4], dv[3], dv[5], dv[8]));
}
