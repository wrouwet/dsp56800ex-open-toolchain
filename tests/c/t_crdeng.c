/* The CORDIC functions of include/dsc_cordic.h: the CORDIC engine's
 * instructions on the 56800EF (simulated), the same algorithm in C
 * elsewhere (host, EX); both must give the same bits. Every function over
 * its input range, the folds of sincos and atan2, a magnitude. */
#include "harness.h"
#include "../../include/dsc_cordic.h"

void run_tests(void)
{
    int32_t s, c, m, l;
    for (int32_t a = -CRD_ONE; a <= CRD_ONE; a += CRD_ONE / 24) {
        crd_sincos(a, &s, &c);
        R32(s);
        R32(c);
    }
    for (int32_t k = -7; k <= 7; k++)
        for (int32_t j = -7; j <= 7; j += 2) {
            R32(crd_atan2(k * (CRD_ONE / 2), j * (CRD_ONE / 3), &m));
            R32(m);
        }
    R32(crd_atan2(0, -CRD_ONE, 0));
    for (int32_t a = -CRD_ONE; a <= CRD_ONE; a += CRD_ONE / 8) {
        crd_sinhcosh(a, &s, &c);
        R32(s);
        R32(c);
        R32(crd_exp(a));
    }
    for (int32_t a = -CRD_Q27(0.8); a <= CRD_Q27(0.8); a += CRD_ONE / 10)
        R32(crd_atanh(a));
    for (int32_t v = CRD_Q27(0.125); v <= CRD_Q27(9.25); v += CRD_Q27(0.375)) {
        R32(crd_sqrtln(v, &l));
        R32(l);
    }
}
