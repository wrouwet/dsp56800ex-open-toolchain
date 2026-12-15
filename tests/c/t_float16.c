/* _Float16: stored as an IEEE half, arithmetic in float and rounded back
 * at each assignment (to a volatile, so the host's gcc rounds there too).
 * Conversions are FSCFH / FSCTH on the DSP56800EF, compiler-rt's
 * __extendhfsf2 / __truncsfhf2 elsewhere; values stay in the normal half
 * range (the EFPU flushes subnormal halves and has no infinities). */
#include "harness.h"

static volatile const float fv[] = {1.0f, -2.5f, 0.333333f, 1000.0f, -0.0009765625f, 3.14159f,
                                    65504.0f, 0.000061035f, 2049.0f, 2051.0f, -7.75f, 0.1f};
static volatile const int16_t iv[] = {0, 1, -1, 7, 2048, 2049, -2050, 32000};
static volatile _Float16 hv[8];

static uint16_t hbits(_Float16 h)
{
    union { _Float16 h; uint16_t u; } u = {h};
    return u.u;
}

static uint32_t fbits(float f)
{
    union { float f; uint32_t u; } u = {f};
    return u.u;
}

void run_tests(void)
{
    /* float -> half (round to nearest even: 2049 and 2051 are ties) */
    for (unsigned i = 0; i < N_ELEMS(fv); i++) {
        volatile _Float16 h = (_Float16)fv[i];
        R16(hbits(h));
        R32(fbits((float)h));             /* and back, exactly */
    }
    /* int <-> half */
    for (unsigned i = 0; i < N_ELEMS(iv); i++) {
        volatile _Float16 h = (_Float16)iv[i];
        R16(hbits(h));
        R16((int16_t)h);
    }
    /* arithmetic: one rounding to half per operation */
    hv[0] = (_Float16)1.5f;
    hv[1] = (_Float16)-0.375f;
    hv[2] = (_Float16)100.25f;
    hv[3] = (_Float16)0.0999f;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) {
            volatile _Float16 a = hv[i], b = hv[j], r;
            r = a + b;
            R16(hbits(r));
            r = a - b;
            R16(hbits(r));
            r = a * b;
            R16(hbits(r));
            r = a / b;
            R16(hbits(r));
            R16((a < b) | (a == b) << 1 | (a > b) << 2);
        }
    /* a running sum that loses bits in half */
    volatile _Float16 acc = (_Float16)0.0f;
    for (int k = 0; k < 300; k++)
        acc = acc + (_Float16)0.1f;
    R16(hbits(acc));
}
