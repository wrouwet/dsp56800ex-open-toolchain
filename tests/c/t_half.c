/* Half-precision conversions of include/dsc_efpu.h: FSCTH / FSCFH on the
 * 56800EF, portable C elsewhere (host, EX); both must give the same bits.
 * Rounding ties, overflow to 65504, underflow to zero, every half value
 * back to float. On the EF also the FPCSR: rounding modes and flags. */
#include "harness.h"
#include "../../include/dsc_efpu.h"

static volatile const float fv[] = {0.0f, -0.0f, 1.0f, -1.0f, 0.5f, 65504.0f, 65519.0f, 65520.0f,
                                    1e6f, -1e6f, 6.1035156e-5f, 6.0e-5f, 3.0e-5f, 1e-10f,
                                    1.0009765625f, 1.00048828125f, 1.00146484375f, 2.0004883f,
                                    3.14159265f, -2.71828f, 1234.567f, 0.1f, -0.333333f};

static uint32_t bits(float f)
{
    union { float f; uint32_t u; } u = {f};
    return u.u;
}

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(fv); i++) {
        uint16_t h = efpu_f32_to_f16(fv[i]);
        R16(h);
        R32(bits(efpu_f16_to_f32(h)));
    }
    /* every exponent, a few significands, both signs */
    for (uint32_t e = 0; e < 32; e++)
        for (uint32_t m = 0; m < 1024; m += 341) {
            uint16_t h = (uint16_t)(e << 10 | m);
            R32(bits(efpu_f16_to_f32(h)));
            R32(bits(efpu_f16_to_f32((uint16_t)(h | 0x8000))));
        }
    /* float -> half -> float round trip of every normal half: exact */
    uint32_t bad = 0;
    for (uint32_t e = 1; e < 31; e++)
        for (uint32_t m = 0; m < 1024; m += 7) {
            uint16_t h = (uint16_t)(e << 10 | m);
            if (efpu_f32_to_f16(efpu_f16_to_f32(h)) != h)
                bad++;
        }
    R32(bad);
#ifdef __DSP56800EF__
    /* rounding modes: 1/3 in each, and the inexact flag */
    static volatile float one = 1.0f, three = 3.0f;
    uint32_t r[4];
    for (int16_t mode = 0; mode < 4; mode++) {
        efpu_set_rounding(mode);
        float q = one / three;
        EFPU_ORDER(q);
        r[mode] = bits(q);
    }
    efpu_set_rounding(EFPU_ROUND_NEAREST);
    R32(r[1] + 1 == r[2] && r[3] == r[1] && (r[0] == r[1] || r[0] == r[2]));
    efpu_clear_flags();
    R32(efpu_flags());
    float x = one / three;
    EFPU_ORDER(x);
    R32(efpu_flags() == EFPU_INEXACT);
#else
    R32(1);
    R32(0);
    R32(1);
#endif
}
