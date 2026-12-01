/* Conversions between integer types, sign and zero extension, truncation,
 * integer promotions, and float edge cases. */
#include "harness.h"

static volatile const float fe[] = {0.0f, -0.0f, 1.5f, -1.5f, 2.5f, 65535.0f, 65536.0f,
                                    -32768.0f, 1e9f, 3e9f, 0.999999f, 255.5f};

static uint32_t fbits(float f) { union { float f; uint32_t u; } u = {f}; return u.u; }

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(u32v); i++) {
        uint32_t v = u32v[i];
        R8((uint8_t)v);
        RS8((int8_t)v);
        R16((uint16_t)v);
        RS16((int16_t)v);
        R32((int32_t)(int8_t)v);
        R32((uint32_t)(uint8_t)v);
        R32((int32_t)(int16_t)v);
        uint64_t w = (int64_t)(int32_t)v;
        R32(w >> 32);
        w = (uint64_t)v;
        R32(w >> 32);
    }
    for (unsigned i = 0; i < N_ELEMS(u8v); i++) {
        uint8_t a = u8v[i], b = u8v[(i + 3) & 7];
        int8_t sa = s8v[i], sb = s8v[(i + 3) & 7];
        R16(a + b);                 /* promoted, no wrap at 8 bits */
        RS16(sa * sb);
        R16(a > b);
        R16(sa > sb);
        R16((uint8_t)(a + b));
        R16(a << 4);
        RS16(sa >> 2);
        R16(~a & 0xFFFF);
    }
    for (unsigned i = 0; i < N_ELEMS(fe); i++) {
        float f = fe[i];
        R32(fbits(f));
        if (f >= 0.0f && f < 4e9f)
            R32((uint32_t)f);
        if (f > -2147483648.0f && f < 2147483647.0f)
            R32((int32_t)f);
        if (f > -32768.5f && f < 32767.5f) {     /* else undefined */
            RS16((int16_t)f);
            R32(fbits((float)(int16_t)f));
        }
        R16(f == f);
        R16(f < 1.0f);
    }
}
