/* Division and remainder by constants: the compiler multiplies by a magic
 * number and keeps the high half (16-bit: IMPY.L; 32-bit: IMPY64 /
 * IMPY64UU), with shifts and sign fixes. Unsigned and signed, 16 and 32
 * bits, odd, even and power-of-two divisors, negative divisors, edge values
 * and sweeps; quotient * d + remainder is checked too. */
#include "harness.h"

#define U16(d) do { R16(a / (d)); R16(a % (d)); } while (0)
#define S16(d) do { RS16(sa / (d)); RS16(sa % (d)); } while (0)
#define U32(d) do { R32(b / (d)); R32(b % (d)); } while (0)
#define S32(d) do { R32(sb / (d)); R32(sb % (d)); } while (0)

__attribute__((noinline)) static void u16s(uint16_t a)
{
    U16(3u); U16(5u); U16(7u); U16(10u); U16(13u); U16(60u); U16(100u); U16(641u);
    U16(1000u); U16(16u); U16(32767u); U16(65535u);
}

__attribute__((noinline)) static void s16s(int16_t sa)
{
    S16(3); S16(-3); S16(7); S16(10); S16(-10); S16(100); S16(1000); S16(16); S16(-16);
    S16(32767);
}

__attribute__((noinline)) static void u32s(uint32_t b)
{
    U32(3u); U32(7u); U32(10u); U32(60u); U32(1000u); U32(3600u); U32(86400u);
    U32(641u); U32(65537u); U32(1000000u); U32(0x10000u); U32(0x7fffffffu);
    U32(0xfffffffbu);
}

__attribute__((noinline)) static void s32s(int32_t sb)
{
    S32(3); S32(-7); S32(10); S32(-10); S32(1000); S32(86400); S32(65537);
    S32((int32_t)1 << 20); S32(-((int32_t)1 << 20)); S32(0x7fffffff); /* int is 16-bit */
}

/* A typical use: seconds to h:m:s and digits of a number. */
__attribute__((noinline)) static uint32_t hms(uint32_t secs)
{
    uint32_t h = secs / 3600u, m = secs / 60u % 60u, s = secs % 60u;
    return h * 10000u + m * 100u + s;
}

__attribute__((noinline)) static uint16_t digit_sum(uint32_t v)
{
    uint16_t s = 0;
    while (v) {
        s += (uint16_t)(v % 10u);
        v /= 10u;
    }
    return s;
}

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(u16v); i++) {
        u16s(u16v[i]);
        s16s(s16v[i]);
    }
    for (unsigned i = 0; i < N_ELEMS(u32v); i++) {
        u32s(u32v[i]);
        s32s(s32v[i]);
    }
    /* Sweeps: quotient and remainder recombine (checked on the target). */
    uint16_t bad = 0;
    for (uint32_t v = 0; v < 0x10000u; v += 97) {
        uint16_t a = (uint16_t)v;
        int16_t sa = (int16_t)v;
        bad += (uint16_t)(a / 7u * 7u + a % 7u != a);
        bad += (uint16_t)(sa / -10 * -10 + sa % -10 != sa);
    }
    uint32_t v = 1;
    for (unsigned n = 0; n < 200; n++, v += 0x0147ae15u) {   /* wraps around: fine */
        int32_t sv = (int32_t)v;
        bad += (uint16_t)(v / 86400u * 86400u + v % 86400u != v);
        bad += (uint16_t)(sv / 1000 * 1000 + sv % 1000 != sv);
        R32(v / 641u);
        R32(sv / -7);
    }
    R16(bad);
    R32(hms(0));
    R32(hms(86399u));
    R32(hms(3725u));
    R32(hms(359999u));
    R16(digit_sum(0xffffffffu));
    R16(digit_sum(1234567890u));
    R16(digit_sum(u32v[5]));
}
