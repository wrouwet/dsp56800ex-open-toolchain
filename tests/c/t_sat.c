/* Saturating arithmetic as C idioms: 16- and 32-bit add/sub/neg/abs, Q15
 * multiply with rounding, clamps, narrowing, and the same over arrays
 * (loops that become hardware loops at -O2). */
#include "harness.h"

static int16_t sat16(int32_t x)
{
    if (x > 32767) return 32767;
    if (x < -32768) return -32768;
    return (int16_t)x;
}

static int16_t add16s(int16_t a, int16_t b) { return sat16((int32_t)a + b); }
static int16_t sub16s(int16_t a, int16_t b) { return sat16((int32_t)a - b); }
static int16_t neg16s(int16_t a) { return a == -32768 ? 32767 : (int16_t)-a; }
static int16_t abs16s(int16_t a) { return a < 0 ? neg16s(a) : a; }

/* Q15 x Q15 -> Q15, rounded; -1 * -1 saturates. */
static int16_t mulq15(int16_t a, int16_t b)
{
    int32_t p = (int32_t)a * b;
    return sat16((p + 0x4000) >> 15);
}

/* 32-bit saturating add/sub without signed overflow. */
static int32_t add32s(int32_t a, int32_t b)
{
    uint32_t s = (uint32_t)a + (uint32_t)b;
    if (((uint32_t)a ^ s) & ((uint32_t)b ^ s) & 0x80000000u)
        return a < 0 ? (int32_t)0x80000000 : 0x7fffffff;
    return (int32_t)s;
}

static int32_t sub32s(int32_t a, int32_t b)
{
    uint32_t d = (uint32_t)a - (uint32_t)b;
    if (((uint32_t)a ^ (uint32_t)b) & ((uint32_t)a ^ d) & 0x80000000u)
        return a < 0 ? (int32_t)0x80000000 : 0x7fffffff;
    return (int32_t)d;
}

static uint16_t addu16s(uint16_t a, uint16_t b)
{
    uint16_t s = (uint16_t)(a + b);
    return s < a ? 0xffff : s;
}

static uint16_t subu16s(uint16_t a, uint16_t b) { return a > b ? (uint16_t)(a - b) : 0; }

static uint8_t clamp_u8(int16_t x) { return x < 0 ? 0 : x > 255 ? 255 : (uint8_t)x; }

static int16_t clamp(int16_t x, int16_t lo, int16_t hi)
{
    return x < lo ? lo : x > hi ? hi : x;
}

/* 32 -> 16 with rounding: the high half of a Q31 value. */
static int16_t round_q31(int32_t x)
{
    if (x >= 0x7fff8000) return 32767;
    return (int16_t)((x + 0x8000) >> 16);
}

static volatile int16_t va[24], vb[24];
static int16_t vout[24];

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(s16v); i++) {
        int16_t a = s16v[i];
        RS16(neg16s(a));
        RS16(abs16s(a));
        R8(clamp_u8(a));
        RS16(clamp(a, -100, 255));
        for (unsigned j = 0; j < N_ELEMS(s16v); j++) {
            int16_t b = s16v[j];
            RS16(add16s(a, b));
            RS16(sub16s(a, b));
            RS16(mulq15(a, b));
        }
    }
    for (unsigned i = 0; i < N_ELEMS(u16v); i++)
        for (unsigned j = 0; j < N_ELEMS(u16v); j += 3) {
            R16(addu16s(u16v[i], u16v[j]));
            R16(subu16s(u16v[i], u16v[j]));
        }
    for (unsigned i = 0; i < N_ELEMS(s32v); i++) {
        RS16(round_q31(s32v[i]));
        for (unsigned j = 0; j < N_ELEMS(s32v); j++) {
            R32(add32s(s32v[i], s32v[j]));
            R32(sub32s(s32v[i], s32v[j]));
        }
    }

    /* Vector forms. */
    for (unsigned i = 0; i < 24; i++) {
        va[i] = s16v[i & 15] ^ (int16_t)(i << 9);
        vb[i] = s16v[(i * 7) & 15];
    }
    int16_t n = (int16_t)(u16v[4] * 3 + 3); /* 24, not foldable */
    for (int16_t i = 0; i < n; i++)
        vout[i] = add16s(va[i], vb[i]);
    for (unsigned i = 0; i < 24; i++)
        RS16(vout[i]);
    for (int16_t i = 0; i < n; i++)
        vout[i] = mulq15(va[i], vb[i]);
    for (unsigned i = 0; i < 24; i++)
        RS16(vout[i]);
    /* Saturating accumulation, as in a gain stage or a leaky integrator. */
    int16_t acc = 0;
    int32_t acc32 = 0;
    for (int16_t i = 0; i < n; i++) {
        acc = add16s(acc, va[i]);
        acc32 = add32s(acc32, (int32_t)va[i] * vb[i]);
        RS16(acc);
        R32(acc32);
    }
    /* Peak (max |x|) and saturated sum of absolute values. */
    int16_t peak = 0, sabs = 0;
    for (int16_t i = 0; i < n; i++) {
        int16_t m = abs16s(va[i]);
        if (m > peak) peak = m;
        sabs = add16s(sabs, m);
    }
    RS16(peak);
    RS16(sabs);
}
