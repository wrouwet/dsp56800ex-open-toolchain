/* Selects (?:) for every comparison, signed and unsigned, 16 and 32 bits:
 * min/max/clamp, abs, sign, selects of expressions and of loaded values, a
 * select inside a loop (branch-free with Tcc, so the loop can become a
 * hardware loop), and selects whose two values are the same expression. */
#include "harness.h"

#define SEL16(name, op) __attribute__((noinline)) static int16_t s16_##name( \
    int16_t a, int16_t b, int16_t t, int16_t f) { return a op b ? t : f; }
#define SEL32(name, op) __attribute__((noinline)) static int32_t s32_##name( \
    int32_t a, int32_t b, int32_t t, int32_t f) { return a op b ? t : f; }
SEL16(lt, <) SEL16(le, <=) SEL16(gt, >) SEL16(ge, >=) SEL16(eq, ==) SEL16(ne, !=)
SEL32(lt, <) SEL32(le, <=) SEL32(gt, >) SEL32(ge, >=) SEL32(eq, ==) SEL32(ne, !=)

__attribute__((noinline)) static uint16_t u16_lt(uint16_t a, uint16_t b, uint16_t t, uint16_t f)
{
    return a < b ? t : f;
}
__attribute__((noinline)) static uint32_t u32_ge(uint32_t a, uint32_t b, uint32_t t, uint32_t f)
{
    return a >= b ? t : f;
}
__attribute__((noinline)) static uint32_t u32_gt(uint32_t a, uint32_t b, uint32_t t, uint32_t f)
{
    return a > b ? t : f;
}

static int16_t min16(int16_t a, int16_t b) { return a < b ? a : b; }
static int16_t max16(int16_t a, int16_t b) { return a > b ? a : b; }
static int32_t clamp32(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : v > hi ? hi : v; }

__attribute__((noinline)) static int16_t abs16(int16_t v) { return v < 0 ? (int16_t)-v : v; }
__attribute__((noinline)) static int32_t sign32(int32_t v) { return v > 0 ? 1 : v < 0 ? -1 : 0; }

/* Branch-free inside a loop: per-element clamp and running max. */
__attribute__((noinline)) static int32_t clamp_all(int16_t *v, int16_t n, int16_t lo, int16_t hi)
{
    int32_t peak = -2147483647 - 1;
    for (int16_t i = 0; i < n; i++) {
        int16_t x = v[i];
        x = x < lo ? lo : x;
        x = x > hi ? hi : x;
        v[i] = x;
        int32_t w = (int32_t)x * 3;
        peak = w > peak ? w : peak;
    }
    return peak;
}

/* Selects of expressions and of memory, and the same value on both sides. */
__attribute__((noinline)) static int32_t mixed(const int32_t *p, int16_t k)
{
    int32_t a = p[k] > p[k + 1] ? p[k] - p[k + 1] : p[k + 1] * 2;
    int16_t b = (int16_t)(k & 1 ? k * 3 : -k);
    int32_t c = p[0] == p[1] ? p[2] : p[2];
    return a + b + c;
}

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(s16v); i++)
        for (unsigned j = 0; j < N_ELEMS(s16v); j += 3) {
            int16_t a = s16v[i], b = s16v[j], t = s16v[(i + 5) & 15], f = s16v[(j + 7) & 15];
            R16(s16_lt(a, b, t, f) ^ s16_le(a, b, t, f) << 1);
            R16(s16_gt(a, b, t, f) + s16_ge(a, b, f, t));
            R16(s16_eq(a, b, t, f) - s16_ne(a, b, t, f));
            R16(u16_lt((uint16_t)a, (uint16_t)b, (uint16_t)t, (uint16_t)f));
            RS16(min16(a, b));
            RS16(max16(a, b));
        }
    for (unsigned i = 0; i < N_ELEMS(s32v); i++)
        for (unsigned j = 1; j < N_ELEMS(s32v); j += 4) {
            int32_t a = s32v[i], b = s32v[j], t = s32v[(i + 3) & 15], f = (int32_t)u32v[j];
            R32(s32_lt(a, b, t, f));
            R32(s32_le(a, b, f, t));
            R32(s32_gt(a, b, t, f));
            R32(s32_ge(a, b, f, t));
            R32(s32_eq(a, b, t, f) ^ s32_ne(a, b, t, f));
            R32(u32_ge((uint32_t)a, (uint32_t)b, (uint32_t)t, (uint32_t)f));
            R32(u32_gt((uint32_t)a, (uint32_t)b, 7u, 9u));
            R32(clamp32(a, -100000, (int32_t)u32v[j] >> 4));
        }
    for (unsigned i = 0; i < N_ELEMS(s16v); i++) {
        RS16(abs16(s16v[i]));
        R32(sign32(s32v[i]));
    }
    int16_t buf[24];
    for (unsigned i = 0; i < 24; i++)
        buf[i] = (int16_t)(s16v[i & 15] ^ (int16_t)(i * 777));
    R32(clamp_all(buf, 24, -1000, 3000));
    for (unsigned i = 0; i < 24; i += 2)
        RS16(buf[i]);
    int32_t vals[8];
    for (unsigned i = 0; i < 8; i++)
        vals[i] = s32v[i * 2];
    for (int16_t k = 0; k < 6; k++)
        R32(mixed(vals, k));
}
