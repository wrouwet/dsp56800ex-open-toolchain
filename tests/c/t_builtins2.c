/* More builtins: byte swaps (16/32/64), ffs, parity, clrsb, rotates by
 * variable amounts, long double (64-bit here and on the host check). */
#include "harness.h"

static uint32_t rotl32(uint32_t x, unsigned r) { r &= 31; return r ? (x << r) | (x >> (32 - r)) : x; }
static uint16_t rotr16(uint16_t x, unsigned r) { r &= 15; return (uint16_t)(r ? (x >> r) | (x << (16 - r)) : x); }

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(s32v); i++) {
        uint32_t v = (uint32_t)s32v[i];
        R16(__builtin_bswap16((uint16_t)v));
        R32(__builtin_bswap32(v));
        uint64_t w = ((uint64_t)v << 32) | (v ^ 0x5A5A5A5Au);
        uint64_t b = __builtin_bswap64(w);
        R32((uint32_t)b);
        R32((uint32_t)(b >> 32));
        RS16(__builtin_ffsl((long)v));
        RS16(__builtin_parityl((long)v));
        RS16(__builtin_clrsbl((long)(int32_t)v) - (int)(sizeof(long) * 8 - 32));   /* host long may be 64-bit */
        R32(rotl32(v, i * 5));
        R16(rotr16((uint16_t)v, i * 3));
    }
    RS16(__builtin_ffs(0));
    RS16(__builtin_ffsll(0x100000000LL));
    RS16(__builtin_parityll(0x8000000000000001ULL));
    /* long double is 64-bit double on the DSC; keep the values exact */
    long double x = 1.5L, y = -0.25L;
    double r = (double)(x * y + x / 4.0L);
    union { double d; uint32_t u[2]; } u = {r};
    R32(u.u[0]);
    R32(u.u[1]);
}
