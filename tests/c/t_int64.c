/* 64-bit integers: arithmetic, shifts, compares, division (libcalls). */
#include "harness.h"

static volatile const uint64_t u64v[] = {0, 1, 0xffffffffULL, 0x100000000ULL,
                                         0x123456789abcdef0ULL, 0x8000000000000000ULL,
                                         0xffffffffffffffffULL, 1000000007ULL};

#define R64(x) do { uint64_t v_ = (x); R32(v_); R32(v_ >> 32); } while (0)

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(u64v); i++)
        for (unsigned j = 0; j < N_ELEMS(u64v); j += 2) {
            uint64_t a = u64v[i], b = u64v[j];
            int64_t sa = (int64_t)a, sb = (int64_t)b;
            R64(a + b);
            R64(a - b);
            R64(a * b);
            R64(a ^ (b << 3));
            R16((a < b) | (sa < sb) << 1 | (a == b) << 2);
            if (b)
                { R64(a / b); R64(a % b); }
            if (sb != 0 && !(sa == INT64_MIN && sb == -1))
                { R64(sa / sb); R64(sa % sb); }
        }
    for (unsigned i = 0; i < N_ELEMS(u64v); i++)
        for (volatile unsigned n = 0; n < 64; n += 13) {
            uint64_t a = u64v[i];
            R64(a << n);
            R64(a >> n);
            R64((int64_t)a >> n);
        }
}
