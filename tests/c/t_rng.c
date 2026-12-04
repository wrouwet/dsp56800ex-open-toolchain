/* Pseudo-random generators as real code uses them: xorshift32, a 32-bit
 * LCG, PCG32 (64-bit multiply-add state, xorshift and rotate output),
 * SplitMix64, xoshiro128**, unbiased bounded draws (Lemire's 32 x 32 -> 64
 * multiply), and a Fisher-Yates shuffle checked to be a permutation. */
#include "harness.h"

static uint32_t xorshift32(uint32_t *s)
{
    uint32_t x = *s;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return *s = x;
}

static uint32_t lcg32(uint32_t *s)
{
    return *s = *s * 1664525u + 1013904223u;
}

struct pcg { uint64_t state, inc; };

static uint32_t pcg32(struct pcg *r)
{
    uint64_t old = r->state;
    r->state = old * 6364136223846793005ull + r->inc;
    uint32_t xs = (uint32_t)(((old >> 18) ^ old) >> 27);
    uint32_t rot = (uint32_t)(old >> 59);
    return (xs >> rot) | (xs << ((32u - rot) & 31u));
}

static void pcg_seed(struct pcg *r, uint64_t seed, uint64_t seq)
{
    r->state = 0;
    r->inc = seq << 1 | 1u;
    pcg32(r);
    r->state += seed;
    pcg32(r);
}

static uint64_t splitmix64(uint64_t *s)
{
    uint64_t z = (*s += 0x9e3779b97f4a7c15ull);
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
    return z ^ (z >> 31);
}

static uint32_t rotl32(uint32_t x, int k) { return (x << k) | (x >> (32 - k)); }

static uint32_t xoshiro128ss(uint32_t s[4])
{
    uint32_t result = rotl32(s[1] * 5u, 7) * 9u;
    uint32_t t = s[1] << 9;
    s[2] ^= s[0];
    s[3] ^= s[1];
    s[1] ^= s[2];
    s[0] ^= s[3];
    s[2] ^= t;
    s[3] = rotl32(s[3], 11);
    return result;
}

/* Lemire: an unbiased draw in [0, range). */
static uint32_t bounded(struct pcg *r, uint32_t range)
{
    uint64_t m = (uint64_t)pcg32(r) * range;
    uint32_t l = (uint32_t)m;
    if (l < range) {
        uint32_t t = (0u - range) % range;
        while (l < t) {
            m = (uint64_t)pcg32(r) * range;
            l = (uint32_t)m;
        }
    }
    return (uint32_t)(m >> 32);
}

void run_tests(void)
{
    uint32_t xs = 2463534242u, lc = u32v[5];
    for (int i = 0; i < 12; i++) {
        R32(xorshift32(&xs));
        R32(lcg32(&lc));
    }

    struct pcg r;
    pcg_seed(&r, 42u, 54u);
    for (int i = 0; i < 16; i++)
        R32(pcg32(&r));

    uint64_t sm = 1234567ull;
    for (int i = 0; i < 8; i++) {
        uint64_t v = splitmix64(&sm);
        R32((uint32_t)v);
        R32((uint32_t)(v >> 32));
    }

    uint32_t xo[4] = {1u, 2u, 3u, 4u};
    for (int i = 0; i < 12; i++)
        R32(xoshiro128ss(xo));

    /* Bounded draws: values and a histogram over 6 bins. */
    uint16_t hist[6] = {0};
    pcg_seed(&r, u32v[6], 7u);
    for (int i = 0; i < 300; i++)
        hist[bounded(&r, 6u)]++;
    for (unsigned b = 0; b < 6; b++)
        R16(hist[b]);
    static const uint32_t ranges[] = {1u, 2u, 10u, 1000u, 0x80000001u, 0xffffffffu};
    for (unsigned k = 0; k < N_ELEMS(ranges); k++)
        R32(bounded(&r, ranges[k]));

    /* Fisher-Yates shuffle of 0..39, then check it is a permutation. */
    int16_t deck[40];
    for (int16_t i = 0; i < 40; i++)
        deck[i] = i;
    for (int16_t i = 39; i > 0; i--) {
        int16_t j = (int16_t)bounded(&r, (uint32_t)i + 1u);
        int16_t t = deck[i];
        deck[i] = deck[j];
        deck[j] = t;
    }
    uint32_t seen = 0, seen2 = 0, chk = 0;
    for (int16_t i = 0; i < 40; i++) {
        if (deck[i] < 32)
            seen |= 1ul << deck[i];
        else
            seen2 |= 1ul << (deck[i] - 32);
        chk = chk * 41u + (uint32_t)deck[i];
    }
    R32(seen);
    R32(seen2);
    R32(chk);
}
