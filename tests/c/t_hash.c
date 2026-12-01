/* Hashes (FNV-1a 32, djb2, a 16-bit mix) and an open-addressing hash table
 * with insert, lookup and tombstone deletion. */
#include "harness.h"

static uint32_t fnv1a(const char *s)
{
    uint32_t h = 2166136261u;
    while (*s) {
        h ^= (uint8_t)*s++;
        h *= 16777619u;
    }
    return h;
}

static uint32_t djb2(const char *s)
{
    uint32_t h = 5381;
    while (*s)
        h = h * 33 + (uint8_t)*s++;
    return h;
}

static uint16_t mix16(uint16_t x)
{
    x ^= x >> 7;
    x = (uint16_t)(x * 0x2993u);
    x ^= x >> 5;
    return x;
}

#define SLOTS 16
static uint16_t keys[SLOTS];
static int16_t vals[SLOTS];
static uint8_t state[SLOTS];            /* 0 empty, 1 used, 2 deleted */

static int ht_find(uint16_t k)
{
    for (unsigned i = 0, j = mix16(k) % SLOTS; i < SLOTS; i++, j = (j + 1) % SLOTS) {
        if (state[j] == 0)
            return -1;
        if (state[j] == 1 && keys[j] == k)
            return (int)j;
    }
    return -1;
}

static int ht_put(uint16_t k, int16_t v)
{
    int f = ht_find(k);
    if (f >= 0) {
        vals[f] = v;
        return f;
    }
    for (unsigned i = 0, j = mix16(k) % SLOTS; i < SLOTS; i++, j = (j + 1) % SLOTS)
        if (state[j] != 1) {
            state[j] = 1;
            keys[j] = k;
            vals[j] = v;
            return (int)j;
        }
    return -1;
}

static int ht_del(uint16_t k)
{
    int f = ht_find(k);
    if (f >= 0)
        state[f] = 2;
    return f;
}

void run_tests(void)
{
    static const char *words[] = {"", "a", "dsc", "56800EX", "hello world", "The quick brown fox"};
    for (int i = 0; i < 6; i++) {
        R32(fnv1a(words[i]));
        R32(djb2(words[i]));
    }
    for (unsigned i = 0; i < N_ELEMS(s16v); i++)
        R16(mix16((uint16_t)s16v[i]));
    for (int i = 0; i < 12; i++)
        RS16(ht_put((uint16_t)(i * 977u), (int16_t)(i * i - 50)));
    RS16(ht_put(977, 1234));
    RS16(ht_del(3 * 977));
    RS16(ht_del(3 * 977));
    RS16(ht_find(3 * 977));
    RS16(ht_put(55555, 7));
    for (int i = 0; i < 12; i++) {
        int f = ht_find((uint16_t)(i * 977u));
        RS16(f);
        RS16(f >= 0 ? vals[f] : -1);
    }
    for (int i = 0; i < 13; i++)
        RS16(ht_put((uint16_t)(30000 + i), (int16_t)i));
}
