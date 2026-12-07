/* Generic sorting and searching through void pointers: a qsort (median-of-
 * three quicksort, insertion sort for short runs, recursion on the smaller
 * side) and a bsearch, with comparators called through function pointers
 * on elements of 1, 2, 4, 6 and 8 bytes and on string pointers. */
#include "harness.h"
#include <string.h>

typedef int (*cmp_fn)(const void *, const void *);

static void swap_bytes(unsigned char *a, unsigned char *b, unsigned size)
{
    while (size--) {
        unsigned char t = *a;
        *a++ = *b;
        *b++ = t;
    }
}

static uint16_t ncmp;     /* comparisons made, a check on the algorithm's path */

static void isort(unsigned char *base, unsigned n, unsigned size, cmp_fn cmp)
{
    for (unsigned i = 1; i < n; i++)
        for (unsigned j = i; j > 0; j--) {
            unsigned char *x = base + (j - 1) * size, *y = x + size;
            ncmp++;
            if (cmp(x, y) <= 0)
                break;
            swap_bytes(x, y, size);
        }
}

static void my_qsort(void *vbase, unsigned n, unsigned size, cmp_fn cmp)
{
    unsigned char *base = vbase;
    while (n > 6) {
        unsigned char *lo = base, *mid = base + (n / 2) * size, *hi = base + (n - 1) * size;
        /* Median of three into mid, then park the pivot at the end. */
        ncmp += 3;
        if (cmp(mid, lo) < 0)
            swap_bytes(mid, lo, size);
        if (cmp(hi, mid) < 0) {
            swap_bytes(hi, mid, size);
            if (cmp(mid, lo) < 0)
                swap_bytes(mid, lo, size);
        }
        swap_bytes(mid, hi, size);
        unsigned i = 0;
        for (unsigned j = 0; j < n - 1; j++) {
            ncmp++;
            if (cmp(base + j * size, hi) < 0) {
                if (i != j)
                    swap_bytes(base + i * size, base + j * size, size);
                i++;
            }
        }
        swap_bytes(base + i * size, hi, size);
        unsigned left = i, right = n - i - 1;
        if (left < right) {
            my_qsort(base, left, size, cmp);
            base += (i + 1) * size;
            n = right;
        } else {
            my_qsort(base + (i + 1) * size, right, size, cmp);
            n = left;
        }
    }
    isort(base, n, size, cmp);
}

static void *my_bsearch(const void *key, const void *vbase, unsigned n, unsigned size,
                        cmp_fn cmp)
{
    const unsigned char *base = vbase;
    while (n) {
        const unsigned char *m = base + (n / 2) * size;
        int c = cmp(key, m);
        if (c == 0)
            return (void *)m;
        if (c > 0) {
            base = m + size;
            n -= n / 2 + 1;
        } else {
            n /= 2;
        }
    }
    return 0;
}

static int cmp_s8(const void *a, const void *b)
{
    return *(const int8_t *)a - *(const int8_t *)b;
}

static int cmp_u16_desc(const void *a, const void *b)
{
    uint16_t x = *(const uint16_t *)a, y = *(const uint16_t *)b;
    return (x < y) - (x > y);
}

static int cmp_s32(const void *a, const void *b)
{
    int32_t x = *(const int32_t *)a, y = *(const int32_t *)b;
    return (x > y) - (x < y);
}

struct rec { int16_t key; uint16_t id; int16_t pad; };   /* 6 bytes */

static int cmp_rec(const void *a, const void *b)
{
    const struct rec *x = a, *y = b;
    if (x->key != y->key)
        return x->key < y->key ? -1 : 1;
    return (x->id > y->id) - (x->id < y->id);
}

struct pair { int32_t hi; uint32_t lo; };                 /* 8 bytes, 64-bit key */

static int cmp_pair(const void *a, const void *b)
{
    const struct pair *x = a, *y = b;
    if (x->hi != y->hi)
        return x->hi < y->hi ? -1 : 1;
    return (x->lo > y->lo) - (x->lo < y->lo);
}

static int cmp_str(const void *a, const void *b)
{
    return strcmp(*(const char *const *)a, *(const char *const *)b);
}

static uint32_t rng = 12345;
static uint16_t next16(void)
{
    rng = rng * 1103515245u + 12345u;
    return (uint16_t)(rng >> 15);
}

#define N 48
static int8_t s8[N];
static uint16_t u16[N];
static int32_t s32[N];
static struct rec recs[N];
static struct pair pairs[N];
static volatile const char *const words_in[] = {
    "delta", "alpha", "kilo", "echo", "bravo", "zulu", "mike", "charlie", "x", "",
    "alphabet", "alp", "golf", "hotel", "india", "juliet", "lima", "foxtrot",
};
#define NW (sizeof words_in / sizeof words_in[0])
static const char *words[NW];

static uint32_t mix(uint32_t h, uint32_t v)
{
    return (h ^ v) * 16777619u;
}

void run_tests(void)
{
    for (unsigned i = 0; i < N; i++) {
        uint16_t r = next16();
        s8[i] = (int8_t)r;
        u16[i] = (uint16_t)(r * 7u);
        s32[i] = (int32_t)((uint32_t)next16() << 16 | next16()) >> (i & 7);
        recs[i] = (struct rec){(int16_t)(r % 9) - 4, (uint16_t)i, 0};
        pairs[i] = (struct pair){(int32_t)(r % 5) - 2, (uint32_t)next16() * 3u};
    }
    /* Already sorted and reversed inputs too (pivot choice paths). */
    for (int pass = 0; pass < 3; pass++) {
        ncmp = 0;
        my_qsort(s8, N, 1, cmp_s8);
        my_qsort(u16, N, 2, cmp_u16_desc);
        my_qsort(s32, N, 4, cmp_s32);
        my_qsort(recs, N, sizeof recs[0], cmp_rec);
        my_qsort(pairs, N, sizeof pairs[0], cmp_pair);
        R16(ncmp);
        uint32_t h = 2166136261u;
        uint16_t ok = 0;
        for (unsigned i = 0; i < N; i++) {
            h = mix(h, (uint8_t)s8[i]);
            h = mix(h, u16[i]);
            h = mix(h, (uint32_t)s32[i]);
            h = mix(h, (uint32_t)(uint16_t)recs[i].key << 8 | recs[i].id);
            h = mix(h, pairs[i].lo ^ (uint32_t)pairs[i].hi);
            if (i) {
                ok += s8[i - 1] <= s8[i];
                ok += u16[i - 1] >= u16[i];
                ok += s32[i - 1] <= s32[i];
                ok += cmp_rec(&recs[i - 1], &recs[i]) < 0;
                ok += cmp_pair(&pairs[i - 1], &pairs[i]) <= 0;
            }
        }
        R32(h);
        R16(ok);
        if (pass == 0)          /* reverse every array for the next pass */
            for (unsigned i = 0; i < N / 2; i++) {
                swap_bytes((unsigned char *)&s8[i], (unsigned char *)&s8[N - 1 - i], 1);
                swap_bytes((unsigned char *)&u16[i], (unsigned char *)&u16[N - 1 - i], 2);
                swap_bytes((unsigned char *)&s32[i], (unsigned char *)&s32[N - 1 - i], 4);
                swap_bytes((unsigned char *)&recs[i], (unsigned char *)&recs[N - 1 - i], 6);
                swap_bytes((unsigned char *)&pairs[i], (unsigned char *)&pairs[N - 1 - i], 8);
            }
    }
    /* Look up every element, and values between them. */
    for (unsigned i = 0; i < N; i += 3) {
        int32_t k = s32[i];
        int32_t *f = my_bsearch(&k, s32, N, 4, cmp_s32);
        R16(f ? (uint16_t)(*f == k) : 99);
        k = s32[i] + 1;
        f = my_bsearch(&k, s32, N, 4, cmp_s32);
        R16(f ? (uint16_t)(f - s32 > (int)i) : 0);
        struct rec rk = recs[i];
        struct rec *r = my_bsearch(&rk, recs, N, sizeof rk, cmp_rec);
        RS16(r ? r - recs : -1);
    }
    for (unsigned i = 0; i < NW; i++)
        words[i] = (const char *)words_in[i];
    my_qsort(words, NW, sizeof words[0], cmp_str);
    for (unsigned i = 0; i < NW; i++) {
        uint32_t h = 2166136261u;
        for (const char *p = words[i]; *p; p++)
            h = mix(h, (uint8_t)*p);
        R32(h);
    }
    static const char *const probes[] = {"alpha", "alp", "zulu", "", "papa", "kilo", "zz"};
    for (unsigned i = 0; i < sizeof probes / sizeof probes[0]; i++) {
        const char **f = my_bsearch(&probes[i], words, NW, sizeof words[0], cmp_str);
        RS16(f ? f - words : -1);
    }
}
