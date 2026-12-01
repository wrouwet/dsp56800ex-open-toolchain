/* Generic code with void * and element sizes: insertion sort with a
 * comparator, binary search, byte-wise swap; arrays of structs. */
#include "harness.h"

typedef unsigned long size_t;

static void swap_bytes(void *a, void *b, size_t n)
{
    unsigned char *p = a, *q = b;
    while (n--) {
        unsigned char t = *p;
        *p++ = *q;
        *q++ = t;
    }
}

static void gsort(void *base, size_t n, size_t size, int (*cmp)(const void *, const void *))
{
    char *b = base;
    for (size_t i = 1; i < n; i++)
        for (size_t j = i; j > 0 && cmp(b + (j - 1) * size, b + j * size) > 0; j--)
            swap_bytes(b + (j - 1) * size, b + j * size, size);
}

static void *gsearch(const void *key, const void *base, size_t n, size_t size,
                     int (*cmp)(const void *, const void *))
{
    const char *b = base;
    size_t lo = 0, hi = n;
    while (lo < hi) {
        size_t mid = (lo + hi) / 2;
        int c = cmp(key, b + mid * size);
        if (!c)
            return (void *)(b + mid * size);
        if (c < 0)
            hi = mid;
        else
            lo = mid + 1;
    }
    return 0;
}

struct rec { int16_t id; int32_t score; char tag; };

static int cmp16(const void *a, const void *b)
{
    int16_t x = *(const int16_t *)a, y = *(const int16_t *)b;
    return (x > y) - (x < y);
}
static int cmp32(const void *a, const void *b)
{
    int32_t x = *(const int32_t *)a, y = *(const int32_t *)b;
    return (x > y) - (x < y);
}
static int cmprec(const void *a, const void *b)
{
    const struct rec *x = a, *y = b;
    if (x->score != y->score)
        return x->score < y->score ? 1 : -1;     /* descending */
    return x->id - y->id;
}
static int cmpchar(const void *a, const void *b)
{
    return *(const unsigned char *)a - *(const unsigned char *)b;
}

void run_tests(void)
{
    int16_t a16[16];
    int32_t a32[16];
    for (int i = 0; i < 16; i++) {
        a16[i] = s16v[i];
        a32[i] = s32v[i];
    }
    gsort(a16, 16, sizeof a16[0], cmp16);
    gsort(a32, 16, sizeof a32[0], cmp32);
    for (int i = 0; i < 16; i += 2)
        RS16(a16[i]), R32(a32[i]);
    int16_t key = 255;
    int16_t *hit = gsearch(&key, a16, 16, sizeof a16[0], cmp16);
    RS16(hit ? (int16_t)(hit - a16) : -1);
    key = 256;
    RS16(gsearch(&key, a16, 16, sizeof a16[0], cmp16) != 0);

    struct rec r[6];
    for (int i = 0; i < 6; i++) {
        r[i].id = (int16_t)(10 - i);
        r[i].score = (int32_t)((i * 37) % 5) * 1000;
        r[i].tag = (char)('a' + i);
    }
    gsort(r, 6, sizeof r[0], cmprec);
    for (int i = 0; i < 6; i++) {
        RS16(r[i].id);
        R8(r[i].tag);
    }
    char word[] = "differential";
    gsort(word, sizeof word - 1, 1, cmpchar);
    for (int i = 0; word[i]; i++)
        R8(word[i]);
}
