/* Function pointers: dispatch tables, callbacks with different signatures,
 * a function returning a function pointer, a struct of operations. */
#include "harness.h"

typedef int16_t (*op16)(int16_t, int16_t);
typedef int32_t (*op32)(int32_t);

static int16_t add16(int16_t a, int16_t b) { return (int16_t)(a + b); }
static int16_t sub16(int16_t a, int16_t b) { return (int16_t)(a - b); }
static int16_t mul16(int16_t a, int16_t b) { return (int16_t)(a * b); }
static int16_t max16(int16_t a, int16_t b) { return a > b ? a : b; }

static int32_t neg32(int32_t a) { return -a; }
static int32_t sq32(int32_t a) { return a * a; }
static int32_t half32(int32_t a) { return a / 2; }

static const op16 table16[] = {add16, sub16, mul16, max16};

static op32 pick(int k)
{
    return k == 0 ? neg32 : k == 1 ? sq32 : half32;
}

static int32_t apply_n(op32 f, int32_t v, int n)
{
    while (n--)
        v = f(v);
    return v;
}

static void foreach(const int16_t *a, int n, void (*cb)(int16_t, void *), void *ctx)
{
    for (int i = 0; i < n; i++)
        cb(a[i], ctx);
}

static void acc_cb(int16_t v, void *ctx) { *(int32_t *)ctx += v; }
static void cnt_neg_cb(int16_t v, void *ctx) { if (v < 0) ++*(int16_t *)ctx; }

struct ops {
    const char *name;
    op16 combine;
    int16_t identity;
};

static int16_t fold(const struct ops *o, const int16_t *a, int n)
{
    int16_t r = o->identity;
    for (int i = 0; i < n; i++)
        r = o->combine(r, a[i]);
    return r;
}

void run_tests(void)
{
    for (int k = 0; k < 4; k++)
        for (unsigned i = 0; i < N_ELEMS(s16v); i += 3)
            RS16(table16[k](s16v[i], s16v[(i + 7) & 15]));
    for (int k = 0; k < 3; k++)
        for (int n = 0; n < 4; n++)
            R32(apply_n(pick(k), 1234 + k, n));
    int32_t sum = 0;
    int16_t negs = 0;
    foreach(s16v, 16, acc_cb, &sum);
    foreach(s16v, 16, cnt_neg_cb, &negs);
    R32(sum);
    RS16(negs);
    static const struct ops all[] = {{"sum", add16, 0}, {"prod", mul16, 1}, {"max", max16, -32768}};
    static const int16_t v[] = {3, -7, 12, 5, -1, 9};
    for (int i = 0; i < 3; i++) {
        RS16(fold(&all[i], v, 6));
        R8(all[i].name[0]);
    }
    R16(table16[2] == mul16);
    R16(pick(1) == sq32);
}
