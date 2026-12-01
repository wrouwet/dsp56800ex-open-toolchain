/* Arrays, structs, pointers, pointer arithmetic, locals in memory. */
#include "harness.h"

struct rec {
    char c;
    int16_t s;
    char d;
    int32_t l;
    char e[3];
    uint16_t u;
};

static struct rec recs[4];
static int16_t arr[20];
static int32_t larr[8];
static volatile uint16_t idx[] = {0, 3, 7, 19};

static void fill(struct rec *r, int k)
{
    r->c = (char)k;
    r->s = (int16_t)(k * 1000 - 3000);
    r->d = (char)(k + 100);
    r->l = (int32_t)k * 100000 - 7;
    r->e[0] = 'x';
    r->e[1] = (char)(k * 3);
    r->e[2] = 0;
    r->u = (uint16_t)(0xF000 + k);
}

static int32_t sum_l(const int32_t *p, int n)
{
    int32_t s = 0;
    for (int i = 0; i < n; i++)
        s += p[i];
    return s;
}

static int16_t local_array(int16_t x)
{
    volatile int16_t a[10];
    for (int i = 0; i < 10; i++)
        a[i] = (int16_t)(x + i * i);
    return (int16_t)(a[3] + a[9] - a[0]);
}

void run_tests(void)
{
    R16(sizeof(struct rec));
    for (int k = 0; k < 4; k++)
        fill(&recs[k], k);
    for (int k = 0; k < 4; k++) {
        R8(recs[k].c);
        RS16(recs[k].s);
        R8(recs[k].d);
        R32(recs[k].l);
        R8(recs[k].e[1]);
        R16(recs[k].u);
    }
    for (int i = 0; i < 20; i++)
        arr[i] = (int16_t)(i * i - 50);
    for (unsigned i = 0; i < N_ELEMS(idx); i++)
        RS16(arr[idx[i]]);
    int16_t *p = &arr[5];
    RS16(p[2]);
    RS16(*(p - 3));
    R16((uint16_t)(&arr[17] - p));
    for (int i = 0; i < 8; i++)
        larr[i] = (int32_t)0x10001 * i - 5;
    R32(sum_l(larr, 8));
    R32(sum_l(larr + 3, 4));
    RS16(local_array(7));
    RS16(local_array(-300));
    struct rec copy = recs[2];
    R32(copy.l);
    R16(copy.u);
}
