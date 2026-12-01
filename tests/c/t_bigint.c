/* Multi-precision integers with 16-bit limbs: add, multiply by small,
 * full multiply, compare; 30! as a checksum. */
#include "harness.h"

#define LIMBS 16
typedef struct { uint16_t l[LIMBS]; } big;

static void big_set(big *a, uint32_t v)
{
    for (int i = 0; i < LIMBS; i++)
        a->l[i] = 0;
    a->l[0] = (uint16_t)v;
    a->l[1] = (uint16_t)(v >> 16);
}

static void big_add(big *r, const big *a, const big *b)
{
    uint32_t c = 0;
    for (int i = 0; i < LIMBS; i++) {
        c += (uint32_t)a->l[i] + b->l[i];
        r->l[i] = (uint16_t)c;
        c >>= 16;
    }
}

static void big_mul_small(big *a, uint16_t m)
{
    uint32_t c = 0;
    for (int i = 0; i < LIMBS; i++) {
        c += (uint32_t)a->l[i] * m;
        a->l[i] = (uint16_t)c;
        c >>= 16;
    }
}

static void big_mul(big *r, const big *a, const big *b)
{
    uint32_t acc[LIMBS] = {0};
    big t;
    for (int i = 0; i < LIMBS; i++)
        t.l[i] = 0;
    for (int i = 0; i < LIMBS; i++) {
        uint32_t c = 0;
        for (int j = 0; i + j < LIMBS; j++) {
            c += (uint32_t)a->l[i] * b->l[j] + t.l[i + j];
            t.l[i + j] = (uint16_t)c;
            c >>= 16;
        }
    }
    (void)acc;
    *r = t;
}

static int big_cmp(const big *a, const big *b)
{
    for (int i = LIMBS - 1; i >= 0; i--)
        if (a->l[i] != b->l[i])
            return a->l[i] < b->l[i] ? -1 : 1;
    return 0;
}

static uint16_t big_sum(const big *a)
{
    uint16_t s = 0;
    for (int i = 0; i < LIMBS; i++)
        s = (uint16_t)(s * 31 + a->l[i]);
    return s;
}

void run_tests(void)
{
    big f, g, h;
    big_set(&f, 1);
    for (uint16_t n = 2; n <= 30; n++)
        big_mul_small(&f, n);
    for (int i = 0; i < 8; i++)
        R16(f.l[i]);
    R16(big_sum(&f));
    big_set(&g, 0xFFFFFFFF);
    big_set(&h, 0x12345678);
    big_mul(&h, &g, &h);
    for (int i = 0; i < 4; i++)
        R16(h.l[i]);
    big_add(&g, &g, &h);
    R16(big_sum(&g));
    RS16(big_cmp(&f, &g));
    RS16(big_cmp(&g, &f));
    RS16(big_cmp(&g, &g));
    big_mul(&g, &f, &f);
    R16(big_sum(&g));
}
