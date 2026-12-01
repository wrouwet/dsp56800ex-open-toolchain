/* Pointers: arithmetic on char/short/long/struct, differences, compares,
 * 2D arrays, pointers to pointers, function pointers in structs. */
#include "harness.h"

static char c[16];
static int16_t s[16];
static int32_t l[8];
static int16_t m[4][5];
struct op { const char *name; int32_t (*fn)(int32_t, int32_t); };
static int32_t add(int32_t a, int32_t b) { return a + b; }
static int32_t mul(int32_t a, int32_t b) { return a * b; }
static int32_t shl(int32_t a, int32_t b) { return a << (b & 15); }
static const struct op ops[] = {{"add", add}, {"mul", mul}, {"shl", shl}};

static void swap(int16_t **a, int16_t **b)
{
    int16_t *t = *a;
    *a = *b;
    *b = t;
}

void run_tests(void)
{
    for (int i = 0; i < 16; i++) {
        c[i] = (char)(i * 7);
        s[i] = (int16_t)(i * 1000 - 5000);
    }
    for (int i = 0; i < 8; i++)
        l[i] = (int32_t)i * 123456 - 400000;
    char *pc = c + 3;
    int16_t *ps = s + 3;
    int32_t *pl = l + 3;
    R8(*pc++);
    R8(*pc);
    R8(pc[-2]);
    RS16(*++ps);
    RS16(ps[3]);
    R32(*(pl + 2));
    R32(pl[-3]);
    R16((uint16_t)(&c[15] - pc));
    R16((uint16_t)(&s[15] - ps));
    R16((uint16_t)(&l[7] - pl));
    R16(pc < &c[10]);
    R16((void *)ps > (void *)&s[2]);
    R16((char *)(ps + 1) - (char *)ps);
    R16((char *)(pl + 1) - (char *)pl);
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 5; j++)
            m[i][j] = (int16_t)(i * 10 + j);
    int16_t (*row)[5] = &m[2];
    RS16((*row)[3]);
    RS16(row[1][4]);
    RS16(*(&m[0][0] + 13));
    int16_t *a = &s[1], *b = &s[9];
    swap(&a, &b);
    RS16(*a);
    RS16(*b);
    for (unsigned i = 0; i < N_ELEMS(ops); i++) {
        R8(ops[i].name[2]);
        R32(ops[i].fn(s32v[6], 3));
    }
}
