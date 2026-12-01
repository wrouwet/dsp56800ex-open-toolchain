/* Global and static initializers, including pointers to data (byte
 * addresses resolved by the assembler), static locals, const tables. */
#include "harness.h"

static int16_t g16 = -1234;
static int32_t g32 = 0x7654321;
static uint8_t gbytes[5] = {1, 2, 3, 250, 255};
static const char *strs[] = {"zero", "one", "two", "three"};
static int16_t arr[6] = {10, 20, 30, 40, 50, 60};
static int16_t *parr[3] = {&arr[0], &arr[2], &arr[5]};
static int32_t *p32 = &g32;
struct cfg { const char *name; int16_t id; int32_t val; const int16_t *table; };
static const int16_t tab[] = {3, 1, 4, 1, 5, 9, 2, 6};
static const struct cfg cfgs[] = {
    {"alpha", 1, 100000, &tab[0]},
    {"beta", 2, -5, &tab[3]},
    {"gamma", 3, 0x10000, &tab[7]},
};
static char buf[8] = "abc";              /* rest zero */
static int16_t zero_init[4];

static uint16_t counter(void)
{
    static uint16_t n = 5;
    return n++;
}

static uint16_t slen(const char *s)
{
    uint16_t n = 0;
    while (s[n])
        n++;
    return n;
}

void run_tests(void)
{
    RS16(g16);
    R32(g32);
    for (int i = 0; i < 5; i++)
        R8(gbytes[i]);
    for (int i = 0; i < 4; i++) {
        R16(slen(strs[i]));
        R8(strs[i][1]);
    }
    for (int i = 0; i < 3; i++)
        RS16(*parr[i]);
    R16((uint16_t)(parr[2] - parr[0]));
    R32(*p32);
    *p32 += 1;
    R32(g32);
    for (int i = 0; i < 3; i++) {
        R8(cfgs[i].name[0]);
        R16(slen(cfgs[i].name));
        RS16(cfgs[i].id);
        R32(cfgs[i].val);
        RS16(*cfgs[i].table);
        RS16(cfgs[i].table[-1 + (i == 0)]);
    }
    for (int i = 0; i < 8; i++)
        R8(buf[i]);
    for (int i = 0; i < 4; i++)
        RS16(zero_init[i]);
    R16(counter());
    R16(counter());
    R16(counter());
}
