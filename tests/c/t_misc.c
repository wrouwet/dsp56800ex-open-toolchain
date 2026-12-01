/* Loops with goto/continue/break, static locals, string runtime functions,
 * ternaries and short-circuit evaluation with side effects. */
#include "harness.h"

typedef unsigned long size_t;
void *memcpy(void *, const void *, size_t);
void *memmove(void *, const void *, size_t);
void *memset(void *, int, size_t);
int memcmp(const void *, const void *, size_t);

static uint16_t calls;
static int16_t side(int16_t v)
{
    calls++;
    return v;
}

static uint16_t find_pair(const int16_t *a, int n, int16_t target)
{
    for (int i = 0; i < n; i++)
        for (int j = i + 1; j < n; j++)
            if (a[i] + a[j] == target)
                goto found;
    return 0xFFFF;
found:
    return (uint16_t)target;
}

void run_tests(void)
{
    char a[20], b[20];
    memset(a, 'x', sizeof a);
    memcpy(a, "hello world", 11);
    memmove(a + 2, a, 9);               /* overlapping, forward */
    for (int i = 0; i < 14; i++)
        R8(a[i]);
    memmove(a, a + 3, 8);               /* overlapping, backward */
    for (int i = 0; i < 10; i++)
        R8(a[i]);
    memcpy(b, a, 20);
    RS16(memcmp(a, b, 20) == 0);
    b[7]++;
    RS16(memcmp(a, b, 20) < 0);

    calls = 0;
    int16_t x = s16v[0];               /* 0 */
    if (side(x) && side(1))
        R16(1);
    if (side(x) || side(2))
        R16(2);
    R16(calls);
    RS16(x ? side(5) : side(-5));
    R16(calls);

    int16_t vals[] = {3, 9, -4, 12, 7, 1};
    R16(find_pair(vals, 6, 8));
    R16(find_pair(vals, 6, 100));

    uint16_t acc = 0;
    int i = 0;
loop:
    if (i < 20) {
        i += 3;
        if (i % 2)
            goto loop;
        acc = (uint16_t)(acc * 3 + i);
        goto loop;
    }
    R16(acc);
}
