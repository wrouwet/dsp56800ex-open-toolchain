/* Large stack frames: locals far from SP (beyond short SP-relative
 * offsets), big local arrays indexed with variables, a big struct
 * passed by value, nested calls with large frames. */
#include "harness.h"

struct big { int16_t a[40]; int32_t b[10]; uint8_t c[7]; };

static int32_t sum_big(struct big s)            /* byval copy */
{
    int32_t t = 0;
    for (int i = 0; i < 40; i++)
        t += s.a[i];
    for (int i = 0; i < 10; i++)
        t += s.b[i];
    for (int i = 0; i < 7; i++)
        t += s.c[i];
    s.a[0] = 9999;                              /* must not affect the caller */
    return t;
}

static int32_t frame_user(int16_t seed)
{
    int16_t first = seed;
    int32_t arr[60];                            /* 120 words */
    int16_t mid[50];
    volatile int16_t last = (int16_t)(seed * 3);
    for (int i = 0; i < 60; i++)
        arr[i] = (int32_t)(i - 30) * seed;
    for (int i = 0; i < 50; i++)
        mid[i] = (int16_t)(arr[i + 5] >> 2);
    int32_t t = first + last;
    for (int i = 59; i >= 0; i -= 7)
        t += arr[i];
    for (int i = 0; i < 50; i += 3)
        t += mid[(i * 7) % 50];
    return t;
}

static int32_t nested(int depth, int16_t k)
{
    int16_t buf[30];
    for (int i = 0; i < 30; i++)
        buf[i] = (int16_t)(k + i * depth);
    int32_t r = buf[depth % 30] + buf[29 - depth % 30];
    if (depth > 0)
        r += nested(depth - 1, (int16_t)(k + 1));
    return r + buf[15];
}

void run_tests(void)
{
    struct big s;
    for (int i = 0; i < 40; i++)
        s.a[i] = s16v[i & 15];
    for (int i = 0; i < 10; i++)
        s.b[i] = s32v[i];
    for (int i = 0; i < 7; i++)
        s.c[i] = (uint8_t)(i * 37);
    R32(sum_big(s));
    RS16(s.a[0]);
    for (int k = 0; k < 6; k++)
        R32(frame_user(s16v[k * 2]));
    R32(nested(6, 100));
    R32(nested(12, -50));
}
