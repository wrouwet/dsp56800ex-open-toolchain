/* Designated initializers, compound literals, nested aggregates, unions,
 * zero-filled tails, local aggregate initialization from constants. */
#include "harness.h"

struct inner { int8_t a; int16_t b; };
union num { int32_t i; uint16_t h[2]; };
struct outer {
    char name[6];
    struct inner in[2];
    union num n;
    int16_t tail[4];
};

static const struct outer g = {
    .name = "dsc",
    .in = {[1] = {.b = -300, .a = 7}},
    .n = {.i = 0x11223344},
    .tail = {[2] = 99},
};

static int16_t sum_inner(const struct inner *p, int n)
{
    int16_t s = 0;
    for (int i = 0; i < n; i++)
        s = (int16_t)(s + p[i].a + p[i].b);
    return s;
}

void run_tests(void)
{
    for (int i = 0; i < 6; i++)
        R8(g.name[i]);
    RS8(g.in[0].a);
    RS16(g.in[0].b);
    RS8(g.in[1].a);
    RS16(g.in[1].b);
    R32(g.n.i);
    R16(g.n.h[0]);
    for (int i = 0; i < 4; i++)
        RS16(g.tail[i]);
    struct outer l = {.name = {'x', 'y'}, .tail = {1, 2}};
    R8(l.name[1]);
    R8(l.name[2]);
    RS16(l.in[1].b);
    RS16(l.tail[1]);
    RS16(l.tail[3]);
    RS16(sum_inner((struct inner[]){{1, 2}, {3, 4}, {-5, -6}}, 3));
    int16_t *p = (int16_t[]){s16v[3], s16v[5], s16v[7]};
    RS16(p[0] + p[1] + p[2]);
    struct inner arr[5] = {[4] = {.a = 9}, [0].b = 17};
    for (int i = 0; i < 5; i++)
        RS16(arr[i].a * 100 + arr[i].b);
}
