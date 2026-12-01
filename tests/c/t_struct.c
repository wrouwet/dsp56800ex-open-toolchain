/* Structs by value (arguments and results), unions, bitfields, function
 * pointer tables, recursion over a tree. */
#include "harness.h"

struct pt { int16_t x, y; };
struct big { int32_t a; char tag[5]; int16_t v[3]; };

__attribute__((noinline)) static struct pt add_pt(struct pt p, struct pt q)
{
    struct pt r = {(int16_t)(p.x + q.x), (int16_t)(p.y + q.y)};
    return r;
}

__attribute__((noinline)) static int32_t sum_big(struct big b)
{
    b.a += 1;                   /* callee's private copy */
    return b.a + b.tag[1] + b.v[0] + b.v[2];
}

__attribute__((noinline)) static struct big make_big(int16_t k)
{
    struct big b = {k * 1000L, "abcd", {k, (int16_t)(k + 1), (int16_t)(k * k)}};
    return b;
}

union u32parts { uint32_t w; uint16_t h[2]; uint8_t b[4]; };

struct flags {
    unsigned a : 3;
    unsigned b : 5;
    unsigned c : 7;
    signed d : 4;
};

static int16_t op_add(int16_t a, int16_t b) { return (int16_t)(a + b); }
static int16_t op_sub(int16_t a, int16_t b) { return (int16_t)(a - b); }
static int16_t op_mul(int16_t a, int16_t b) { return (int16_t)(a * b); }
static int16_t (*const ops[])(int16_t, int16_t) = {op_add, op_sub, op_mul};

struct node { int16_t val; struct node *l, *r; };
static struct node nodes[7];

static int32_t tree_sum(const struct node *n)
{
    return n ? n->val + tree_sum(n->l) + tree_sum(n->r) : 0;
}

void run_tests(void)
{
    for (unsigned i = 0; i + 1 < N_ELEMS(s16v); i++) {
        struct pt p = {s16v[i], s16v[i + 1]}, q = {s16v[i + 1], 7};
        struct pt r = add_pt(p, q);
        RS16(r.x);
        RS16(r.y);
    }
    struct big b = make_big(3);
    R32(sum_big(b));
    R32(b.a);                   /* unchanged by sum_big */
    R8(b.tag[3]);
    RS16(b.v[2]);

    union u32parts u;
    u.w = 0x12345678;
    R16(u.h[0]);
    R16(u.h[1]);
    R8(u.b[0]);
    R8(u.b[3]);

    for (unsigned i = 0; i < 4; i++) {
        struct flags f = {0};
        f.a = (unsigned)s16v[i + 3];
        f.b = (unsigned)s16v[i + 5];
        f.c = (unsigned)s16v[i + 7];
        f.d = s16v[i];
        R16(f.a);
        R16(f.b);
        R16(f.c);
        RS16(f.d);
    }

    for (unsigned k = 0; k < 3; k++)
        for (unsigned i = 0; i + 1 < 6; i++)
            RS16(ops[k](s16v[i], s16v[i + 1]));

    for (int i = 0; i < 7; i++) {
        nodes[i].val = (int16_t)(i * 10 + 1);
        nodes[i].l = 2 * i + 1 < 7 ? &nodes[2 * i + 1] : 0;
        nodes[i].r = 2 * i + 2 < 7 ? &nodes[2 * i + 2] : 0;
    }
    R32(tree_sum(&nodes[0]));
    R32(tree_sum(&nodes[1]));
}
