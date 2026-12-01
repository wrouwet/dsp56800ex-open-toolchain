/* Unions: float bit patterns, byte views of 32-bit values, tagged unions,
 * anonymous members, union assignment and return. */
#include "harness.h"

union fbits { float f; uint32_t u; uint16_t h[2]; uint8_t b[4]; };

enum kind { K_INT, K_FLOAT, K_PAIR };
struct value {
    enum kind kind;
    union {
        int32_t i;
        float f;
        struct { int16_t a, b; } pair;
    };
};

static struct value make(enum kind k, int32_t raw)
{
    struct value v;
    v.kind = k;
    v.i = raw;
    return v;
}

static int32_t as_int(struct value v)
{
    switch (v.kind) {
    case K_INT: return v.i;
    case K_FLOAT: return (int32_t)v.f;
    case K_PAIR: return (int32_t)v.pair.a * v.pair.b;
    }
    return -1;
}

static union fbits negate(union fbits x)
{
    x.u ^= 0x80000000u;
    return x;
}

void run_tests(void)
{
    static const float fs[] = {0.0f, -0.0f, 1.0f, -2.5f, 3.14159f, 1e-20f, 65504.0f};
    for (int i = 0; i < 7; i++) {
        union fbits x = {fs[i]};
        R32(x.u);
        R16(x.h[1]);
        R8(x.b[0]);
        R32(negate(x).u);
    }
    union fbits y;
    y.u = 0x40490FDBu;                   /* pi */
    R32((uint32_t)(int32_t)(y.f * 1000.0f));
    for (unsigned i = 0; i < N_ELEMS(s32v); i += 3) {
        union { int32_t l; uint8_t b[4]; uint16_t w[2]; } z = {s32v[i]};
        R8(z.b[0]);
        R8(z.b[3]);
        R16(z.w[1]);
    }
    struct value vs[3] = {make(K_INT, -77777), make(K_FLOAT, 0), make(K_PAIR, 0)};
    vs[1].f = -1234.75f;
    vs[2].pair.a = -300;
    vs[2].pair.b = 41;
    for (int i = 0; i < 3; i++)
        R32(as_int(vs[i]));
    struct value copy = vs[2];
    copy.pair.b = 2;
    R32(as_int(copy));
    R32(as_int(vs[2]));
}
