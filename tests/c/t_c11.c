/* C11 and GNU C features: offsetof and _Static_assert on fixed-width
 * structs, _Alignas/_Alignof (checked through the address), flexible array
 * members, _Bool conversions, typeof / __auto_type macros,
 * __builtin_choose_expr, _Generic, restrict, compound literals, static
 * locals initialised with addresses. Only what is defined the same on the
 * DSC (16-bit int) and the host. */
#include "harness.h"
#include <stddef.h>

struct rec {
    uint8_t tag;
    int16_t a;
    int32_t b;
    uint8_t c[3];
    struct { int16_t x, y; } pt;
};
_Static_assert(offsetof(struct rec, a) == 2, "a after one byte of padding");
_Static_assert(offsetof(struct rec, b) == 4, "b on 4 bytes");
_Static_assert(offsetof(struct rec, pt.y) == 14, "c[3] at 8..10, pt at 12");
_Static_assert(sizeof(int32_t) == 4 && _Alignof(int16_t) == 2, "fixed widths");

struct msg {
    uint16_t len;
    int16_t data[];                       /* flexible array member */
};

static _Alignas(4) uint8_t pool[64];
static uint8_t odd_byte;
static _Alignas(4) uint8_t after_odd[4];

#define MAX(a, b) ({ __typeof__(a) a_ = (a); __typeof__(b) b_ = (b); a_ > b_ ? a_ : b_; })
#define SWAP(x, y) do { __auto_type t_ = (x); (x) = (y); (y) = t_; } while (0)
#define KIND(v) _Generic((v), int8_t: 1, uint8_t: 2, int16_t: 3, uint16_t: 4, \
                         int32_t: 5, uint32_t: 6, float: 7, default: 0)
#define WIDE(v) __builtin_choose_expr(sizeof(v) == 4, (uint32_t)(v) ^ 0xffffffffu, \
                                      (uint32_t)(uint16_t)(v))

__attribute__((noinline)) static void vadd(int16_t *restrict out, const int16_t *restrict a,
                                           const int16_t *restrict b, int16_t n)
{
    for (int16_t i = 0; i < n; i++)
        out[i] = (int16_t)(a[i] + b[i]);
}

__attribute__((noinline)) static int32_t sum_msg(const struct msg *m)
{
    int32_t s = 0;
    for (uint16_t i = 0; i < m->len; i++)
        s += m->data[i] * (int32_t)(i + 1);
    return s;
}

__attribute__((noinline)) static uint16_t bools(int32_t v, float f, const void *p)
{
    _Bool b1 = v, b2 = f, b3 = p, b4 = v & 0x10000;
    _Bool b5 = 0;
    b5 += 3;                              /* stays 1 */
    return (uint16_t)(b1 | b2 << 1 | b3 << 2 | b4 << 3 | b5 << 4 | (b1 + b2 + b3) << 5);
}

/* Static locals initialised with addresses, updated across calls. */
__attribute__((noinline)) static int16_t next_item(void)
{
    static const int16_t items[] = {5, -3, 99, 7};
    static const int16_t *p = items;
    static int16_t calls;
    calls++;
    int16_t v = *p++;
    if (p == items + 4)
        p = items;
    return (int16_t)(v * 10 + calls);
}

void run_tests(void)
{
    struct rec r = {.tag = 9, .a = -2, .b = 70000, .c = {1, 2, 3}, .pt = {.y = 6, .x = -5}};
    R16(offsetof(struct rec, c));
    R16(offsetof(struct rec, pt));
    R16(sizeof(struct rec));
    R8(*((uint8_t *)&r + offsetof(struct rec, tag)));
    RS16(*(int16_t *)((uint8_t *)&r + offsetof(struct rec, pt.x)));
    R32(*(int32_t *)((uint8_t *)&r + offsetof(struct rec, b)));

    /* Alignment, through the byte address. */
    R16(((uintptr_t)pool & 3) == 0);
    R16(((uintptr_t)after_odd & 3) == 0);
    odd_byte = 1;
    R16(_Alignof(struct rec));

    /* A message built in the pool through the flexible array member. */
    struct msg *m = (struct msg *)pool;
    m->len = 9;
    for (uint16_t i = 0; i < m->len; i++)
        m->data[i] = (int16_t)(s16v[i] >> 2);
    R32(sum_msg(m));
    R16(sizeof(struct msg));

    for (unsigned i = 0; i < N_ELEMS(s32v); i += 3)
        R16(bools(s32v[i], (float)s16v[i] * 0.25f, i & 1 ? (const void *)pool : 0));

    for (unsigned i = 0; i < N_ELEMS(s16v); i += 2) {
        int16_t a = s16v[i], b = s16v[i + 1];
        uint32_t ua = u32v[i], ub = u32v[i + 1];
        RS16(MAX(a, b));
        R32(MAX(ua, ub));
        SWAP(a, b);
        RS16(a - b);
        R16(KIND(a) * 10 + KIND(ua));
        R32(WIDE(a));
        R32(WIDE(ua));
    }
    R16(KIND((int8_t)1) | KIND((uint8_t)1) << 3 | KIND(1.0f) << 6 | KIND(1.0) << 9);

    int16_t out[8];
    vadd(out, (const int16_t[]){1, 2, 3, 4, 5, 6, 7, 8},
         (const int16_t[]){-8, 7, -6, 5, -4, 3, -2, 32767}, 8);
    for (unsigned i = 0; i < 8; i++)
        RS16(out[i]);
    for (unsigned i = 0; i < 6; i++)
        RS16(next_item());
    struct rec *rp = &(struct rec){.a = 11, .pt.y = 22};
    RS16(rp->a + rp->pt.y + rp->tag);
}
