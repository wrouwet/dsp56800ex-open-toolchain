/* setjmp/longjmp (runtime/setjmp.asm): return values, longjmp(env, 0),
 * unwinding deep recursion, values kept in callee-saved registers across
 * the jump, nested handlers (try/catch emulation) and jumps out of calls
 * through function pointers. */
#include "harness.h"
#ifdef __DSC__
#include "../../include/setjmp.h"
#else
#include <setjmp.h>
#endif

static jmp_buf env, outer;
static volatile int16_t depth_reached;

__attribute__((noinline)) static void thrower(int16_t v)
{
    longjmp(env, v);
}

__attribute__((noinline)) static int16_t recurse(int16_t n, int16_t limit)
{
    volatile int16_t pad[3] = {n, (int16_t)(n * 2), (int16_t)(n * 3)};
    depth_reached = n;
    if (n == limit)
        longjmp(env, (int16_t)(pad[0] + pad[1] + pad[2]));
    return (int16_t)(recurse((int16_t)(n + 1), limit) + pad[1]);
}

__attribute__((noinline)) static int32_t mix(int32_t a, int32_t b)
{
    return a * 31 + b;
}

/* Values computed before setjmp and not changed afterwards: the compiler
 * keeps some in callee-saved registers, which longjmp must restore. */
__attribute__((noinline)) static int32_t keep_values(volatile const int16_t *in, int16_t jump)
{
    int32_t a = in[0] * 1000L, b = in[1] * 77L, c = in[2] - 5L, d = in[3] * in[0];
    int16_t e = (int16_t)(in[1] ^ 0x5a5a), f = (int16_t)(in[2] << 3);
    if (setjmp(env)) {
        return mix(mix(mix(a, b), mix(c, d)), mix(e, f));
    }
    /* Clobber the callee-saved registers in a call before jumping. */
    int32_t junk = mix(mix(in[3], in[2]), mix(in[1], in[0]));
    if (jump)
        thrower((int16_t)junk | 1);
    return junk + a + b + c + d + e + f;
}

/* The case the register restore is for: a caller with values in callee-
 * saved registers (keeper) calls a function that sets the jump point
 * (jump_host) and then code that uses those registers for its own values
 * (clobber) jumps back. Without the restore keeper's values are lost. */
static volatile int32_t sink;

__attribute__((noinline)) static void clobber(int16_t k, const int16_t *p, const int16_t *q)
{
    int32_t a = k * 3L, b = k * 5L, c = k * 7L, d = k * 11L;
    int32_t m = mix(a, b);                     /* a..d, p, q live across the call */
    sink = m + a + b + c + d + *p + *q;
    longjmp(env, 1);
}

__attribute__((noinline)) static int16_t jump_host(int16_t k, const int16_t *p)
{
    if (setjmp(env))
        return 7;
    clobber((int16_t)(k + 1), p + 1, p + 2);
    return 0;
}

__attribute__((noinline)) static int32_t keeper(volatile const int16_t *in)
{
    int32_t a = in[0] * 4321L, b = in[1] - 99999L;
    const int16_t *p = (const int16_t *)in, *q = p + 3;
    int16_t r = jump_host(in[2], p);           /* a, b, p, q live across */
    return mix(mix(a, b), r) + *q + p[1];
}

/* A try/catch stack: handlers nest, and an uncaught code goes outwards. */
static jmp_buf *handler;

__attribute__((noinline)) static void raise_code(int16_t code)
{
    longjmp(*handler, code);
}

__attribute__((noinline)) static int16_t inner_work(int16_t x)
{
    if (x % 3 == 0)
        raise_code((int16_t)(100 + x));        /* caught by middle */
    if (x % 5 == 0)
        raise_code((int16_t)(200 + x));        /* passed through to outer */
    return (int16_t)(x * 2);
}

__attribute__((noinline)) static int16_t middle(int16_t x)
{
    jmp_buf here, *saved = handler;
    int16_t code;
    handler = &here;
    if ((code = (int16_t)setjmp(here)) == 0) {
        int16_t r = inner_work(x);
        handler = saved;
        return r;
    }
    handler = saved;
    if (code >= 200)
        raise_code(code);                      /* rethrow */
    return (int16_t)-code;
}

static int16_t (*const fptrs[])(int16_t) = {middle, inner_work};

void run_tests(void)
{
    volatile int16_t count = 0;
    int16_t r;

    /* Plain return values, and longjmp(env, 0) giving 1. */
    static volatile const int16_t vals[] = {5, 0, -1, 32767, 1, -32768};
    for (unsigned i = 0; i < sizeof vals / sizeof vals[0]; i++) {
        if ((r = (int16_t)setjmp(env)) == 0) {
            count++;
            thrower(vals[i]);
        }
        RS16(r);
    }
    RS16(count);

    /* Out of deep recursion: the stack pointer comes back. */
    for (int16_t limit = 1; limit < 40; limit += 7) {
        volatile int16_t guard = (int16_t)(0x1234 + limit);
        if ((r = (int16_t)setjmp(env)) == 0)
            r = recurse(0, limit);                     /* never returns normally */
        RS16(r);
        RS16(depth_reached);
        RS16(guard);
    }

    static volatile const int16_t in[4] = {12, -345, 678, 9};
    R32(keep_values(in, 0));
    R32(keep_values(in, 1));
    R32(keeper(in));
    R32(sink);

    /* Nested handlers. */
    jmp_buf top;
    handler = &top;
    for (int16_t x = 1; x <= 16; x++) {
        int16_t code = (int16_t)setjmp(top);
        if (code == 0)
            RS16(fptrs[x > 12](x));           /* inner_work alone: top catches all */
        else
            RS16(code);                                 /* uncaught: 200 + x */
        handler = &top;
    }

    /* A jmp_buf used repeatedly: count to 10 by jumping back. */
    volatile int16_t n = 0;
    if (setjmp(outer) < 10) {
        n++;
        if (n < 10)
            longjmp(outer, n);
    }
    RS16(n);
}
