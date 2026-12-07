/* Inline assembly for the forms with a parallel move: "y" (the 32-bit Y),
 * "b" (A or B) and "q" (R0-R3) operands, used for MPY32/MAC32 with
 * parallel loads and a 2P2Z filter step. MPY32/MAC32 round the doubled
 * 64-bit product to the upper 32 bits (ties upward), which the host
 * computes in C. */
#include "harness.h"

#ifdef __DSC__
#define ON_DSC 1
#else
#define ON_DSC 0
#endif

static int32_t fmul_r(int32_t a, int32_t b)
{
    return (int32_t)(((int64_t)a * b + 0x40000000) >> 31);
}

static int32_t add(int32_t a, int32_t b)
{
    return (int32_t)((uint32_t)a + (uint32_t)b);
}

static int32_t mpy32(int32_t a, int32_t b)
{
#if ON_DSC
    int32_t r;
    __asm__("mpy32 %1,%2,%0" : "=b"(r) : "b"(a), "y"(b));
    return r;
#else
    return fmul_r(a, b);
#endif
}

/* Sum of n fractional products of two Q31 vectors (pointers advanced with
 * the parallel loads). */
static int32_t fdot(const int32_t *x, const int32_t *c, int16_t n)
{
#if ON_DSC
    int32_t acc = 0, xv, cv;
    __asm__ volatile(
        "lsra    %[x]\n\t"
        "lsra    %[c]\n\t"
        : [x] "+q"(x), [c] "+q"(c));
    for (int16_t i = 0; i < n; i++)
        __asm__ volatile(
            "move.l  X:(%[x])+,%[xv]\n\t"
            "move.l  X:(%[c])+,C\n\t"
            "tfr     %[xv],%[y]\n\t"
            "mac32   C,%[y],%[acc]"
            : [acc] "+b"(acc), [x] "+q"(x), [c] "+q"(c), [xv] "=&b"(xv), [y] "=&y"(cv)
            :
            : "c", "memory");
    return acc;
#else
    int32_t acc = 0;
    for (int16_t i = 0; i < n; i++)
        acc = add(acc, fmul_r(c[i], x[i]));
    return acc;
#endif
}

typedef struct {
    int32_t w1, w2, b0, b1, a1, b2, a2;
} filt_t;

/* 2P2Z transposed DF-II step, IFD = 24, CFD = 29, state kept before the
 * coefficient shift (one shift per sample). */
static int32_t iir(int32_t x, filt_t *p)
{
#if ON_DSC
    filt_t *alt;
    int32_t y, t;
    __asm__ volatile(
        "lsra    %[p]\n\t"
        "asrr.l  #7,%[x]\n\t"
        "tfr     %[x],%[y]\n\t"
        "adda    #2,%[p],%[alt]\n\t"
        "move.l  X:(%[alt])+,%[x]\n\t"
        "move.l  X:(%[alt])+,C\n\t"
        "mac32   C,%[y],%[x] X:(%[alt])+,C\n\t"
        "move.l  X:(%[p])+,%[t]\n\t"
        "mac32   C,%[y],%[t] X:(%[alt])+,C\n\t"
        "asll.l  #2,%[x]\n\t"
        "mac32   %[x],C,%[t]\n\t"
        "move.l  X:(%[alt])+,C\n\t"
        "move.l  %L[t],X:(%[p])-\n\t"
        "mpy32   C,%[y],%[t] X:(%[alt])+,C\n\t"
        "mac32   %[x],C,%[t]\n\t"
        "move.l  %L[t],X:(%[p])"
        : [x] "+b"(x), [p] "+q"(p), [alt] "=&q"(alt), [y] "=&y"(y), [t] "=&b"(t)
        :
        : "c", "memory");
    return x;
#else
    int32_t in = x >> 7;
    int32_t out = (int32_t)((uint32_t)add(p->w2, fmul_r(p->b0, in)) << 2);
    p->w2 = add(add(p->w1, fmul_r(p->b1, in)), fmul_r(p->a1, out));
    p->w1 = add(fmul_r(p->b2, in), fmul_r(p->a2, out));
    return out;
#endif
}

#define Q29(x) ((int32_t)((x) * 536870912.0))

static volatile const int32_t prods[] = {
    0x40000000, -0x40000000, 3, -3, 0x12345678, -0x12345678, 0x7fffffff,
    (int32_t)0x80000000, 0x00010001, 1, -1, 0x55555555, -0x2aaaaaab,
};

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(prods); i++)
        for (unsigned j = 0; j < N_ELEMS(prods); j += 2)
            R32(mpy32(prods[i], prods[j]));

    static int32_t xs[16], cs[16];
    for (int16_t i = 0; i < 16; i++) {
        xs[i] = s32v[i] >> 2;
        cs[i] = (int32_t)(0x0800000L * (i - 7)) ^ (int32_t)u32v[i];
    }
    for (int16_t n = 0; n <= 16; n += 4)
        R32(fdot(xs, cs, n));
    R32(fdot(xs + 3, cs + 1, 9));

    static filt_t f = {0, 0, Q29(0.20), Q29(0.40), Q29(0.60), Q29(0.20), Q29(-0.20)};
    uint32_t seed = 1, h = 0;
    for (int16_t i = 0; i < 128; i++) {
        seed = seed * 1664525u + 1013904223u;
        int32_t in = (i & 32 ? 0x18000000 : -0x18000000) + ((int32_t)seed >> 3);
        int32_t out = iir(in, &f);
        h = (h ^ (uint32_t)out) * 16777619u;
        if (i % 16 == 0)
            R32(out);
    }
    R32(h);
    R32(f.w1);
    R32(f.w2);
}
