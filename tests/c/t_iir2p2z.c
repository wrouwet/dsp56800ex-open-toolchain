/* 2-pole 2-zero filters in transposed direct form II, as motor-control and
 * power-conversion code writes them: Q31 input scaled to Q(IFD), Q(CFD)
 * coefficients, fractional 32x32 products through 64-bit intermediates.
 * Both state scalings (state kept after or before the << (31 - CFD))
 * must give the same outputs; also a 3-stage cascade, a saturating
 * variant and a DC-gain check. */
#include "harness.h"

#define IFD 24
#define CFD 29

typedef struct {
    int32_t w1, w2;
    int32_t b0, b1, a1, b2, a2;
} filt_t;

/* The fractional product of the 32-bit multiply-accumulate units: the
 * upper half of the doubled 64-bit product. */
static int32_t fmul(int32_t a, int32_t b)
{
    return (int32_t)(((int64_t)a * b) >> 31);
}

/* Wrapping 32-bit arithmetic, as the accumulators' low 32 bits behave. */
static int32_t shl(int32_t x, int16_t s)
{
    return (int32_t)((uint32_t)x << s);
}

static int32_t add(int32_t a, int32_t b)
{
    return (int32_t)((uint32_t)a + (uint32_t)b);
}

/* State after the shift (the textbook form). */
static int32_t step_post(int32_t in32, filt_t *f)
{
    int32_t in = in32 >> (31 - IFD);
    int32_t out = add(f->w2, shl(fmul(f->b0, in), 31 - CFD));
    f->w2 = add(shl(add(fmul(f->b1, in), fmul(f->a1, out)), 31 - CFD), f->w1);
    f->w1 = shl(add(fmul(f->b2, in), fmul(f->a2, out)), 31 - CFD);
    return out;
}

/* State before the shift: one shift per sample instead of three. */
static int32_t step_pre(int32_t in32, filt_t *f)
{
    int32_t in = in32 >> (31 - IFD);
    int32_t out = shl(add(f->w2, fmul(f->b0, in)), 31 - CFD);
    f->w2 = add(add(f->w1, fmul(f->b1, in)), fmul(f->a1, out));
    f->w1 = add(fmul(f->b2, in), fmul(f->a2, out));
    return out;
}

static int32_t sat32(int64_t x)
{
    return x > INT32_MAX ? INT32_MAX : x < INT32_MIN ? INT32_MIN : (int32_t)x;
}

/* Saturating: sums in 64 bits, clamped at every store. */
static int32_t step_sat(int32_t in32, filt_t *f)
{
    int32_t in = in32 >> (31 - IFD);
    const int64_t k = 1LL << (31 - CFD);
    int32_t out = sat32((int64_t)f->w2 + (int64_t)fmul(f->b0, in) * k);
    f->w2 = sat32(((int64_t)fmul(f->b1, in) + fmul(f->a1, out)) * k + f->w1);
    f->w1 = sat32(((int64_t)fmul(f->b2, in) + fmul(f->a2, out)) * k);
    return out;
}

#define Q(x) ((int32_t)((x) * (double)(1L << CFD)))

static void init(filt_t *f, int32_t b0, int32_t b1, int32_t b2, int32_t a1, int32_t a2)
{
    f->w1 = f->w2 = 0;
    f->b0 = b0;
    f->b1 = b1;
    f->b2 = b2;
    f->a1 = a1;
    f->a2 = a2;
}

static volatile const int32_t coef[][5] = {
    /* b0, b1, b2, a1, a2 (a1, a2 already negated: y += a1*y[-1] + a2*y[-2]) */
    {Q(0.2), Q(0.4), Q(0.2), Q(0.6), Q(-0.2)},          /* low-pass */
    {Q(0.75), Q(-1.5), Q(0.75), Q(1.2), Q(-0.45)},      /* high-pass */
    {Q(1.9), Q(-3.1), Q(1.25), Q(1.8), Q(-0.85)},       /* PI-like, gain > 1 */
    {Q(0.05), Q(0.0), Q(-0.05), Q(1.85), Q(-0.9)},      /* resonant band-pass */
    {Q(1.9), Q(1.9), Q(0.0), Q(1.0), Q(0.0)},           /* integrator: overflows */
};

static uint32_t lcg = 2463534242u;

static int32_t sample(int16_t i, int16_t kind)
{
    lcg = lcg * 1664525u + 1013904223u;
    switch (kind) {
    case 0: return (i & 32) ? 0x20000000 : -0x20000000;          /* square */
    case 1: return (int32_t)lcg >> 3;                             /* noise */
    case 2: return i == 0 ? 0x40000000 : 0;                       /* impulse */
    default: return 0x7fffffff;                                   /* full scale */
    }
}

void run_tests(void)
{
    filt_t a, b, s;
    for (unsigned c = 0; c < N_ELEMS(coef); c++) {
        for (int16_t kind = 0; kind < 4; kind++) {
            init(&a, coef[c][0], coef[c][1], coef[c][2], coef[c][3], coef[c][4]);
            b = a;
            s = a;
            uint32_t h = 0;
            int16_t diff = 0, satdiff = 0;
            int32_t last = 0;
            for (int16_t i = 0; i < 96; i++) {
                int32_t x = sample(i, kind);
                int32_t ya = step_post(x, &a), yb = step_pre(x, &b), ys = step_sat(x, &s);
                diff += ya != yb;
                satdiff += ya != ys;
                h = (h ^ (uint32_t)ya) * 16777619u;
                last = ya;
            }
            R32(h);
            RS16(diff);                      /* 0: the two scalings agree */
            RS16(satdiff);                   /* > 0 only where the filter overflows */
            R32(last);
            R32(a.w1);
            R32(a.w2 == shl(b.w2, 31 - CFD) && a.w1 == shl(b.w1, 31 - CFD));
        }
    }
    /* A cascade of three low-pass stages: settles to the DC gain. */
    filt_t st[3];
    for (int16_t k = 0; k < 3; k++)
        init(&st[k], coef[0][0], coef[0][1], coef[0][2], coef[0][3], coef[0][4]);
    int32_t y = 0;
    for (int16_t i = 0; i < 200; i++) {
        y = 0x10000000;
        for (int16_t k = 0; k < 3; k++)
            y = shl(step_pre(y, &st[k]), 31 - IFD);      /* back to Q31 for the next */
        if (i % 25 == 0)
            R32(y);
    }
    R32(y);
}
