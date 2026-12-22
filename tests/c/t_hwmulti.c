/* Counted loops with branches inside (DSCHWLoops, a DO body of several
 * blocks): argmax, conditional sums and stores, if / else, a nested loop
 * whose inner loop has a branch, and trip counts 0, 1, 2 and large. */
#include "harness.h"

static int16_t xs[64];
static int32_t xl[64];
static float xf[64];
static volatile int16_t vn[] = {0, 1, 2, 3, 17, 64};

__attribute__((noinline)) static int16_t argmax16(const int16_t *x, int16_t n, int16_t *idx)
{
    int16_t m = x[0], k = 0;
    for (int16_t i = 1; i < n; i++)
        if (x[i] > m) {
            m = x[i];
            k = i;
        }
    *idx = k;
    return m;
}

__attribute__((noinline)) static float argminf(const float *x, int16_t n, int16_t *idx)
{
    float m = x[0];
    int16_t k = 0;
    for (int16_t i = 1; i < n; i++)
        if (x[i] < m) {
            m = x[i];
            k = i;
        }
    *idx = k;
    return m;
}

/* sum of the positive values, count of the negative ones */
__attribute__((noinline)) static int32_t possum(const int32_t *x, int16_t n, int16_t *neg)
{
    int32_t s = 0;
    int16_t c = 0;
    for (int16_t i = 0; i < n; i++) {
        if (x[i] > 0)
            s += x[i];
        else if (x[i] < 0)
            c++;
    }
    *neg = c;
    return s;
}

/* clip in place, counting the clipped values */
__attribute__((noinline)) static int16_t clip16(int16_t *x, int16_t n, int16_t lo, int16_t hi)
{
    int16_t c = 0;
    for (int16_t i = 0; i < n; i++) {
        int16_t v = x[i];
        if (v > hi) {
            x[i] = hi;
            c++;
        } else if (v < lo) {
            x[i] = lo;
            c += 2;
        }
    }
    return c;
}

/* if / else with work on both sides */
__attribute__((noinline)) static float branchy(const float *x, int16_t n)
{
    float a = 0.0f, b = 1.0f;
    for (int16_t i = 0; i < n; i++) {
        if (x[i] >= 0.0f)
            a = a + x[i] * 0.5f;
        else
            b = b * 0.75f - x[i];
    }
    return a + b;
}

/* rows of a matrix: the inner loop (with a branch) is the DO loop */
__attribute__((noinline)) static int32_t rows(const int16_t *x, int16_t r, int16_t c)
{
    int32_t t = 0;
    for (int16_t i = 0; i < r; i++) {
        int16_t best = -32768;
        for (int16_t j = 0; j < c; j++)
            if (x[i * c + j] > best)
                best = x[i * c + j];
        t = t * 3 + best;
    }
    return t;
}

static void fill(void)
{
    for (int16_t i = 0; i < 64; i++) {
        xs[i] = (int16_t)(((int32_t)i * 7919) % 601 - 300);
        xl[i] = (int32_t)xs[i] * 1001 - 77;
        xf[i] = (float)xs[i] * 0.125f;
    }
}

void run_tests(void)
{
    for (unsigned t = 0; t < N_ELEMS(vn); t++) {
        int16_t n = vn[t], k = -1;
        fill();
        if (n >= 1) {
            R16(argmax16(xs, n, &k));
            R16(k);
            union { float f; uint32_t u; } u = {argminf(xf, n, &k)};
            R32(u.u);
            R16(k);
        }
        R32(possum(xl, n, &k));
        R16(k);
        R16(clip16(xs, n, -150, 200));
        int32_t h = 0;
        for (int16_t i = 0; i < 64; i++)
            h = h * 31 + xs[i];
        R32(h);
        union { float f; uint32_t u; } v = {branchy(xf, n)};
        R32(v.u);
        fill();
        if (n <= 16)
            R32(rows(xs, n, 4));
        R32(rows(xs, 4, n < 16 ? n : 16));
    }
}
