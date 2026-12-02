/* Loops whose word and long accesses get word-address induction variables
 * in address registers (DSCWordAddr, DSCAGUOpt): forward and backward
 * steps, neighbouring offsets, longs, struct strides, stores, pointer
 * arguments, nested loops, more streams than address registers. */
#include "harness.h"

#define N 40
static int16_t a[N + 2], b[N + 2], c[N + 2];
static int32_t la[N], lb[N];
struct pt { int16_t x, y; int32_t w; };
static struct pt pts[N];
static int16_t m[6][7];

__attribute__((noinline)) static int32_t dot(const int16_t *p, const int16_t *q, int n)
{
    int32_t s = 0;
    for (int i = 0; i < n; i++)
        s += (int32_t)p[i] * q[i];
    return s;
}

__attribute__((noinline)) static void smooth(int16_t *out, const int16_t *in, int n)
{
    for (int i = 1; i < n - 1; i++)
        out[i] = (int16_t)(((int32_t)in[i - 1] + 2L * in[i] + in[i + 1]) >> 2);
}

__attribute__((noinline)) static void reverse_copy(int16_t *out, const int16_t *in, int n)
{
    for (int i = n - 1, j = 0; i >= 0; i--, j++)
        out[j] = in[i];
}

__attribute__((noinline)) static int32_t sum_long(const int32_t *p, int n, int stride)
{
    int32_t s = 0;
    for (int i = 0; i < n; i += stride)
        s += p[i] ^ (s << 1);
    return s;
}

__attribute__((noinline)) static void scale_long(int32_t *out, const int32_t *in, int n)
{
    for (int i = 0; i < n; i++)
        out[i] = in[i] * 3 - (in[i] >> 2);
}

__attribute__((noinline)) static int32_t walk_pts(struct pt *p, int n)
{
    int32_t s = 0;
    for (int i = 0; i < n; i++) {
        p[i].w += p[i].x * p[i].y;
        s += p[i].w;
    }
    return s;
}

__attribute__((noinline)) static int32_t column_sums(void)
{
    int32_t s = 0;
    for (int j = 0; j < 7; j++) {
        int16_t t = 0;
        for (int i = 0; i < 6; i++)
            t += m[i][j];
        s = s * 3 + t;
    }
    return s;
}

/* Five streams: more than the three the pass takes on. */
__attribute__((noinline)) static void five(int16_t *o, const int16_t *p, const int16_t *q,
                                           const int16_t *r, const int32_t *l, int n)
{
    for (int i = 0; i < n; i++)
        o[i] = (int16_t)(p[i] + q[i] - r[i] + (int16_t)l[i]);
}

__attribute__((noinline)) static int16_t ptr_walk(const int16_t *p, const int16_t *end)
{
    int16_t mx = -32768;
    while (p < end) {
        if (*p > mx) mx = *p;
        p += 2;
    }
    return mx;
}

static uint32_t hsum(const int16_t *p, int n)
{
    uint32_t h = 0;
    for (int i = 0; i < n; i++) h = h * 31 + (uint16_t)p[i];
    return h;
}

void run_tests(void)
{
    for (int i = 0; i < N + 2; i++) {
        a[i] = (int16_t)(s16v[i & 15] ^ (i * 77));
        b[i] = (int16_t)(u16v[(i * 3) & 15] + i);
    }
    for (int i = 0; i < N; i++) {
        la[i] = s32v[i & 15] ^ (int32_t)i * 1000;
        pts[i].x = (int16_t)(i - 20); pts[i].y = s16v[i & 15] >> 4; pts[i].w = i;
    }
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 7; j++) m[i][j] = (int16_t)(i * 10 - j * j + s16v[(i + j) & 15]);

    R32(dot(a, b, N));
    R32(dot(a + 1, b + 3, N - 5));
    R32(dot(a, a, 0));
    smooth(c, a, N);
    R32(hsum(c + 1, N - 2));
    reverse_copy(c, b, N);
    R32(hsum(c, N));
    R32(sum_long(la, N, 1));
    R32(sum_long(la, N, 3));
    scale_long(lb, la, N);
    R32(sum_long(lb, N, 1));
    R32(walk_pts(pts, N));
    R32(walk_pts(pts + 5, N - 10));
    R32(column_sums());
    five(c, a, b, a + 2, la, N);
    R32(hsum(c, N));
    RS16(ptr_walk(a, a + N));
    RS16(ptr_walk(b + 1, b + N));
}
