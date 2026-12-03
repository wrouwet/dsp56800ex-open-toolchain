/* Loops the word-address pass turns into X:(Rn+N) and register-step
 * pointers: two points of one array at a run-time distance (16- and 32-bit,
 * forward and backward), FFT-style butterflies, matrix row swaps and row
 * operations, run-time strides, and the same with calls in the loop. */
#include "harness.h"

static volatile int16_t vin[64];
static int16_t a16[64];
static int32_t a32[48];
static int32_t m[6][6];

__attribute__((noinline)) static void sink(int32_t v) { (void)v; }

/* x[k] and x[k + d]: the butterfly shape, any d. */
__attribute__((noinline)) static void butterfly16(int16_t *x, int16_t n, int16_t d)
{
    for (int16_t k = 0; k < n; k++) {
        int16_t p = x[k], q = x[k + d];
        x[k] = (int16_t)(((int32_t)p + q) >> 1);   /* int is 16-bit on the DSC */
        x[k + d] = (int16_t)(((int32_t)p - q) >> 1);
    }
}

__attribute__((noinline)) static void butterfly32(int32_t *x, int16_t n, int16_t d)
{
    for (int16_t k = 0; k < n; k++) {
        int32_t p = x[k], q = x[k + d];
        x[k] = p + q;
        x[k + d] = p - q * 3;
    }
}

/* Backward distance: y[k] -= y[k - d]. */
__attribute__((noinline)) static void diff16(int16_t *y, int16_t from, int16_t to, int16_t d)
{
    for (int16_t k = from; k < to; k++)
        y[k] = (int16_t)(y[k] - y[k - d]);
}

/* Row swap and row operation (Gaussian elimination's shapes). */
__attribute__((noinline)) static void swap_rows(int32_t (*mm)[6], int16_t r1, int16_t r2)
{
    for (int16_t k = 0; k < 6; k++) {
        int32_t t = mm[r1][k];
        mm[r1][k] = mm[r2][k];
        mm[r2][k] = t;
    }
}

__attribute__((noinline)) static void row_op(int32_t (*mm)[6], int16_t dst, int16_t src,
                                             int32_t f, int16_t from)
{
    for (int16_t k = from; k < 6; k++)
        mm[dst][k] -= f * mm[src][k];
}

/* Run-time stride, and a stride with a second stream at a distance. */
__attribute__((noinline)) static int32_t strided_sum(const int16_t *x, int16_t n, int16_t stride)
{
    int32_t s = 0;
    for (int16_t i = 0; i < n; i++)
        s += (int32_t)x[i * stride] * (i + 1);
    return s;
}

__attribute__((noinline)) static void strided_pair(int16_t *x, int16_t n, int16_t stride,
                                                   int16_t d)
{
    for (int16_t i = 0; i < n; i++) {
        int16_t j = i * stride;
        int16_t t = x[j];
        x[j] = (int16_t)(t + x[j + d]);
        x[j + d] = (int16_t)(t ^ 0x5a5a);
    }
}

/* A distance with a call in the loop (N and the pointers live across it). */
__attribute__((noinline)) static void with_call(int32_t *x, int16_t n, int16_t d)
{
    for (int16_t k = 0; k < n; k++) {
        sink(x[k + d]);
        x[k] += x[k + d] >> 1;
    }
}

static void reset(void)
{
    for (unsigned i = 0; i < 64; i++)
        a16[i] = vin[i];
    for (unsigned i = 0; i < 48; i++)
        a32[i] = (int32_t)vin[i] * 70001 - (int32_t)i * 13;
    for (unsigned r = 0; r < 6; r++)
        for (unsigned c = 0; c < 6; c++)
            m[r][c] = (int32_t)vin[r * 6 + c] * 3 + (int32_t)r - (int32_t)c;
}

void run_tests(void)
{
    for (unsigned i = 0; i < 64; i++)
        vin[i] = (int16_t)(s16v[i & 15] ^ (int16_t)(i * 0x3a7));

    static const int16_t ds[] = {1, 2, 5, 16, 31};
    for (unsigned t = 0; t < N_ELEMS(ds); t++) {
        int16_t d = ds[t];
        reset();
        butterfly16(a16, (int16_t)(32 - d / 2), d);
        for (unsigned i = 0; i < 64; i += 3)
            RS16(a16[i]);
        butterfly32(a32, (int16_t)(24 - d / 2), d);
        for (unsigned i = 0; i < 48; i += 3)
            R32(a32[i]);
        diff16(a16, d, 64, d);
        for (unsigned i = 0; i < 64; i += 5)
            RS16(a16[i]);
    }

    reset();
    swap_rows(m, 0, 4);
    swap_rows(m, 5, 1);
    swap_rows(m, 2, 2);
    for (int16_t c = 0; c < 5; c++)
        for (int16_t r = c + 1; r < 6; r++)
            row_op(m, r, c, (m[r][c] & 7) - 3, c);
    for (unsigned r = 0; r < 6; r++)
        for (unsigned c = 0; c < 6; c++)
            R32(m[r][c]);

    for (int16_t stride = 1; stride <= 7; stride += 3) {
        reset();
        R32(strided_sum(a16, (int16_t)(64 / stride), stride));
        strided_pair(a16, (int16_t)(60 / (stride + 1)), stride, 3);
        for (unsigned i = 0; i < 64; i += 4)
            RS16(a16[i]);
    }

    reset();
    with_call(a32, 20, 7);
    with_call(a32 + 30, 10, -9);
    for (unsigned i = 0; i < 48; i += 2)
        R32(a32[i]);
}
