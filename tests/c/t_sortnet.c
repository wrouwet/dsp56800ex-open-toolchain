/* Sorting networks (8 inputs, int16 and uint8), branchless min/max,
 * insertion sort on int8, median of 5. */
#include "harness.h"

#define CSWAP(a, b) do { int16_t lo_ = a < b ? a : b, hi_ = a < b ? b : a; a = lo_; b = hi_; } while (0)

static void net8(int16_t *v)
{
    static const uint8_t pairs[][2] = {
        {0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3}, {4, 6}, {5, 7}, {1, 2}, {5, 6},
        {0, 4}, {3, 7}, {1, 5}, {2, 6}, {1, 4}, {3, 6}, {2, 4}, {3, 5}, {3, 4}};
    for (unsigned i = 0; i < sizeof pairs / sizeof pairs[0]; i++)
        CSWAP(v[pairs[i][0]], v[pairs[i][1]]);
}

static int16_t bmin(int16_t a, int16_t b)
{
    int16_t m = (int16_t)-(a < b);
    return (int16_t)((a & m) | (b & ~m));
}

static uint8_t umax8(uint8_t a, uint8_t b)
{
    uint8_t m = (uint8_t)-(a > b);
    return (uint8_t)((a & m) | (b & (uint8_t)~m));
}

static void isort8(int8_t *v, int n)
{
    for (int i = 1; i < n; i++) {
        int8_t x = v[i];
        int j = i - 1;
        while (j >= 0 && v[j] > x) {
            v[j + 1] = v[j];
            j--;
        }
        v[j + 1] = x;
    }
}

static int16_t median5(int16_t a, int16_t b, int16_t c, int16_t d, int16_t e)
{
    int16_t v[8] = {a, b, c, d, e, 32767, 32767, 32767};
    net8(v);
    return v[2];
}

void run_tests(void)
{
    int16_t v[8];
    for (int r = 0; r < 4; r++) {
        for (int i = 0; i < 8; i++)
            v[i] = s16v[(i * 5 + r * 3) & 15];
        net8(v);
        for (int i = 0; i < 8; i++)
            RS16(v[i]);
    }
    for (unsigned i = 0; i < N_ELEMS(s16v); i += 2)
        RS16(bmin(s16v[i], s16v[(i + 3) & 15]));
    for (unsigned i = 0; i < N_ELEMS(u8v); i++)
        R8(umax8(u8v[i], u8v[(i + 5) % N_ELEMS(u8v)]));
    int8_t w[12];
    for (int i = 0; i < 12; i++)
        w[i] = (int8_t)(s16v[i] >> 4);
    isort8(w, 12);
    for (int i = 0; i < 12; i++)
        RS8(w[i]);
    RS16(median5(5, -3, 99, 0, 7));
    RS16(median5(s16v[1], s16v[4], s16v[9], s16v[12], s16v[15]));
}
