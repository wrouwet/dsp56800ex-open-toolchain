/* Down-counting loops that end above zero (DSCHWLoops: the counter tested
 * unsigned >= K after each decrement, from a start n + c): a delay-line
 * shift `for (j = m - 1; j > 0; j--) z[j] = z[j - 1]`, its float and long
 * versions, bounds 1 and 2 (j > 1, j >= 2), and counts where the body runs
 * zero times or once (the hardware loop's count is clamped to at least 1;
 * the guard must keep the zero-trip cases out). */
#include "harness.h"

static int16_t zs[40];
static int32_t zl[40];
static float zf[40];
static volatile int16_t vm[] = {0, 1, 2, 3, 4, 17, 40, -5};

__attribute__((noinline)) static void shift16(int16_t *z, int16_t m)
{
    for (int16_t j = m - 1; j > 0; j--)
        z[j] = z[j - 1];
}

__attribute__((noinline)) static void shift32(int32_t *z, int16_t m)
{
    for (int16_t j = m - 1; j > 0; j--)
        z[j] = z[j - 1];
}

__attribute__((noinline)) static void shiftf(float *z, int16_t m)
{
    for (int16_t j = m - 1; j > 0; j--)
        z[j] = z[j - 1];
}

__attribute__((noinline)) static int32_t down_gt1(const int16_t *p, int16_t m)
{
    int32_t s = 0;
    for (int16_t j = m; j > 1; j--)
        s = s * 5 + p[j];
    return s;
}

__attribute__((noinline)) static int32_t down_ge2(const int16_t *p, int16_t m)
{
    int32_t s = 0;
    for (int16_t j = m; j >= 2; j--)
        s = s * 7 - p[j - 2];
    return s;
}

__attribute__((noinline)) static int32_t down_unsigned(const int16_t *p, uint16_t m)
{
    int32_t s = 0;
    for (uint16_t j = m; j > 3; j--)
        s += p[j - 4] * (int32_t)j;
    return s;
}

static void fill(void)
{
    for (int16_t i = 0; i < 40; i++) {
        zs[i] = (int16_t)(i * 37 - 500);
        zl[i] = (int32_t)i * 100003 - 7;
        zf[i] = (float)i * 0.25f - 3.0f;
    }
}

void run_tests(void)
{
    for (unsigned k = 0; k < N_ELEMS(vm); k++) {
        int16_t m = vm[k];
        fill();
        shift16(zs, m);
        shift32(zl, m);
        shiftf(zf, m);
        int32_t h = 0;
        for (int16_t i = 0; i < 40; i++) {
            union { float f; uint32_t u; } u = {zf[i]};
            h = h * 31 + zs[i] + (zl[i] ^ (int32_t)u.u);
        }
        R32(h);
        fill();
        if (m < 39) {
            R32(down_gt1(zs, m));
            R32(down_ge2(zs, m));
        }
        if (m >= 0 && m < 40)
            R32(down_unsigned(zs, (uint16_t)m));
    }
}
