/* Dynamic stack allocation: variable-length arrays and __builtin_alloca,
 * in loops and nested calls; the frame must be restored correctly. */
#include "harness.h"

static int32_t vla_sum(int n, int16_t seed)
{
    int16_t a[n];                               /* VLA */
    for (int i = 0; i < n; i++)
        a[i] = (int16_t)(seed + i * 3);
    int32_t s = 0;
    for (int i = n - 1; i >= 0; i--)
        s += a[i] * (i & 1 ? -1 : 1);
    return s;
}

static int32_t vla2d(int rows, int cols)
{
    int32_t m[rows][cols];
    for (int r = 0; r < rows; r++)
        for (int c = 0; c < cols; c++)
            m[r][c] = (int32_t)r * 1000 + c;
    int32_t t = 0;
    for (int r = 0; r < rows; r++)
        t += m[r][(r * 3) % cols];
    return t + (int32_t)sizeof m;
}

static uint16_t with_alloca(unsigned n)
{
    uint8_t *p = __builtin_alloca(n);
    for (unsigned i = 0; i < n; i++)
        p[i] = (uint8_t)(i * 7 + n);
    uint16_t h = 0;
    for (unsigned i = 0; i < n; i++)
        h = (uint16_t)(h * 31 + p[i]);
    return h;
}

static int32_t nested(int depth, int n)
{
    int16_t buf[n + 1];
    for (int i = 0; i <= n; i++)
        buf[i] = (int16_t)(depth * 100 + i);
    int32_t r = buf[n] - buf[0];
    if (depth > 0)
        r += nested(depth - 1, (n * 3 + 1) % 17);
    return r + buf[n / 2];
}

void run_tests(void)
{
    volatile int16_t keep = 1234;               /* a local below the VLAs */
    for (int n = 1; n < 40; n += 6)
        R32(vla_sum(n, (int16_t)(n * 11)));
    R32(vla2d(3, 4));
    R32(vla2d(7, 5));
    for (unsigned n = 1; n < 100; n += 23)
        R16(with_alloca(n));
    R32(nested(5, 9));
    for (int k = 0; k < 20; k++) {              /* VLA in a loop: frees each time */
        int16_t t[k + 1];
        t[k] = (int16_t)k;
        if (k == 19)
            RS16(t[k]);
    }
    RS16(keep);
}
