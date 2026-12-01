/* Q31 fixed point with 64-bit intermediates; CORDIC sine/cosine. */
#include "harness.h"

typedef int32_t q31;

static q31 q31_mul(q31 a, q31 b) { return (q31)(((int64_t)a * b) >> 31); }

static q31 q31_mac(q31 acc, q31 a, q31 b)
{
    int64_t r = (int64_t)acc + (((int64_t)a * b) >> 31);
    return r > 0x7fffffff ? 0x7fffffff : r < -0x7fffffff - 1 ? -0x7fffffff - 1 : (q31)r;
}

/* CORDIC in Q29 (angles in Q29 radians). */
static const int32_t atan_tab[16] = {
    421657428, 248918914, 131521918, 66762579, 33510843, 16771757, 8387925, 4194218,
    2097141, 1048574, 524287, 262143, 131071, 65535, 32767, 16383};

static void cordic(int32_t angle, int32_t *c, int32_t *s)
{
    int32_t x = 326016435, y = 0;   /* 0.607252935 in Q29 */
    for (int i = 0; i < 16; i++) {
        int32_t dx = x >> i, dy = y >> i;
        if (angle >= 0) {
            x -= dy;
            y += dx;
            angle -= atan_tab[i];
        } else {
            x += dy;
            y -= dx;
            angle += atan_tab[i];
        }
    }
    *c = x;
    *s = y;
}

void run_tests(void)
{
    static const q31 v[] = {0x40000000, -0x40000000, 0x7fffffff, -0x7fffffff - 1,
                            0x12345678, -0x0abcdef0, 1, 0};
    for (unsigned i = 0; i < 8; i++)
        for (unsigned j = 0; j < 8; j += 3)
            R32(q31_mul(v[i], v[j]));
    q31 acc = 0;
    for (unsigned i = 0; i < 8; i++) {
        acc = q31_mac(acc, v[i], v[(i + 2) & 7]);
        R32(acc);
    }
    static const int32_t angles[] = {0, 281104523, 562209046, -421657428, 843313569};
    for (unsigned i = 0; i < 5; i++) {
        int32_t c, s;
        cordic(angles[i], &c, &s);
        R32(c);
        R32(s);
    }
}
