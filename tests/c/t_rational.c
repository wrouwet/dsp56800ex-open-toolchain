/* Rational numbers in 32 bits: normalize with gcd, add/sub/mul/div,
 * compare by cross-multiplying in 64 bits, continued fraction of a ratio. */
#include "harness.h"

struct q { int32_t n, d; };

static int32_t gcd32(int32_t a, int32_t b)
{
    if (a < 0) a = -a;
    if (b < 0) b = -b;
    while (b) {
        int32_t t = a % b;
        a = b;
        b = t;
    }
    return a;
}

static struct q norm(int32_t n, int32_t d)
{
    if (d < 0) {
        n = -n;
        d = -d;
    }
    int32_t g = gcd32(n, d);
    if (g > 1) {
        n /= g;
        d /= g;
    }
    return (struct q){n, d};
}

static struct q qadd(struct q a, struct q b)
{
    int32_t g = gcd32(a.d, b.d);
    return norm(a.n * (b.d / g) + b.n * (a.d / g), a.d / g * b.d);
}

static struct q qmul(struct q a, struct q b)
{
    int32_t g1 = gcd32(a.n, b.d), g2 = gcd32(b.n, a.d);
    if (!g1) g1 = 1;
    if (!g2) g2 = 1;
    return norm((a.n / g1) * (b.n / g2), (a.d / g2) * (b.d / g1));
}

static struct q qdiv(struct q a, struct q b) { return qmul(a, (struct q){b.d, b.n}); }

static int qcmp(struct q a, struct q b)
{
    int64_t l = (int64_t)a.n * b.d, r = (int64_t)b.n * a.d;
    return (l > r) - (l < r);
}

void run_tests(void)
{
    struct q h = {0, 1};
    for (int k = 1; k <= 12; k++) {
        h = qadd(h, (struct q){1, k});              /* harmonic numbers */
        R32(h.n);
        R32(h.d);
    }
    struct q a = norm(-84, 126), b = norm(35, -10), c = qmul(a, b), d = qdiv(a, b);
    R32(a.n); R32(a.d); R32(b.n); R32(b.d);
    R32(c.n); R32(c.d); R32(d.n); R32(d.d);
    RS16(qcmp(a, b));
    RS16(qcmp(b, a));
    RS16(qcmp(c, (struct q){c.n * 3, c.d * 3}));
    /* continued fraction of 355/113 and of 103993/33102 */
    static const int32_t ratios[][2] = {{355, 113}, {103993, 33102}, {-17, 5}};
    for (int i = 0; i < 3; i++) {
        int32_t n = ratios[i][0], dd = ratios[i][1];
        for (int t = 0; t < 6 && dd; t++) {
            int32_t f = n / dd - ((n % dd) < 0);
            RS16((int16_t)f);
            int32_t r = n - f * dd;
            n = dd;
            dd = r;
        }
    }
}
