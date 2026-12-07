/* Single-phase PLL based on a second order generalized integrator (SOGI),
 * after Ciobotaru, Teodorescu, Blaabjerg, "A New Single-Phase PLL Structure
 * Based on Second Order Generalized Integrator", PESC 2006, in fixed point:
 *
 *   SOGI:  v' = int(k*w*(v - v') - w*qv'),  qv' = int(w*v')
 *          (third-order Adams-Bashforth integrators, as in the paper's
 *          Fig. 9: no algebraic loop and close to -90 degrees of phase)
 *   Park:  vd = v' sin(th) - qv' cos(th),  vq = v' cos(th) + qv' sin(th)
 *   PI:    w = w_ff + Kp*vq + Ki*sum(vq),  th += w*Ts
 *
 * Ts = 100 us (10 kHz), 50 Hz grid, k = 0.8. Signals are Q31 with the grid
 * voltage at 0.5; the angle is a 32-bit phase (2^32 = one turn) and the
 * frequency state its increment per sample, so w*Ts = pi * increment / 2^31.
 * The test signals come from the same sine table with their own phase
 * accumulators: harmonics, a frequency step, a phase jump and a sag. */
#include "harness.h"

#define FS 10000L                               /* samples per second */
#define Q31(x) ((int32_t)((x) * 2147483648.0))
#define TURN 4294967296.0

/* Fractional product, rounded like MPY32/MAC32. */
static int32_t fmul(int32_t a, int32_t b)
{
    return (int32_t)(((int64_t)a * b + 0x40000000) >> 31);
}

static int32_t add(int32_t a, int32_t b)
{
    return (int32_t)((uint32_t)a + (uint32_t)b);
}

static int32_t sub(int32_t a, int32_t b)
{
    return (int32_t)((uint32_t)a - (uint32_t)b);
}

/* sin(i * pi / 128), i = 0..64, Q31. */
static const int32_t quarter[65] = {
    0, 52701887, 105372028, 157978697, 210490206, 262874923,
    315101294, 367137860, 418953276, 470516330, 521795963, 572761285,
    623381597, 673626408, 723465451, 772868706, 821806413, 870249095,
    918167571, 965532978, 1012316784, 1058490807, 1104027236, 1148898640,
    1193077990, 1236538675, 1279254515, 1321199780, 1362349204, 1402677999,
    1442161874, 1480777044, 1518500249, 1555308767, 1591180425, 1626093615,
    1660027308, 1692961061, 1724875039, 1755750016, 1785567395, 1814309215,
    1841958164, 1868497585, 1893911493, 1918184580, 1941302224, 1963250500,
    1984016188, 2003586778, 2021950483, 2039096240, 2055013722, 2069693341,
    2083126253, 2095304369, 2106220351, 2115867625, 2124240379, 2131333571,
    2137142926, 2141664947, 2144896909, 2146836865, 2147483647,
};

/* sin of a 32-bit phase, Q31: quarter-wave table, linear interpolation
 * (error below 1e-4). */
static int32_t sin32(uint32_t ph)
{
    uint32_t f = ph & 0x3fffffffu;
    if (ph & 0x40000000u)
        f = 0x40000000u - f;                    /* mirror: 2nd and 4th quarter */
    uint16_t i = (uint16_t)(f >> 24);
    int32_t s = quarter[i];
    if (i < 64) {
        int32_t w = (int32_t)((f >> 8) & 0xffff);
        s += (int32_t)(((int64_t)(quarter[i + 1] - s) * w) >> 16);
    }
    return ph & 0x80000000u ? -s : s;
}

static int32_t cos32(uint32_t ph)
{
    return sin32(ph + 0x40000000u);
}

/* Integer square root of a 64-bit value: sqrt of a Q62 square is Q31. */
static uint32_t isqrt64(uint64_t x)
{
    uint64_t r = 0, bit = (uint64_t)1 << 62;
    while (bit > x)
        bit >>= 2;
    while (bit) {
        if (x >= r + bit) {
            x -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    return (uint32_t)r;
}

/* PI gains for zeta = 1, wn = 2*pi*15 rad/s with vq = A*sin(phase error),
 * A = 0.5: per-sample phase increment (2^32 per turn) per unit of vq. */
#define WN (2 * 3.14159265358979 * 15)
#define KP Q31(2 * WN / FS / 3.14159265358979 / 0.5)
#define KI Q31(WN * WN / FS / FS / 3.14159265358979 / 0.5)
#define INC(hz) ((int32_t)((hz) * TURN / FS))
#define C23 Q31(23.0 / 24)                      /* AB3 weights / 2 (times 2 */
#define C16 Q31(16.0 / 24)                      /* after the sum: 23/12 > 1) */
#define C5 Q31(5.0 / 24)
#define K Q31(0.8)
#define PI_Q29 ((int32_t)(3.14159265358979 * 536870912.0))

typedef struct {
    int32_t vp, qvp;                            /* v', qv' */
    int32_t ua[3], ub[3];                       /* integrator inputs, newest first */
    uint32_t th;                                /* estimated phase */
    int32_t inc;                                /* phase increment per sample */
    int32_t integ;                              /* PI integral (increment units) */
    int32_t inc_lp;                             /* low-pass filtered increment */
} pll_t;

static void pll_init(pll_t *p)
{
    p->vp = p->qvp = 0;
    for (int16_t i = 0; i < 3; i++)
        p->ua[i] = p->ub[i] = 0;
    p->th = 0;
    p->inc = p->inc_lp = INC(50);
    p->integ = 0;
}

static int32_t ab3(const int32_t *u)
{
    int32_t s = add(sub(fmul(C23, u[0]), fmul(C16, u[1])), fmul(C5, u[2]));
    return (int32_t)((uint32_t)s << 1);
}

/* One sample. The SOGI's explicit integrators give v' and qv' for the next
 * sample, so Park and the PI use the values from the previous step: those
 * belong to this sample's phase. */
static void pll_step(pll_t *p, int32_t v)
{
    /* Park and PI. */
    int32_t s = sin32(p->th), c = cos32(p->th);
    int32_t vq = add(fmul(p->vp, c), fmul(p->qvp, s));
    p->integ = add(p->integ, fmul(vq, KI));
    int32_t inc = add(add(INC(50), fmul(vq, KP)), p->integ);
    if (inc < INC(40))
        inc = INC(40);
    if (inc > INC(70))
        inc = INC(70);
    p->inc = inc;
    p->inc_lp += (inc - p->inc_lp) >> 8;        /* 25.6 ms: 100-300 Hz ripple out */
    /* SOGI, tuned to the estimated frequency: w*Ts = pi * inc / 2^31 (Q31);
     * derivatives * Ts from the states before this step. */
    int32_t wts = (int32_t)(((int64_t)inc * PI_Q29) >> 29);
    int32_t kw = fmul(K, wts);
    p->ua[2] = p->ua[1];
    p->ua[1] = p->ua[0];
    p->ua[0] = sub(fmul(kw, sub(v, p->vp)), fmul(wts, p->qvp));
    p->ub[2] = p->ub[1];
    p->ub[1] = p->ub[0];
    p->ub[0] = fmul(wts, p->vp);
    p->vp = add(p->vp, ab3(p->ua));
    p->qvp = add(p->qvp, ab3(p->ub));
    p->th += (uint32_t)inc;
}

static int32_t pll_vd(const pll_t *p)
{
    return sub(fmul(p->vp, sin32(p->th)), fmul(p->qvp, cos32(p->th)));
}

static int32_t pll_amp(const pll_t *p)
{
    return (int32_t)isqrt64((uint64_t)((int64_t)p->vp * p->vp) +
                            (uint64_t)((int64_t)p->qvp * p->qvp));
}

#ifdef SOGI_DIAG
#include <stdio.h>
#define DIAG(...) printf(__VA_ARGS__)
#else
#define DIAG(...)
#endif

/* Grid voltage: amplitude a (Q31) at phase ph, 3rd and 5th harmonics. */
static int32_t grid(uint32_t ph, int32_t a, int32_t h3, int32_t h5)
{
    return add(add(fmul(a, sin32(ph)), fmul(h3, sin32(ph * 3))), fmul(h5, sin32(ph * 5)));
}

static void scenario(int16_t kind)
{
    pll_t p;
    pll_init(&p);
    uint32_t ph = 0x12345678u;                  /* the grid starts out of phase */
    int32_t inc = INC(50), a = Q31(0.5);
    int32_t h3 = Q31(0.025), h5 = Q31(0.015);   /* 5 % and 3 % of 0.5 */
    for (int16_t n = 0; n < 4000; n++) {
        if (n == 2000) {
            if (kind == 1)
                inc = INC(51);                  /* frequency step */
            else if (kind == 2)
                ph += 0x2aaaaaabu;              /* phase jump of 60 degrees */
            else if (kind == 3)
                a = Q31(0.25);                  /* sag to 50 % */
        }
        int32_t v = grid(ph, a, h3, h5);
        pll_step(&p, v);
        ph += (uint32_t)inc;
        if (n % 250 == 249) {
            /* The estimated phase follows v' = A sin(phase). */
            int32_t err = (int32_t)(p.th - ph);
            int32_t hz16 = (int32_t)(((int64_t)p.inc_lp * FS) >> 16);   /* Hz, Q16 */
            R32(hz16);
            R32(err);
            R32(pll_amp(&p));
            R32(pll_vd(&p));
            DIAG("kind %d n %4d: f %.4f Hz, phase err %+.3f deg, amp %.5f, vd %.5f\n",
                 kind, n + 1, hz16 / 65536.0, err * 360.0 / TURN, pll_amp(&p) / 2147483648.0,
                 pll_vd(&p) / 2147483648.0);
        }
    }
}

void run_tests(void)
{
    for (uint32_t ph = 0; ph < 0xf0000000u; ph += 0x0fedcba9u) {
        R32(sin32(ph));
        R32(cos32(ph));
    }
    for (int16_t kind = 0; kind < 4; kind++)
        scenario(kind);
}
