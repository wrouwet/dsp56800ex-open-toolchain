/* Field-oriented motor control in Q15, the MC56F83xxx's main job: sine and
 * cosine from an interpolated quarter-wave table, Clarke and Park
 * transforms and their inverses, PI current controllers with output
 * saturation and anti-windup, space-vector PWM (sector and duty cycles),
 * and a first-order motor model closing the loop for 64 steps. */
#include "harness.h"

typedef int16_t q15;

static q15 sat(int32_t v) { return v > 32767 ? 32767 : v < -32768 ? -32768 : (q15)v; }
static q15 qmul(q15 a, q15 b) { return sat(((int32_t)a * b + 0x4000) >> 15); }

/* sin(2*pi*k/64) for k = 0..16, Q15. */
static const q15 qsin[17] = {0, 3212, 6393, 9512, 12539, 15446, 18204, 20787, 23170,
                             25329, 27245, 28898, 30273, 31356, 32137, 32609, 32767};

/* Angle: 0..65535 is one turn. Table of 64 steps per turn, linear between. */
static q15 sin_q15(uint16_t ang)
{
    uint16_t idx = ang >> 10, frac = ang & 1023;   /* 64 steps, 10-bit fraction */
    uint16_t quad = idx >> 4, i = idx & 15;
    q15 a, b;
    if (quad & 1) {
        a = qsin[16 - i];
        b = qsin[15 - i];
    } else {
        a = qsin[i];
        b = qsin[i + 1];
    }
    q15 v = (q15)(a + (((int32_t)(b - a) * frac) >> 10));
    return quad >= 2 ? (q15)-v : v;
}

static q15 cos_q15(uint16_t ang) { return sin_q15((uint16_t)(ang + 16384u)); }

struct ab { q15 alpha, beta; };
struct dq { q15 d, q; };

/* Clarke: ia, ib (ic = -ia - ib) -> alpha, beta. 1/sqrt(3) = 18919 in Q15. */
static struct ab clarke(q15 ia, q15 ib)
{
    struct ab r = {ia, sat(((int32_t)ia * 18919 + (int32_t)ib * 37837 + 0x4000) >> 15)};
    return r;
}

static struct dq park(struct ab x, q15 s, q15 c)
{
    struct dq r = {sat(((int32_t)x.alpha * c + (int32_t)x.beta * s + 0x4000) >> 15),
                   sat(((int32_t)x.beta * c - (int32_t)x.alpha * s + 0x4000) >> 15)};
    return r;
}

static struct ab ipark(struct dq x, q15 s, q15 c)
{
    struct ab r = {sat(((int32_t)x.d * c - (int32_t)x.q * s + 0x4000) >> 15),
                   sat(((int32_t)x.d * s + (int32_t)x.q * c + 0x4000) >> 15)};
    return r;
}

struct pi { q15 kp, ki, lo, hi; int32_t integ; };

/* Output = kp * e + integral; the integral stops growing while saturated. */
static q15 pi_step(struct pi *c, q15 err)
{
    int32_t p = ((int32_t)c->kp * err) >> 15;
    int32_t i = c->integ + (((int32_t)c->ki * err) >> 15);
    int32_t out = p + i;
    if (out > c->hi) {
        out = c->hi;
        if (err < 0) c->integ = i;           /* only unwind */
    } else if (out < c->lo) {
        out = c->lo;
        if (err > 0) c->integ = i;
    } else {
        c->integ = i;
    }
    return (q15)out;
}

/* Space-vector PWM: sector 1..6 and three duty cycles 0..32767. */
static uint16_t svpwm(struct ab v, q15 duty[3])
{
    int32_t x = v.beta;
    int32_t y = ((int32_t)v.beta * 16384 + (int32_t)v.alpha * 28378) >> 15;   /* sqrt3/2 */
    int32_t z = ((int32_t)v.beta * 16384 - (int32_t)v.alpha * 28378) >> 15;
    uint16_t sector = (uint16_t)((y > 0) | (z > 0) << 1 | (x > 0) << 2);
    int32_t t1, t2;
    switch (sector) {
    case 1: t1 = z; t2 = y; break;
    case 2: t1 = y; t2 = -x; break;
    case 3: t1 = -z; t2 = x; break;
    case 4: t1 = -x; t2 = z; break;
    case 5: t1 = x; t2 = -y; break;
    default: t1 = -y; t2 = -z; break;
    }
    if (t1 + t2 > 32767) {                    /* over-modulation: scale down */
        int32_t sum = t1 + t2;
        t1 = t1 * 32767 / sum;
        t2 = 32767 - t1;
    }
    int32_t ta = (32767 - t1 - t2) / 2, tb = ta + t1, tc = tb + t2;
    duty[0] = (q15)ta;
    duty[1] = (q15)tb;
    duty[2] = (q15)tc;
    return sector;
}

void run_tests(void)
{
    for (uint32_t a = 0; a < 65536; a += 4099) {
        RS16(sin_q15((uint16_t)a));
        RS16(cos_q15((uint16_t)a));
    }

    /* Transforms round trip at several angles and currents. */
    for (unsigned i = 0; i < N_ELEMS(s16v); i += 3) {
        uint16_t ang = (uint16_t)(i * 5003u);
        q15 s = sin_q15(ang), c = cos_q15(ang);
        q15 ia = (q15)(s16v[i] >> 2), ib = (q15)(s16v[(i + 5) & 15] >> 2);
        struct ab x = clarke(ia, ib);
        struct dq d = park(x, s, c);
        struct ab y = ipark(d, s, c);
        RS16(x.alpha); RS16(x.beta); RS16(d.d); RS16(d.q); RS16(y.alpha); RS16(y.beta);
    }

    /* Closed loop: id -> 0, iq -> target; the motor is a first-order lag. */
    struct pi pid = {12000, 900, -20000, 20000, 0}, piq = {12000, 900, -20000, 20000, 0};
    q15 id = 0, iq = 0, iq_ref = 8000;
    uint16_t ang = 0;
    uint32_t hist = 0;
    for (int16_t k = 0; k < 64; k++) {
        q15 s = sin_q15(ang), c = cos_q15(ang);
        struct dq v = {pi_step(&pid, (q15)(0 - id)), pi_step(&piq, sat((int32_t)iq_ref - iq))};
        struct ab vab = ipark(v, s, c);
        q15 duty[3];
        uint16_t sector = svpwm(vab, duty);
        /* Motor: currents follow voltage with time constant 1/8 per step. */
        id = (q15)(id + (((int32_t)v.d - id) >> 3));    /* int is 16-bit */
        iq = (q15)(iq + (((int32_t)v.q - iq) >> 3));
        ang = (uint16_t)(ang + 1000u + (uint16_t)(iq >> 4));
        hist = hist * 7u + sector + (uint32_t)duty[0] + (uint32_t)duty[2] * 3u;
        if ((k & 7) == 7) {
            RS16(id); RS16(iq); R16(sector); RS16(duty[1]);
            R32((uint32_t)piq.integ);
        }
        if (k == 40)
            iq_ref = -6000;                    /* step the reference */
    }
    R32(hist);
    R16(ang);
    RS16(qmul(-32768, -32768));               /* saturates */
}
