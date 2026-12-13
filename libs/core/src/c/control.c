/* dsp_pi, dsp_pr, dsp_iir1, dsp_pid, dsp_fal, dsp_adrc, dsp_rc, dsp_pi2,
 * dsp_pibc (see dsp.h). */
#include "dsp_internal.h"

static int64_t clamp64(int64_t v, int64_t lo, int64_t hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

frac16 dsp_pi(dsp_pi_t *p, frac16 err)
{
    int64_t lo = (int64_t)p->lower * 65536, hi = (int64_t)p->upper * 65536;
    int64_t prop = (int64_t)(2 * (int32_t)p->kp * err) * (1 << p->sh);  /* Q31 */
    int64_t in = (int64_t)(2 * (int32_t)p->ki * err) * (1 << p->sh);
    int64_t i = clamp64((int64_t)p->integ + in, lo, hi);
    p->integ = (frac32)i;
    int64_t u = clamp64(prop + i, lo, hi);
    return (frac16)(u >> 16);
}

static int64_t pr_m(frac16 wt, int32_t x)
{
    return ((int64_t)wt * x) >> 15;             /* floor */
}

frac16 dsp_pr(dsp_pr_t *p, frac16 e)
{
    int64_t L = (int64_t)p->lim * 65536;
    p->v1 = (frac32)clamp64((int64_t)p->v1 + 2 * (int64_t)p->krt * e - pr_m(p->wt, p->v2), -L, L);
    p->v2 = (frac32)clamp64((int64_t)p->v2 + pr_m(p->wt, p->v1), -L, L);
    int64_t u = clamp64(2 * (int64_t)p->kp * e + p->v1, -L, L);
    return (frac16)(u >> 16);
}

frac16 dsp_iir1(dsp_iir1_t *f, frac16 x)
{
    int64_t s = (int64_t)f->b0 * x + (int64_t)f->b1 * f->x1 + (int64_t)f->a1 * f->y1;  /* Q29 */
    s >>= 14;
    frac16 y = s > 32767 ? 32767 : s < -32768 ? -32768 : (frac16)s;
    f->x1 = x;
    f->y1 = y;
    return y;
}

frac16 dsp_pid(dsp_pid_t *p, frac16 err)
{
    int64_t lo = (int64_t)p->lower * 65536, hi = (int64_t)p->upper * 65536;
    int64_t prop = (int64_t)(2 * (int32_t)p->kp * err) * (1 << p->sh);  /* Q31 */
    int64_t in = (int64_t)(2 * (int32_t)p->ki * err) * (1 << p->sh);
    int64_t i = clamp64((int64_t)p->integ + in, lo, hi);
    p->integ = (frac32)i;
    /* derivative: Q30 sum, then shift and saturate like a saturating move */
    int64_t ds = (int64_t)p->c * p->d1 + (int64_t)p->kd * err - (int64_t)p->kd * p->e1;
    ds >>= 15;
    frac16 d = ds > 32767 ? 32767 : ds < -32768 ? -32768 : (frac16)ds;
    p->e1 = err;
    p->d1 = d;
    int64_t u = clamp64(prop + i + (int64_t)d * 65536, lo, hi);
    return (frac16)(u >> 16);
}

/* 32768 log2((64 + i) / 128), i = 0 .. 64 */
const frac16 dsp_log2_tab[65] = {
    -32768, -32035, -31313, -30602, -29902, -29212, -28532, -27861, -27200, -26548,
    -25905, -25270, -24644, -24026, -23416, -22814, -22219, -21632, -21052, -20479,
    -19913, -19353, -18800, -18254, -17713, -17179, -16651, -16129, -15612, -15101,
    -14595, -14095, -13600, -13110, -12625, -12145, -11670, -11200, -10734, -10273,
    -9816, -9364, -8916, -8472, -8032, -7596, -7164, -6737, -6313, -5892,
    -5476, -5063, -4654, -4248, -3846, -3447, -3051, -2659, -2270, -1884,
    -1501, -1121, -744, -371, 0,
};

/* 32768 2^(i / 64 - 1), i = 0 .. 64 (the last one 32767) */
const frac16 dsp_exp2_tab[65] = {
    16384, 16562, 16743, 16925, 17109, 17296, 17484, 17674, 17867, 18061,
    18258, 18457, 18658, 18861, 19066, 19274, 19484, 19696, 19911, 20127,
    20347, 20568, 20792, 21019, 21247, 21479, 21713, 21949, 22188, 22430,
    22674, 22921, 23170, 23423, 23678, 23936, 24196, 24460, 24726, 24995,
    25268, 25543, 25821, 26102, 26386, 26674, 26964, 27258, 27554, 27855,
    28158, 28464, 28774, 29088, 29405, 29725, 30048, 30376, 30706, 31041,
    31379, 31720, 32066, 32415, 32767,
};

/* t[i] + floor((t[i+1] - t[i]) fr / 2^b), fr 0 .. 2^b - 1 */
static frac16 lerp(const frac16 *t, int16_t i, int16_t fr, int16_t b)
{
    return (frac16)(t[i] + (dsp_mul((frac16)(t[i + 1] - t[i]), fr) >> b));
}

frac16 dsp_fal(const dsp_fal_t *c, frac16 e)
{
    frac16 a = e >= 0 ? e : e == -32768 ? 32767 : (frac16)-e;
    if (a <= c->delta) {
        int64_t s = ((int64_t)dsp_mul(c->kd, e) << c->sh) >> 15;
        return s > 32767 ? 32767 : s < -32768 ? -32768 : (frac16)s;
    }
    /* a = m 2^-n with m in [16384, 32767]: log2 a = log2(m / 32768) - n */
    int16_t n = 0, m = a;
    while (m < 16384) {
        m = (int16_t)(m << 1);
        n++;
    }
    frac16 l = lerp(dsp_log2_tab, (m >> 8) - 64, m & 255, 8);     /* <= -1 */
    /* z = alpha log2 a (Q15) <= -1, then 2^z = 2^(f - 1) 2^(zi + 1) */
    int32_t z = (dsp_mul(c->alpha, l) >> 15) - (int32_t)c->alpha * n;
    int16_t f = (int16_t)(z & 32767), s = (int16_t)(-(z >> 15) - 1);
    frac16 y = (frac16)(lerp(dsp_exp2_tab, f >> 9, f & 511, 9) >> s);
    return e < 0 ? (frac16)-y : y;
}

static int32_t sat32a(int64_t v)
{
    return v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : (int32_t)v;
}

static frac16 sat16a(int32_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

frac16 dsp_adrc(dsp_adrc_t *a, frac16 r, frac16 y)
{
    a->e = sat16a((int32_t)y - (frac16)(a->z1 >> 16));
    a->z1 = sat32a((int64_t)a->z1 + a->z2 + 2 * ((int64_t)a->cb * a->u + (int64_t)a->c2 * a->e));
    a->z2 = sat32a((int64_t)a->z2 + 2 * (int64_t)a->c3 * a->e);
    frac16 ev = sat16a((int32_t)r - (frac16)(a->z1 >> 16));
    int64_t t = (2 * (int64_t)a->kz * a->z2) >> 16;     /* kz z2 / 2^15, full z2 */
    int32_t v = sat32a(2 * (int64_t)a->kp * ev - t);
    for (int16_t k = 0; k < a->sh; k++)
        v = sat32a(2 * (int64_t)v);
    frac16 u = (frac16)(v >> 16);
    if (u < a->umin)
        u = a->umin;
    if (u > a->umax)
        u = a->umax;
    a->u = u;
    return u;
}

frac16 dsp_rc(dsp_rc_t *r, frac16 *buf, frac16 e)
{
    int16_t n = r->len, k = r->k;
    int16_t i1 = k + 1 == n ? 0 : k + 1, i2 = i1 + 1 == n ? 0 : i1 + 1;
    int32_t f = ((int32_t)buf[k] + 2 * (int32_t)buf[i1] + buf[i2]) >> 2;
    int64_t a = 2 * (int64_t)r->qg * f + 2 * (int64_t)r->kr * e;
    a = a > INT32_MAX ? INT32_MAX : a < INT32_MIN ? INT32_MIN : a;
    int16_t io = k + r->m;
    if (io >= n)
        io -= n;
    io = io + 1 == n ? 0 : io + 1;
    r->u = buf[io];
    buf[k] = (frac16)(a >> 16);
    r->k = i1;
    return r->u;
}

frac16 dsp_pi2(dsp_pi2_t *p, frac16 r, frac16 y)
{
    int32_t e = (int32_t)r - y, ep = (int32_t)((2 * (int64_t)p->b * r) >> 16);
    e = e > 32767 ? 32767 : e < -32768 ? -32768 : e;
    ep = (ep > 32767 ? 32767 : ep) - y;         /* -1 * -1 saturates */
    ep = ep > 32767 ? 32767 : ep < -32768 ? -32768 : ep;
    int64_t lo = (int64_t)p->lower * 65536, hi = (int64_t)p->upper * 65536;
    int64_t i = clamp64((int64_t)p->integ + 2 * (int64_t)p->ki * e * (1 << p->sh), lo, hi);
    p->integ = (frac32)i;
    int64_t u = clamp64(2 * (int64_t)p->kp * ep * (1 << p->sh) + i, lo, hi);
    return (frac16)(u >> 16);
}

frac16 dsp_pibc(dsp_pibc_t *p, frac16 e)
{
    int64_t v = 2 * (int64_t)p->kp * e * (1 << p->sh) + p->integ;
    int64_t hi = (int64_t)p->upper * 65536, lo = (int64_t)p->lower * 65536, x;
    frac16 u;
    if (hi - v < 0) {
        u = p->upper;
        x = hi - v;
    } else if (lo - v > 0) {
        u = p->lower;
        x = lo - v;
    } else {
        u = (frac16)(v >> 16);
        x = 0;
    }
    x = x > 2147483647 ? 2147483647 : x < -2147483647 - 1 ? -2147483647 - 1 : x;
    int64_t n = (int64_t)p->integ + 2 * (int64_t)p->kb * (frac16)(x >> 16) + 2 * (int64_t)p->ki * e * (1 << p->sh);
    p->integ = (frac32)(n > 2147483647 ? 2147483647 : n < -2147483647 - 1 ? -2147483647 - 1 : n);
    return u;
}
