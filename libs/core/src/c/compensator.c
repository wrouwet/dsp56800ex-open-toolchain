/* dsp_df22, dsp_df23, dsp_notch, dsp_goertzel, dsp_goertzel_get, dsp_sinc,
 * dsp_fir, dsp_anf, dsp_median (see dsp.h). */
#include "dsp_internal.h"

static frac16 finish(int64_t s, frac16 upper, frac16 lower)
{
    s >>= 14;                                   /* Q29 -> Q15 */
    frac16 y = s > 32767 ? 32767 : s < -32768 ? -32768 : (frac16)s;
    return y > upper ? upper : y < lower ? lower : y;
}

frac16 dsp_df22(dsp_df22_t *f, frac16 x)
{
    int64_t s = (int64_t)f->b0 * x + (int64_t)f->b1 * f->x1 + (int64_t)f->b2 * f->x2 +
                (int64_t)f->a1 * f->y1 + (int64_t)f->a2 * f->y2;
    frac16 y = finish(s, f->upper, f->lower);
    f->x2 = f->x1;
    f->x1 = x;
    f->y2 = f->y1;
    f->y1 = y;
    return y;
}

frac16 dsp_df23(dsp_df23_t *f, frac16 x)
{
    int64_t s = (int64_t)f->b0 * x + (int64_t)f->b1 * f->x1 + (int64_t)f->b2 * f->x2 +
                (int64_t)f->b3 * f->x3 + (int64_t)f->a1 * f->y1 + (int64_t)f->a2 * f->y2 +
                (int64_t)f->a3 * f->y3;
    frac16 y = finish(s, f->upper, f->lower);
    f->x3 = f->x2;
    f->x2 = f->x1;
    f->x1 = x;
    f->y3 = f->y2;
    f->y2 = f->y1;
    f->y1 = y;
    return y;
}

void dsp_notch(frac16 w0, frac16 r, dsp_df22_t *f)
{
    dsp_sincos_t sc;
    dsp_sincos(w0, &sc);
    f->b0 = 16384;
    f->b1 = sc.cos == -32768 ? 32767 : (frac16)-sc.cos;     /* -2 cos in Q14 */
    f->b2 = 16384;
    f->a1 = (frac16)(dsp_mul(r, sc.cos) >> 15);              /* 2 r cos in Q14 */
    f->a2 = (frac16)-(dsp_mul(r, r) >> 16);                  /* -r^2 in Q14 */
}

static int64_t gz_m(frac32 c, int32_t s)
{
    return ((int64_t)c * s) >> 31;                     /* floor */
}

void dsp_goertzel(dsp_goertzel_t *g, frac16 x)
{
    int64_t s0 = (((int32_t)x * 65536) >> g->sh) + 2 * gz_m(g->c, g->s1) - g->s2;
    g->s2 = g->s1;
    g->s1 = s0 > INT32_MAX ? INT32_MAX : s0 < INT32_MIN ? INT32_MIN : (frac32)s0;
}

void dsp_goertzel_get(const dsp_goertzel_t *g, dsp_2ph_t *out)
{
    int64_t re = ((int64_t)g->s1 - gz_m(g->c, g->s2)) >> 16;
    out->alpha = re > 32767 ? 32767 : re < -32768 ? -32768 : (frac16)re;
    out->beta = (frac16)(gz_m(g->sn, g->s2) >> 16);    /* c, sn < 1: fits */
}

frac16 dsp_sinc(dsp_sinc_t *f, uint16_t bits)
{
    uint32_t i1 = f->i1, i2 = f->i2, i3 = f->i3;
    for (int16_t k = 0; k < 16; k++) {
        i1 += bits >> 15;
        bits = (uint16_t)(bits << 1);
        i2 += i1;
        i3 += i2;
    }
    f->i1 = i1;
    f->i2 = i2;
    f->i3 = i3;
    if (++f->cnt < f->ndec)
        return f->y;
    f->cnt = 0;
    uint32_t c1 = i3 - f->d1, c2 = c1 - f->d2, c3 = c2 - f->d3;
    f->d1 = i3;
    f->d2 = c1;
    f->d3 = c2;
    int64_t v = ((int64_t)(int32_t)(c3 - f->off) * 256) >> f->sh;
    f->y = v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
    return f->y;
}

frac16 dsp_fir(dsp_fir_t *f, frac16 x)
{
    f->idx = (f->idx > 0 ? f->idx : f->n) - 1;
    frac16 *b = f->buf + f->idx;
    b[0] = b[f->n] = x;
    int64_t s = 16384;
    for (int16_t k = 0; k < f->n; k++)
        s += (int32_t)f->c[k] * b[k];
    s >>= 15;
    return (frac16)(s > 32767 ? 32767 : s < -32768 ? -32768 : s);
}

static frac16 anf_sat16(int64_t v)
{
    v >>= 16;
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

frac16 dsp_anf(dsp_anf_t *f, frac16 x)
{
    int32_t a = f->a >> 16, ra = (int32_t)((2 * (int64_t)f->rho * a) >> 16);
    frac16 y = anf_sat16(((int64_t)x << 16) + ((int64_t)f->x2 << 16) + 4 * (int64_t)a * f->x1 - 4 * (int64_t)ra * f->y1 -
                         2 * (int64_t)f->rho2 * f->y2);
    frac16 g = anf_sat16(((int64_t)f->x1 << 16) - 2 * (int64_t)f->rho * f->y1);
    frac16 d = anf_sat16(2 * (int64_t)y * g);
    int64_t A = (int64_t)f->a - 2 * (int64_t)f->mu * d;
    f->a = A > INT32_MAX ? INT32_MAX : A < INT32_MIN ? INT32_MIN : (frac32)A;
    f->x2 = f->x1, f->x1 = x, f->y2 = f->y1, f->y1 = y;
    return y;
}

frac16 dsp_median(dsp_median_t *m, frac16 x)
{
    frac16 *s = m->srt;
    int16_t n = m->n, i = 0;
    frac16 old = m->buf[m->idx];
    m->buf[m->idx] = x;
    if (++m->idx == n)
        m->idx = 0;
    while (s[i] != old)
        i++;
    if (x > old) {
        while (i < n - 1 && s[i + 1] < x) {
            s[i] = s[i + 1];
            i++;
        }
    } else {
        while (i > 0 && s[i - 1] > x) {
            s[i] = s[i - 1];
            i--;
        }
    }
    s[i] = x;
    return s[n >> 1];
}
