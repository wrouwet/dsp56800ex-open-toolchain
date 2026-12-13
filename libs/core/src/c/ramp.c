/* dsp_ramp, dsp_scurve, dsp_foldback, dsp_ema, dsp_mavg, dsp_framp,
 * dsp_refgen (see dsp.h). */
#include "dsp_internal.h"

frac16 dsp_ramp(dsp_ramp_t *r, frac16 target)
{
    int32_t s = r->state;
    if (target > s) {
        s += r->up;
        if (s > target)
            s = target;
    } else {
        s -= r->down;
        if (s < target)
            s = target;
    }
    r->state = (frac16)s;
    return (frac16)s;
}

frac16 dsp_scurve(dsp_scurve_t *c, frac16 target)
{
    int32_t t = (int32_t)target * 65536;
    int64_t e = (int64_t)t - c->v, a = c->a, d = c->d, j = c->j;
    int n = c->n, neg = e < 0;
    if (neg)
        e = -e, a = -a, n = -n;                 /* frame where e >= 0 */
    if (n < 0) {
        a += j, n++;
        d += a;
    } else if (n < c->nmax && e >= d + 2 * a + j) {
        d += a;
        a += j, n++;
    } else if (e < d + a) {
        a -= j, n--;
        d -= a;
    }
    if (n >= 0 && n <= 1 && e - a < j) {        /* lands */
        c->n = 0, c->a = 0, c->d = 0, c->v = t;
        return target;
    }
    if (neg)
        a = -a, n = -n;
    int64_t v = (int64_t)c->v + a;
    c->n = (int16_t)n, c->a = (frac32)a, c->d = (frac32)d;
    c->v = v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : (frac32)v;
    return (frac16)(c->v >> 16);
}

frac16 dsp_foldback(const dsp_foldback_t *f, frac16 x)
{
    if (x <= f->x0)
        return f->lim;
    uint32_t q = ((uint32_t)(uint16_t)(x - f->x0) * (uint16_t)f->g) >> f->sh;   /* < 2^31 */
    int32_t r = f->lim - (int32_t)q;
    return r < f->omin ? f->omin : (frac16)r;
}

frac16 dsp_ema(dsp_ema_t *f, frac16 x)
{
    /* (x - acc) needs 33 bits; floor division by 2^sh, as repeated
     * arithmetic shifts of the 36-bit accumulator give */
    int64_t d = (int64_t)x * 65536 - f->acc;
    f->acc += (frac32)(d >> f->sh);
    return (frac16)(f->acc >> 16);
}

frac16 dsp_mavg(dsp_mavg_t *f, frac16 x)
{
    frac16 old = f->buf[f->idx];
    f->buf[f->idx] = x;
    f->idx = (f->idx + 1) & ((1u << f->sh) - 1);
    f->sum += (int32_t)x - old;
    return (frac16)(f->sum >> f->sh);
}

frac16 dsp_framp(dsp_framp_t *r, frac16 target)
{
    int32_t t = (int32_t)target * 65536;
    if (target != r->tprev) {
        r->tprev = target;
        int64_t dd = (int64_t)t - r->state;
        uint32_t d = (uint32_t)(dd < 0 ? -dd : dd);
        uint32_t q = d / (uint16_t)r->n + (d % (uint16_t)r->n != 0);
        r->incr = q > (uint32_t)r->imax ? r->imax : (frac32)q;
    }
    int64_t diff = (int64_t)t - r->state;
    if (diff > 0)
        r->state = diff <= r->incr ? t : r->state + r->incr;
    else
        r->state = -diff <= r->incr ? t : r->state - r->incr;
    r->reached = r->state == t;
    return (frac16)(r->state >> 16);
}

static frac16 rg_y(const dsp_refgen_t *g, frac16 w)
{
    int64_t y = ((int64_t)g->offset * 65536 + 2 * (int32_t)g->amp * w) >> 16;
    return (frac16)(y > 32767 ? 32767 : y < -32768 ? -32768 : y);
}

frac16 dsp_refgen(dsp_refgen_t *g)
{
    int32_t a = g->amp;
    if (a < g->atgt) {
        a += g->arate;
        a = a > g->atgt ? g->atgt : a;
    } else {
        a -= g->arate;
        a = a < g->atgt ? g->atgt : a;
    }
    g->amp = (frac16)a;
    uint16_t p = g->p;
    frac16 w;
    switch (g->mode) {
    case 1:
        w = dsp_sin_q15((frac16)p);
        break;
    case 2:
        w = p < 32768u ? 32767 : -32767;
        break;
    case 3:
        w = (frac16)(p ^ 0x8000u);
        break;
    case 4:
        w = (frac16)((uint16_t)(2 * (p < 32768u ? p : (uint16_t)~p)) ^ 0x8000u);
        break;
    case 5:
        w = (uint32_t)p < 2 * (uint32_t)(uint16_t)g->duty ? 32767 : 0;
        break;
    case 6:
        w = dsp_sin_q15((frac16)p);
        g->y2 = rg_y(g, dsp_sin_q15((frac16)(uint16_t)(p - 21845u)));
        g->y3 = rg_y(g, dsp_sin_q15((frac16)(uint16_t)(p + 21845u)));
        break;
    default: {
        int32_t y = (int32_t)g->offset + g->amp;
        g->y1 = (frac16)(y > 32767 ? 32767 : y < -32768 ? -32768 : y);
        g->p = (uint16_t)(p + (uint16_t)g->freq);
        return g->y1;
    }
    }
    g->y1 = rg_y(g, w);
    g->p = (uint16_t)(p + (uint16_t)g->freq);
    return g->y1;
}
