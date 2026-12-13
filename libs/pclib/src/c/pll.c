/* pc_gprot, pc_sms, pc_vsg, pc_gcurve, pc_sync (see pclib.h). */
#include "dsp_internal.h"
#include "pclib.h"

static frac16 sat16(int64_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

static frac32 sat32(int64_t v)
{
    return v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : (frac32)v;
}

int16_t pc_gprot(pc_gprot_t *p, frac16 v, frac16 f)
{
    for (int16_t k = 0; k < 8; k++) {
        pc_glim_t *l = &p->l[k];
        frac16 x = k < 4 ? v : f;
        int16_t out = (k & 2) ? x < l->thr : x > l->thr;
        if (out) {
            if (l->cnt < 32767)
                l->cnt++;
            if (l->cnt >= l->time)
                p->trip |= (int16_t)(1 << k);
        } else {
            l->cnt = 0;
        }
    }
    return p->trip;
}

frac16 pc_sms(pc_sms_t *s, frac16 theta, frac16 f)
{
    int32_t e = (int32_t)f - s->fg;
    e = e > 32767 ? 32767 : e < -32768 ? -32768 : e;
    int64_t v = 2 * (int64_t)s->kf * e;
    for (int16_t k = 0; k < s->sh; k++) {
        v *= 2;
        v = v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : v;
    }
    int32_t x = (int32_t)(v >> 16);
    s->x = (frac16)(x > 16384 ? 16384 : x < -16384 ? -16384 : x);
    s->dth = (frac16)(dsp_mul(s->thm, dsp_sin_q15(s->x)) >> 15);
    return (frac16)(theta + s->dth);
}

frac16 pc_vsg(pc_vsg_t *g, frac16 p, frac16 q)
{
    int32_t dq = (int32_t)g->qref - q;
    dq = dq > 32767 ? 32767 : dq < -32768 ? -32768 : dq;
    g->e = (frac16)(sat32(((int64_t)g->e0 << 16) + 2 * (int64_t)g->kq * dq) >> 16);
    int32_t a = (int32_t)g->pref - p;
    a = a > 32767 ? 32767 : a < -32768 ? -32768 : a;
    frac16 dwh = (frac16)(g->dw32 >> 16);
    frac16 t = (frac16)(sat32(((int64_t)a << 16) - 2 * (int64_t)g->kd * dwh) >> 16);
    g->dw32 = sat32((int64_t)g->dw32 + 2 * (int64_t)g->kj * t);
    g->th32 = (frac32)((uint32_t)g->th32 + ((uint32_t)(uint16_t)g->wg << 16)
                       + (uint32_t)(g->dw32 >> g->sh));                 /* wraps */
    return (frac16)(g->th32 >> 16);
}

frac16 pc_gcurve(pc_gcurve_t *g, frac16 x)
{
    frac16 q;
    if (x <= g->x[0]) {
        q = g->y[0];
    } else if (x >= g->x[3]) {
        q = g->y[3];
    } else {
        int16_t k = x < g->x[1] ? 0 : x < g->x[2] ? 1 : 2;
        frac16 f = dsp_div(sat16((int32_t)x - g->x[k]), sat16((int32_t)g->x[k + 1] - g->x[k]));
        frac16 dy = sat16((int32_t)g->y[k + 1] - g->y[k]);
        q = sat16((int32_t)g->y[k] + (dsp_mul(dy, f) >> 15));
    }
    g->acc += (frac32)((((int64_t)q << 16) - g->acc) >> g->sh);
    return (frac16)(g->acc >> 16);
}

static int32_t sync_abs(int32_t d)
{
    d = d < 0 ? -d : d;
    return d > 32767 ? 32767 : d;
}

int16_t pc_sync(pc_sync_t *c, const frac16 *m)
{
    frac16 eth = (frac16)(m[2] - m[5]);                     /* wraps */
    int32_t t = ((int32_t)c->kth * eth) >> 15;
    c->trim = (frac16)(t > c->fmax ? c->fmax : t < -c->fmax ? -c->fmax : t);
    int16_t in = sync_abs((int32_t)m[0] - m[3]) <= c->dv && sync_abs((int32_t)m[1] - m[4]) <= c->df &&
                 sync_abs(eth) <= c->dth;
    c->cnt = in ? (c->cnt < 32767 ? c->cnt + 1 : 32767) : 0;
    return c->cnt >= c->n;
}
