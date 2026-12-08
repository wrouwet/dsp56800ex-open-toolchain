/* BEMF observer and sliding-mode observer (see mclib.h). */
#include "mc_internal.h"

static frac16 sat16(int32_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

static frac16 sat_q30(int64_t s)
{
    s >>= 15;
    return s > 32767 ? 32767 : s < -32768 ? -32768 : (frac16)s;
}

frac16 mc_bemfdq(mc_bemfdq_t *o)
{
    /* correction: the BEMF estimate from the current errors */
    o->e.d = mc_pi(&o->pid, sat16((int32_t)o->iest.d - o->i.d));
    o->e.q = mc_pi(&o->piq, sat16((int32_t)o->iest.q - o->i.q));
    /* prediction of the currents at the next sample (four Q30 terms) */
    frac16 wk = (frac16)(mc_mul(o->w, o->kw) >> 15);
    frac16 id = o->iest.d, iq = o->iest.q;
    o->iest.d = sat_q30((int64_t)mc_mul(o->ki, id) + mc_mul(wk, iq) +
                        mc_mul(o->ku, o->u.d) - mc_mul(o->ku, o->e.d));
    o->iest.q = sat_q30((int64_t)mc_mul(o->ki, iq) - mc_mul(wk, id) +
                        mc_mul(o->ku, o->u.q) - mc_mul(o->ku, o->e.q));
    return mc_atan2(o->e.d == -32768 ? 32767 : (frac16)-o->e.d, o->e.q);
}

static void smo_axis(const mc_smo_t *o, frac16 i, frac16 v, frac16 *iest, frac16 *z, frac16 *e)
{
    frac16 err = sat16((int32_t)*iest - i);
    int64_t lin = ((int64_t)mc_mul(o->kz, err) << o->zsh) >> 15;
    *z = (frac16)(lin > o->kslide ? o->kslide : lin < -o->kslide ? -o->kslide : lin);
    *iest = sat_q30((int64_t)mc_mul(o->f, *iest) + mc_mul(o->g, v) - mc_mul(o->g, *z) -
                    mc_mul(o->g, *e));
    *e = sat_q30((int64_t)*e * 32768 + mc_mul(o->kslf, *z) - mc_mul(o->kslf, *e));
}

frac16 mc_smo(mc_smo_t *o)
{
    smo_axis(o, o->i.alpha, o->v.alpha, &o->iest.alpha, &o->z.alpha, &o->e.alpha);
    smo_axis(o, o->i.beta, o->v.beta, &o->iest.beta, &o->z.beta, &o->e.beta);
    return mc_atan2(o->e.alpha == -32768 ? 32767 : (frac16)-o->e.alpha, o->e.beta);
}
