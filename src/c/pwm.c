/* Three-shunt current reconstruction and dead-time compensation (see
 * mclib.h). */
#include "mc_internal.h"

static frac16 neg_sum(frac16 x, frac16 y)
{
    int32_t v = -((int32_t)x + y);
    return v > 32767 ? 32767 : v < -32768 ? -32768 : (frac16)v;
}

void mc_cur3sh(const mc_3ph_t *meas, const mc_3ph_t *duty, mc_3ph_t *out)
{
    *out = *meas;
    if (duty->b > duty->a) {
        if (duty->c > duty->b)
            out->c = neg_sum(meas->a, meas->b);
        else
            out->b = neg_sum(meas->a, meas->c);
    } else {
        if (duty->c > duty->a)
            out->c = neg_sum(meas->a, meas->b);
        else
            out->a = neg_sum(meas->b, meas->c);
    }
}

static frac16 dtc_one(const mc_dtc_t *c, frac16 i, frac16 d)
{
    int64_t lin = ((int64_t)mc_mul(c->kz, i) << c->zsh) >> 15;
    int32_t comp = (int32_t)(lin > c->vdt ? c->vdt : lin < -c->vdt ? -c->vdt : lin);
    int32_t v = d + comp;
    return v < 0 ? 0 : v > 32767 ? 32767 : (frac16)v;
}

void mc_deadtime(const mc_dtc_t *c, const mc_3ph_t *i, mc_3ph_t *duty)
{
    duty->a = dtc_one(c, i->a, duty->a);
    duty->b = dtc_one(c, i->b, duty->b);
    duty->c = dtc_one(c, i->c, duty->c);
}
