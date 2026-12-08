/* Power measurement (see mclib.h). */
#include "mc_internal.h"

static frac32 avg(frac32 acc, int32_t x, int16_t sh)
{
    int64_t d = (int64_t)x - acc;               /* up to 2^31: 33 bits */
    return (frac32)(acc + (d >> sh));
}

void mc_pmeas(mc_pmeas_t *m, frac16 v, frac16 i)
{
    m->vv = avg(m->vv, mc_mul(v, v), m->sh);    /* Q30 */
    m->ii = avg(m->ii, mc_mul(i, i), m->sh);
    m->vi = avg(m->vi, mc_mul(v, i), m->sh);
}

static frac16 rms(frac32 ms)
{
    int64_t x = (int64_t)ms * 2;                /* Q30 -> Q31, saturated */
    return mc_sqrt(x > 2147483647 ? 2147483647 : (frac32)x);
}

void mc_pmeas_get(const mc_pmeas_t *m, mc_power_t *out)
{
    out->vrms = rms(m->vv);
    out->irms = rms(m->ii);
    out->p = mc_q30_to_q15(m->vi);
}
