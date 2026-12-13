/* mc_phvolt, mc_idc, mc_dtcv, mc_rzpwm (see mclib.h). */
#include "dsp_internal.h"
#include "mclib.h"

void mc_phvolt(const dsp_3ph_t *duty, frac16 udc, dsp_2ph_t *out)
{
    frac16 u = dsp_q30_to_q15(21845L * duty->a - 10923L * duty->b - 10923L * duty->c);
    frac16 v = dsp_q30_to_q15(18919L * duty->b - 18919L * duty->c);
    out->alpha = (frac16)(dsp_mul(u, udc) >> 15);
    out->beta = (frac16)(dsp_mul(v, udc) >> 15);
}

frac16 mc_idc(const dsp_3ph_t *duty, const dsp_3ph_t *i)
{
    int64_t s = (int64_t)dsp_mul(duty->a, i->a) + dsp_mul(duty->b, i->b) + dsp_mul(duty->c, i->c);
    return dsp_q30_to_q15((int32_t)(s > INT32_MAX ? INT32_MAX : s < INT32_MIN ? INT32_MIN : s));
}

const uint16_t mc_dtcv_pat[8] = {0, 1, 3, 2, 6, 4, 5, 7};

int16_t mc_dtcv(mc_dtcv_t *c, const dsp_2ph_t *psi, frac16 ef, frac16 et)
{
    if (ef > c->hf)
        c->sf = 1;
    else if (ef < -c->hf)
        c->sf = 0;
    if (et > c->ht)
        c->st = 1;
    else if (et < -c->ht)
        c->st = -1;
    else if ((c->st == 1 && et < 0) || (c->st == -1 && et > 0))
        c->st = 0;
    int32_t m = dsp_mul(psi->beta, 28378) >> 15, h = psi->alpha >> 1;
    int32_t g2 = m - h, g3 = -m - h;
    if (psi->alpha >= 0)
        c->sector = g2 > 0 ? 1 : g3 > 0 ? 5 : 0;
    else
        c->sector = g3 > 0 ? (g2 > 0 ? 3 : 4) : 2;
    if (c->st != 0) {
        int16_t v = c->sector + (c->st > 0 ? 2 - c->sf : 4 + c->sf);
        c->sv = (v >= 6 ? v - 6 : v) + 1;
    } else if (c->sv != 0 && c->sv != 7)
        c->sv = (c->sv & 1) ? 0 : 7;
    return (int16_t)mc_dtcv_pat[c->sv];
}

frac16 mc_rzpwm(mc_rzpwm_t *c, dsp_3ph_t *d)
{
    c->x = (uint16_t)(25173u * c->x + 13849u);
    frac16 r = (frac16)(c->x >> 1);
    c->q = (frac16)(16384 + (dsp_mul((frac16)(r - 16384), c->kr) >> 15));
    frac16 mn = d->a, mx = d->a;
    if (d->b < mn) mn = d->b;
    if (d->b > mx) mx = d->b;
    if (d->c < mn) mn = d->c;
    if (d->c > mx) mx = d->c;
    frac16 m = (frac16)(32767 - (mx - mn));
    frac16 off = (frac16)((dsp_mul(c->q, m) >> 15) - mn);
    d->a += off;
    d->b += off;
    d->c += off;
    return off;
}
