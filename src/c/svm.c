/* Space-vector modulation: min-max injection, DPWM, sine PWM, three-level
 * NPC, DC-bus current from the duties, DTC vector selection, random
 * zero-vector PWM (see mclib.h). */
#include "mc_internal.h"

static int32_t sat16(int32_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : v;
}

static frac16 clip_duty(int32_t d)
{
    return d < 0 ? 0 : d > 32767 ? 32767 : (frac16)d;
}

void mc_svm(const mc_2ph_t *in, mc_3ph_t *duty)
{
    /* phase voltages, Q15 of Udc / sqrt 3 */
    int32_t a = in->alpha;
    int32_t h = -(int32_t)in->alpha * 16384;
    int32_t k = (int32_t)in->beta * 28378;      /* sqrt 3 / 2 */
    /* phase voltages saturate to Q15 (they never do inside the hexagon) */
    int32_t b = sat16((h + k) >> 15), c = sat16((h - k) >> 15);
    int32_t mx = a > b ? a : b, mn = a < b ? a : b;
    if (c > mx)
        mx = c;
    if (c < mn)
        mn = c;
    int32_t off = (mx + mn) >> 1;
    /* duty = 1/2 + (u - off) / sqrt 3 */
    duty->a = clip_duty(16384 + ((sat16(a - off) * 18919) >> 15));
    duty->b = clip_duty(16384 + ((sat16(b - off) * 18919) >> 15));
    duty->c = clip_duty(16384 + ((sat16(c - off) * 18919) >> 15));
}

void mc_svm_dpwm(const mc_2ph_t *in, int16_t mode, mc_3ph_t *duty)
{
    int32_t a = in->alpha;
    int32_t h = -(int32_t)in->alpha * 16384;
    int32_t k = (int32_t)in->beta * 28378;
    int32_t b = sat16((h + k) >> 15), c = sat16((h - k) >> 15);
    int32_t mx = a > b ? a : b, mn = a < b ? a : b;
    if (c > mx)
        mx = c;
    if (c < mn)
        mn = c;
    /* a phase at duty 0 has u - off = -sqrt3 / 2, at 100 % +sqrt3 / 2 */
    int32_t off;
    if (mode == MC_DPWM_60)
        mode = mx + mn >= 0 ? MC_DPWM_MAX : MC_DPWM_MIN;
    if (mode == MC_DPWM_MIN)
        off = mn + 28378;
    else if (mode == MC_DPWM_MAX)
        off = mx - 28378;
    else
        off = 0;
    duty->a = clip_duty(16384 + ((sat16(a - off) * 18919) >> 15));
    duty->b = clip_duty(16384 + ((sat16(b - off) * 18919) >> 15));
    duty->c = clip_duty(16384 + ((sat16(c - off) * 18919) >> 15));
}

frac16 mc_svm_ovm(const mc_2ph_t *in, mc_3ph_t *duty)
{
    int32_t a = in->alpha;
    int32_t h = -(int32_t)in->alpha * 16384;
    int32_t k = (int32_t)in->beta * 28378;
    int32_t b = sat16((h + k) >> 15), c = sat16((h - k) >> 15);
    int32_t mx = a > b ? a : b, mn = a < b ? a : b;
    if (c > mx)
        mx = c;
    if (c < mn)
        mn = c;
    int32_t off = (mx + mn) >> 1, span = mx - mn;
    int32_t na = sat16(a - off), nb = sat16(b - off), nc = sat16(c - off);
    if (span <= 32767) {
        duty->a = clip_duty(16384 + na);
        duty->b = clip_duty(16384 + nb);
        duty->c = clip_duty(16384 + nc);
        return 32767;
    }
    int32_t g = ((1L << 29) - 1) / (span >> 1);       /* 16384 .. 32767 */
    duty->a = clip_duty(16384 + ((na * g) >> 15));
    duty->b = clip_duty(16384 + ((nb * g) >> 15));
    duty->c = clip_duty(16384 + ((nc * g) >> 15));
    return (frac16)g;
}

void mc_phvolt(const mc_3ph_t *duty, frac16 udc, mc_2ph_t *out)
{
    frac16 u = mc_q30_to_q15(21845L * duty->a - 10923L * duty->b - 10923L * duty->c);
    frac16 v = mc_q30_to_q15(18919L * duty->b - 18919L * duty->c);
    out->alpha = (frac16)(mc_mul(u, udc) >> 15);
    out->beta = (frac16)(mc_mul(v, udc) >> 15);
}

static frac16 max3(frac16 a, frac16 b, frac16 c)
{
    frac16 m = a > b ? a : b;
    return m > c ? m : c;
}

static frac16 min3(frac16 a, frac16 b, frac16 c)
{
    frac16 m = a < b ? a : b;
    return m < c ? m : c;
}

frac16 mc_svm3l(const mc_3ph_t *v, frac16 dnp, mc_3ph_t *u)
{
    int32_t c1 = -(((int32_t)max3(v->a, v->b, v->c) + min3(v->a, v->b, v->c)) >> 1);
    frac16 wa = (frac16)sat16(v->a + c1), wb = (frac16)sat16(v->b + c1), wc = (frac16)sat16(v->c + c1);
    frac16 xa = wa & 0x7fff, xb = wb & 0x7fff, xc = wc & 0x7fff;
    int32_t off = 16384 - (((int32_t)max3(xa, xb, xc) + min3(xa, xb, xc)) >> 1) + dnp;
    frac16 wmax = max3(wa, wb, wc), wmin = min3(wa, wb, wc);
    if (wmax + off > 32767)
        off = 32767 - (int32_t)wmax;
    if (wmin + off < -32768)
        off = -32768 - (int32_t)wmin;
    u->a = (frac16)(wa + off);
    u->b = (frac16)(wb + off);
    u->c = (frac16)(wc + off);
    return (frac16)sat16(off);
}

frac16 mc_idc(const mc_3ph_t *duty, const mc_3ph_t *i)
{
    int64_t s = (int64_t)mc_mul(duty->a, i->a) + mc_mul(duty->b, i->b) + mc_mul(duty->c, i->c);
    return mc_q30_to_q15((int32_t)(s > INT32_MAX ? INT32_MAX : s < INT32_MIN ? INT32_MIN : s));
}

const uint16_t mc_dtcv_pat[8] = {0, 1, 3, 2, 6, 4, 5, 7};

int16_t mc_dtcv(mc_dtcv_t *c, const mc_2ph_t *psi, frac16 ef, frac16 et)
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
    int32_t m = mc_mul(psi->beta, 28378) >> 15, h = psi->alpha >> 1;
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

frac16 mc_rzpwm(mc_rzpwm_t *c, mc_3ph_t *d)
{
    c->x = (uint16_t)(25173u * c->x + 13849u);
    frac16 r = (frac16)(c->x >> 1);
    c->q = (frac16)(16384 + (mc_mul((frac16)(r - 16384), c->kr) >> 15));
    frac16 mn = d->a, mx = d->a;
    if (d->b < mn) mn = d->b;
    if (d->b > mx) mx = d->b;
    if (d->c < mn) mn = d->c;
    if (d->c > mx) mx = d->c;
    frac16 m = (frac16)(32767 - (mx - mn));
    frac16 off = (frac16)((mc_mul(c->q, m) >> 15) - mn);
    d->a += off;
    d->b += off;
    d->c += off;
    return off;
}
