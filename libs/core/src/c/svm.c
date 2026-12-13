/* dsp_svm, dsp_svm_dpwm, dsp_svm_ovm, dsp_svm3l (see dsp.h). */
#include "dsp_internal.h"

static int32_t sat16(int32_t v)
{
    return v > 32767 ? 32767 : v < -32768 ? -32768 : v;
}

static frac16 clip_duty(int32_t d)
{
    return d < 0 ? 0 : d > 32767 ? 32767 : (frac16)d;
}

void dsp_svm(const dsp_2ph_t *in, dsp_3ph_t *duty)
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

void dsp_svm_dpwm(const dsp_2ph_t *in, int16_t mode, dsp_3ph_t *duty)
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
    if (mode == DSP_DPWM_60)
        mode = mx + mn >= 0 ? DSP_DPWM_MAX : DSP_DPWM_MIN;
    if (mode == DSP_DPWM_MIN)
        off = mn + 28378;
    else if (mode == DSP_DPWM_MAX)
        off = mx - 28378;
    else
        off = 0;
    duty->a = clip_duty(16384 + ((sat16(a - off) * 18919) >> 15));
    duty->b = clip_duty(16384 + ((sat16(b - off) * 18919) >> 15));
    duty->c = clip_duty(16384 + ((sat16(c - off) * 18919) >> 15));
}

frac16 dsp_svm_ovm(const dsp_2ph_t *in, dsp_3ph_t *duty)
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

frac16 dsp_svm3l(const dsp_3ph_t *v, frac16 dnp, dsp_3ph_t *u)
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
