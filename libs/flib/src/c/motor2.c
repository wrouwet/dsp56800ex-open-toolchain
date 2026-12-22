/* flib motor control, batch 7 (flib_motor.h). Every operation rounds once,
 * in the order written. */
#include "flib_internal.h"

#define SQRT3_2 0.866025404f

static float wrap_pi_(float a)
{
    if (a > F32_PI)
        a = a - 2.0f * F32_PI;
    else if (a < -F32_PI)
        a = a + 2.0f * F32_PI;
    return a;
}

void mc_clarke_inv_f32(const f32_2ph_t *in, f32_3ph_t *out)
{
    float h = -0.5f * in->alpha, s = SQRT3_2 * in->beta;
    out->a = in->alpha;
    out->b = h + s;
    out->c = h - s;
}

void mc_decouple_f32(const f32_dq_t *u, const f32_dq_t *i, float w, float ld, float lq, float psi, f32_dq_t *out)
{
    float t = lq * i->q;
    t = w * t;
    float ud = u->d - t;
    float f = ld * i->d + psi;
    f = w * f;
    float uq = u->q + f;
    out->d = ud;
    out->q = uq;
}

void mc_elim_dcbus_f32(const f32_2ph_t *u, float udc, float mmax, f32_2ph_t *out)
{
    float k = 1.0f / udc;
    float a = u->alpha * k, b = u->beta * k;
    float m2 = b * b;
    m2 = a * a + m2;
    float lim = mmax * mmax;
    if (m2 > lim) {
        float s = mmax / dsp_sqrt_f32(m2);
        a = a * s;
        b = b * s;
    }
    out->alpha = a;
    out->beta = b;
}

void mc_circlim_f32(f32_dq_t *v, float vmax, int16_t mode)
{
    float d2 = v->d * v->d, q2 = v->q * v->q;
    float m2 = d2 + q2, l2 = vmax * vmax;
    if (!(m2 > l2))
        return;
    if (mode == CIRC_D) {
        float d = clamp_(v->d, -vmax, vmax);
        float r = l2 - d * d;
        float q = dsp_sqrt_f32(fmax_(r, 0.0f));
        v->d = d;
        v->q = v->q < 0.0f ? -q : q;
    } else if (mode == CIRC_Q) {
        float q = clamp_(v->q, -vmax, vmax);
        float r = l2 - q * q;
        float d = dsp_sqrt_f32(fmax_(r, 0.0f));
        v->q = q;
        v->d = v->d < 0.0f ? -d : d;
    } else {
        float s = vmax / dsp_sqrt_f32(m2);
        v->d = v->d * s;
        v->q = v->q * s;
    }
}

/* phase voltages (modulation indices) from alpha-beta */
static void phases_(const f32_2ph_t *v, float *a, float *b, float *c)
{
    f32_3ph_t p;
    mc_clarke_inv_f32(v, &p);
    *a = p.a, *b = p.b, *c = p.c;
}

void mc_svm_u0n_f32(const f32_2ph_t *v, f32_3ph_t *duty)
{
    float a, b, c;
    phases_(v, &a, &b, &c);
    float mn = fmin_(fmin_(a, b), c);
    duty->a = a - mn;
    duty->b = b - mn;
    duty->c = c - mn;
}

void mc_svm_u7n_f32(const f32_2ph_t *v, f32_3ph_t *duty)
{
    float a, b, c;
    phases_(v, &a, &b, &c);
    float mx = fmax_(fmax_(a, b), c);
    float k = 1.0f - mx;
    duty->a = a + k;
    duty->b = b + k;
    duty->c = c + k;
}

void mc_dpwm_f32(const f32_2ph_t *v, f32_3ph_t *duty)
{
    /* clamp the phase with the largest magnitude to its rail: to 1 when it
     * is the most positive, to 0 when the most negative */
    float a, b, c;
    phases_(v, &a, &b, &c);
    float mx = fmax_(fmax_(a, b), c), mn = fmin_(fmin_(a, b), c);
    float k;
    if (mx + mn >= 0.0f)
        k = 1.0f - mx;
    else
        k = -mn;
    duty->a = a + k;
    duty->b = b + k;
    duty->c = c + k;
}

int16_t mc_svm_sector_f32(const f32_2ph_t *v)
{
    /* N = sgn(v1) + 2 sgn(v2) + 4 sgn(v3) of the reference's projections
     * v1 = beta, v2 = (sqrt3 alpha - beta) / 2, v3 = (-sqrt3 alpha - beta) / 2 */
    float h = 0.5f * v->beta, s = SQRT3_2 * v->alpha;
    float v2 = s - h;
    float v3 = -s - h;
    int16_t n = (v->beta > 0.0f ? 1 : 0) + (v2 > 0.0f ? 2 : 0) + (v3 > 0.0f ? 4 : 0);
    static const int8_t map[8] = {1, 2, 6, 1, 4, 3, 5, 1};
    return map[n];
}

static float dt_one_(float d, float i, float dt, float ilin)
{
    if (i > ilin)
        return d + dt;
    if (i < -ilin)
        return d - dt;
    float k = i / ilin;
    return k * dt + d;
}

void mc_deadtime_f32(f32_3ph_t *duty, const f32_3ph_t *i, float dt, float ilin)
{
    duty->a = dt_one_(duty->a, i->a, dt, ilin);
    duty->b = dt_one_(duty->b, i->b, dt, ilin);
    duty->c = dt_one_(duty->c, i->c, dt, ilin);
}

void mc_curr3_f32(const f32_3ph_t *meas, const f32_3ph_t *duty, f32_3ph_t *out)
{
    float a = meas->a, b = meas->b, c = meas->c;
    if (duty->a >= duty->b && duty->a >= duty->c) {
        a = -b - c;
    } else if (duty->b >= duty->c) {
        b = -a - c;
    } else {
        c = -a - b;
    }
    out->a = a, out->b = b, out->c = c;
}

void mc_curr2_f32(float ia, float ib, f32_3ph_t *out)
{
    out->a = ia;
    out->b = ib;
    out->c = -ia - ib;
}

float mc_ato_f32(mc_ato_f32_t *o, float s, float c)
{
    f32_sincos_t e;
    dsp_sincos_f32(o->th, &e);
    float t = c * e.sin;
    float err = s * e.cos - t;
    float i = o->ki * err + o->i;
    o->i = i;
    float w = o->kp * err + i;
    o->w = w;
    o->th = wrap_pi_(o->th + w);
    return o->th;
}

float mc_bemfab_f32(mc_bemfab_f32_t *o, const f32_2ph_t *u, const f32_2ph_t *i)
{
    o->e.alpha = mc_pi_f32(&o->pia, o->iest.alpha - i->alpha);
    o->e.beta = mc_pi_f32(&o->pib, o->iest.beta - i->beta);
    float k = o->ts / o->l;
    float da = u->alpha - o->e.alpha;
    float t = o->r * o->iest.alpha;
    da = da - t;
    float db = u->beta - o->e.beta;
    t = o->r * o->iest.beta;
    db = db - t;
    o->iest.alpha = k * da + o->iest.alpha;
    o->iest.beta = k * db + o->iest.beta;
    return dsp_atan2_f32(-o->e.alpha, o->e.beta);
}

float mc_fluxobs_f32(mc_fluxobs_f32_t *o, const f32_2ph_t *u, const f32_2ph_t *i, float w)
{
    /* low-passed integrator: psi += ts (u - r i - wc psi) */
    float t = o->r * i->alpha;
    float ea = u->alpha - t;
    t = o->wc * o->psi.alpha;
    ea = ea - t;
    t = o->r * i->beta;
    float eb = u->beta - t;
    t = o->wc * o->psi.beta;
    eb = eb - t;
    o->psi.alpha = o->ts * ea + o->psi.alpha;
    o->psi.beta = o->ts * eb + o->psi.beta;
    /* the low-pass 1 / (jw + wc) in place of 1 / (jw): its output is the
     * integral times jw / (jw + wc), undone by (jw + wc) / (jw) =
     * 1 - j wc / w: psi_c = psi (1 - j k), k = wc / w */
    float pa = o->psi.alpha, pb = o->psi.beta;
    float aw = __builtin_fabsf(w);
    if (aw > 1e-3f) {
        float k = o->wc / w;
        float na = k * pb + pa;
        float nb = -k * pa + pb;
        pa = na, pb = nb;
    }
    /* the rotor's share: minus the stator inductance's flux l i */
    float ra = -o->l * i->alpha + pa;
    float rb = -o->l * i->beta + pb;
    /* Euler's half-sample lag (w ts / 2) taken back */
    float a = dsp_atan2_f32(rb, ra);
    float h = 0.5f * w;
    return wrap_pi_(-h * o->ts + a);
}

float mc_acim_rfo_f32(mc_acim_rfo_f32_t *o, const f32_dq_t *i, float w_rotor)
{
    float d = o->lm * i->d - o->psi;
    float k = o->ts / o->tr;
    o->psi = k * d + o->psi;
    float wsl = 0.0f;
    if (o->psi > 1e-6f) {
        float n = o->lm * i->q;
        float den = o->tr * o->psi;
        wsl = n / den;
    }
    o->wsl = wsl;
    float we = w_rotor + wsl;
    o->th = wrap_pi_(o->ts * we + o->th);
    return we;
}

float mc_acim_mras_f32(mc_acim_mras_f32_t *o, const f32_2ph_t *u, const f32_2ph_t *i)
{
    /* reference: stator flux psi_s by a low-passed integrator of u - rs i,
     * rotor flux psi_v = lr / lm (psi_s - sigma ls i) */
    float t = o->rs * i->alpha;
    float ea = u->alpha - t;
    t = o->wc * o->psi_s.alpha;
    ea = ea - t;
    t = o->rs * i->beta;
    float eb = u->beta - t;
    t = o->wc * o->psi_s.beta;
    eb = eb - t;
    o->psi_s.alpha = o->ts * ea + o->psi_s.alpha;
    o->psi_s.beta = o->ts * eb + o->psi_s.beta;
    float kr = o->lr / o->lm;
    float va = -o->ls_sigma * i->alpha + o->psi_s.alpha;
    float vb = -o->ls_sigma * i->beta + o->psi_s.beta;
    o->psi_v.alpha = kr * va;
    o->psi_v.beta = kr * vb;
    /* adjustable: rotor current model psi' = (lm i - psi) / tr + j w psi
     * (alpha: - w psi_beta, beta: + w psi_alpha) */
    float inv = 1.0f / o->tr;
    float pa = o->psi_i.alpha, pb = o->psi_i.beta;
    float da = o->lm * i->alpha - pa;
    da = da * inv;
    t = o->w * pb;
    da = da - t;
    float db = o->lm * i->beta - pb;
    db = db * inv;
    db = o->w * pa + db;
    o->psi_i.alpha = o->ts * da + pa;
    o->psi_i.beta = o->ts * db + pb;
    /* error: psi_v x psi_i (sign: the adjustable model lags when w is low) */
    t = o->psi_v.beta * o->psi_i.alpha;
    float err = o->psi_v.alpha * o->psi_i.beta - t;
    o->w = mc_pi_f32(&o->pi, -err);
    return o->w;
}

float mc_vf_f32(float f, float boost, float vrated, float frated, float vmax)
{
    float k = vrated - boost;
    k = k / frated;
    float v = k * __builtin_fabsf(f) + boost;
    return fmin_(v, vmax);
}

float mc_enc_speed_f32(int16_t dcount, float dt, float ppr)
{
    if (!(dt > 0.0f))
        return 0.0f;
    float rev = (float)dcount / ppr;
    rev = rev * (2.0f * F32_PI);
    return rev / dt;
}

float mc_luen_f32(mc_luen_f32_t *o, float th_meas, float te)
{
    float e = th_meas - o->th;
    /* th' = w + l1 e, w' = (te - tl) / j + l2 e, tl' = -l3 e */
    float dth = o->l1 * e + o->w;
    float a = te - o->tl;
    a = a / o->j;
    float dw = o->l2 * e + a;
    float dtl = o->l3 * e;
    o->th = o->ts * dth + o->th;
    o->w = o->ts * dw + o->w;
    o->tl = o->tl - o->ts * dtl;
    return o->w;
}

float mc_torque_f32(const f32_dq_t *i, float p, float psi, float ld, float lq)
{
    float dl = ld - lq;
    float t = dl * i->d + psi;
    t = t * i->q;
    float k = 1.5f * p;
    return k * t;
}

float mc_mtpv_id_f32(float psi, float ld, float lq, float vmax, float w)
{
    float d = lq - ld;
    if (__builtin_fabsf(d) < 1e-12f)
        return -psi / ld;                   /* SPM: psi_d = 0 */
    float psis = vmax / __builtin_fabsf(w);
    /* psi_d = (psi lq - sqrt(psi^2 lq^2 + 8 d^2 psis^2)) / (4 d) */
    float a = psi * lq;
    float b = d * psis;
    float r = a * a;
    float b2 = b * b;
    r = 8.0f * b2 + r;
    r = dsp_sqrt_f32(r);
    float pd = a - r;
    pd = pd / (4.0f * d);
    float id = pd - psi;
    return id / ld;
}
