/* Single-precision kernels in plain C: soft float on the 56800EX, the
 * floating-point unit with -mcpu=56800ef. Cycles per call, and a checksum
 * of the outputs' bit patterns that bench/run.py compares with a host
 * build (gcc -ffp-contract=off: every operation rounds once, as soft float
 * and the EFPU do). Inputs stay in the normal range (the EFPU flushes
 * denormals). */
#include <stdint.h>
#include "board.h"
/* runtime/libm.c under bm_ names, so the host build runs the same code */
#define DSC_MATH_NAME(f) bm_##f
#include "../../runtime/libm.c"

#define N_DOT   64
#define TAPS    16
#define N_FIR   32
#define N_IIR   32
#define N_MAT   6
#define N_VEC   32

static float xa[N_DOT + TAPS], xb[N_DOT], coef[TAPS], out[N_DOT];
static float ma[N_MAT][N_MAT], mb[N_MAT][N_MAT], mc[N_MAT][N_MAT];
static int16_t adc[N_VEC], pwm[N_VEC];

static uint32_t hash;
static void mix(uint32_t v) { hash = (hash ^ v) * 16777619u; }
static void mixf(float f)
{
    union { float f; uint32_t u; } u = {f};
    mix(u.u);
}

static uint32_t rnd_state = 12345;
/* uniform in -1 .. 1, 16 random bits (exact in float) */
static float frnd(void)
{
    rnd_state = rnd_state * 1103515245u + 12345u;
    return (float)(int16_t)(rnd_state >> 16) * (1.0f / 32768.0f);
}

__attribute__((noinline)) static float dot(const float *a, const float *b, int n)
{
    float s = 0.0f;
    for (int i = 0; i < n; i++)
        s += a[i] * b[i];
    return s;
}

__attribute__((noinline)) static void fir(const float *x, float *y, int n)
{
    for (int i = 0; i < n; i++) {
        float s = 0.0f;
        for (int k = 0; k < TAPS; k++)
            s += coef[k] * x[i + k];
        y[i] = s;
    }
}

/* two biquad sections, transposed direct form II */
static const float bq[2][5] = {{0.0675f, 0.135f, 0.0675f, 1.143f, -0.413f},
                               {0.2929f, 0.5858f, 0.2929f, 0.0f, -0.1716f}};
static float bz[2][2];
__attribute__((noinline)) static void biquad(const float *x, float *y, int n)
{
    for (int i = 0; i < n; i++) {
        float v = x[i];
        for (int s = 0; s < 2; s++) {
            float o = bq[s][0] * v + bz[s][0];
            bz[s][0] = bq[s][1] * v + bq[s][3] * o + bz[s][1];
            bz[s][1] = bq[s][2] * v + bq[s][4] * o;
            v = o;
        }
        y[i] = v;
    }
}

__attribute__((noinline)) static void matmul(void)
{
    for (int i = 0; i < N_MAT; i++)
        for (int j = 0; j < N_MAT; j++) {
            float s = 0.0f;
            for (int k = 0; k < N_MAT; k++)
                s += ma[i][k] * mb[k][j];
            mc[i][j] = s;
        }
}

/* square root by Newton steps (divisions), x in 0.25 .. 2 */
__attribute__((noinline)) static void newton(const float *x, float *y, int n)
{
    for (int i = 0; i < n; i++) {
        float r = 0.5f * (x[i] + 1.0f);
        for (int k = 0; k < 4; k++)
            r = 0.5f * (r + x[i] / r);
        y[i] = r;
    }
}

/* sin by a Taylor polynomial, |x| <= pi/2 */
__attribute__((noinline)) static void poly(const float *x, float *y, int n)
{
    for (int i = 0; i < n; i++) {
        float t = x[i], t2 = t * t;
        y[i] = t * (1.0f + t2 * (-1.66666667e-1f + t2 * (8.33333333e-3f + t2 * (-1.98412698e-4f +
                                                                               t2 * 2.75573192e-6f))));
    }
}

/* a control step: ADC counts to float, PI with clamp, back to a PWM count */
static float integ;
__attribute__((noinline)) static void ctrl(const int16_t *a, int16_t *p, int n)
{
    for (int i = 0; i < n; i++) {
        float e = 0.25f - (float)a[i] * (1.0f / 32768.0f);
        integ += 0.01f * e;
        integ = integ > 0.9f ? 0.9f : integ < -0.9f ? -0.9f : integ;
        float u = 0.6f * e + integ;
        u = u > 1.0f ? 1.0f : u < -1.0f ? -1.0f : u;
        p[i] = (int16_t)(u * 2000.0f);
    }
}

static void report(const char *name, uint32_t cyc, uint32_t per, const char *unit)
{
    printf("%-8s %8lu cycles  %6lu.%02lu cycles/%s  hash %08lx\n", name, (unsigned long)cyc,
           (unsigned long)(per / 100), (unsigned long)(per % 100), unit, (unsigned long)hash);
}

#define BARRIER() __asm__ volatile("" ::: "memory")
#define TIME(stmt, reps, out) do { uint32_t t0_ = cycles(); \
    for (int r_ = 0; r_ < (reps); r_++) { BARRIER(); stmt; } \
    out = (cycles() - t0_) / (reps); } while (0)

int main(void)
{
    uint32_t c;
    float d = 0.0f;
    board_init();
    printf("\nFloat kernels, cycles per call (average of 4), 100 MHz\n");
    for (int i = 0; i < N_DOT + TAPS; i++)
        xa[i] = frnd();
    for (int i = 0; i < N_DOT; i++)
        xb[i] = frnd();
    for (int i = 0; i < TAPS; i++)
        coef[i] = frnd() * 0.25f;
    for (int i = 0; i < N_MAT; i++)
        for (int j = 0; j < N_MAT; j++)
            ma[i][j] = frnd(), mb[i][j] = frnd();
    for (int i = 0; i < N_VEC; i++)
        adc[i] = (int16_t)(frnd() * 16384.0f);

    hash = 2166136261u;
    TIME(d = dot(xa, xb, N_DOT), 4, c);
    mixf(d);
    report("fdot", c, c * 100 / N_DOT, "MAC");

    hash = 2166136261u;
    TIME(fir(xa, out, N_FIR), 4, c);
    for (int i = 0; i < N_FIR; i++)
        mixf(out[i]);
    report("ffir", c, c * 100 / (N_FIR * TAPS), "tap");

    hash = 2166136261u;
    TIME(biquad(xa, out, N_IIR), 4, c);
    for (int i = 0; i < N_IIR; i++)
        mixf(out[i]);
    report("fbiquad", c, c * 100 / N_IIR, "sample");

    hash = 2166136261u;
    TIME(matmul(), 4, c);
    for (int i = 0; i < N_MAT; i++)
        for (int j = 0; j < N_MAT; j++)
            mixf(mc[i][j]);
    report("fmatmul", c, c * 100 / (N_MAT * N_MAT * N_MAT), "MAC");

    for (int i = 0; i < N_VEC; i++)
        xb[i] = 0.25f + 0.875f * (xa[i] + 1.0f);
    hash = 2166136261u;
    TIME(newton(xb, out, N_VEC), 4, c);
    for (int i = 0; i < N_VEC; i++)
        mixf(out[i]);
    report("fnewton", c, c * 100 / N_VEC, "sqrt");

    for (int i = 0; i < N_VEC; i++)
        xb[i] = xa[i] * 1.5707963f;
    hash = 2166136261u;
    TIME(poly(xb, out, N_VEC), 4, c);
    for (int i = 0; i < N_VEC; i++)
        mixf(out[i]);
    report("fsin", c, c * 100 / N_VEC, "sin");

    hash = 2166136261u;
    TIME(ctrl(adc, pwm, N_VEC), 4, c);
    for (int i = 0; i < N_VEC; i++)
        mix((uint16_t)pwm[i]);
    report("fctrl", c, c * 100 / N_VEC, "step");

    /* the math library (runtime/libm.c), per call over N_VEC arguments */
    for (int i = 0; i < N_VEC; i++)
        xb[i] = xa[i] * 3.0f, out[i] = 0.5f + 0.25f * (xa[i] + 1.0f);
#define LIBM(name, expr) do { hash = 2166136261u; \
        TIME(for (int i = 0; i < N_VEC; i++) out[i + N_VEC] = expr, 4, c); \
        for (int i = 0; i < N_VEC; i++) mixf(out[i + N_VEC]); \
        report(name, c, c * 100 / N_VEC, "call"); } while (0)
    LIBM("sinf", bm_sinf(xb[i]));
    LIBM("expf", bm_expf(xb[i]));
    LIBM("logf", bm_logf(out[i]));
    LIBM("atan2f", bm_atan2f(xb[i], xa[i + 1]));
    LIBM("sqrtf", bm_sqrtf(out[i]));
    /* both powf cores by name: powf itself is the float-pair one on the EF */
    LIBM("powf_d", bm___powf_d(out[i], xb[i]));
    LIBM("powf_f", bm___powf_f(out[i], xb[i]));
#undef LIBM
    return 0;
}
