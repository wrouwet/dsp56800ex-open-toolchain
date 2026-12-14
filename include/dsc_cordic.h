/* The DSP56800EF CORDIC engine from C (clang -mcpu=56800ef), and the same
 * functions in portable C for other targets (the EX, the host).
 *
 * Values are Q5.27 (int32_t, 1.0 = 1 << 27, range -16 .. 16). Circular
 * angles are in units of pi (0.5 = pi/2), hyperbolic ones in radians.
 * Every function is one CORDIC run of CRD_ITERS iterations (24: about
 * 2^-22 absolute error inside the stated ranges).
 *
 * The C version is the textbook algorithm that tools/isa/cordic.py also
 * simulates (shifts rounded toward minus infinity, rounded angle tables,
 * hyperbolic iterations 4 and 13 twice); how the silicon rounds isn't
 * documented, so on real hardware the last bits may differ.
 *
 * The CORDIC registers are not saved by the compiler: an interrupt
 * handler that uses the CORDIC must save and restore CX, CY, CZ and CDC. */
#ifndef DSC_CORDIC_H
#define DSC_CORDIC_H
#include <stdint.h>

#define CRD_ITERS       24
#define CRD_Q27(x)      ((int32_t)((x) * 134217728.0 + ((x) < 0 ? -0.5 : 0.5)))
#define CRD_ONE         ((int32_t)1 << 27)
#define CRD_INV_KN      0x04DBA76DL     /* 1 / circular gain, Q5.27 */
#define CRD_INV_LN      0x09A8F439L     /* 1 / hyperbolic gain */

/* CDC: hyperbolic, vectoring, iterations, start */
#define CRD_CDC(miu, t) ((int32_t)(miu) << 14 | (int32_t)(t) << 13 | CRD_ITERS << 8 | 1)

#ifdef __DSP56800EF__
static inline void crd_run(int32_t *x, int32_t *y, int32_t *z, int32_t cdc)
{
    __asm__ volatile("crdpld %0,CX" : : "r"(*x));
    __asm__ volatile("crdpld %0,CY" : : "r"(*y));
    __asm__ volatile("crdpld %0,CZ" : : "r"(*z));
    __asm__ volatile("crdpld %0,CDC" : : "r"(cdc));
    __asm__ volatile("crdpst CX,%0" : "=r"(*x));        /* waits for the run */
    __asm__ volatile("crdpst CY,%0" : "=r"(*y));
    __asm__ volatile("crdpst CZ,%0" : "=r"(*z));
}
#else
static const int32_t crd_atan_pi_[CRD_ITERS] = {
    33554432, 19808338, 10466182, 5312797, 2666708, 1334654, 667490, 333765, 166885, 83443, 41722,
    20861, 10430, 5215, 2608, 1304, 652, 326, 163, 81, 41, 20, 10, 5};
/* i = 1 .. 22: the hyperbolic shifts of 24 iterations */
static const int32_t crd_atanh_[23] = {
    0, 73726623, 34280927, 16865426, 8399556, 4195670, 2097323, 1048597, 524291, 262144, 131072,
    65536, 32768, 16384, 8192, 4096, 2048, 1024, 512, 256, 128, 64, 32};

static inline void crd_run(int32_t *px, int32_t *py, int32_t *pz, int32_t cdc)
{
    int32_t x = *px, y = *py, z = *pz;
    int16_t hyp = cdc >> 14 & 1, vec = cdc >> 13 & 1, n = cdc >> 8 & 31;
    int16_t i = hyp, rep = 0;
    for (int16_t k = 0; k < n; k++) {
        int16_t up = vec ? y < 0 : z >= 0;
        int32_t xs = x >> i, ys = y >> i;
        if (hyp) {
            int32_t a = crd_atanh_[i];
            x = (int32_t)(up ? (uint32_t)x + (uint32_t)ys : (uint32_t)x - (uint32_t)ys);
            y = (int32_t)(up ? (uint32_t)y + (uint32_t)xs : (uint32_t)y - (uint32_t)xs);
            z = (int32_t)(up ? (uint32_t)z - (uint32_t)a : (uint32_t)z + (uint32_t)a);
            if ((i == 4 || i == 13) && !rep)
                rep = 1;                            /* the same shift once more */
            else {
                rep = 0;
                i++;
            }
        } else {
            x = (int32_t)(up ? (uint32_t)x - (uint32_t)ys : (uint32_t)x + (uint32_t)ys);
            y = (int32_t)(up ? (uint32_t)y + (uint32_t)xs : (uint32_t)y - (uint32_t)xs);
            z = (int32_t)(up ? (uint32_t)z - (uint32_t)crd_atan_pi_[i] : (uint32_t)z + (uint32_t)crd_atan_pi_[i]);
            i++;
        }
    }
    *px = x, *py = y, *pz = z;
}
#endif

/* (a b) >> 27, rounded toward minus infinity */
static inline int32_t crd_mul(int32_t a, int32_t b)
{
    return (int32_t)((int64_t)a * b >> 27);
}

/* sin and cos of a pi (a in -1 .. 1, folded to -0.5 .. 0.5) */
static inline void crd_sincos(int32_t a, int32_t *s, int32_t *c)
{
    int16_t neg = 0;
    if (a > CRD_ONE / 2) {
        a = CRD_ONE - a;
        neg = 1;
    } else if (a < -CRD_ONE / 2) {
        a = -CRD_ONE - a;
        neg = 1;
    }
    int32_t x = CRD_INV_KN, y = 0, z = a;
    crd_run(&x, &y, &z, CRD_CDC(0, 0));
    *s = y;
    *c = neg ? -x : x;
}

/* atan2(y, x) / pi (-1 .. 1) and, if m is not null, the magnitude
 * sqrt(x^2 + y^2); |x|, |y| below 4 */
static inline int32_t crd_atan2(int32_t y, int32_t x, int32_t *m)
{
    int16_t left = x < 0;
    int32_t cx = left ? -x : x, cy = y, z = 0;
    crd_run(&cx, &cy, &z, CRD_CDC(0, 1));
    if (m)
        *m = crd_mul(cx, CRD_INV_KN);
    if (left)
        z = (y < 0 ? -CRD_ONE : CRD_ONE) - z;
    return z;
}

/* sinh and cosh of a (a in -1 .. 1); exp(a) = cosh + sinh */
static inline void crd_sinhcosh(int32_t a, int32_t *sh, int32_t *ch)
{
    int32_t x = CRD_INV_LN, y = 0, z = a;
    crd_run(&x, &y, &z, CRD_CDC(1, 0));
    *sh = y;
    *ch = x;
}

static inline int32_t crd_exp(int32_t a)
{
    int32_t s, c;
    crd_sinhcosh(a, &s, &c);
    return c + s;
}

/* atanh(a), a in -0.8069 .. 0.8069 */
static inline int32_t crd_atanh(int32_t a)
{
    int32_t x = CRD_ONE, y = a, z = 0;
    crd_run(&x, &y, &z, CRD_CDC(1, 1));
    return z;
}

/* sqrt(v) and ln(v) for v in 0.11 .. 9.35 (one run gives both) */
static inline int32_t crd_sqrtln(int32_t v, int32_t *ln)
{
    int32_t x = (v + CRD_ONE) >> 1, y = (v - CRD_ONE) >> 1, z = 0;
    crd_run(&x, &y, &z, CRD_CDC(1, 1));
    if (ln)
        *ln = z * 2;
    return crd_mul(x, CRD_INV_LN);
}
#endif
