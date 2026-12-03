/* _Complex: complex short (GNU) and complex float values as arguments,
 * results, array elements and struct members; add, subtract, conjugate,
 * multiply (complex float * calls __mulsc3), __real__/__imag__ as lvalues,
 * a complex-short DFT and a complex-float rotation loop. */
#include "harness.h"

typedef _Complex short cs16;
typedef _Complex float cf;

static uint32_t fb(float f) { union { float f; uint32_t u; } u = {f}; return u.u; }

#define RCS(z) do { RS16(__real__ (z)); RS16(__imag__ (z)); } while (0)
#define RCF(z) do { R32(fb(__real__ (z))); R32(fb(__imag__ (z))); } while (0)

static cs16 mk16(int16_t re, int16_t im)
{
    cs16 z;
    __real__ z = re;
    __imag__ z = im;
    return z;
}

__attribute__((noinline)) static cs16 add16(cs16 a, cs16 b) { return a + b; }
__attribute__((noinline)) static cs16 sub16(cs16 a, cs16 b) { return a - b; }
__attribute__((noinline)) static cs16 conj16(cs16 a) { return ~a; }   /* GNU: conjugate */
__attribute__((noinline)) static cs16 mul16(cs16 a, cs16 b) { return a * b; }

/* Q15 complex multiply with rounding, as in an FFT butterfly. */
static cs16 mulq15(cs16 a, cs16 b)
{
    int32_t ar = __real__ a, ai = __imag__ a, br = __real__ b, bi = __imag__ b;
    return mk16((int16_t)((ar * br - ai * bi + 0x4000) >> 15),
                (int16_t)((ar * bi + ai * br + 0x4000) >> 15));
}

__attribute__((noinline)) static cf addf(cf a, cf b) { return a + b; }
__attribute__((noinline)) static cf mulf(cf a, cf b) { return a * b; }
__attribute__((noinline)) static float normf(cf a)
{
    return __real__ a * __real__ a + __imag__ a * __imag__ a;
}

struct sample { int16_t tag; cs16 v; cf w; };

static volatile int16_t vin[16];
/* Q15 cos/sin of 2*pi*k/8. */
static const int16_t tw_re[8] = {32767, 23170, 0, -23170, -32767, -23170, 0, 23170};
static const int16_t tw_im[8] = {0, -23170, -32767, -23170, 0, 23170, 32767, 23170};

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(s16v); i += 2)
        for (unsigned j = 1; j < N_ELEMS(s16v); j += 3) {
            cs16 a = mk16(s16v[i], s16v[i + 1]), b = mk16(s16v[j], s16v[(j + 5) & 15]);
            RCS(add16(a, b));
            RCS(sub16(a, b));
            RCS(conj16(a));
            RCS(mul16(a, b));
            RCS(mulq15(a, b));
            R16(a == b);
            R16(a != conj16(a));
        }

    /* 8-point DFT of a complex-short signal, Q15 twiddles, scaled by 1/8. */
    for (unsigned i = 0; i < 16; i++)
        vin[i] = (int16_t)(s16v[i] >> 3);
    cs16 x[8], X[8];
    for (unsigned n = 0; n < 8; n++)
        x[n] = mk16(vin[2 * n], vin[2 * n + 1]);
    for (unsigned k = 0; k < 8; k++) {
        int32_t sr = 0, si = 0;
        for (unsigned n = 0; n < 8; n++) {
            cs16 p = mulq15(x[n], mk16(tw_re[(k * n) & 7], tw_im[(k * n) & 7]));
            sr += __real__ p;
            si += __imag__ p;
        }
        X[k] = mk16((int16_t)(sr >> 3), (int16_t)(si >> 3));
        RCS(X[k]);
    }

    /* __real__/__imag__ as lvalues through pointers and in structs. */
    struct sample s[3];
    for (unsigned i = 0; i < 3; i++) {
        s[i].tag = (int16_t)i;
        s[i].v = mk16(s16v[i + 5], s16v[i + 9]);
        __real__ s[i].w = (float)s16v[i + 7];
        __imag__ s[i].w = 0.5f * (float)s16v[i + 2];
    }
    for (unsigned i = 0; i < 3; i++) {
        cs16 *p = &s[i].v;
        __imag__ *p += 3;
        __real__ *p = (int16_t)(__real__ *p * 2);
        RCS(s[i].v);
        RCF(s[i].w);
        R16(s[i].tag);
    }

    /* Complex float: arithmetic, multiplication, a rotation loop. */
    static const float fv[] = {0.0f, 1.0f, -1.0f, 0.5f, -2.25f, 3.0e3f, -1.0e-3f, 7.125f};
    for (unsigned i = 0; i < 8; i++)
        for (unsigned j = 0; j < 8; j += 3) {
            cf a = fv[i] + fv[(i + 3) & 7] * 1.0fi, b = fv[j] - fv[(j + 1) & 7] * 1.0fi;
            RCF(addf(a, b));
            RCF(mulf(a, b));
            R32(fb(normf(a)));
        }
    cf rot = 0.9659258f + 0.2588190f * 1.0fi;   /* 15 degrees */
    cf z = 1.0f;
    for (int k = 0; k < 24; k++) {
        z = mulf(z, rot);
        RCF(z);
    }
    R32(fb(normf(z)));
}
