/* X:(Rn+N) addressing, measured: word and long loads and stores with the
 * index in N (the compiler uses it for accesses at a loop-invariant
 * distance, e.g. the two halves of an FFT butterfly). Word accesses address
 * Rn + N; long accesses address Rn + 2 * N (N counts longs, like the encoded
 * offset of X:(Rn+xxxx)). The host computes the same in C. */
#include "harness.h"

#ifdef __DSC__
#define ON_DSC 1
#else
#define ON_DSC 0
#endif

static volatile uint16_t buf[32];

static uint16_t load_w(const volatile uint16_t *p, int16_t n)
{
#if ON_DSC
    register uint16_t v __asm__("y0");
    register int32_t nn __asm__("a") = n;
    const volatile uint16_t *q = p;
    __asm__ volatile("lsra %1\n\tmove.l A10,N\n\tmove.w X:(%1+N),Y0"
                     : "=r"(v), "+a"(q) : "r"(nn) : "memory");
    return v;
#else
    return p[n];
#endif
}

static uint32_t load_l(const volatile uint16_t *p, int16_t n)
{
#if ON_DSC
    register uint32_t v __asm__("b");
    register int32_t nn __asm__("a") = n;
    const volatile uint16_t *q = p;
    __asm__ volatile("lsra %1\n\tmove.l A10,N\n\tmove.l X:(%1+N),B"
                     : "=r"(v), "+a"(q) : "r"(nn) : "memory");
    return v;
#else
    return p[2 * n] | (uint32_t)p[2 * n + 1] << 16;
#endif
}

static void store_l(volatile uint16_t *p, int16_t n, uint32_t v)
{
#if ON_DSC
    register uint32_t vv __asm__("b") = v;
    register int32_t nn __asm__("a") = n;
    volatile uint16_t *q = p;
    __asm__ volatile("lsra %0\n\tmove.l A10,N\n\tmove.l B10,X:(%0+N)"
                     : "+a"(q) : "r"(nn), "r"(vv) : "memory");
#else
    p[2 * n] = (uint16_t)v;
    p[2 * n + 1] = (uint16_t)(v >> 16);
#endif
}

void run_tests(void)
{
    for (unsigned i = 0; i < 32; i++)
        buf[i] = (uint16_t)(0x1100 + i);
    for (int16_t n = 0; n < 8; n++)
        R16(load_w(buf + 4, n));
    for (int16_t n = -4; n < 8; n++)
        R32(load_l(buf + 8, n));
    store_l(buf + 16, 4, 0xCAFEBABEu);
    store_l(buf + 16, -3, 0x12345678u);
    for (unsigned i = 0; i < 32; i++)
        R16(buf[i]);
}
