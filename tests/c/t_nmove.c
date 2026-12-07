/* The N register through memory with MOVE.L, as interrupt handlers save it
 * (tests/c/t_nmove.asm): store with X:(SP-k) and absolute addresses, load
 * back, and the plain moveu.w N / tfra path for reference. The host
 * computes what a working round trip gives. */
#include "harness.h"

#ifdef __DSC__
uint32_t n_store_sp(uint16_t v);
uint32_t n_load_sp(uint32_t x);
uint32_t n_store_abs(uint16_t v);
uint32_t n_load_abs(uint32_t x);
uint32_t n_copy_r0(uint16_t v);
#else
static uint32_t n_store_sp(uint16_t v) { return v; }
static uint32_t n_load_sp(uint32_t x) { return x & 0xFFFFFF; }
static uint32_t n_store_abs(uint16_t v) { return v; }
static uint32_t n_load_abs(uint32_t x) { return x & 0xFFFFFF; }
static uint32_t n_copy_r0(uint16_t v) { return v; }
#endif

void run_tests(void)
{
    static const uint16_t v[] = {0, 1, 7, 0x1234, 0x7fff, 0x8000, 0xffff};
    for (unsigned i = 0; i < N_ELEMS(v); i++) {
        R32(n_copy_r0(v[i]));
        R32(n_store_sp(v[i]));
        R32(n_store_abs(v[i]));
    }
    static const uint32_t x[] = {0, 5, 0x1234, 0x00ffff, 0x010000, 0x123456, 0x7fffff};
    for (unsigned i = 0; i < N_ELEMS(x); i++) {
        R32(n_load_sp(x[i]));
        R32(n_load_abs(x[i]));
    }
}
