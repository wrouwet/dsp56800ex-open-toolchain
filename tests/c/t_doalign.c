/* DO loops entered right after a conditional branch (tests/c/t_doalign.asm,
 * docs/hardware-findings.md 13): each must count its iterations (n, or 0 for
 * n < 1); the host models them. */
#include "harness.h"

#ifdef __DSC__
#define D(f) int16_t f(int16_t n);
#else
#define D(f) static int16_t f(int16_t n) { return n < 1 ? 0 : n; }
#endif
D(v_blt_do)
D(v_blt_nop)
D(v_blt_asra)
D(v_beq_asra)
D(v_blt_asra_nop)
D(v_asra)
static volatile int16_t cnt[] = {5, 1, 3, 0};

void run_tests(void)
{
    for (int i = 0; i < 4; i++) {
        int16_t n = cnt[i];
        RS16(v_blt_do(n));
        RS16(v_blt_nop(n));
        RS16(v_blt_asra(n));
        RS16(v_beq_asra(n));
        RS16(v_blt_asra_nop(n));
        RS16(v_asra(n));
    }
}
