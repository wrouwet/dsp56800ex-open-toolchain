/* Branches inside DO loops (tests/c/t_dobranch.asm, docs/hardware-findings.md
 * 14): a branch taken to LA - k, every iteration or every other one; each
 * must count n iterations. The host models them. */
#include "harness.h"

#ifdef __DSC__
#define D(f, k) int16_t f(int16_t n);
#else
#define D(f, k) static int16_t f(int16_t n) { return n; }
#endif
D(v_take0, 0)
D(v_take1, 1)
D(v_take2, 2)
D(v_take3, 3)
D(v_take4, 4)
D(v_alt0, 5)
D(v_alt1, 6)
D(v_alt2, 7)
D(v_alt3, 8)
D(v_alt4, 9)
D(v_alt5, 10)
D(v_altd1, 11)
D(v_altd2, 12)
D(v_altd3, 13)
D(v_altd4, 14)
static volatile int16_t cnt[] = {5, 1, 3, 8, 2, 7, 16};

void run_tests(void)
{
    for (int i = 0; i < (int)N_ELEMS(cnt); i++) {
        int16_t n = cnt[i];
        RS16(v_take0(n));
        RS16(v_take1(n));
        RS16(v_take2(n));
        RS16(v_take3(n));
        RS16(v_take4(n));
        RS16(v_alt0(n));
        RS16(v_alt1(n));
        RS16(v_alt2(n));
        RS16(v_alt3(n));
        RS16(v_alt4(n));
        RS16(v_alt5(n));
        RS16(v_altd1(n));
        RS16(v_altd2(n));
        RS16(v_altd3(n));
        RS16(v_altd4(n));
    }
}
