/* C symbols spelled like DSC registers: dsc-as once refused "jsr c0"
 * because c0 looked like register C0. Functions, globals, arrays and a
 * function pointer named after registers, called and addressed. */
#include "harness.h"

int16_t a1 = 11, x0 = 22, n = 33, sp[4] = {1, 2, 3, 4};
int32_t pc = 0x12345678;
volatile int16_t omr;
static int16_t r2[4] = {5, 6, 7, 8};

__attribute__((noinline)) int16_t c0(int16_t v) { return v + a1; }
__attribute__((noinline)) int16_t la(int16_t v) { return v * x0 - n; }
__attribute__((noinline)) int32_t c10(int32_t v) { return v ^ pc; }
__attribute__((noinline)) static int16_t y(const int16_t *p) { return p[0] + p[3]; }
int16_t (*const r0)(int16_t) = la;

void run_tests(void)
{
    unsigned i;
    for (i = 0; i < 16; i++) {
        RS16(c0(s16v[i]));
        RS16(r0(s16v[i]));
        R32(c10(s32v[i]));
    }
    omr = 7;
    a1 += omr;
    RS16(c0(1));
    RS16(y(r2));
    RS16(y(sp) + sp[2]);
    R32((uint32_t)(uintptr_t)&n != (uint32_t)(uintptr_t)&x0);
    n = la(2);
    RS16(n);
}
