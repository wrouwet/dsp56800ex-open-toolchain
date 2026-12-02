/* 32-bit constants near the assembler's short-form edges: dsc-as used to
 * encode $00FF8000..$00FFFFFF loaded into an accumulator in the 16-bit
 * sign-extended form, giving $FFFFxxxx. Constants as masks, addends and
 * compare operands, and returned directly. */
#include "harness.h"

static uint32_t k0(void) { return 0x00FFFF00ul; }
static uint32_t k1(void) { return 0x00FF8000ul; }
static uint32_t k2(void) { return 0x00FFFFFFul; }
static uint32_t k3(void) { return 0x00800000ul; }
static uint32_t k4(void) { return 0x007FFFFFul; }
static uint32_t k5(void) { return 0xFFFF8000ul; }
static uint32_t k6(void) { return 0x0000FFFFul; }
static uint32_t k7(void) { return 0x00008000ul; }
static int32_t k8(void) { return -32768; }
static int32_t k9(void) { return -32769; }
static uint32_t (*const ks[])(void) = {k0, k1, k2, k3, k4, k5, k6, k7};

void run_tests(void)
{
    unsigned i, j;
    for (i = 0; i < N_ELEMS(ks); i++) R32(ks[i]());
    R32(k8());
    R32(k9());
    for (i = 0; i < 16; i++) {
        uint32_t v = u32v[i];
        R32(v & 0x00FFFF00ul);
        R32(v + 0x00FFFFFFul);
        R32(v ^ 0x00FF8000ul);
        R32(v | 0x00800000ul);
        R16(v < 0x00FFFFF0ul);
        R16(v == 0x00FFFFFFul);
        R32(v * 0x00FF0001ul);
    }
    for (i = 0, j = 0; i < 16; i++) j += (s32v[i] > (int32_t)0x00FF8000l) + (s32v[i] < -0x10000l);
    R16(j);
}
