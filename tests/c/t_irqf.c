/* Interrupts and floating point: the PIT0 handler (__attribute__((interrupt)))
 * does float arithmetic while main keeps float accumulators live across
 * loops. On the DSP56800EF both use the F registers, so the handler must
 * save and restore the ones it touches, and the FPCSR: the handler's
 * inexact division must not show in main's flags (EF only: on the EX the
 * same code runs in soft float). The main results must match the host's
 * bit for bit. */
#include "harness.h"
#ifdef __DSP56800EF__
#include "../../include/dsc_efpu.h"
#endif

static volatile uint16_t ticks;
static volatile float hf;

#ifdef __DSC__
#define REG(a) (*(volatile uint16_t *)((unsigned long)(a) * 2))
#define PIT0_CTRL 0xE100
#define PIT0_MOD  0xE101
#define SIM_PCE2  0xE40E
#define INTC_IPR10 0xE30A
#define INTC_VBA  0xE30D

__attribute__((interrupt)) void __vec_95(void)   /* PIT0 roll-over */
{
    REG(PIT0_CTRL) &= ~0x0004;          /* clear PRF */
    ticks++;
    float a = hf, b = (float)ticks;
    hf = a * 0.75f + b * 0.125f - 1.5f / (b + 1.0f);
}

static void irq_start(void)
{
    REG(SIM_PCE2) |= 0x0008;
    REG(INTC_VBA) = 0;
    REG(INTC_IPR10) = (REG(INTC_IPR10) & ~0x3000) | 0x1000;
    REG(PIT0_MOD) = 10000;             /* well above the handler in soft float */
    REG(PIT0_CTRL) = 0x0003;
    __asm__ volatile("bfclr #$0300,SR");
}

static void irq_stop(void)
{
    __asm__ volatile("bfset #$0300,SR");
    REG(PIT0_CTRL) = 0;
}
#else
static void irq_start(void) {}
static void irq_stop(void) { ticks = 1000; hf = 1.0f; }
#endif

static float xs[64], ys[64];

static uint32_t bits(float f)
{
    union { float f; uint32_t u; } u = {f};
    return u.u;
}

void run_tests(void)
{
    for (int i = 0; i < 64; i++) {
        xs[i] = (float)(i * 37 % 64 - 32) * 0.03125f;
        ys[i] = (float)(i * 11 % 64 - 30) * 0.0625f;
    }
    irq_start();
    for (int round = 0; round < 8; round++) {
        /* several accumulators live in F registers through the loop */
        float s0 = 0.0f, s1 = 1.0f, s2 = -0.5f, s3 = 0.25f;
        for (int k = 0; k < 10; k++)
            for (int i = 0; i < 64; i += 4) {
                s0 = xs[i] * ys[i] + s0;
                s1 = s1 * 0.999f + xs[i + 1] * ys[i + 1];
                s2 = s2 - xs[i + 2] * 0.5f;
                s3 = (s3 + ys[i + 3]) * 0.5f;
            }
        R32(bits(s0));
        R32(bits(s1));
        R32(bits(s2));
        R32(bits(s3 + (float)round));
    }
#ifdef __DSP56800EF__
    /* exact additions while interrupts come: no inexact flag may appear */
    efpu_clear_flags();
    uint16_t t0 = ticks;
    volatile float acc = 0.0f;
    for (int i = 0; i < 6000; i++)
        acc = acc + 1.0f;
    R16(!(efpu_flags() & EFPU_INEXACT) && ticks != t0);
#else
    R16(1);
#endif
    irq_stop();
    R16(ticks > 1);
    R16(hf > 0.0f);
}
