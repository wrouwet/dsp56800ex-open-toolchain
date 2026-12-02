/* Interrupts with a C handler: __attribute__((interrupt)) on the vector
 * function itself (no assembly wrapper): the compiler saves what the
 * handler uses and returns with RTI. PIT0 fires every ~400 bus clocks while
 * the main code computes; results must match the host's. The handler also
 * multiplies and accumulates, to clobber more registers. */
#include "harness.h"

static volatile uint16_t ticks;
static volatile int32_t hacc;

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
    hacc += (int32_t)ticks * 7 - (hacc >> 3);
}

static void irq_start(void)
{
    REG(SIM_PCE2) |= 0x0008;            /* PIT0 clock */
    REG(INTC_VBA) = 0;                  /* vectors at P:0 */
    REG(INTC_IPR10) = (REG(INTC_IPR10) & ~0x3000) | 0x1000;   /* PIT0: level 1 */
    REG(PIT0_MOD) = 400;
    REG(PIT0_CTRL) = 0x0003;            /* PRIE | CNT_EN, prescaler 1 */
    __asm__ volatile("bfclr #$0300,SR");   /* unmask interrupts */
}

static void irq_stop(void)
{
    __asm__ volatile("bfset #$0300,SR");
    REG(PIT0_CTRL) = 0;
}
#else
static void irq_start(void) {}
static void irq_stop(void) { ticks = 1000; hacc = 1; }
#endif

static uint8_t data[200];

static uint32_t crc32(const uint8_t *p, unsigned n)
{
    uint32_t crc = 0xFFFFFFFF;
    while (n--) {
        crc ^= *p++;
        for (int k = 0; k < 8; k++)
            crc = (crc >> 1) ^ (0xEDB88320 & (0 - (crc & 1)));
    }
    return ~crc;
}

static int64_t mix(int64_t a, int32_t b, int16_t c)
{
    return a * 3 + (int64_t)b * c - (a >> 5);
}

void run_tests(void)
{
    for (unsigned i = 0; i < sizeof data; i++)
        data[i] = (uint8_t)(i * 37 + 11);
    irq_start();
    for (unsigned round = 0; round < 6; round++) {
        R32(crc32(data, sizeof data - round * 20));
        int64_t m = s32v[round];
        for (unsigned k = 0; k < 40; k++)
            m = mix(m, s32v[(k + round) & 15], s16v[k & 15]);
        R32(m);
        R32(m >> 32);
    }
    irq_stop();
    R16(ticks > 100);
    R16(hacc != 0);
}
