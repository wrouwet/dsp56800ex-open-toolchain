/* Timer check: does the core run at 100 MHz, and does the cycle counter
 * count core cycles? Straight-line NOPs from flash take one cycle each if
 * the flash keeps up; bench/run.py also compares the counter with the
 * host's clock while this program spins at the end. */
#include "board.h"

#ifndef WALL_SECS
#define WALL_SECS 10
#endif
#define NOP10  "nop\n nop\n nop\n nop\n nop\n nop\n nop\n nop\n nop\n nop\n"
#define NOP100 NOP10 NOP10 NOP10 NOP10 NOP10 NOP10 NOP10 NOP10 NOP10 NOP10

static uint32_t empty(void)
{
    uint32_t t0 = cycles();
    return cycles() - t0;
}

static uint32_t nops1000(void)
{
    uint32_t t0 = cycles();
    __asm__ volatile(NOP100 NOP100 NOP100 NOP100 NOP100 NOP100 NOP100 NOP100 NOP100 NOP100);
    return cycles() - t0;
}

static uint32_t loop(uint16_t n)
{
    uint32_t t0 = cycles();
    for (volatile uint16_t i = 0; i < n; i++)
        ;
    return cycles() - t0;
}

int main(void)
{
    uint32_t base, t;
    board_init();
    printf("\ntimer check: core clock %lu Hz\n", CORE_HZ);
    base = empty();
    printf("empty measurement: %lu cycles\n", base);
    t = nops1000();
    printf("1000 nops: %lu cycles (%lu after the empty measurement)\n", t, t - base);
    t = loop(10000);
    printf("10000 iterations of a volatile counter loop: %lu cycles\n", t);
    /* Spin WALL_SECS by the counter, then return (crt0 halts the core):
     * bench/run.py compares two such runs with its own clock. */
    t = cycles();
    while (cycles() - t < WALL_SECS * CORE_HZ)
        ;
    printf("wall check: %lu cycles\n", cycles());
    return 0;
}
