/* Target side of the harness: results go to RAM, read back by the probe. */
#include "harness.h"

#define MAX_RESULTS 2400
#define DSC_TRACE ((volatile uint16_t *)(0x5F00UL * 2))

volatile uint16_t results[2 * MAX_RESULTS];
volatile uint16_t n_results;
volatile uint16_t test_done;

void result(uint32_t v, int line)
{
    uint16_t n = n_results;
    if (n < MAX_RESULTS) {
        results[2 * n] = (uint16_t)v;
        results[2 * n + 1] = (uint16_t)(v >> 16);
    }
    n_results = n + 1;
    /* Progress outside .bss (crt0 clears .bss), to locate crashes. */
    DSC_TRACE[0] = n + 1;
    DSC_TRACE[1] = (uint16_t)line;
}

int main(void)
{
    run_tests();
    test_done = 0xD0E5;
    for (;;)
        ;
}
