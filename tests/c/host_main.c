/* Host side of the harness: print the results, one per line. */
#include <stdio.h>
#include "harness.h"

void result(uint32_t v, int line) { printf("%d %08x\n", line, (unsigned)v); }

int main(void)
{
    run_tests();
    return 0;
}
