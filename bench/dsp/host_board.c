/* Host stand-in for bench/board.c, to compute the expected checksums of a
 * benchmark with gcc: no timing, printf from the C library. */
#include <stdint.h>
#include <stdio.h>
void board_init(void) {}
uint32_t cycles(void) { return 0; }
