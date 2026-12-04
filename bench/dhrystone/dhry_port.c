/* Dhrystone 2.1 on the board: dhry_1.c and dhry_2.c are fetched unchanged
 * (bench/run.py; github.com/sifive/benchmark-dhrystone at a fixed commit)
 * and built separately, as Dhrystone's rules ask, with -DMSC_CLOCK and
 * dhry_1.c's main renamed. This file supplies clock() from the cycle
 * counter, malloc for Dhrystone's two records, and a main that prints the
 * cycle count; bench/run.py computes DMIPS from it (1757 Dhrystones per
 * second = 1 DMIPS) and checks Dhrystone's "should be" values. */
#include <stdint.h>
#include "board.h"

#undef main     /* -Dmain=dhry_main renames dhry_1.c's main, not this one */

extern long Begin_Time, End_Time, User_Time;
int dhry_main(void);

long clock(void) { return (long)cycles(); }

/* Two records of a few dozen bytes. */
static long pool[64];
static unsigned used;
char *malloc(unsigned long n)
{
    char *p = (char *)pool + used;
    used += (unsigned)((n + 3) & ~3ul);
    return used <= sizeof pool ? p : 0;
}

int main(void)
{
    board_init();
    dhry_main();
    printf("Dhrystone cycles: %ld for %d runs\n", End_Time - Begin_Time, DHRY_ITERS);
    return 0;
}
