/* Minimal <time.h> for Dhrystone's MSC_CLOCK timing: clock() counts core
 * cycles (bench/board.c), so CLK_TCK (Dhrystone's HZ) is the core clock. */
#ifndef DHRY_PORT_TIME_H
#define DHRY_PORT_TIME_H
typedef long clock_t;
#define CLK_TCK 100000000L
clock_t clock(void);
#endif
