/* CoreMark port for the MC56F83789: timing with the 32-bit cycle counter of
 * bench/board.c (100 MHz, wraps after 42.9 s; a CoreMark run takes 10-20 s).
 * Structure after CoreMark's barebones/core_portme.c (Copyright 2018 EEMBC,
 * Apache License 2.0). */
#include "coremark.h"
#include "core_portme.h"
#include "board.h"

#if VALIDATION_RUN
volatile ee_s32 seed1_volatile = 0x3415;
volatile ee_s32 seed2_volatile = 0x3415;
volatile ee_s32 seed3_volatile = 0x66;
#endif
#if PERFORMANCE_RUN
volatile ee_s32 seed1_volatile = 0x0;
volatile ee_s32 seed2_volatile = 0x0;
volatile ee_s32 seed3_volatile = 0x66;
#endif
#if PROFILE_RUN
volatile ee_s32 seed1_volatile = 0x8;
volatile ee_s32 seed2_volatile = 0x8;
volatile ee_s32 seed3_volatile = 0x8;
#endif
volatile ee_s32 seed4_volatile = ITERATIONS;
volatile ee_s32 seed5_volatile = 0;

static CORETIMETYPE start_time_val, stop_time_val;

void start_time(void)
{
    start_time_val = cycles();
}

void stop_time(void)
{
    stop_time_val = cycles();
}

CORE_TICKS get_time(void)
{
    return stop_time_val - start_time_val;
}

secs_ret time_in_secs(CORE_TICKS ticks)
{
    return ticks / CORE_HZ;
}

ee_u32 default_num_contexts = 1;

void portable_init(core_portable *p, int *argc, char *argv[])
{
    (void)argc;
    (void)argv;
    board_init();
    if (sizeof(ee_ptr_int) != sizeof(ee_u8 *))
        printf("ERROR! ee_ptr_int must hold a pointer\n");
    if (sizeof(ee_u32) != 4)
        printf("ERROR! ee_u32 must be 32 bits\n");
    p->portable_id = 1;
}

void portable_fini(core_portable *p)
{
    p->portable_id = 0;
}
