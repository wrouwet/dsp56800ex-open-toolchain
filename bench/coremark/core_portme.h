/* CoreMark port for the MC56F83789 (DSP56800EX), clang DSC backend.
 * Follows the structure of CoreMark's barebones/core_portme.h (Copyright 2018
 * EEMBC, Apache License 2.0). The CoreMark sources themselves are fetched by
 * bench/run.py and not modified. */
#ifndef CORE_PORTME_H
#define CORE_PORTME_H
#include <stddef.h>

#define HAS_FLOAT 0             /* soft float only: keep it out of the timing */
#define HAS_TIME_H 0
#define USE_CLOCK 0
#define HAS_STDIO 0
#define HAS_PRINTF 1            /* runtime/printf.c, to the UART and a RAM log */
int printf(const char *fmt, ...);

#ifndef COMPILER_VERSION
#define COMPILER_VERSION "clang " __clang_version__ " (DSC backend)"
#endif
#ifndef COMPILER_FLAGS
#define COMPILER_FLAGS FLAGS_STR
#endif
#define MEM_LOCATION "STATIC"

/* int is 16 bits and pointers are 32 bits on this target. */
typedef signed short   ee_s16;
typedef unsigned short ee_u16;
typedef signed long    ee_s32;
typedef unsigned char  ee_u8;
typedef unsigned long  ee_u32;
typedef ee_u32         ee_ptr_int;
typedef size_t         ee_size_t;
typedef ee_u32         ee_f32;  /* unused without HAS_FLOAT */

/* Round up to 4 bytes through char *, which is a byte address in every DSC
 * data model (with word pointers for other types, an integer round trip of
 * a non-char pointer would mix word and byte addresses). */
#define align_mem(x) \
    (void *)((char *)(x) + ((4 - ((ee_ptr_int)(char *)(x) & 3)) & 3))

#define CORETIMETYPE ee_u32
typedef ee_u32 CORE_TICKS;      /* core cycles (100 MHz) */

#ifndef ITERATIONS
#define ITERATIONS 0            /* 0: calibrate to run at least 10 s */
#endif
#define SEED_METHOD SEED_VOLATILE
#define MEM_METHOD MEM_STATIC
#define MULTITHREAD 1
#define USE_PTHREAD 0
#define USE_FORK 0
#define USE_SOCKET 0
#define MAIN_HAS_NOARGC 1
#define MAIN_HAS_NORETURN 0

extern ee_u32 default_num_contexts;

typedef struct CORE_PORTABLE_S {
    ee_u8 portable_id;
} core_portable;

void portable_init(core_portable *p, int *argc, char *argv[]);
void portable_fini(core_portable *p);

#if !defined(PROFILE_RUN) && !defined(PERFORMANCE_RUN) && !defined(VALIDATION_RUN)
#if (TOTAL_DATA_SIZE == 1200)
#define PROFILE_RUN 1
#elif (TOTAL_DATA_SIZE == 2000)
#define PERFORMANCE_RUN 1
#else
#define VALIDATION_RUN 1
#endif
#endif

#endif
