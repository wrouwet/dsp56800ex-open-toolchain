/* Differential test harness: the same test source runs on the host (gcc)
 * and on the MC56F83789 (clang --target=dsc); tests/c/run.py compares the
 * recorded results.
 *
 * Inputs come from volatile tables so the compiler can't fold them. Every
 * result is cast to its type before recording, so int width (32 bits on the
 * host, 16 on the DSC) doesn't matter. */
#ifndef HARNESS_H
#define HARNESS_H
#include <stdint.h>

void result(uint32_t v, int line);
void run_tests(void);

#define R8(x)   result((uint8_t)(x), __LINE__)
#define RS8(x)  result((uint32_t)(int32_t)(int8_t)(x), __LINE__)
#define R16(x)  result((uint16_t)(x), __LINE__)
#define RS16(x) result((uint32_t)(int32_t)(int16_t)(x), __LINE__)
#define R32(x)  result((uint32_t)(x), __LINE__)

#define N_ELEMS(a) (sizeof(a) / sizeof((a)[0]))

/* Interesting values for each width. */
static volatile const uint16_t u16v[] = {0, 1, 2, 3, 7, 0x7f, 0x80, 0xff, 0x100, 0x1234,
                                         0x7ffe, 0x7fff, 0x8000, 0x8001, 0xfffe, 0xffff};
static volatile const int16_t s16v[] = {0, 1, -1, 2, -2, 5, -7, 100, -100, 0x1234,
                                        -0x1234, 32767, -32767, -32768, 255, -256};
static volatile const uint32_t u32v[] = {0, 1, 2, 0xffff, 0x10000, 0x12345678, 0x7fffffff,
                                         0x80000000, 0x80000001, 0xfffffffe, 0xffffffff,
                                         0x00ff00ff, 0xdeadbeef, 100000, 65535, 3};
static volatile const int32_t s32v[] = {0, 1, -1, 2, -2, 1000, -1000, 0x12345678,
                                        -0x12345678, 0x7fffffff, -0x7fffffff,
                                        (int32_t)0x80000000, 65536, -65536, 32768, -32769};
static volatile const uint8_t u8v[] = {0, 1, 2, 0x7f, 0x80, 0x81, 0xfe, 0xff};
static volatile const int8_t s8v[] = {0, 1, -1, 127, -128, -127, 5, -5};

#endif
