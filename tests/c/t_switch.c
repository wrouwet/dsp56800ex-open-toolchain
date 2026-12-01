/* switch: dense (lookup tables / branch trees), sparse, fallthrough, chars. */
#include "harness.h"

__attribute__((noinline)) static int16_t dense(int16_t x)
{
    switch (x) {
    case 0: return 7;
    case 1: return -3;
    case 2: return 100;
    case 3: return 55;
    case 4: return -1000;
    case 5: return 1;
    case 6: return 2;
    case 7: return 3;
    case 8: return 4;
    case 9: return 99;
    default: return 0;
    }
}

__attribute__((noinline)) static uint16_t fall(uint16_t x)
{
    uint16_t r = 0;
    switch (x & 7) {
    case 7: r += 1;
    /* fall through */
    case 6: r += 2;
    /* fall through */
    case 5: r += 4;
        break;
    case 4: r += 8;
    /* fall through */
    case 3: r += 16;
    /* fall through */
    default: r += 32;
    }
    return r;
}

__attribute__((noinline)) static int32_t sparse(int32_t x)
{
    switch (x) {
    case -100000: return 1;
    case -1: return 2;
    case 0: return 3;
    case 65535: return 4;
    case 65536: return 5;
    case 0x12345678: return 6;
    case 1000000: return 7;
    default: return -1;
    }
}

__attribute__((noinline)) static int16_t ch(char c)
{
    switch (c) {
    case 'a': case 'e': case 'i': case 'o': case 'u': return 1;
    case ' ': return 2;
    case '0' ... '9': return 3;
    default: return 0;
    }
}

void run_tests(void)
{
    for (int16_t x = -2; x < 12; x++)
        RS16(dense(x));
    for (uint16_t x = 0; x < 9; x++)
        R16(fall(x));
    for (unsigned i = 0; i < N_ELEMS(s32v); i++)
        R32(sparse(s32v[i]));
    R32(sparse(-100000));
    R32(sparse(1000000));
    R32(sparse(65535));
    const char *s = "Hello, audio 2026!";
    for (unsigned i = 0; s[i]; i++)
        RS16(ch(s[i]));
}
