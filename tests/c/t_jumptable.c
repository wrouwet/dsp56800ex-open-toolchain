/* Dense switches whose cases do work (jump tables: a table of code labels
 * in .rodata and JMP (N)): an opcode interpreter, a switch on a 32-bit
 * value, a switch with an offset base, fall-through cases, and nested
 * switches. */
#include "harness.h"

static int32_t acc;
static int16_t calls;

static void __attribute__((noinline)) bump(int16_t k) { acc += k; calls++; }

static int32_t interp(const uint8_t *code, int n)
{
    int32_t r = 1;
    for (int pc = 0; pc < n; pc++) {
        switch (code[pc]) {
        case 0: r += 3; break;
        case 1: r *= 5; break;
        case 2: r -= 7; break;
        case 3: r ^= 0x55; break;
        case 4: r <<= 2; break;
        case 5: r >>= 1; break;
        case 6: bump((int16_t)r); break;
        case 7: r = -r; break;
        case 8: r += code[++pc]; break;
        case 9: r = r * r % 10007; break;
        default: r += 1000; break;
        }
    }
    return r;
}

static int16_t big(int32_t v)
{
    switch (v) {
    case 100000: return 1;
    case 100001: bump(2); return 2;
    case 100002: return 3;
    case 100003: bump(4); /* fall through */
    case 100004: return 5;
    case 100005: return (int16_t)(calls + 6);
    case 100006: bump(7); return 7;
    case 100007: return 8;
    default: return -1;
    }
}

static int16_t letters(char c)
{
    int16_t r = 0;
    switch (c) {
    case 'a': case 'e': case 'i': case 'o': case 'u': r = 1; break;
    case 'b': bump(1); r = 2; break;
    case 'c': r = 3; /* fall through */
    case 'd': r += 4; break;
    case 'f': bump(10); break;
    case 'g': r = (int16_t)acc; break;
    case 'h': r = -8; break;
    default: r = 99;
    }
    return r;
}

static int16_t nested(int a, int b)
{
    switch (a) {
    case 0:
        switch (b) { case 0: return 1; case 1: return 2; case 2: bump(3); return 3; case 3: return 4; case 4: return 5; default: return 6; }
    case 1: return 10;
    case 2: bump(20); return 20;
    case 3:
        switch (b) { case 0: return 30; case 1: bump(31); return 31; case 2: return 32; case 3: return 33; case 4: return 34; default: return 35; }
    case 4: return 40;
    case 5: return 50;
    default: return -1;
    }
}

void run_tests(void)
{
    static const uint8_t prog[] = {0, 1, 4, 6, 2, 3, 9, 6, 8, 200, 5, 7, 6, 12, 9, 1, 1, 6};
    R32(interp(prog, sizeof prog));
    R32(acc);
    RS16(calls);
    for (int32_t v = 99998; v < 100010; v++)
        RS16(big(v));
    for (char ch = '`'; ch <= 'j'; ch++)
        RS16(letters(ch));
    for (int a = -1; a < 7; a++)
        for (int b = 0; b < 6; b += 2)
            RS16(nested(a, b));
    R32(acc);
    RS16(calls);
}
