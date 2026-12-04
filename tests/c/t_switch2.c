/* switch shapes: GNU case ranges, Duff's device (a switch into a loop),
 * 32-bit sparse and dense cases (jump tables and compare trees), uint8_t
 * and char switches, nested switches with fall-through, and break/continue
 * from a switch inside a loop. */
#include "harness.h"

__attribute__((noinline)) static uint16_t classify(char c)
{
    switch (c) {
    case '0' ... '9': return 1;
    case 'a' ... 'f':
    case 'A' ... 'F': return 2;
    case 'g' ... 'z':
    case 'G' ... 'Z': return 3;
    case ' ': case '\t': case '\n': return 4;
    case -128 ... -1: return 5;
    default: return 0;
    }
}

/* Duff's device: copy n words, 8 per iteration, entering mid-loop. */
__attribute__((noinline)) static void duff(int16_t *to, const int16_t *from, int16_t n)
{
    if (n <= 0)
        return;
    int16_t k = (int16_t)((n + 7) / 8);
    switch (n % 8) {
    case 0: do { *to++ = *from++;
    case 7:      *to++ = *from++;
    case 6:      *to++ = *from++;
    case 5:      *to++ = *from++;
    case 4:      *to++ = *from++;
    case 3:      *to++ = *from++;
    case 2:      *to++ = *from++;
    case 1:      *to++ = *from++;
            } while (--k > 0);
    }
}

__attribute__((noinline)) static int32_t sparse32(int32_t v)
{
    switch (v) {
    case -2147483647 - 1: return 1;
    case -100000: return 2;
    case -1: return 3;
    case 0: return 4;
    case 7: return 5;
    case 65535: return 6;
    case 65536: return 7;
    case 0x12345678: return 8;
    case 2147483647: return 9;
    default: return v >> 16;
    }
}

__attribute__((noinline)) static int16_t dense32(uint32_t v)
{
    switch (v) {
    case 100: return 11; case 101: return -3; case 102: return 5; case 103: return 99;
    case 104: return 0; case 105: return 7; case 106: return -50; case 107: return 21;
    case 108: return 8; case 109: return 1; case 110: return 2; case 111: return 3;
    default: return -1;
    }
}

__attribute__((noinline)) static uint16_t bytes(uint8_t b)
{
    switch (b) {
    case 0x00: return 1;
    case 0x7f: return 2;
    case 0x80: return 3;
    case 0xff: return 4;
    case 0x10 ... 0x1f: return (uint16_t)(b & 15);
    default: return 0;
    }
}

/* Nested switches with fall-through: a tiny instruction decoder. */
__attribute__((noinline)) static int32_t decode(uint16_t op, int32_t acc)
{
    switch (op >> 12) {
    case 0:
        return acc;
    case 1:
        switch (op & 0xf) {
        case 0: acc += op >> 4 & 0xff; break;
        case 1: acc -= op >> 4 & 0xff; break;
        case 2: acc <<= 1;        /* fall through */
        case 3: acc ^= 0x55; break;
        default: acc = -acc;
        }
        break;
    case 2:
    case 3:
        acc *= (op & 0xff) + 1;
        /* fall through */
    case 4:
        acc += 1000;
        break;
    default:
        acc = (int32_t)op << 8;
    }
    return acc;
}

/* break leaves the switch, continue the loop; a counted state machine. */
__attribute__((noinline)) static uint32_t run(const char *s)
{
    uint32_t h = 0;
    int16_t depth = 0;
    for (; *s; s++) {
        switch (*s) {
        case '(':
            depth++;
            continue;
        case ')':
            if (--depth < 0)
                return 0xdead;
            break;
        case '#':
            goto out;
        default:
            h = h * 33 + (uint8_t)*s + (uint32_t)depth;
            continue;
        }
        h ^= 0x5a5a;
    }
out:
    return h + (uint32_t)depth * 7;
}

void run_tests(void)
{
    for (int16_t c = -130; c < 130; c += 3)
        R16(classify((char)c));
    R16(classify('Z') * 100 + classify('f') * 10 + classify('\n'));

    int16_t src[40], dst[40];
    for (unsigned i = 0; i < 40; i++)
        src[i] = s16v[i & 15] ^ (int16_t)(i * 13);
    for (int16_t n = 0; n <= 19; n += 1) {
        for (unsigned i = 0; i < 40; i++)
            dst[i] = -1;
        duff(dst, src + 3, n);
        int32_t chk = 0;
        for (unsigned i = 0; i < 40; i++)
            chk = chk * 31 + dst[i];
        R32(chk);
    }

    for (unsigned i = 0; i < N_ELEMS(s32v); i++)
        R32(sparse32(s32v[i]));
    R32(sparse32(-100000) + sparse32(65536) + sparse32(0x12345678));
    for (uint32_t v = 98; v < 114; v++)
        RS16(dense32(v));
    for (unsigned i = 0; i < N_ELEMS(u8v); i++)
        R16(bytes(u8v[i]));
    for (unsigned v = 0x0c; v < 0x22; v += 3)
        R16(bytes((uint8_t)v));

    static const uint16_t prog[] = {0x1050, 0x1021, 0x1002, 0x1003, 0x100f, 0x2003,
                                    0x3001, 0x4000, 0x0000, 0x9abc, 0x1ff0};
    int32_t acc = 1;
    for (unsigned i = 0; i < N_ELEMS(prog); i++) {
        acc = decode(prog[i], acc);
        R32(acc);
    }

    R32(run("a(b(c)d)e"));
    R32(run("(((x"));
    R32(run("ab)c"));
    R32(run("hello#world"));
    R32(run(""));
}
