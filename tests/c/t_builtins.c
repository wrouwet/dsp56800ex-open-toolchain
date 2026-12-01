/* Overflow builtins, abs/min/max, bool, enums and a small state machine. */
#include <stdbool.h>
#include "harness.h"

enum state { IDLE, START, DATA, PARITY, STOP, ERROR };

static enum state step(enum state s, bool bit, uint16_t *count)
{
    switch (s) {
    case IDLE:   return bit ? IDLE : START;
    case START:  *count = 0; return DATA;
    case DATA:   return ++*count == 8 ? PARITY : DATA;
    case PARITY: return STOP;
    case STOP:   return bit ? IDLE : ERROR;
    default:     return ERROR;
    }
}

static int16_t imin(int16_t a, int16_t b) { return a < b ? a : b; }
static int32_t lmax(int32_t a, int32_t b) { return a > b ? a : b; }
static int16_t iabs(int16_t a) { return a < 0 ? (int16_t)-a : a; }

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(s16v); i++)
        for (unsigned j = 0; j < N_ELEMS(s16v); j += 5) {
            int16_t r16;
            R16(__builtin_add_overflow(s16v[i], s16v[j], &r16));
            RS16(r16);
            R16(__builtin_mul_overflow(s16v[i], s16v[j], &r16));
            RS16(r16);
            uint16_t u16;
            R16(__builtin_sub_overflow((uint16_t)s16v[i], (uint16_t)s16v[j], &u16));
            R16(u16);
            RS16(imin(s16v[i], s16v[j]));
            RS16(iabs(s16v[i]));
        }
    for (unsigned i = 0; i < N_ELEMS(s32v); i++) {
        int32_t r32;
        R16(__builtin_add_overflow(s32v[i], s32v[(i + 3) & 15], &r32));
        R32(r32);
        R32(lmax(s32v[i], s32v[(i + 7) & 15]));
    }
    /* frame: start bit, 8 data bits, parity, stop */
    static const uint16_t bits = 0x5A5;
    enum state s = IDLE;
    uint16_t count = 0;
    for (int i = 0; i < 16; i++) {
        s = step(s, (bits >> (i % 12)) & 1, &count);
        R16(s);
    }
    bool flags[4] = {true, false, s == IDLE, count > 3};
    for (int i = 0; i < 4; i++)
        R16(flags[i]);
}
