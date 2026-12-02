/* LZ77-style compression: greedy matcher over a 64-byte window, tokens
 * (literal | offset,length), decompression and round-trip check. */
#include "harness.h"

#define WIN 64
#define MINM 3
#define MAXM 18

/* Output: flag byte per 8 tokens; literal = 1 byte, match = 2 bytes
 * (offset 1..64 in 6 bits + length-3 in 4 bits, packed in 10 bits). */
static unsigned compress(const uint8_t *in, unsigned n, uint8_t *out)
{
    unsigned i = 0, o = 0;
    while (i < n) {
        unsigned flagpos = o++;
        uint8_t flags = 0;
        for (int t = 0; t < 8 && i < n; t++) {
            unsigned best = 0, bestoff = 0;
            unsigned start = i > WIN ? i - WIN : 0;
            for (unsigned j = start; j < i; j++) {
                unsigned l = 0;
                while (l < MAXM && i + l < n && in[j + l] == in[i + l])
                    l++;
                if (l > best) {
                    best = l;
                    bestoff = i - j;
                }
            }
            if (best >= MINM) {
                uint16_t code = (uint16_t)(((bestoff - 1) << 4) | (best - MINM));
                out[o++] = (uint8_t)(code >> 8);
                out[o++] = (uint8_t)code;
                flags |= (uint8_t)(1 << t);
                i += best;
            } else {
                out[o++] = in[i++];
            }
        }
        out[flagpos] = flags;
    }
    return o;
}

static unsigned decompress(const uint8_t *in, unsigned n, uint8_t *out)
{
    unsigned i = 0, o = 0;
    while (i < n) {
        uint8_t flags = in[i++];
        for (int t = 0; t < 8 && i < n; t++) {
            if (flags & (1 << t)) {
                uint16_t code = (uint16_t)((in[i] << 8) | in[i + 1]);
                i += 2;
                unsigned off = (code >> 4) + 1, len = (code & 15) + MINM;
                while (len--) {
                    out[o] = out[o - off];
                    o++;
                }
            } else {
                out[o++] = in[i++];
            }
        }
    }
    return o;
}

void run_tests(void)
{
    static const char text[] =
        "the quick brown fox jumps over the lazy dog; the quick brown fox jumps again. "
        "abababababababababab 0123456789 0123456789 0123456789 aaaaaaaaaaaaaaaaaaaaaaaa";
    uint8_t in[200], packed[260], back[200];
    unsigned n = sizeof text - 1;
    for (unsigned i = 0; i < n; i++)
        in[i] = (uint8_t)text[i];
    unsigned c = compress(in, n, packed);
    R16(n);
    R16(c);
    uint16_t sum = 0;
    for (unsigned i = 0; i < c; i++)
        sum = (uint16_t)(sum * 7 + packed[i]);
    R16(sum);
    unsigned d = decompress(packed, c, back);
    R16(d);
    unsigned same = 0;
    for (unsigned i = 0; i < n; i++)
        same += back[i] == in[i];
    R16(same);
    uint16_t x = 5;
    for (unsigned i = 0; i < 150; i++) {
        x = (uint16_t)(x * 109 + 89);
        in[i] = (uint8_t)("abcd"[(x >> 9) & 3]);
    }
    c = compress(in, 150, packed);
    R16(c);
    R16(decompress(packed, c, back));
    same = 0;
    for (unsigned i = 0; i < 150; i++)
        same += back[i] == in[i];
    R16(same);
}
