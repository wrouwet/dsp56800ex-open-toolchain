/* Huffman coding: frequency count, tree built with a small binary heap of
 * node indices, code lengths and canonical codes, bit-level encode into a
 * buffer and decode by walking the tree. */
#include "harness.h"

#define NSYM 32
struct hnode { uint16_t freq; int16_t left, right; };
static struct hnode nodes[2 * NSYM];
static int16_t heap[NSYM];
static int hn;

static int less(int16_t a, int16_t b)
{
    return nodes[a].freq < nodes[b].freq || (nodes[a].freq == nodes[b].freq && a < b);
}

static void push(int16_t v)
{
    int i = hn++;
    while (i && less(v, heap[(i - 1) / 2])) { heap[i] = heap[(i - 1) / 2]; i = (i - 1) / 2; }
    heap[i] = v;
}

static int16_t pop(void)
{
    int16_t top = heap[0], v = heap[--hn];
    int i = 0;
    for (;;) {
        int c = 2 * i + 1;
        if (c >= hn) break;
        if (c + 1 < hn && less(heap[c + 1], heap[c])) c++;
        if (!less(heap[c], v)) break;
        heap[i] = heap[c];
        i = c;
    }
    heap[i] = v;
    return top;
}

static uint8_t len[NSYM];
static uint16_t code[NSYM];

static void lengths(int16_t n, uint8_t d)
{
    if (nodes[n].left < 0) { len[n] = d ? d : 1; return; }
    lengths(nodes[n].left, d + 1);
    lengths(nodes[n].right, d + 1);
}

static uint8_t out[256];
static uint16_t nbits;

static void put(uint16_t c, uint8_t l)
{
    while (l--) {
        if ((c >> l) & 1) out[nbits >> 3] |= (uint8_t)(0x80 >> (nbits & 7));
        nbits++;
    }
}

static volatile const char msg[] =
    "abracadabra alakazam! she sells sea shells by the sea shore; peter piper picked a peck";

static uint8_t sym(char c) { return c >= 'a' && c <= 'z' ? (uint8_t)(c - 'a') : c == ' ' ? 26 : c == '!' ? 27 : c == ';' ? 28 : 29; }

void run_tests(void)
{
    uint16_t freq[NSYM] = {0}, i, n, next;
    int16_t root;
    uint16_t nmsg = sizeof(msg) - 1, pos, ok = 0;
    uint32_t h = 0;
    uint16_t c = 0;
    int l;

    for (i = 0; i < nmsg; i++) freq[sym(msg[i])]++;
    hn = 0;
    for (i = 0; i < NSYM; i++) {
        nodes[i].freq = freq[i];
        nodes[i].left = nodes[i].right = -1;
        len[i] = 0;
        if (freq[i]) push((int16_t)i);
    }
    next = NSYM;
    while (hn > 1) {
        int16_t a = pop(), b = pop();
        nodes[next].freq = nodes[a].freq + nodes[b].freq;
        nodes[next].left = a;
        nodes[next].right = b;
        push((int16_t)next++);
    }
    root = pop();
    R16(root);
    R16(nodes[root].freq);
    lengths(root, 0);
    for (i = 0; i < NSYM; i++) R8(len[i]);
    /* Canonical codes: by length, then symbol. */
    for (l = 1; l <= 16; l++) {
        for (i = 0; i < NSYM; i++)
            if (len[i] == l) code[i] = c++;
        c <<= 1;
    }
    for (i = 0; i < NSYM; i++) h = h * 33 + code[i];
    R32(h);
    /* Encode with the canonical codes, decode by searching (length, code). */
    for (i = 0; i < sizeof(out); i++) out[i] = 0;
    nbits = 0;
    for (i = 0; i < nmsg; i++) put(code[sym(msg[i])], len[sym(msg[i])]);
    R16(nbits);
    for (i = 0; i < (nbits + 7) / 8; i += 4) R32((uint32_t)out[i] << 24 | (uint32_t)out[i + 1] << 16 | (uint32_t)out[i + 2] << 8 | out[i + 3]);
    for (pos = 0, n = 0; n < nmsg; n++) {
        uint16_t v = 0;
        uint8_t k;
        for (k = 1; k <= 16; k++) {
            v = (uint16_t)(v << 1 | ((out[pos >> 3] >> (7 - (pos & 7))) & 1));
            pos++;
            for (i = 0; i < NSYM; i++)
                if (len[i] == k && code[i] == v) goto found;
        }
        break;
found:
        if (i == sym(msg[n])) ok++;
    }
    R16(ok);
    R16(pos);
}
