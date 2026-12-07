/* The runtime's string and memory functions called directly: memcpy at
 * every alignment pair (its word-copy path for even pointers, the odd last
 * byte) for lengths 0..40, memmove both ways, memset (also its word path,
 * every offset and length 0..40), memcmp, strcmp
 * (equal, prefixes, a difference at each position, bytes >= 0x80, which
 * compare unsigned), strcpy and strlen. Results are checksums and signs
 * (the size of strcmp's result is not specified). */
#include "harness.h"

typedef unsigned long size_t;
void *memcpy(void *, const void *, size_t);
void *memmove(void *, const void *, size_t);
void *memset(void *, int, size_t);
int memcmp(const void *, const void *, size_t);
int strcmp(const char *, const char *);
char *strcpy(char *, const char *);
size_t strlen(const char *);

static uint16_t sum(const unsigned char *p, int16_t n)
{
    uint16_t h = 0;
    for (int16_t i = 0; i < n; i++)
        h = (uint16_t)(h * 31u + p[i] + 1u);
    return h;
}
static int16_t sgn(int v) { return (int16_t)(v > 0) - (int16_t)(v < 0); }

static unsigned char src[64], dst[64];

void run_tests(void)
{
    for (int16_t i = 0; i < 64; i++)
        src[i] = (unsigned char)(i * 37 + 11);
    /* memcpy: source and destination offsets 0..3, lengths 0..40. */
    for (int16_t so = 0; so < 4; so++)
        for (int16_t dof = 0; dof < 4; dof++) {
            uint16_t h = 0;
            for (int16_t n = 0; n <= 40; n++) {
                memset(dst, 0xA5, sizeof dst);
                void *r = memcpy(dst + dof, src + so, (size_t)n);
                h = (uint16_t)(h * 7u + sum(dst, 64) + (r == dst + dof));
            }
            R16(h);
        }
    /* memmove, overlapping both ways. */
    for (int16_t k = 0; k < 6; k++) {
        memcpy(dst, src, 64);
        memmove(dst + k, dst + 3, 30);
        R16(sum(dst, 64));
        memcpy(dst, src, 64);
        memmove(dst + 3, dst + k, 30);
        R16(sum(dst, 64));
    }
    memset(dst + 1, 0x5A, 17);
    R16(sum(dst, 64));
    /* memset: offsets 0..3 (its word path for even ones), lengths 0..40,
     * bytes with the top bit set (the fill byte goes in both halves). */
    static const int fill[] = {0, 0x5A, 0x80, 0xFF, 0x1234};
    for (unsigned f = 0; f < N_ELEMS(fill); f++)
        for (int16_t off = 0; off < 4; off++) {
            uint16_t h = 0;
            for (int16_t n = 0; n <= 40; n++) {
                memcpy(dst, src, 64);
                void *r = memset(dst + off, fill[f], (size_t)n);
                h = (uint16_t)(h * 7u + sum(dst, 64) + (r == dst + off));
            }
            R16(h);
        }
    /* memcmp and strcmp. */
    static const char *const w[] = {"", "a", "ab", "abc", "abd", "abcd", "b", "\x80", "\x7f",
                                    "\xff\x01", "\xff", "hello", "help", "hello world"};
    for (unsigned i = 0; i < N_ELEMS(w); i++)
        for (unsigned j = 0; j < N_ELEMS(w); j++) {
            RS16(sgn(strcmp(w[i], w[j])));
            size_t li = strlen(w[i]), lj = strlen(w[j]);
            RS16(sgn(memcmp(w[i], w[j], (li < lj ? li : lj) + 1)));
        }
    /* A difference at each position of a 20-character string. */
    char a[24], b[24];
    for (int16_t p = 0; p < 20; p++) {
        strcpy(a, "abcdefghijklmnopqrst");
        strcpy(b, a);
        b[p] = (char)(b[p] + (p & 1 ? 1 : -1));
        RS16(sgn(strcmp(a, b)));
        RS16((int16_t)strlen(b));
    }
    R16(sum((const unsigned char *)a, 21));
}
