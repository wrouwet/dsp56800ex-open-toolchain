/* Bit streams: writer/reader of variable-width fields, Elias-gamma codes,
 * round trip and checksums of the packed bytes. */
#include "harness.h"

struct bw { uint8_t *buf; uint16_t pos; };      /* pos in bits */

static void put_bits(struct bw *w, uint32_t v, int n)
{
    for (int i = n - 1; i >= 0; i--) {
        uint8_t *p = &w->buf[w->pos >> 3];
        uint8_t m = (uint8_t)(0x80 >> (w->pos & 7));
        if ((v >> i) & 1)
            *p |= m;
        else
            *p &= (uint8_t)~m;
        w->pos++;
    }
}

static uint32_t get_bits(struct bw *r, int n)
{
    uint32_t v = 0;
    while (n--) {
        v = (v << 1) | ((r->buf[r->pos >> 3] >> (7 - (r->pos & 7))) & 1);
        r->pos++;
    }
    return v;
}

static void put_gamma(struct bw *w, uint32_t v)        /* v >= 1 */
{
    int n = 0;
    while ((v >> n) > 1)
        n++;
    put_bits(w, 0, n);
    put_bits(w, v, n + 1);
}

static uint32_t get_gamma(struct bw *r)
{
    int n = 0;
    while (!get_bits(r, 1))
        n++;
    return (1ul << n) | get_bits(r, n);
}

void run_tests(void)
{
    uint8_t buf[96] = {0};
    struct bw w = {buf, 0};
    static const uint8_t widths[] = {1, 3, 7, 8, 9, 13, 16, 17, 24, 31, 32, 5};
    uint32_t vals[12];
    for (int i = 0; i < 12; i++) {
        vals[i] = (uint32_t)s32v[i] & (widths[i] == 32 ? 0xFFFFFFFFu : ((1ul << widths[i]) - 1));
        put_bits(&w, vals[i], widths[i]);
    }
    static const uint32_t gs[] = {1, 2, 3, 4, 7, 8, 100, 1000, 65535, 70000};
    for (int i = 0; i < 10; i++)
        put_gamma(&w, gs[i]);
    R16(w.pos);
    uint16_t sum = 0;
    for (int i = 0; i < (w.pos + 7) / 8; i++)
        sum = (uint16_t)(sum * 31 + buf[i]);
    R16(sum);
    struct bw r = {buf, 0};
    for (int i = 0; i < 12; i++) {
        uint32_t v = get_bits(&r, widths[i]);
        R32(v);
        R16(v == vals[i]);
    }
    for (int i = 0; i < 10; i++)
        R32(get_gamma(&r));
    R16(r.pos == w.pos);
}
