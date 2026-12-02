/* Packed structs: 16- and 32-bit fields at odd byte offsets (word-addressed
 * memory: the compiler must assemble them from bytes), arrays of packed
 * structs, copies and pointers to packed members. */
#include "harness.h"

struct __attribute__((packed)) rec {
    uint8_t tag;
    int16_t a;          /* byte offset 1 */
    uint32_t b;         /* byte offset 3 */
    uint8_t c;
    int32_t d;          /* byte offset 8 */
};

struct __attribute__((packed)) hdr { uint8_t kind; uint16_t len; uint8_t flags; };

static struct rec recs[4];

static uint32_t sum(const struct rec *r, int n)
{
    uint32_t s = 0;
    for (int i = 0; i < n; i++)
        s += (uint32_t)r[i].a + r[i].b + r[i].c + (uint32_t)r[i].d + r[i].tag;
    return s;
}

void run_tests(void)
{
    R16(sizeof(struct rec));
    R16(sizeof(struct hdr));
    for (int i = 0; i < 4; i++) {
        recs[i].tag = (uint8_t)(0xA0 + i);
        recs[i].a = s16v[i * 3];
        recs[i].b = (uint32_t)s32v[i * 2];
        recs[i].c = (uint8_t)(i * 51);
        recs[i].d = s32v[i * 3 + 1];
    }
    for (int i = 0; i < 4; i++) {
        RS16(recs[i].a);
        R32(recs[i].b);
        R32(recs[i].d);
        R8(recs[i].c);
    }
    R32(sum(recs, 4));
    struct rec copy = recs[2];
    copy.a = (int16_t)(copy.a + 1);
    R32(sum(&copy, 1));
    R32(sum(&recs[2], 1));
    const uint8_t *raw = (const uint8_t *)&recs[1];
    for (unsigned i = 0; i < sizeof(struct rec); i++)
        R8(raw[i]);
    uint8_t buf[12] = {1, 0x34, 0x12, 0x80, 2, 0xcd, 0xab, 0x01, 3, 0, 0, 0};
    const struct hdr *h = (const struct hdr *)buf;
    for (int i = 0; i < 2; i++) {
        R8(h[i].kind);
        R16(h[i].len);
        R8(h[i].flags);
    }
    struct hdr w;
    w.kind = 9;
    w.len = 0xBEEF;
    w.flags = 0x5A;
    const uint8_t *wr = (const uint8_t *)&w;
    for (int i = 0; i < 4; i++)
        R8(wr[i]);
}
