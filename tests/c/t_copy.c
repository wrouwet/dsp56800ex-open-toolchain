/* Aggregate copies: big struct assignment, arrays of structs, struct return
 * used in place, memcpy of odd-sized and unaligned byte ranges. */
#include "harness.h"

typedef unsigned long size_t;
void *memcpy(void *, const void *, size_t);

struct blob { int16_t id; char text[13]; int32_t vals[5]; uint8_t tail; };

static struct blob make(int16_t k)
{
    struct blob b;
    b.id = k;
    for (int i = 0; i < 13; i++)
        b.text[i] = (char)('A' + (i + k) % 26);
    for (int i = 0; i < 5; i++)
        b.vals[i] = (int32_t)k * 100000 + i;
    b.tail = (uint8_t)(k * 17);
    return b;
}

static uint16_t sum(const struct blob *b)
{
    uint16_t s = (uint16_t)b->id;
    for (int i = 0; i < 13; i++)
        s = (uint16_t)(s * 7 + b->text[i]);
    for (int i = 0; i < 5; i++)
        s = (uint16_t)(s + (uint16_t)b->vals[i] + (uint16_t)(b->vals[i] >> 16));
    return (uint16_t)(s + b->tail);
}

static struct blob arr[4];

void run_tests(void)
{
    for (int i = 0; i < 4; i++)
        arr[i] = make((int16_t)(i * 3 - 2));
    struct blob t = arr[1];
    arr[1] = arr[3];
    arr[3] = t;
    for (int i = 0; i < 4; i++)
        R16(sum(&arr[i]));
    R16(sum(&(struct blob){0}));
    R8(make(9).text[4]);
    R32(make(-4).vals[3]);
    uint8_t src[40], dst[40];
    for (int i = 0; i < 40; i++)
        src[i] = (uint8_t)(i * 13 + 1);
    for (int off = 0; off < 4; off++)
        for (int len = 1; len < 12; len += 5) {
            for (int i = 0; i < 40; i++)
                dst[i] = 0xEE;
            memcpy(dst + off + 1, src + off * 3, (size_t)len);
            uint16_t s = 0;
            for (int i = 0; i < 40; i++)
                s = (uint16_t)(s * 5 + dst[i]);
            R16(s);
        }
}
