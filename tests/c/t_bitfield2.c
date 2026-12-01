/* Bitfields: signed fields, fields crossing 16-bit units, read-modify-write
 * of neighbours, bitfields in unions with a raw view. */
#include "harness.h"

struct bf {
    signed s3 : 3;
    unsigned u5 : 5;
    unsigned u12 : 12;          /* crosses the first 16-bit unit */
    signed s7 : 7;
    unsigned flag : 1;
    unsigned long l20 : 20;
};

union reg {
    uint16_t raw;
    struct { unsigned en : 1; unsigned mode : 3; unsigned div : 8; unsigned rsv : 4; } f;
};

void run_tests(void)
{
    struct bf b = {0};
    for (unsigned i = 0; i < N_ELEMS(s16v); i++) {
        int16_t v = s16v[i];
        b.s3 = v;
        b.u5 = (unsigned)v;
        b.u12 = (unsigned)v * 3;
        b.s7 = v >> 3;
        b.flag = v < 0;
        b.l20 = (unsigned long)(int32_t)v * 1000;
        RS16(b.s3);
        R16(b.u5);
        R16(b.u12);
        RS16(b.s7);
        R16(b.flag);
        R32(b.l20);
    }
    b.u12 += 4000;
    R16(b.u12);
    RS16(b.s7);
    union reg r = {.raw = 0};
    r.f.en = 1;
    r.f.mode = 5;
    r.f.div = 200;
    R16(r.raw);
    r.raw ^= 0xF000;
    R16(r.f.rsv);
    R16(r.f.div);
}
