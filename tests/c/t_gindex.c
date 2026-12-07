/* Global arrays indexed by a variable, which the compiler addresses as
 * X:(Rn+N) with Rn the array's word address: 16- and 32-bit tables, stores,
 * negative indices from a pointer into the middle, an array inside a
 * struct (nonzero offset), and a table-driven CRC-16 loop. */
#include "harness.h"

static uint16_t t16[64];
static uint32_t t32[32];
static int16_t mid[21];
static struct { int16_t hdr; int16_t v[8]; int32_t w[4]; } rec;

__attribute__((noinline)) static uint16_t get16(uint16_t i) { return t16[i]; }
__attribute__((noinline)) static uint32_t get32(uint16_t i) { return t32[i & 31]; }
__attribute__((noinline)) static void put16(int16_t i, uint16_t v) { t16[i] = v; }
__attribute__((noinline)) static int16_t around(int16_t k) { int16_t *p = &mid[10]; return p[k] - p[-k]; }
__attribute__((noinline)) static int32_t recsum(int16_t i) { return rec.v[i] + rec.w[i & 3]; }

static uint16_t crctab[256];
static void crc_init(void)
{
    for (uint16_t i = 0; i < 256; i++) {
        uint16_t c = (uint16_t)(i << 8);
        for (int16_t b = 0; b < 8; b++)
            c = (uint16_t)(c & 0x8000 ? (c << 1) ^ 0x1021 : c << 1);
        crctab[i] = c;
    }
}
__attribute__((noinline)) static uint16_t crc16(const uint8_t *p, int16_t n)
{
    uint16_t c = 0xffff;
    for (int16_t i = 0; i < n; i++)
        c = (uint16_t)((c << 8) ^ crctab[((c >> 8) ^ p[i]) & 0xff]);
    return c;
}

void run_tests(void)
{
    for (uint16_t i = 0; i < 64; i++)
        put16((int16_t)i, (uint16_t)(i * 1009u + 7u));
    for (uint16_t i = 0; i < 32; i++)
        t32[i] = (uint32_t)i * 0x01010101u + 0x12340000u;
    for (int16_t i = 0; i < 21; i++)
        mid[i] = (int16_t)(i * i - 50);
    rec.hdr = -1;
    for (int16_t i = 0; i < 8; i++)
        rec.v[i] = (int16_t)(i * 300 - 1000);
    for (int16_t i = 0; i < 4; i++)
        rec.w[i] = (int32_t)i * 100000 - 7;
    uint16_t h = 0;
    for (uint16_t i = 0; i < 64; i++)
        h = (uint16_t)(h * 31u + get16(i));
    R16(h);
    for (uint16_t i = 0; i < 40; i += 3)
        R32(get32(i));
    for (int16_t k = 0; k <= 10; k++)
        RS16(around(k));
    for (int16_t i = 0; i < 8; i++)
        R32(recsum(i));
    crc_init();
    R16(crctab[1]);
    R16(crctab[255]);
    uint8_t msg[33];
    for (int16_t i = 0; i < 33; i++)
        msg[i] = (uint8_t)(i * 7 + 1);
    R16(crc16(msg, 33));
    R16(crc16(msg, 1));
}
