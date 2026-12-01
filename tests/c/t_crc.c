/* Checksums: CRC-32 (table-driven and bitwise), CRC-8, Adler-32, Fletcher-16. */
#include "harness.h"

static uint32_t crc_table[256];

static void crc32_init(void)
{
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++)
            c = c & 1 ? 0xEDB88320u ^ (c >> 1) : c >> 1;
        crc_table[i] = c;
    }
}

static uint32_t crc32_table(const uint8_t *p, unsigned n)
{
    uint32_t c = 0xFFFFFFFFu;
    while (n--)
        c = crc_table[(c ^ *p++) & 0xFF] ^ (c >> 8);
    return ~c;
}

static uint32_t crc32_bits(const uint8_t *p, unsigned n)
{
    uint32_t c = 0xFFFFFFFFu;
    while (n--) {
        c ^= *p++;
        for (int k = 0; k < 8; k++)
            c = (c >> 1) ^ (0xEDB88320u & -(c & 1));
    }
    return ~c;
}

static uint8_t crc8(const uint8_t *p, unsigned n)
{
    uint8_t c = 0;
    while (n--) {
        c ^= *p++;
        for (int k = 0; k < 8; k++)
            c = (uint8_t)(c & 0x80 ? (c << 1) ^ 0x07 : c << 1);
    }
    return c;
}

static uint32_t adler32(const uint8_t *p, unsigned n)
{
    uint32_t a = 1, b = 0;
    while (n--) {
        a = (a + *p++) % 65521;
        b = (b + a) % 65521;
    }
    return (b << 16) | a;
}

static uint16_t fletcher16(const uint8_t *p, unsigned n)
{
    uint16_t s1 = 0, s2 = 0;
    while (n--) {
        s1 = (uint16_t)((s1 + *p++) % 255);
        s2 = (uint16_t)((s2 + s1) % 255);
    }
    return (uint16_t)((s2 << 8) | s1);
}

void run_tests(void)
{
    static const char check[] = "123456789";
    uint8_t buf[200];
    crc32_init();
    R32(crc_table[1]);
    R32(crc_table[255]);
    R32(crc32_table((const uint8_t *)check, 9));
    R32(crc32_bits((const uint8_t *)check, 9));
    R16(crc8((const uint8_t *)check, 9));
    R32(adler32((const uint8_t *)"Wikipedia", 9));
    R16(fletcher16((const uint8_t *)"abcde", 5));
    uint16_t x = 77;
    for (int i = 0; i < 200; i++) {
        x = (uint16_t)(x * 75u + 74u);
        buf[i] = (uint8_t)(x >> 3);
    }
    for (unsigned n = 0; n <= 200; n += 40) {
        R32(crc32_table(buf, n));
        R32(crc32_bits(buf, n) ^ crc32_table(buf, n));
        R16(crc8(buf, n));
        R32(adler32(buf, n));
        R16(fletcher16(buf, n));
    }
}
