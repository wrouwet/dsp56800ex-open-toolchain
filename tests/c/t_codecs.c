/* Byte codecs: UTF-8 encode/decode (with error detection), base64
 * encode/decode and hex. Byte pointers walked with post-increment, table
 * lookups, shifts and masks of 8/16/32-bit values. */
#include "harness.h"

static volatile const uint32_t cps_in[] = {
    0x24, 0x7f, 0x80, 0xa2, 0x3a9, 0x7ff, 0x800, 0x20ac, 0xd7ff, 0xe000,
    0xfffd, 0xffff, 0x10000, 0x10348, 0x1f600, 0x10ffff, 0x41, 0x0,
};
#define NCP (sizeof cps_in / sizeof cps_in[0])

/* Returns the number of bytes written (1..4), 0 for an invalid code point. */
static int16_t utf8_put(uint8_t *p, uint32_t c)
{
    if (c < 0x80) {
        *p = (uint8_t)c;
        return 1;
    }
    if (c < 0x800) {
        *p++ = (uint8_t)(0xc0 | (c >> 6));
        *p = (uint8_t)(0x80 | (c & 0x3f));
        return 2;
    }
    if (c >= 0xd800 && c < 0xe000)
        return 0;
    if (c < 0x10000) {
        *p++ = (uint8_t)(0xe0 | (c >> 12));
        *p++ = (uint8_t)(0x80 | ((c >> 6) & 0x3f));
        *p = (uint8_t)(0x80 | (c & 0x3f));
        return 3;
    }
    if (c < 0x110000) {
        *p++ = (uint8_t)(0xf0 | (c >> 18));
        *p++ = (uint8_t)(0x80 | ((c >> 12) & 0x3f));
        *p++ = (uint8_t)(0x80 | ((c >> 6) & 0x3f));
        *p = (uint8_t)(0x80 | (c & 0x3f));
        return 4;
    }
    return 0;
}

/* Decodes one character at *pp (advancing it); 0xffffffff on a malformed,
 * overlong or surrogate sequence. */
static uint32_t utf8_get(const uint8_t **pp, const uint8_t *end)
{
    const uint8_t *p = *pp;
    uint8_t b = *p++;
    int16_t n;
    uint32_t c, min;
    if (b < 0x80) {
        *pp = p;
        return b;
    } else if ((b & 0xe0) == 0xc0) {
        n = 1; c = b & 0x1f; min = 0x80;
    } else if ((b & 0xf0) == 0xe0) {
        n = 2; c = b & 0x0f; min = 0x800;
    } else if ((b & 0xf8) == 0xf0) {
        n = 3; c = b & 0x07; min = 0x10000;
    } else {
        *pp = p;
        return 0xffffffffu;
    }
    while (n--) {
        if (p == end || (*p & 0xc0) != 0x80) {
            *pp = p;
            return 0xffffffffu;
        }
        c = (c << 6) | (*p++ & 0x3f);
    }
    *pp = p;
    if (c < min || c > 0x10ffff || (c >= 0xd800 && c < 0xe000))
        return 0xffffffffu;
    return c;
}

static const char b64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

static uint16_t b64_encode(char *out, const uint8_t *in, uint16_t n)
{
    char *o = out;
    while (n >= 3) {
        uint32_t v = (uint32_t)in[0] << 16 | (uint16_t)(in[1] << 8) | in[2];
        *o++ = b64[(v >> 18) & 63];
        *o++ = b64[(v >> 12) & 63];
        *o++ = b64[(v >> 6) & 63];
        *o++ = b64[v & 63];
        in += 3;
        n -= 3;
    }
    if (n) {
        uint32_t v = (uint32_t)in[0] << 16 | (n == 2 ? (uint16_t)(in[1] << 8) : 0);
        *o++ = b64[(v >> 18) & 63];
        *o++ = b64[(v >> 12) & 63];
        *o++ = n == 2 ? b64[(v >> 6) & 63] : '=';
        *o++ = '=';
    }
    *o = 0;
    return (uint16_t)(o - out);
}

static int8_t b64_val(char c)
{
    if (c >= 'A' && c <= 'Z')
        return (int8_t)(c - 'A');
    if (c >= 'a' && c <= 'z')
        return (int8_t)(c - 'a' + 26);
    if (c >= '0' && c <= '9')
        return (int8_t)(c - '0' + 52);
    if (c == '+')
        return 62;
    if (c == '/')
        return 63;
    return -1;
}

/* Returns the decoded length, or -1 on a bad character or length. */
static int16_t b64_decode(uint8_t *out, const char *in)
{
    uint8_t *o = out;
    while (*in) {
        int8_t a = b64_val(in[0]), b = b64_val(in[1]);
        if (a < 0 || b < 0)
            return -1;
        uint32_t v = (uint32_t)a << 18 | (uint32_t)b << 12;
        *o++ = (uint8_t)(v >> 16);
        if (in[2] == '=') {
            if (in[3] != '=' || in[4])
                return -1;
            break;
        }
        int8_t c = b64_val(in[2]);
        if (c < 0)
            return -1;
        v |= (uint16_t)c << 6;
        *o++ = (uint8_t)(v >> 8);
        if (in[3] == '=') {
            if (in[4])
                return -1;
            break;
        }
        int8_t d = b64_val(in[3]);
        if (d < 0)
            return -1;
        *o++ = (uint8_t)(v | (uint8_t)d);
        in += 4;
    }
    return (int16_t)(o - out);
}

static void hex(char *out, const uint8_t *in, uint16_t n)
{
    static const char digits[] = "0123456789abcdef";
    while (n--) {
        *out++ = digits[*in >> 4];
        *out++ = digits[*in++ & 15];
    }
    *out = 0;
}

static uint32_t hash_str(const char *s)
{
    uint32_t h = 2166136261u;           /* FNV-1a */
    while (*s)
        h = (h ^ (uint8_t)*s++) * 16777619u;
    return h;
}

static uint8_t buf[80], dec[80];
static char txt[120];

static volatile const char *const bad_b64[] = {"QQ", "Q===", "QUJD=", "QU*D", "QUI=x", "Zm9v"};
static volatile const uint8_t bad_utf8[][4] = {
    {0xc0, 0xaf, 0, 0},          /* overlong '/' */
    {0xe0, 0x80, 0xaf, 0},       /* overlong */
    {0xed, 0xa0, 0x80, 0},       /* surrogate */
    {0xf4, 0x90, 0x80, 0x80},    /* above U+10FFFF */
    {0x80, 0, 0, 0},             /* lone continuation */
    {0xe2, 0x82, 0x41, 0},       /* truncated */
    {0xf8, 0x88, 0x80, 0x80},    /* 5-byte lead */
};

void run_tests(void)
{
    /* UTF-8: encode every code point, decode the stream back. */
    uint8_t *p = buf;
    for (unsigned i = 0; i < NCP; i++) {
        int16_t k = utf8_put(p, cps_in[i]);
        RS16(k);
        p += k;
    }
    uint16_t len = (uint16_t)(p - buf);
    R16(len);
    hex(txt, buf, len < 40 ? len : 40);
    R32(hash_str(txt));
    const uint8_t *q = buf;
    for (unsigned i = 0; i < NCP; i++)
        R32(utf8_get(&q, buf + len));
    R16(q - buf);
    R16(utf8_put(buf, 0xd800));
    R16(utf8_put(buf, 0x110000));
    for (unsigned i = 0; i < sizeof bad_utf8 / sizeof bad_utf8[0]; i++) {
        uint8_t t[4];
        for (int j = 0; j < 4; j++)
            t[j] = bad_utf8[i][j];
        const uint8_t *r = t;
        R32(utf8_get(&r, t + 4));
        R16(r - t);
    }

    /* base64 round trips over every length 0..40 of a byte ramp. */
    for (uint16_t n = 0; n <= 40; n++) {
        for (uint16_t i = 0; i < n; i++)
            buf[i] = (uint8_t)(i * 37 + n * 11 + 0x80);
        uint16_t m = b64_encode(txt, buf, n);
        R16(m);
        R32(hash_str(txt));
        int16_t d = b64_decode(dec, txt);
        RS16(d);
        uint16_t same = 0;
        for (uint16_t i = 0; i < n && i < (uint16_t)d; i++)
            same += dec[i] == buf[i];
        R16(same);
    }
    for (unsigned i = 0; i < sizeof bad_b64 / sizeof bad_b64[0]; i++) {
        char t[8];
        unsigned j = 0;
        do
            t[j] = bad_b64[i][j];
        while (t[j++]);
        RS16(b64_decode(dec, t));
    }
}
