/* Text codecs: base64 encode/decode round trips, UTF-8 encode/decode of
 * code points across all lengths, hex dump parsing, run-length coding. */
#include "harness.h"

static const char b64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

static uint16_t b64enc(const uint8_t *in, uint16_t n, char *out)
{
    uint16_t i, o = 0;
    for (i = 0; i + 2 < n; i += 3) {
        uint32_t v = (uint32_t)in[i] << 16 | (uint32_t)in[i + 1] << 8 | in[i + 2];
        out[o++] = b64[v >> 18]; out[o++] = b64[(v >> 12) & 63];
        out[o++] = b64[(v >> 6) & 63]; out[o++] = b64[v & 63];
    }
    if (n - i == 1) {
        uint32_t v = (uint32_t)in[i] << 16;
        out[o++] = b64[v >> 18]; out[o++] = b64[(v >> 12) & 63];
        out[o++] = '='; out[o++] = '=';
    } else if (n - i == 2) {
        uint32_t v = (uint32_t)in[i] << 16 | (uint32_t)in[i + 1] << 8;
        out[o++] = b64[v >> 18]; out[o++] = b64[(v >> 12) & 63];
        out[o++] = b64[(v >> 6) & 63]; out[o++] = '=';
    }
    out[o] = 0;
    return o;
}

static int8_t b64val(char c)
{
    if (c >= 'A' && c <= 'Z') return c - 'A';
    if (c >= 'a' && c <= 'z') return c - 'a' + 26;
    if (c >= '0' && c <= '9') return c - '0' + 52;
    if (c == '+') return 62;
    if (c == '/') return 63;
    return -1;
}

static int16_t b64dec(const char *in, uint8_t *out)
{
    uint16_t o = 0;
    uint32_t acc = 0;
    int bits = 0;
    for (; *in && *in != '='; in++) {
        int8_t v = b64val(*in);
        if (v < 0) return -1;
        acc = acc << 6 | (uint8_t)v;
        bits += 6;
        if (bits >= 8) {
            bits -= 8;
            out[o++] = (uint8_t)(acc >> bits);
        }
    }
    return (int16_t)o;
}

static uint16_t utf8enc(uint32_t cp, uint8_t *o)
{
    if (cp < 0x80) { o[0] = (uint8_t)cp; return 1; }
    if (cp < 0x800) { o[0] = 0xc0 | (uint8_t)(cp >> 6); o[1] = 0x80 | (cp & 0x3f); return 2; }
    if (cp < 0x10000) {
        o[0] = 0xe0 | (uint8_t)(cp >> 12); o[1] = 0x80 | ((cp >> 6) & 0x3f);
        o[2] = 0x80 | (cp & 0x3f); return 3;
    }
    o[0] = 0xf0 | (uint8_t)(cp >> 18); o[1] = 0x80 | ((cp >> 12) & 0x3f);
    o[2] = 0x80 | ((cp >> 6) & 0x3f); o[3] = 0x80 | (cp & 0x3f); return 4;
}

static uint32_t utf8dec(const uint8_t **pp)
{
    const uint8_t *p = *pp;
    uint32_t cp;
    int n, i;
    if (p[0] < 0x80) { cp = p[0]; n = 1; }
    else if ((p[0] & 0xe0) == 0xc0) { cp = p[0] & 0x1f; n = 2; }
    else if ((p[0] & 0xf0) == 0xe0) { cp = p[0] & 0x0f; n = 3; }
    else { cp = p[0] & 0x07; n = 4; }
    for (i = 1; i < n; i++) cp = cp << 6 | (p[i] & 0x3f);
    *pp = p + n;
    return cp;
}

static uint16_t rle(const uint8_t *in, uint16_t n, uint8_t *out)
{
    uint16_t i = 0, o = 0;
    while (i < n) {
        uint8_t c = in[i], run = 1;
        while (i + run < n && in[i + run] == c && run < 255) run++;
        out[o++] = run;
        out[o++] = c;
        i += run;
    }
    return o;
}

static volatile const char hex[] = "00ff7F80a5C3 1e 2D";
static volatile const uint32_t cps[] = {0, 0x41, 0x7f, 0x80, 0xe9, 0x7ff, 0x800, 0x20ac,
                                        0xfffd, 0xffff, 0x10000, 0x1f600, 0x10ffff};

static uint32_t sum(const uint8_t *p, uint16_t n)
{
    uint32_t s = 0;
    while (n--) s = s * 31 + *p++;
    return s;
}

void run_tests(void)
{
    uint8_t data[64], back[64], u[64];
    char txt[100];
    uint16_t i, n;
    const uint8_t *p;

    for (i = 0; i < 64; i++) data[i] = (uint8_t)(u16v[i & 15] ^ (i * 37));
    for (n = 0; n <= 10; n++) {
        uint16_t len = b64enc(data, n * 5, txt);
        int16_t got = b64dec(txt, back);
        R16(len);
        RS16(got);
        R32(sum((const uint8_t *)txt, len));
        R32(sum(back, (uint16_t)got) ^ sum(data, n * 5));
    }
    RS16(b64dec("ab*c", back));

    n = 0;
    for (i = 0; i < N_ELEMS(cps); i++) {
        uint16_t k = utf8enc(cps[i], u + n);
        R16(k);
        n += k;
    }
    R16(n);
    R32(sum(u, n));
    p = u;
    for (i = 0; i < N_ELEMS(cps); i++) R32(utf8dec(&p));
    R16(p - u);

    /* Hex parsing, skipping spaces. */
    for (i = 0, n = 0; hex[i]; i++) {
        char c = hex[i];
        int v;
        if (c == ' ') continue;
        v = c <= '9' ? c - '0' : (c | 0x20) - 'a' + 10;
        if (n & 1) back[n >> 1] = (uint8_t)(back[n >> 1] << 4 | v);
        else back[n >> 1] = (uint8_t)v;
        n++;
    }
    for (i = 0; i < n / 2; i++) R8(back[i]);

    for (i = 0; i < 64; i++) data[i] = (uint8_t)(i < 20 ? 7 : i < 23 ? i : i < 50 ? 0 : 0xff);
    n = rle(data, 64, back);
    R16(n);
    for (i = 0; i < n; i++) R8(back[i]);
}
