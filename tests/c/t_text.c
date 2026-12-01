/* Text processing: strcmp/strchr/atoi/itoa, a tokenizer, run-length
 * encoding, CRC-16/CCITT. */
#include "harness.h"

static int my_strcmp(const char *a, const char *b)
{
    while (*a && *a == *b)
        a++, b++;
    return (unsigned char)*a - (unsigned char)*b;
}

static const char *my_strchr(const char *s, char c)
{
    for (; *s; s++)
        if (*s == c)
            return s;
    return 0;
}

static int32_t my_atoi(const char *s)
{
    int neg = 0;
    int32_t v = 0;
    while (*s == ' ')
        s++;
    if (*s == '-' || *s == '+')
        neg = *s++ == '-';
    while (*s >= '0' && *s <= '9')
        v = v * 10 + (*s++ - '0');
    return neg ? -v : v;
}

static char *my_itoa(int32_t v, char *buf, int base)
{
    char tmp[34];
    int n = 0, neg = v < 0 && base == 10;
    uint32_t u = neg ? (uint32_t)-v : (uint32_t)v;
    do tmp[n++] = "0123456789abcdefghijklmnopqrstuvwxyz"[u % base]; while ((u /= base));
    char *p = buf;
    if (neg)
        *p++ = '-';
    while (n)
        *p++ = tmp[--n];
    *p = 0;
    return buf;
}

static uint16_t crc16(const char *s, unsigned n)
{
    uint16_t crc = 0xFFFF;
    while (n--) {
        crc ^= (uint16_t)((uint8_t)*s++ << 8);
        for (int k = 0; k < 8; k++)
            crc = (uint16_t)(crc & 0x8000 ? (crc << 1) ^ 0x1021 : crc << 1);
    }
    return crc;
}

static unsigned rle(const char *in, char *out)
{
    unsigned o = 0;
    while (*in) {
        char c = *in;
        unsigned n = 0;
        while (*in == c && n < 9)
            in++, n++;
        out[o++] = (char)('0' + n);
        out[o++] = c;
    }
    out[o] = 0;
    return o;
}

void run_tests(void)
{
    static const char *words[] = {"apple", "apricot", "banana", "app", "", "zebra"};
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j += 2) {
            int c = my_strcmp(words[i], words[j]);
            RS16((c > 0) - (c < 0));
        }
    const char *s = "key=value;other=42;x=-17";
    R16((uint16_t)(my_strchr(s, ';') - s));
    R16(my_strchr(s, '#') == 0);
    R32(my_atoi("  -12345"));
    R32(my_atoi("+2147483647"));
    R32(my_atoi(my_strchr(s, '4')));
    char buf[40];
    static const int32_t vals[] = {0, -1, 123456789, -2147483647, 255};
    for (int i = 0; i < 5; i++)
        for (int base = 2; base <= 36; base += 7) {
            my_itoa(vals[i], buf, base);
            R16(crc16(buf, 0) ^ crc16(buf, (unsigned)(my_strchr(buf, 0) ? 0 : 0) + 0));
            uint16_t len = 0;
            while (buf[len])
                len++;
            R16(len);
            R16(crc16(buf, len));
        }
    /* tokenizer */
    char line[] = "  alpha beta   gamma delta  ";
    char *p = line;
    int count = 0;
    while (*p) {
        while (*p == ' ')
            p++;
        if (!*p)
            break;
        char *start = p;
        while (*p && *p != ' ')
            p++;
        R16((uint16_t)(p - start));
        R8(*start);
        count++;
    }
    R16(count);
    char out[64];
    R16(rle("aaabccddddddddddde", out));
    for (int i = 0; out[i]; i++)
        R8(out[i]);
    R16(crc16("123456789", 9));
}
