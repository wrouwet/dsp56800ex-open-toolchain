/* Variadic functions: sums of ints/longs/pointers and a small formatter. */
#include <stdarg.h>
#include "harness.h"

__attribute__((noinline)) static int16_t sum16(int16_t n, ...)
{
    va_list ap;
    int16_t s = 0;
    va_start(ap, n);
    while (n--)
        s = (int16_t)(s + va_arg(ap, int));
    va_end(ap);
    return s;
}

__attribute__((noinline)) static int32_t mixed(int16_t n, ...)
{
    va_list ap;
    int32_t s = 0;
    va_start(ap, n);
    for (int16_t i = 0; i < n; i++) {
        if (i & 1)
            s += va_arg(ap, int32_t);
        else
            s += va_arg(ap, int);
    }
    va_end(ap);
    return s;
}

/* Tiny formatter: %d %u %x %s %c %ld %lx. Returns a checksum of the text. */
static char out[64];

__attribute__((noinline)) static uint16_t fmt(const char *f, ...)
{
    va_list ap;
    char *o = out;
    va_start(ap, f);
    for (; *f; f++) {
        if (*f != '%') {
            *o++ = *f;
            continue;
        }
        int lng = 0;
        if (*++f == 'l') {
            lng = 1;
            f++;
        }
        char tmp[12];
        int n = 0;
        uint32_t v;
        int neg = 0;
        switch (*f) {
        case 'c':
            *o++ = (char)va_arg(ap, int);
            continue;
        case 's':
            for (const char *s = va_arg(ap, const char *); *s;)
                *o++ = *s++;
            continue;
        case 'd':
            if (lng) {
                int32_t x = va_arg(ap, int32_t);
                neg = x < 0;
                v = neg ? (uint32_t)-x : (uint32_t)x;
            } else {
                int16_t x = (int16_t)va_arg(ap, int);
                neg = x < 0;
                v = neg ? (uint32_t)-(int32_t)x : (uint32_t)x;
            }
            do tmp[n++] = (char)('0' + v % 10); while ((v /= 10));
            break;
        case 'u':
            v = lng ? va_arg(ap, uint32_t) : (uint16_t)va_arg(ap, unsigned);
            do tmp[n++] = (char)('0' + v % 10); while ((v /= 10));
            break;
        case 'x':
            v = lng ? va_arg(ap, uint32_t) : (uint16_t)va_arg(ap, unsigned);
            do tmp[n++] = "0123456789abcdef"[v & 15]; while ((v >>= 4));
            break;
        }
        if (neg)
            *o++ = '-';
        while (n)
            *o++ = tmp[--n];
    }
    *o = 0;
    va_end(ap);
    uint16_t sum = 0;
    for (o = out; *o; o++)
        sum = (uint16_t)(sum * 31 + (uint8_t)*o);
    return sum;
}

void run_tests(void)
{
    R16(sum16(0));
    R16(sum16(3, 1, 2, 3));
    R16(sum16(6, s16v[3], s16v[4], s16v[5], s16v[6], s16v[7], s16v[8]));
    R32(mixed(4, (int)s16v[9], s32v[7], (int)s16v[3], s32v[9]));
    R16(fmt("n=%d u=%u x=%x", (int)s16v[8], (unsigned)u16v[12], (unsigned)u16v[9]));
    for (unsigned i = 0; out[i]; i++)
        R8(out[i]);
    R16(fmt("%ld|%lx|%s|%c", s32v[8], (uint32_t)u32v[12], "dsc", 'Z'));
    for (unsigned i = 0; out[i]; i++)
        R8(out[i]);
}
