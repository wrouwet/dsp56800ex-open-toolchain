/* Small printf family for the DSC: %d %i %u %x %X %o %c %s %p %%, with the
 * h/l/ll length modifiers, '-', '0', '+', ' ' flags, width and precision
 * (strings and integers). No floating point. printf() writes characters
 * with __dsc_putchar(), which the application provides (e.g. the UART). */
#include <stdarg.h>

typedef unsigned long size_t;

struct out {
    char *buf;
    size_t size, len;
};

void __dsc_putchar(char c);

/* Weak default: output goes nowhere until the program provides one.
 * Compilers that ignore the weak attribute can leave it out with
 * -DDSC_NO_DEFAULT_PUTCHAR (the program must then define __dsc_putchar). */
#ifndef DSC_NO_DEFAULT_PUTCHAR
__attribute__((weak)) void __dsc_putchar(char c)
{
    (void)c;
}
#endif

static void emit(struct out *o, char c)
{
    if (o->buf) {
        if (o->len + 1 < o->size)
            o->buf[o->len] = c;
    } else {
        __dsc_putchar(c);
    }
    o->len++;
}

static void pad(struct out *o, char c, int n)
{
    while (n-- > 0)
        emit(o, c);
}

static int format(struct out *o, const char *f, va_list ap)
{
    for (; *f; f++) {
        if (*f != '%') {
            emit(o, *f);
            continue;
        }
        int left = 0, zero = 0, plus = 0, space = 0, width = 0, prec = -1, lng = 0;
        for (;; f++) {
            if (f[1] == '-')
                left = 1;
            else if (f[1] == '0')
                zero = 1;
            else if (f[1] == '+')
                plus = 1;
            else if (f[1] == ' ')
                space = 1;
            else
                break;
        }
        f++;
        if (*f == '*') {
            width = va_arg(ap, int);
            f++;
        } else {
            while (*f >= '0' && *f <= '9')
                width = width * 10 + (*f++ - '0');
        }
        if (*f == '.') {
            prec = 0;
            f++;
            while (*f >= '0' && *f <= '9')
                prec = prec * 10 + (*f++ - '0');
        }
        while (*f == 'l' || *f == 'h') {
            if (*f == 'l')
                lng++;
            f++;
        }
        char tmp[24];
        int n = 0;
        const char *str = tmp;
        int len;
        char sign = 0;
        unsigned long long v = 0;
        int base = 10, upper = 0;
        switch (*f) {
        case 'c':
            tmp[0] = (char)va_arg(ap, int);
            len = 1;
            goto put_string;
        case 's':
            str = va_arg(ap, const char *);
            if (!str)
                str = "(null)";
            for (len = 0; str[len] && (prec < 0 || len < prec); len++)
                ;
            goto put_string;
        case '%':
            emit(o, '%');
            continue;
        case 'd':
        case 'i': {
            long long x = lng >= 2 ? va_arg(ap, long long)
                        : lng ? va_arg(ap, long) : va_arg(ap, int);
            if (x < 0) {
                sign = '-';
                v = 0 - (unsigned long long)x;
            } else {
                sign = plus ? '+' : space ? ' ' : 0;
                v = (unsigned long long)x;
            }
            break;
        }
        case 'p':
            lng = 1;
            base = 16;
            v = (unsigned long)va_arg(ap, void *);
            break;
        case 'X':
            upper = 1;
            /* fall through */
        case 'x':
            base = 16;
            goto get_unsigned;
        case 'o':
            base = 8;
            goto get_unsigned;
        case 'u':
        get_unsigned:
            v = lng >= 2 ? va_arg(ap, unsigned long long)
              : lng ? va_arg(ap, unsigned long) : va_arg(ap, unsigned);
            break;
        default:
            emit(o, *f);
            continue;
        }
        /* integer: digits in reverse */
        do {
            unsigned d = (unsigned)(v % base);
            tmp[n++] = (char)(d < 10 ? '0' + d : (upper ? 'A' : 'a') + d - 10);
            v /= base;
        } while (v);
        while (n < prec)
            tmp[n++] = '0';
        {
            int digits = n + (sign != 0);
            if (!left && !(zero && prec < 0))
                pad(o, ' ', width - digits);
            if (sign)
                emit(o, sign);
            if (!left && zero && prec < 0)
                pad(o, '0', width - digits);
            while (n)
                emit(o, tmp[--n]);
            if (left)
                pad(o, ' ', width - digits);
        }
        continue;
    put_string:
        if (!left)
            pad(o, ' ', width - len);
        for (int i = 0; i < len; i++)
            emit(o, str[i]);
        if (left)
            pad(o, ' ', width - len);
    }
    if (o->buf && o->size)
        o->buf[o->len < o->size ? o->len : o->size - 1] = 0;
    return (int)o->len;
}

int vsnprintf(char *buf, size_t size, const char *f, va_list ap)
{
    struct out o = {buf, size, 0};
    return format(&o, f, ap);
}

int snprintf(char *buf, size_t size, const char *f, ...)
{
    va_list ap;
    va_start(ap, f);
    int n = vsnprintf(buf, size, f, ap);
    va_end(ap);
    return n;
}

int vprintf(const char *f, va_list ap)
{
    struct out o = {0, 0, 0};
    return format(&o, f, ap);
}

int printf(const char *f, ...)
{
    va_list ap;
    va_start(ap, f);
    int n = vprintf(f, ap);
    va_end(ap);
    return n;
}
