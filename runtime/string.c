/* memcpy/memset/memmove/memcmp: LLVM emits calls to these for struct
 * copies and clears even in freestanding code. Build with -fno-builtin so
 * the loops aren't turned back into calls to themselves. */
typedef unsigned long size_t;

void *memcpy(void *dst, const void *src, size_t n)
{
    unsigned char *d = dst;
    const unsigned char *s = src;
    /* Both even (byte addresses: word-aligned) and under 64 KiB: copy
     * words, with a 16-bit count the compiler makes a hardware loop. */
    if ((((unsigned long)d | (unsigned long)s) & 1) == 0 && n < 0x10000ul) {
        unsigned short *dw = (unsigned short *)d;
        const unsigned short *sw = (const unsigned short *)s;
        if (n & 1)                      /* the odd last byte first */
            d[n - 1] = s[n - 1];
        for (unsigned k = (unsigned)n >> 1; k; k--)
            *dw++ = *sw++;
        return dst;
    }
    while (n--)
        *d++ = *s++;
    return dst;
}

void *memmove(void *dst, const void *src, size_t n)
{
    unsigned char *d = dst;
    const unsigned char *s = src;
    if (d < s) {
        while (n--)
            *d++ = *s++;
    } else {
        d += n;
        s += n;
        while (n--)
            *--d = *--s;
    }
    return dst;
}

void *memset(void *dst, int c, size_t n)
{
    unsigned char *d = dst;
    while (n--)
        *d++ = (unsigned char)c;
    return dst;
}

int memcmp(const void *a, const void *b, size_t n)
{
    const unsigned char *p = a, *q = b;
    for (; n; n--, p++, q++)
        if (*p != *q)
            return *p - *q;
    return 0;
}

char *strcpy(char *dst, const char *src)
{
    char *d = dst;
    while ((*d++ = *src++) != 0)
        ;
    return dst;
}

int strcmp(const char *a, const char *b)
{
    /* Both bytes loaded with post-increment, then compared: 6 instructions
     * per character. */
    const unsigned char *p = (const unsigned char *)a, *q = (const unsigned char *)b;
    unsigned c, d;
    do {
        c = *p++;
        d = *q++;
    } while (c == d && c);
    return (int)(c - d);
}

size_t strlen(const char *s)
{
    const char *p = s;
    while (*p)
        p++;
    return (size_t)(p - s);
}
