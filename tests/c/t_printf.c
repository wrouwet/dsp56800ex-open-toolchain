/* runtime/printf.c on the chip against glibc's snprintf on the host. */
#include "harness.h"

int snprintf(char *buf, unsigned long size, const char *f, ...);
void __dsc_putchar(char c) { (void)c; }

static char buf[80];

static void check(int n)
{
    R16(n);
    for (int i = 0; buf[i]; i++)
        R8(buf[i]);
    R8(0);
}

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(s16v); i += 3) {
        int v = s16v[i];
        check(snprintf(buf, sizeof buf, "[%d|%5d|%-5d|%05d|%+d|%x|%X|%o|%u]", v, v, v, v, v,
                       (unsigned)(uint16_t)v, (unsigned)(uint16_t)v, (unsigned)(uint16_t)v,
                       (unsigned)(uint16_t)v));
    }
    for (unsigned i = 0; i < N_ELEMS(s32v); i += 3) {
        long v = s32v[i];
        check(snprintf(buf, sizeof buf, "<%ld|%12ld|%lx|%08lX|%lu>", v, v,
                       (unsigned long)(uint32_t)v, (unsigned long)(uint32_t)v,
                       (unsigned long)(uint32_t)v));
    }
    check(snprintf(buf, sizeof buf, "%s/%10s/%-6s/%.3s/%c%c%%", "dsc", "right", "left",
                   "truncate", 'o', 'k'));
    check(snprintf(buf, sizeof buf, "%lld %llx", -1234567890123LL, 0xfedcba9876543210ULL));
    check(snprintf(buf, 8, "overflowing %d", 12345));
}
