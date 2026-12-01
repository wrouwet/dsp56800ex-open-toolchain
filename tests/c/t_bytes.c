/* chars: loads, stores, sign/zero extension, strings, byte arrays. */
#include "harness.h"

static char buf[33];
static const char msg[] = "Hello, DSC! 0123456789";
static unsigned char ubuf[16];
static signed char sbuf[16];

static uint16_t my_strlen(const char *s)
{
    uint16_t n = 0;
    while (*s++)
        n++;
    return n;
}

static void my_strcpy(char *d, const char *s)
{
    while ((*d++ = *s++))
        ;
}

void run_tests(void)
{
    R16(my_strlen(msg));
    my_strcpy(buf, msg);
    for (unsigned i = 0; i < sizeof msg; i++)
        R8(buf[i]);
    for (unsigned i = 0; i < N_ELEMS(u8v); i++) {
        ubuf[i] = u8v[i];
        sbuf[i] = s8v[i];
    }
    for (unsigned i = 0; i < N_ELEMS(u8v); i++) {
        R16(ubuf[i]);
        RS16(sbuf[i]);
        R16(ubuf[i] + ubuf[(i + 1) & 7]);
        RS16(sbuf[i] * 2);
        R8(ubuf[i] << 1);
        RS8(sbuf[i] >> 1);
        R32((int32_t)sbuf[i]);
        R32((uint32_t)ubuf[i]);
    }
    for (unsigned i = 0; i < 8; i++)
        buf[i * 2 + 1] = (char)('a' + i);
    for (unsigned i = 0; i < 17; i++)
        R8(buf[i]);
}
