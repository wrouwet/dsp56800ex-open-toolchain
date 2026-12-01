/* Recursion: deep, mutual, Ackermann, recursive descent parser. */
#include "harness.h"

__attribute__((noinline)) static uint16_t depth(uint16_t n)
{
    volatile uint16_t pad[3] = {n, n, n};
    return n ? (uint16_t)(depth(n - 1) + pad[1] % 7) : 0;
}

static int16_t is_odd(uint16_t n);
__attribute__((noinline)) static int16_t is_even(uint16_t n) { return n ? is_odd(n - 1) : 1; }
__attribute__((noinline)) static int16_t is_odd(uint16_t n) { return n ? is_even(n - 1) : 0; }

__attribute__((noinline)) static uint16_t ack(uint16_t m, uint16_t n)
{
    if (!m)
        return n + 1;
    if (!n)
        return ack(m - 1, 1);
    return ack(m - 1, ack(m, n - 1));
}

/* expr := term (('+'|'-') term)* ; term := factor (('*'|'/') factor)* ;
 * factor := number | '(' expr ')' | '-' factor */
static const char *p;
static int32_t expr(void);
static int32_t factor(void)
{
    if (*p == '(') {
        p++;
        int32_t v = expr();
        p++;
        return v;
    }
    if (*p == '-') {
        p++;
        return -factor();
    }
    int32_t v = 0;
    while (*p >= '0' && *p <= '9')
        v = v * 10 + (*p++ - '0');
    return v;
}
static int32_t term(void)
{
    int32_t v = factor();
    while (*p == '*' || *p == '/') {
        char op = *p++;
        int32_t r = factor();
        v = op == '*' ? v * r : v / r;
    }
    return v;
}
static int32_t expr(void)
{
    int32_t v = term();
    while (*p == '+' || *p == '-') {
        char op = *p++;
        int32_t r = term();
        v = op == '+' ? v + r : v - r;
    }
    return v;
}

static int32_t eval(const char *s)
{
    p = s;
    return expr();
}

void run_tests(void)
{
    R16(depth(10));
    R16(depth(150));
    for (uint16_t n = 0; n < 12; n += 3)
        RS16(is_even(n)), RS16(is_odd(n));
    R16(ack(1, 5));
    R16(ack(2, 3));
    R16(ack(3, 3));
    R32(eval("1+2*3"));
    R32(eval("(1+2)*3-4/2"));
    R32(eval("-(7*(8+9))+1000*1000"));
    R32(eval("123456/7-89*(3-10)"));
}
