/* Integer helpers the DSC backend calls (libgcc names): 16- and 32-bit
 * multiply, divide and remainder: division with DIV where the divisor fits
 * (below), the rest plain shift-and-add/subtract versions, written so they
 * never call themselves.
 * int is 16 bits, long 32. */

typedef unsigned short u16;
typedef short s16;
typedef unsigned long u32;
typedef long s32;

u16 __mulhi3(u16 a, u16 b)
{
    u16 r = 0;
    while (b) {
        if (b & 1)
            r += a;
        a <<= 1;
        b >>= 1;
    }
    return r;
}

u32 __mulsi3(u32 a, u32 b)
{
    u32 r = 0;
    while (b) {
        if (b & 1)
            r += a;
        a <<= 1;
        b >>= 1;
    }
    return r;
}

/* 16-bit division with the DIV iteration (core manual 5.3.4.2, positive
 * integer data): B = n, ASL B, clear C, 16 x DIV d,B leaves the quotient in
 * B0; ADD d,B and ASR B then leave the remainder in B1. DIV takes a signed
 * 16-bit divisor and needs the dividend's high word (0 or 1 after the ASL)
 * below it, so d >= 0x8000 (quotient 0 or 1) and d == 1 are done apart;
 * for d >= 2 the quotient is below 2^15 and fits (tests/c/t_div16.c). */
static u16 div_step(u32 x, u16 d, u16 *rem)
{
    /* x < d * 2^15, 2 <= d < 0x8000. SXT.L sets the extension B2 (0: x is
     * positive), which DIV needs and the compiler's own moves into B leave
     * undefined. */
    register u32 b __asm__("b") = x;
    __asm__("sxt.l B,B\n\tasl B\n\tbfclr #1,SR\n\trep #16\n\tdiv %1,B"
            : "+r"(b) : "r"(d));
    u16 q = (u16)b;
    __asm__("add %1,B\n\tasr B" : "+r"(b) : "r"(d));
    *rem = (u16)(b >> 16);
    return q;
}

static u16 udivmod16(u16 n, u16 d, u16 *rem)
{
    if (d & 0x8000) {
        if (n >= d) {
            *rem = n - d;
            return 1;
        }
        *rem = n;
        return 0;
    }
    if (d == 1) {
        *rem = 0;
        return n;
    }
    return div_step(n, d, rem);
}

/* 32-bit division: by a divisor of 2..0x7FFF with three DIV runs (the high
 * word, then two bytes of the low word, each dividend below d * 2^8 so the
 * quotient fits); 16-bit operands with udivmod16; otherwise the loop. */
static u32 udivmod32(u32 n, u32 d, u32 *rem)
{
    if (d < 0x8000 && d >= 2) {
        u16 r, q1 = div_step(n >> 16, (u16)d, &r);
        u16 q2 = div_step((u32)r << 8 | (u16)(n >> 8 & 0xff), (u16)d, &r);
        u16 q3 = div_step((u32)r << 8 | (u16)(n & 0xff), (u16)d, &r);
        *rem = r;
        return (u32)q1 << 16 | (u32)q2 << 8 | q3;
    }
    if (n >> 16 == 0 && d >> 16 == 0) {
        u16 r, q = udivmod16((u16)n, (u16)d, &r);
        *rem = r;
        return q;
    }
    u32 q = 0, r = 0;
    for (int i = 31; i >= 0; i--) {
        r = (r << 1) | ((n >> i) & 1);
        if (r >= d) {
            r -= d;
            q |= (u32)1 << i;
        }
    }
    *rem = r;
    return q;
}

u16 __udivhi3(u16 n, u16 d) { u16 r; return udivmod16(n, d, &r); }
u16 __umodhi3(u16 n, u16 d) { u16 r; udivmod16(n, d, &r); return r; }

s16 __divhi3(s16 n, s16 d)
{
    u16 r, q = udivmod16(n < 0 ? -n : n, d < 0 ? -d : d, &r);
    return (n < 0) != (d < 0) ? -q : q;
}

s16 __modhi3(s16 n, s16 d)
{
    u16 r;
    udivmod16(n < 0 ? -n : n, d < 0 ? -d : d, &r);
    return n < 0 ? -r : r;
}

u32 __udivsi3(u32 n, u32 d) { u32 r; return udivmod32(n, d, &r); }
u32 __umodsi3(u32 n, u32 d) { u32 r; udivmod32(n, d, &r); return r; }

s32 __divsi3(s32 n, s32 d)
{
    u32 r, q = udivmod32(n < 0 ? -n : n, d < 0 ? -d : d, &r);
    return (n < 0) != (d < 0) ? -q : q;
}

s32 __modsi3(s32 n, s32 d)
{
    u32 r;
    udivmod32(n < 0 ? -n : n, d < 0 ? -d : d, &r);
    return n < 0 ? -r : r;
}
