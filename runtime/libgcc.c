/* Integer helpers the DSC backend calls (libgcc names): 16- and 32-bit
 * multiply, divide and remainder: 16-bit division with DIV, the rest plain
 * shift-and-add/subtract versions, written so they never call themselves.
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
    /* CLR B also clears the extension B2, which DIV needs (the compiler's
     * own 32-bit moves into B leave it undefined). */
    register u32 b __asm__("b");
    __asm__("clr B\n\tmove.w %1,B0\n\tasl B\n\tbfclr #1,SR\n\trep #16\n\tdiv %2,B"
            : "=r"(b) : "r"(n), "r"(d));
    u16 q = (u16)b;
    __asm__("add %1,B\n\tasr B" : "+r"(b) : "r"(d));
    *rem = (u16)(b >> 16);
    return q;
}

static u16 udivmod16_loop(u16 n, u16 d, u16 *rem)
{
    u16 q = 0, r = 0;
    for (int i = 15; i >= 0; i--) {
        r = (r << 1) | ((n >> i) & 1);
        if (r >= d) {
            r -= d;
            q |= (u16)1 << i;
        }
    }
    *rem = r;
    return q;
}

static u32 udivmod32(u32 n, u32 d, u32 *rem)
{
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
