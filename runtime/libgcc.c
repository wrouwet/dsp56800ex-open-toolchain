/* Integer helpers the DSC backend calls (libgcc names): 16- and 32-bit
 * multiply, divide and remainder. Plain shift-and-add/subtract versions,
 * written so they never call themselves; faster ones using IMPY/DIV can
 * replace them later. int is 16 bits, long 32. */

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

static u16 udivmod16(u16 n, u16 d, u16 *rem)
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
