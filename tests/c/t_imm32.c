/* Immediate operands at the edges of the instruction short forms (5-bit,
 * 6/7-bit signed, 16-bit, 24-bit, 32-bit) in add, sub, and, or, xor,
 * compares, on 32-bit values (dsc-as once loaded $00FF8000..$00FFFFFF as negative). Generated: one function per constant, so each constant
 * reaches an instruction rather than a register. */
#include "harness.h"

static void c0(uint32_t v, int32_t s)
{
    R32(v + 0x0ul); R32(v - 0x0ul); R32(v & 0x0ul); R32(v | 0x0ul); R32(v ^ 0x0ul);
    R16((v < 0x0ul) | (v == 0x0ul) << 1 | (v > 0x0ul) << 2 |
        (s < (int32_t)0x0ul) << 3 | (s >= (int32_t)0x0ul) << 4);
}
static void c1(uint32_t v, int32_t s)
{
    R32(v + 0x1ul); R32(v - 0x1ul); R32(v & 0x1ul); R32(v | 0x1ul); R32(v ^ 0x1ul);
    R16((v < 0x1ul) | (v == 0x1ul) << 1 | (v > 0x1ul) << 2 |
        (s < (int32_t)0x1ul) << 3 | (s >= (int32_t)0x1ul) << 4);
}
static void c2(uint32_t v, int32_t s)
{
    R32(v + 0x1ful); R32(v - 0x1ful); R32(v & 0x1ful); R32(v | 0x1ful); R32(v ^ 0x1ful);
    R16((v < 0x1ful) | (v == 0x1ful) << 1 | (v > 0x1ful) << 2 |
        (s < (int32_t)0x1ful) << 3 | (s >= (int32_t)0x1ful) << 4);
}
static void c3(uint32_t v, int32_t s)
{
    R32(v + 0x20ul); R32(v - 0x20ul); R32(v & 0x20ul); R32(v | 0x20ul); R32(v ^ 0x20ul);
    R16((v < 0x20ul) | (v == 0x20ul) << 1 | (v > 0x20ul) << 2 |
        (s < (int32_t)0x20ul) << 3 | (s >= (int32_t)0x20ul) << 4);
}
static void c4(uint32_t v, int32_t s)
{
    R32(v + 0x3ful); R32(v - 0x3ful); R32(v & 0x3ful); R32(v | 0x3ful); R32(v ^ 0x3ful);
    R16((v < 0x3ful) | (v == 0x3ful) << 1 | (v > 0x3ful) << 2 |
        (s < (int32_t)0x3ful) << 3 | (s >= (int32_t)0x3ful) << 4);
}
static void c5(uint32_t v, int32_t s)
{
    R32(v + 0x40ul); R32(v - 0x40ul); R32(v & 0x40ul); R32(v | 0x40ul); R32(v ^ 0x40ul);
    R16((v < 0x40ul) | (v == 0x40ul) << 1 | (v > 0x40ul) << 2 |
        (s < (int32_t)0x40ul) << 3 | (s >= (int32_t)0x40ul) << 4);
}
static void c6(uint32_t v, int32_t s)
{
    R32(v + 0x7ffful); R32(v - 0x7ffful); R32(v & 0x7ffful); R32(v | 0x7ffful); R32(v ^ 0x7ffful);
    R16((v < 0x7ffful) | (v == 0x7ffful) << 1 | (v > 0x7ffful) << 2 |
        (s < (int32_t)0x7ffful) << 3 | (s >= (int32_t)0x7ffful) << 4);
}
static void c7(uint32_t v, int32_t s)
{
    R32(v + 0x8000ul); R32(v - 0x8000ul); R32(v & 0x8000ul); R32(v | 0x8000ul); R32(v ^ 0x8000ul);
    R16((v < 0x8000ul) | (v == 0x8000ul) << 1 | (v > 0x8000ul) << 2 |
        (s < (int32_t)0x8000ul) << 3 | (s >= (int32_t)0x8000ul) << 4);
}
static void c8(uint32_t v, int32_t s)
{
    R32(v + 0xfffful); R32(v - 0xfffful); R32(v & 0xfffful); R32(v | 0xfffful); R32(v ^ 0xfffful);
    R16((v < 0xfffful) | (v == 0xfffful) << 1 | (v > 0xfffful) << 2 |
        (s < (int32_t)0xfffful) << 3 | (s >= (int32_t)0xfffful) << 4);
}
static void c9(uint32_t v, int32_t s)
{
    R32(v + 0x10000ul); R32(v - 0x10000ul); R32(v & 0x10000ul); R32(v | 0x10000ul); R32(v ^ 0x10000ul);
    R16((v < 0x10000ul) | (v == 0x10000ul) << 1 | (v > 0x10000ul) << 2 |
        (s < (int32_t)0x10000ul) << 3 | (s >= (int32_t)0x10000ul) << 4);
}
static void c10(uint32_t v, int32_t s)
{
    R32(v + 0x7ffffful); R32(v - 0x7ffffful); R32(v & 0x7ffffful); R32(v | 0x7ffffful); R32(v ^ 0x7ffffful);
    R16((v < 0x7ffffful) | (v == 0x7ffffful) << 1 | (v > 0x7ffffful) << 2 |
        (s < (int32_t)0x7ffffful) << 3 | (s >= (int32_t)0x7ffffful) << 4);
}
static void c11(uint32_t v, int32_t s)
{
    R32(v + 0x800000ul); R32(v - 0x800000ul); R32(v & 0x800000ul); R32(v | 0x800000ul); R32(v ^ 0x800000ul);
    R16((v < 0x800000ul) | (v == 0x800000ul) << 1 | (v > 0x800000ul) << 2 |
        (s < (int32_t)0x800000ul) << 3 | (s >= (int32_t)0x800000ul) << 4);
}
static void c12(uint32_t v, int32_t s)
{
    R32(v + 0xff7ffful); R32(v - 0xff7ffful); R32(v & 0xff7ffful); R32(v | 0xff7ffful); R32(v ^ 0xff7ffful);
    R16((v < 0xff7ffful) | (v == 0xff7ffful) << 1 | (v > 0xff7ffful) << 2 |
        (s < (int32_t)0xff7ffful) << 3 | (s >= (int32_t)0xff7ffful) << 4);
}
static void c13(uint32_t v, int32_t s)
{
    R32(v + 0xff8000ul); R32(v - 0xff8000ul); R32(v & 0xff8000ul); R32(v | 0xff8000ul); R32(v ^ 0xff8000ul);
    R16((v < 0xff8000ul) | (v == 0xff8000ul) << 1 | (v > 0xff8000ul) << 2 |
        (s < (int32_t)0xff8000ul) << 3 | (s >= (int32_t)0xff8000ul) << 4);
}
static void c14(uint32_t v, int32_t s)
{
    R32(v + 0xfffffful); R32(v - 0xfffffful); R32(v & 0xfffffful); R32(v | 0xfffffful); R32(v ^ 0xfffffful);
    R16((v < 0xfffffful) | (v == 0xfffffful) << 1 | (v > 0xfffffful) << 2 |
        (s < (int32_t)0xfffffful) << 3 | (s >= (int32_t)0xfffffful) << 4);
}
static void c15(uint32_t v, int32_t s)
{
    R32(v + 0x1000000ul); R32(v - 0x1000000ul); R32(v & 0x1000000ul); R32(v | 0x1000000ul); R32(v ^ 0x1000000ul);
    R16((v < 0x1000000ul) | (v == 0x1000000ul) << 1 | (v > 0x1000000ul) << 2 |
        (s < (int32_t)0x1000000ul) << 3 | (s >= (int32_t)0x1000000ul) << 4);
}
static void c16(uint32_t v, int32_t s)
{
    R32(v + 0x7ffffffful); R32(v - 0x7ffffffful); R32(v & 0x7ffffffful); R32(v | 0x7ffffffful); R32(v ^ 0x7ffffffful);
    R16((v < 0x7ffffffful) | (v == 0x7ffffffful) << 1 | (v > 0x7ffffffful) << 2 |
        (s < (int32_t)0x7ffffffful) << 3 | (s >= (int32_t)0x7ffffffful) << 4);
}
static void c17(uint32_t v, int32_t s)
{
    R32(v + 0x80000000ul); R32(v - 0x80000000ul); R32(v & 0x80000000ul); R32(v | 0x80000000ul); R32(v ^ 0x80000000ul);
    R16((v < 0x80000000ul) | (v == 0x80000000ul) << 1 | (v > 0x80000000ul) << 2 |
        (s < (int32_t)0x80000000ul) << 3 | (s >= (int32_t)0x80000000ul) << 4);
}
static void c18(uint32_t v, int32_t s)
{
    R32(v + 0xffff7ffful); R32(v - 0xffff7ffful); R32(v & 0xffff7ffful); R32(v | 0xffff7ffful); R32(v ^ 0xffff7ffful);
    R16((v < 0xffff7ffful) | (v == 0xffff7ffful) << 1 | (v > 0xffff7ffful) << 2 |
        (s < (int32_t)0xffff7ffful) << 3 | (s >= (int32_t)0xffff7ffful) << 4);
}
static void c19(uint32_t v, int32_t s)
{
    R32(v + 0xffff8000ul); R32(v - 0xffff8000ul); R32(v & 0xffff8000ul); R32(v | 0xffff8000ul); R32(v ^ 0xffff8000ul);
    R16((v < 0xffff8000ul) | (v == 0xffff8000ul) << 1 | (v > 0xffff8000ul) << 2 |
        (s < (int32_t)0xffff8000ul) << 3 | (s >= (int32_t)0xffff8000ul) << 4);
}
static void c20(uint32_t v, int32_t s)
{
    R32(v + 0xffffffc0ul); R32(v - 0xffffffc0ul); R32(v & 0xffffffc0ul); R32(v | 0xffffffc0ul); R32(v ^ 0xffffffc0ul);
    R16((v < 0xffffffc0ul) | (v == 0xffffffc0ul) << 1 | (v > 0xffffffc0ul) << 2 |
        (s < (int32_t)0xffffffc0ul) << 3 | (s >= (int32_t)0xffffffc0ul) << 4);
}
static void c21(uint32_t v, int32_t s)
{
    R32(v + 0xffffffe0ul); R32(v - 0xffffffe0ul); R32(v & 0xffffffe0ul); R32(v | 0xffffffe0ul); R32(v ^ 0xffffffe0ul);
    R16((v < 0xffffffe0ul) | (v == 0xffffffe0ul) << 1 | (v > 0xffffffe0ul) << 2 |
        (s < (int32_t)0xffffffe0ul) << 3 | (s >= (int32_t)0xffffffe0ul) << 4);
}
static void c22(uint32_t v, int32_t s)
{
    R32(v + 0xfffffffful); R32(v - 0xfffffffful); R32(v & 0xfffffffful); R32(v | 0xfffffffful); R32(v ^ 0xfffffffful);
    R16((v < 0xfffffffful) | (v == 0xfffffffful) << 1 | (v > 0xfffffffful) << 2 |
        (s < (int32_t)0xfffffffful) << 3 | (s >= (int32_t)0xfffffffful) << 4);
}
void run_tests(void)
{
    unsigned i;
    for (i = 0; i < 16; i++) {
        c0(u32v[i], s32v[i]);
        c1(u32v[i], s32v[i]);
        c2(u32v[i], s32v[i]);
        c3(u32v[i], s32v[i]);
        c4(u32v[i], s32v[i]);
        c5(u32v[i], s32v[i]);
        c6(u32v[i], s32v[i]);
        c7(u32v[i], s32v[i]);
        c8(u32v[i], s32v[i]);
        c9(u32v[i], s32v[i]);
        c10(u32v[i], s32v[i]);
        c11(u32v[i], s32v[i]);
        c12(u32v[i], s32v[i]);
        c13(u32v[i], s32v[i]);
        c14(u32v[i], s32v[i]);
        c15(u32v[i], s32v[i]);
        c16(u32v[i], s32v[i]);
        c17(u32v[i], s32v[i]);
        c18(u32v[i], s32v[i]);
        c19(u32v[i], s32v[i]);
        c20(u32v[i], s32v[i]);
        c21(u32v[i], s32v[i]);
        c22(u32v[i], s32v[i]);
    }
}
