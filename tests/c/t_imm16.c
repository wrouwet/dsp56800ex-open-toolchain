/* Immediate operands at the edges of the instruction short forms (5-bit,
 * 6/7-bit signed, 16-bit, 24-bit, 32-bit) in add, sub, and, or, xor,
 * compares and multiply, on 16-bit values. Generated: one function per constant, so each constant
 * reaches an instruction rather than a register. */
#include "harness.h"

static void c0(uint16_t v, int16_t s)
{
    R16(v + 0x0u); R16(v - 0x0u); R16(v & 0x0u); R16(v | 0x0u); R16(v ^ 0x0u);
    R16((v < 0x0u) | (v == 0x0u) << 1 | (v > 0x0u) << 2 |
        (s < (int16_t)0x0) << 3 | (s >= (int16_t)0x0) << 4);
    R16(v * 0x0u);
}
static void c1(uint16_t v, int16_t s)
{
    R16(v + 0x1u); R16(v - 0x1u); R16(v & 0x1u); R16(v | 0x1u); R16(v ^ 0x1u);
    R16((v < 0x1u) | (v == 0x1u) << 1 | (v > 0x1u) << 2 |
        (s < (int16_t)0x1) << 3 | (s >= (int16_t)0x1) << 4);
    R16(v * 0x1u);
}
static void c2(uint16_t v, int16_t s)
{
    R16(v + 0xfu); R16(v - 0xfu); R16(v & 0xfu); R16(v | 0xfu); R16(v ^ 0xfu);
    R16((v < 0xfu) | (v == 0xfu) << 1 | (v > 0xfu) << 2 |
        (s < (int16_t)0xf) << 3 | (s >= (int16_t)0xf) << 4);
    R16(v * 0xfu);
}
static void c3(uint16_t v, int16_t s)
{
    R16(v + 0x10u); R16(v - 0x10u); R16(v & 0x10u); R16(v | 0x10u); R16(v ^ 0x10u);
    R16((v < 0x10u) | (v == 0x10u) << 1 | (v > 0x10u) << 2 |
        (s < (int16_t)0x10) << 3 | (s >= (int16_t)0x10) << 4);
    R16(v * 0x10u);
}
static void c4(uint16_t v, int16_t s)
{
    R16(v + 0x1fu); R16(v - 0x1fu); R16(v & 0x1fu); R16(v | 0x1fu); R16(v ^ 0x1fu);
    R16((v < 0x1fu) | (v == 0x1fu) << 1 | (v > 0x1fu) << 2 |
        (s < (int16_t)0x1f) << 3 | (s >= (int16_t)0x1f) << 4);
    R16(v * 0x1fu);
}
static void c5(uint16_t v, int16_t s)
{
    R16(v + 0x20u); R16(v - 0x20u); R16(v & 0x20u); R16(v | 0x20u); R16(v ^ 0x20u);
    R16((v < 0x20u) | (v == 0x20u) << 1 | (v > 0x20u) << 2 |
        (s < (int16_t)0x20) << 3 | (s >= (int16_t)0x20) << 4);
    R16(v * 0x20u);
}
static void c6(uint16_t v, int16_t s)
{
    R16(v + 0x3fu); R16(v - 0x3fu); R16(v & 0x3fu); R16(v | 0x3fu); R16(v ^ 0x3fu);
    R16((v < 0x3fu) | (v == 0x3fu) << 1 | (v > 0x3fu) << 2 |
        (s < (int16_t)0x3f) << 3 | (s >= (int16_t)0x3f) << 4);
    R16(v * 0x3fu);
}
static void c7(uint16_t v, int16_t s)
{
    R16(v + 0x40u); R16(v - 0x40u); R16(v & 0x40u); R16(v | 0x40u); R16(v ^ 0x40u);
    R16((v < 0x40u) | (v == 0x40u) << 1 | (v > 0x40u) << 2 |
        (s < (int16_t)0x40) << 3 | (s >= (int16_t)0x40) << 4);
    R16(v * 0x40u);
}
static void c8(uint16_t v, int16_t s)
{
    R16(v + 0x7fu); R16(v - 0x7fu); R16(v & 0x7fu); R16(v | 0x7fu); R16(v ^ 0x7fu);
    R16((v < 0x7fu) | (v == 0x7fu) << 1 | (v > 0x7fu) << 2 |
        (s < (int16_t)0x7f) << 3 | (s >= (int16_t)0x7f) << 4);
    R16(v * 0x7fu);
}
static void c9(uint16_t v, int16_t s)
{
    R16(v + 0x80u); R16(v - 0x80u); R16(v & 0x80u); R16(v | 0x80u); R16(v ^ 0x80u);
    R16((v < 0x80u) | (v == 0x80u) << 1 | (v > 0x80u) << 2 |
        (s < (int16_t)0x80) << 3 | (s >= (int16_t)0x80) << 4);
    R16(v * 0x80u);
}
static void c10(uint16_t v, int16_t s)
{
    R16(v + 0xffu); R16(v - 0xffu); R16(v & 0xffu); R16(v | 0xffu); R16(v ^ 0xffu);
    R16((v < 0xffu) | (v == 0xffu) << 1 | (v > 0xffu) << 2 |
        (s < (int16_t)0xff) << 3 | (s >= (int16_t)0xff) << 4);
    R16(v * 0xffu);
}
static void c11(uint16_t v, int16_t s)
{
    R16(v + 0x100u); R16(v - 0x100u); R16(v & 0x100u); R16(v | 0x100u); R16(v ^ 0x100u);
    R16((v < 0x100u) | (v == 0x100u) << 1 | (v > 0x100u) << 2 |
        (s < (int16_t)0x100) << 3 | (s >= (int16_t)0x100) << 4);
    R16(v * 0x100u);
}
static void c12(uint16_t v, int16_t s)
{
    R16(v + 0x7fffu); R16(v - 0x7fffu); R16(v & 0x7fffu); R16(v | 0x7fffu); R16(v ^ 0x7fffu);
    R16((v < 0x7fffu) | (v == 0x7fffu) << 1 | (v > 0x7fffu) << 2 |
        (s < (int16_t)0x7fff) << 3 | (s >= (int16_t)0x7fff) << 4);
    R16(v * 0x7fffu);
}
static void c13(uint16_t v, int16_t s)
{
    R16(v + 0x8000u); R16(v - 0x8000u); R16(v & 0x8000u); R16(v | 0x8000u); R16(v ^ 0x8000u);
    R16((v < 0x8000u) | (v == 0x8000u) << 1 | (v > 0x8000u) << 2 |
        (s < (int16_t)0x8000) << 3 | (s >= (int16_t)0x8000) << 4);
    R16(v * 0x8000u);
}
static void c14(uint16_t v, int16_t s)
{
    R16(v + 0x8001u); R16(v - 0x8001u); R16(v & 0x8001u); R16(v | 0x8001u); R16(v ^ 0x8001u);
    R16((v < 0x8001u) | (v == 0x8001u) << 1 | (v > 0x8001u) << 2 |
        (s < (int16_t)0x8001) << 3 | (s >= (int16_t)0x8001) << 4);
    R16(v * 0x8001u);
}
static void c15(uint16_t v, int16_t s)
{
    R16(v + 0xff80u); R16(v - 0xff80u); R16(v & 0xff80u); R16(v | 0xff80u); R16(v ^ 0xff80u);
    R16((v < 0xff80u) | (v == 0xff80u) << 1 | (v > 0xff80u) << 2 |
        (s < (int16_t)0xff80) << 3 | (s >= (int16_t)0xff80) << 4);
    R16(v * 0xff80u);
}
static void c16(uint16_t v, int16_t s)
{
    R16(v + 0xffbfu); R16(v - 0xffbfu); R16(v & 0xffbfu); R16(v | 0xffbfu); R16(v ^ 0xffbfu);
    R16((v < 0xffbfu) | (v == 0xffbfu) << 1 | (v > 0xffbfu) << 2 |
        (s < (int16_t)0xffbf) << 3 | (s >= (int16_t)0xffbf) << 4);
    R16(v * 0xffbfu);
}
static void c17(uint16_t v, int16_t s)
{
    R16(v + 0xffc0u); R16(v - 0xffc0u); R16(v & 0xffc0u); R16(v | 0xffc0u); R16(v ^ 0xffc0u);
    R16((v < 0xffc0u) | (v == 0xffc0u) << 1 | (v > 0xffc0u) << 2 |
        (s < (int16_t)0xffc0) << 3 | (s >= (int16_t)0xffc0) << 4);
    R16(v * 0xffc0u);
}
static void c18(uint16_t v, int16_t s)
{
    R16(v + 0xffe0u); R16(v - 0xffe0u); R16(v & 0xffe0u); R16(v | 0xffe0u); R16(v ^ 0xffe0u);
    R16((v < 0xffe0u) | (v == 0xffe0u) << 1 | (v > 0xffe0u) << 2 |
        (s < (int16_t)0xffe0) << 3 | (s >= (int16_t)0xffe0) << 4);
    R16(v * 0xffe0u);
}
static void c19(uint16_t v, int16_t s)
{
    R16(v + 0xfff0u); R16(v - 0xfff0u); R16(v & 0xfff0u); R16(v | 0xfff0u); R16(v ^ 0xfff0u);
    R16((v < 0xfff0u) | (v == 0xfff0u) << 1 | (v > 0xfff0u) << 2 |
        (s < (int16_t)0xfff0) << 3 | (s >= (int16_t)0xfff0) << 4);
    R16(v * 0xfff0u);
}
static void c20(uint16_t v, int16_t s)
{
    R16(v + 0xffffu); R16(v - 0xffffu); R16(v & 0xffffu); R16(v | 0xffffu); R16(v ^ 0xffffu);
    R16((v < 0xffffu) | (v == 0xffffu) << 1 | (v > 0xffffu) << 2 |
        (s < (int16_t)0xffff) << 3 | (s >= (int16_t)0xffff) << 4);
    R16(v * 0xffffu);
}
void run_tests(void)
{
    unsigned i;
    for (i = 0; i < 16; i++) {
        c0(u16v[i], s16v[i]);
        c1(u16v[i], s16v[i]);
        c2(u16v[i], s16v[i]);
        c3(u16v[i], s16v[i]);
        c4(u16v[i], s16v[i]);
        c5(u16v[i], s16v[i]);
        c6(u16v[i], s16v[i]);
        c7(u16v[i], s16v[i]);
        c8(u16v[i], s16v[i]);
        c9(u16v[i], s16v[i]);
        c10(u16v[i], s16v[i]);
        c11(u16v[i], s16v[i]);
        c12(u16v[i], s16v[i]);
        c13(u16v[i], s16v[i]);
        c14(u16v[i], s16v[i]);
        c15(u16v[i], s16v[i]);
        c16(u16v[i], s16v[i]);
        c17(u16v[i], s16v[i]);
        c18(u16v[i], s16v[i]);
        c19(u16v[i], s16v[i]);
        c20(u16v[i], s16v[i]);
    }
}
