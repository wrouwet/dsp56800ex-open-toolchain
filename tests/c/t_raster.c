/* 1-bit raster graphics on a 64x48 framebuffer of bytes: pixel set/test,
 * Bresenham lines in all octants, midpoint circles, a scanline flood fill
 * with an explicit stack, rectangle XOR, 8x8 bit-matrix transpose (for a
 * 90-degree rotation), row run-length encoding and per-row/column counts. */
#include "harness.h"

#define W 64
#define H 48
#define STRIDE (W / 8)

static uint8_t fb[H * STRIDE];

static void clear(void)
{
    for (unsigned i = 0; i < sizeof fb; i++)
        fb[i] = 0;
}

static void pset(int16_t x, int16_t y)
{
    if ((uint16_t)x < W && (uint16_t)y < H)
        fb[y * STRIDE + (x >> 3)] |= (uint8_t)(0x80 >> (x & 7));
}

static int16_t ptest(int16_t x, int16_t y)
{
    if ((uint16_t)x >= W || (uint16_t)y >= H)
        return 1;                               /* outside counts as a wall */
    return (fb[y * STRIDE + (x >> 3)] >> (7 - (x & 7))) & 1;
}

static void line(int16_t x0, int16_t y0, int16_t x1, int16_t y1)
{
    int16_t dx = x1 > x0 ? x1 - x0 : x0 - x1, sx = x0 < x1 ? 1 : -1;
    int16_t dy = y1 > y0 ? y0 - y1 : y1 - y0, sy = y0 < y1 ? 1 : -1;
    int16_t err = dx + dy;
    for (;;) {
        pset(x0, y0);
        if (x0 == x1 && y0 == y1)
            break;
        int16_t e2 = (int16_t)(2 * err);
        if (e2 >= dy) {
            err += dy;
            x0 += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y0 += sy;
        }
    }
}

static void circle(int16_t cx, int16_t cy, int16_t r)
{
    int16_t x = r, y = 0, err = (int16_t)(1 - r);
    while (x >= y) {
        pset(cx + x, cy + y); pset(cx + y, cy + x);
        pset(cx - y, cy + x); pset(cx - x, cy + y);
        pset(cx - x, cy - y); pset(cx - y, cy - x);
        pset(cx + y, cy - x); pset(cx + x, cy - y);
        y++;
        if (err < 0) {
            err += (int16_t)(2 * y + 1);
        } else {
            x--;
            err += (int16_t)(2 * (y - x) + 1);
        }
    }
}

/* Scanline fill: pop a seed, extend it left and right, push the spans
 * above and below. Returns the pixels filled, or -1 if the stack ran out. */
static int16_t fill(int16_t x, int16_t y)
{
    static int16_t stack[2 * 96];
    int16_t sp = 0, n = 0;
    if (ptest(x, y))
        return 0;
    stack[sp++] = x;
    stack[sp++] = y;
    while (sp) {
        y = stack[--sp];
        x = stack[--sp];
        if (ptest(x, y))
            continue;
        int16_t l = x, r = x;
        while (!ptest((int16_t)(l - 1), y))
            l--;
        while (!ptest((int16_t)(r + 1), y))
            r++;
        for (int16_t i = l; i <= r; i++) {
            pset(i, y);
            n++;
        }
        for (int16_t dy = -1; dy <= 1; dy += 2) {
            int16_t yy = (int16_t)(y + dy), in = 0;
            for (int16_t i = l; i <= r; i++) {
                if (!ptest(i, yy)) {
                    if (!in) {
                        if (sp + 2 > (int16_t)N_ELEMS(stack))
                            return -1;
                        stack[sp++] = i;
                        stack[sp++] = yy;
                        in = 1;
                    }
                } else {
                    in = 0;
                }
            }
        }
    }
    return n;
}

static void xor_rect(int16_t x0, int16_t y0, int16_t x1, int16_t y1)
{
    for (int16_t y = y0; y <= y1; y++)
        for (int16_t x = x0; x <= x1; x++)
            fb[y * STRIDE + (x >> 3)] ^= (uint8_t)(0x80 >> (x & 7));
}

/* Transpose an 8x8 bit block held as 8 bytes (row 0 in the top byte). */
static uint64_t transpose8(uint64_t x)
{
    uint64_t t;
    t = (x ^ (x >> 7)) & 0x00AA00AA00AA00AAull;
    x ^= t ^ (t << 7);
    t = (x ^ (x >> 14)) & 0x0000CCCC0000CCCCull;
    x ^= t ^ (t << 14);
    t = (x ^ (x >> 28)) & 0x00000000F0F0F0F0ull;
    x ^= t ^ (t << 28);
    return x;
}

static uint64_t block(int16_t bx, int16_t by)
{
    uint64_t v = 0;
    for (int16_t r = 0; r < 8; r++)
        v = (v << 8) | fb[(by * 8 + r) * STRIDE + bx];
    return v;
}

static uint16_t checksum(void)
{
    uint16_t h = 0xffff;
    for (unsigned i = 0; i < sizeof fb; i++) {
        h ^= fb[i];
        h = (uint16_t)((h << 5) | (h >> 11));
        h = (uint16_t)(h + 0x9e37);
    }
    return h;
}

static int16_t count_row(int16_t y)
{
    int16_t n = 0;
    for (int16_t i = 0; i < STRIDE; i++)
        n = (int16_t)(n + __builtin_popcount(fb[y * STRIDE + i]));
    return n;
}

/* Run lengths of one row, alternating background/ink, starting with
 * background; returns the number of runs. */
static int16_t rle_row(int16_t y, uint8_t *runs)
{
    int16_t n = 0, cur = 0, len = 0;
    for (int16_t x = 0; x < W; x++) {
        if (ptest(x, y) != cur) {
            runs[n++] = (uint8_t)len;
            cur ^= 1;
            len = 0;
        }
        len++;
    }
    runs[n++] = (uint8_t)len;
    return n;
}

static volatile const int16_t pts[] = {
    0, 0, 63, 47,   63, 0, 0, 47,   5, 40, 60, 3,   32, 2, 33, 45,
    1, 24, 62, 25,  50, 10, 10, 11,  20, 46, 21, 1,  7, 7, 7, 7,
    -10, 5, 70, 9,  30, -5, 34, 60,
};

void run_tests(void)
{
    clear();
    for (unsigned i = 0; i < N_ELEMS(pts); i += 4) {
        line(pts[i], pts[i + 1], pts[i + 2], pts[i + 3]);
        R16(checksum());
    }
    for (int16_t y = 0; y < H; y += 5)
        RS16(count_row(y));

    /* Circles, then fill inside and outside them. */
    clear();
    circle(20, 20, 15);
    circle(20, 20, 6);
    circle(50, 30, 10);
    R16(checksum());
    RS16(fill(20, 20));                     /* inner disc */
    RS16(fill(20, 9));                      /* the ring */
    RS16(fill(50, 30));
    R16(checksum());
    RS16(fill(0, 47));                      /* everything outside */
    RS16(fill(20, 20));                     /* already filled: 0 */
    R16(checksum());
    RS16(count_row(20));
    RS16(count_row(47));

    /* A maze-like pattern the fill has to wind through. */
    clear();
    for (int16_t k = 0; k < 6; k++) {
        int16_t x = (int16_t)(4 + 10 * k);
        line(x, (int16_t)(k & 1 ? 0 : 6), x, (int16_t)(k & 1 ? 41 : 47));
    }
    RS16(fill(1, 1));
    R16(checksum());

    clear();
    xor_rect(3, 3, 40, 20);
    xor_rect(10, 10, 60, 40);
    R16(checksum());
    uint8_t runs[W + 1];
    for (int16_t y = 0; y < H; y += 7) {
        int16_t n = rle_row(y, runs);
        RS16(n);
        for (int16_t i = 0; i < n; i++)
            R8(runs[i]);
    }

    /* 8x8 transposes: a block of the drawing, twice gives it back. */
    clear();
    line(0, 0, 63, 47);
    circle(12, 12, 9);
    for (int16_t b = 0; b < 4; b++) {
        uint64_t v = block((int16_t)(2 * b), (int16_t)(b * 3 / 2));   /* along the line */
        uint64_t t = transpose8(v);
        R32(v);
        R32(v >> 32);
        R32(t);
        R32(t >> 32);
        R8(transpose8(t) == v);
    }
    R32(transpose8(0x8040201008040201ull));
    R32(transpose8(0xff00000000000000ull) >> 32);
    R32(transpose8(0xff00000000000000ull));
}
