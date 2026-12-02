/* Backtracking sudoku solver with bitmask candidate sets: deep recursion,
 * 2D arrays, popcount/ctz on 16-bit masks, a struct copied by value. */
#include "harness.h"

struct board { uint8_t c[9][9]; uint16_t row[9], col[9], box[9]; };
static uint32_t calls;

static void place(struct board *b, int r, int c, int v)
{
    uint16_t m = (uint16_t)(1u << v);
    b->c[r][c] = (uint8_t)v;
    b->row[r] |= m; b->col[c] |= m; b->box[r / 3 * 3 + c / 3] |= m;
}

static void unplace(struct board *b, int r, int c, int v)
{
    uint16_t m = (uint16_t)~(1u << v);
    b->c[r][c] = 0;
    b->row[r] &= m; b->col[c] &= m; b->box[r / 3 * 3 + c / 3] &= m;
}

static int bits(uint16_t m) { int n = 0; while (m) { m &= m - 1; n++; } return n; }

static int solve(struct board *b)
{
    int r, c, br = -1, bc = -1, best = 10;
    uint16_t bm = 0;
    calls++;
    for (r = 0; r < 9; r++)
        for (c = 0; c < 9; c++)
            if (!b->c[r][c]) {
                uint16_t m = (uint16_t)(~(b->row[r] | b->col[c] | b->box[r / 3 * 3 + c / 3]) & 0x3fe);
                int n = bits(m);
                if (n < best) { best = n; br = r; bc = c; bm = m; }
            }
    if (br < 0) return 1;
    while (bm) {
        int v = __builtin_ctz(bm);
        bm &= bm - 1;
        place(b, br, bc, v);
        if (solve(b)) return 1;
        unplace(b, br, bc, v);
    }
    return 0;
}

static const char *const puzzles[] = {
    "53..7....6..195....98....6.8...6...34..8.3..17...2...6.6....28....419..5....8..79",
    "..9748...7.........2.1.9.....7...24..64.1.59..98...3.....8.3.2.........6...2759..",
    "1....7.9..3..2...8..96..5....53..9...1..8...26....4...3......1..4......7..7...3..",
};

static uint32_t check(const struct board *b)
{
    uint32_t h = 0;
    int r, c;
    for (r = 0; r < 9; r++)
        for (c = 0; c < 9; c++)
            h = h * 7 + b->c[r][c];
    return h;
}

static int valid(struct board b)     /* by value: a 279-byte copy */
{
    int i;
    for (i = 0; i < 9; i++)
        if (b.row[i] != 0x3fe || b.col[i] != 0x3fe || b.box[i] != 0x3fe) return 0;
    return 1;
}

void run_tests(void)
{
    static struct board b;
    unsigned p;
    int r, c;
    for (p = 0; p < N_ELEMS(puzzles); p++) {
        for (r = 0; r < 9; r++) b.row[r] = b.col[r] = b.box[r] = 0;
        for (r = 0; r < 9; r++)
            for (c = 0; c < 9; c++) {
                char ch = puzzles[p][r * 9 + c];
                b.c[r][c] = 0;
                if (ch != '.') place(&b, r, c, ch - '0');
            }
        calls = 0;
        R16(solve(&b));
        R32(calls);
        R32(check(&b));
        R16(valid(b));
        for (r = 0; r < 9; r++) R16(b.c[r][0] * 100 + b.c[r][4] * 10 + b.c[r][8]);
    }
}
