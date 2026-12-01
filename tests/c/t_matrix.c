/* Integer matrices: 4x4 int16 multiply into int32, transpose, 3x3
 * determinant, and matrix powers mod a prime (Fibonacci). */
#include "harness.h"

typedef int16_t m4[4][4];

static void mul4(const m4 a, const m4 b, int32_t c[4][4])
{
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) {
            int32_t s = 0;
            for (int k = 0; k < 4; k++)
                s += (int32_t)a[i][k] * b[k][j];
            c[i][j] = s;
        }
}

static void transpose4(m4 a)
{
    for (int i = 0; i < 4; i++)
        for (int j = i + 1; j < 4; j++) {
            int16_t t = a[i][j];
            a[i][j] = a[j][i];
            a[j][i] = t;
        }
}

static int32_t det3(const int16_t m[3][3])
{
    return (int32_t)m[0][0] * ((int32_t)m[1][1] * m[2][2] - (int32_t)m[1][2] * m[2][1])
         - (int32_t)m[0][1] * ((int32_t)m[1][0] * m[2][2] - (int32_t)m[1][2] * m[2][0])
         + (int32_t)m[0][2] * ((int32_t)m[1][0] * m[2][1] - (int32_t)m[1][1] * m[2][0]);
}

#define P 65521u
static void mulmod2(uint32_t a[2][2], const uint32_t b[2][2])
{
    uint32_t r[2][2];
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 2; j++)
            r[i][j] = (a[i][0] * b[0][j] % P + a[i][1] * b[1][j] % P) % P;
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 2; j++)
            a[i][j] = r[i][j];
}

static uint32_t fib_mod(uint32_t n)
{
    uint32_t r[2][2] = {{1, 0}, {0, 1}}, b[2][2] = {{1, 1}, {1, 0}};
    while (n) {
        if (n & 1)
            mulmod2(r, (const uint32_t (*)[2])b);
        mulmod2(b, (const uint32_t (*)[2])b);
        n >>= 1;
    }
    return r[0][1];
}

void run_tests(void)
{
    m4 a, b;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) {
            a[i][j] = s16v[(i * 4 + j) & 15];
            b[i][j] = (int16_t)(i * 7 - j * 3 + 1);
        }
    int32_t c[4][4];
    mul4((const int16_t (*)[4])a, (const int16_t (*)[4])b, c);
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            R32(c[i][j]);
    transpose4(a);
    for (int i = 0; i < 4; i++)
        RS16(a[i][(i + 1) & 3]);
    static const int16_t m[3][3] = {{2, -3, 1}, {2, 0, -1}, {1, 4, 5}};
    R32(det3(m));
    int16_t big[3][3] = {{300, -200, 100}, {-50, 400, 250}, {120, 90, -310}};
    R32(det3((const int16_t (*)[3])big));
    static const uint32_t ns[] = {1, 2, 10, 50, 90, 1000, 65535, 100000};
    for (int i = 0; i < 8; i++)
        R32(fib_mod(ns[i]));
}
