/* Float: 3x3 matrix multiply, Gaussian elimination, polynomial, sqrt by
 * Newton. Compared bit for bit (IEEE single, no fused operations). */
#include "harness.h"

static uint32_t fb(float f) { union { float f; uint32_t u; } u = {f}; return u.u; }

static void matmul(const float a[3][3], const float b[3][3], float c[3][3])
{
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            float s = 0.0f;
            for (int k = 0; k < 3; k++) {
                float p = a[i][k] * b[k][j];
                s = s + p;
            }
            c[i][j] = s;
        }
}

static void solve3(float m[3][4], float x[3])
{
    for (int c = 0; c < 3; c++) {
        int piv = c;
        for (int r = c + 1; r < 3; r++)
            if ((m[r][c] < 0 ? -m[r][c] : m[r][c]) > (m[piv][c] < 0 ? -m[piv][c] : m[piv][c]))
                piv = r;
        for (int k = 0; k < 4; k++) {
            float t = m[c][k];
            m[c][k] = m[piv][k];
            m[piv][k] = t;
        }
        for (int r = c + 1; r < 3; r++) {
            float f = m[r][c] / m[c][c];
            for (int k = c; k < 4; k++) {
                float p = f * m[c][k];
                m[r][k] = m[r][k] - p;
            }
        }
    }
    for (int r = 2; r >= 0; r--) {
        float s = m[r][3];
        for (int k = r + 1; k < 3; k++) {
            float p = m[r][k] * x[k];
            s = s - p;
        }
        x[r] = s / m[r][r];
    }
}

static float newton_sqrt(float v)
{
    float g = v > 1.0f ? v / 2.0f : 1.0f;
    for (int i = 0; i < 20; i++)
        g = 0.5f * (g + v / g);
    return g;
}

void run_tests(void)
{
    static const float A[3][3] = {{1.5f, -2.0f, 0.25f}, {3.0f, 0.1f, -1.0f}, {2.0f, 2.0f, 2.0f}};
    static const float B[3][3] = {{0.5f, 1.0f, -3.0f}, {7.0f, -0.2f, 1.0f}, {1.0f, 0.0f, 4.0f}};
    float C[3][3];
    matmul(A, B, C);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            R32(fb(C[i][j]));
    float m[3][4] = {{2, 1, -1, 8}, {-3, -1, 2, -11}, {-2, 1, 2, -3}};
    float x[3];
    solve3(m, x);
    for (int i = 0; i < 3; i++)
        R32(fb(x[i]));
    static const float vals[] = {2.0f, 10.0f, 0.5f, 12345.678f, 1e-3f};
    for (int i = 0; i < 5; i++) {
        R32(fb(newton_sqrt(vals[i])));
        float t = vals[i];
        float p = ((0.5f * t - 1.25f) * t + 3.0f) * t - 0.75f;
        R32(fb(p));
    }
}
