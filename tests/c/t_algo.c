/* Small real programs: sorting, CRC32, binary search, matrices, sieve,
 * string reverse, 32-bit fixed-point math. */
#include "harness.h"

static int16_t arr[40];
static uint8_t msg[] = "The quick brown fox jumps over the lazy dog";

static void insertion_sort(int16_t *a, int n)
{
    for (int i = 1; i < n; i++) {
        int16_t v = a[i];
        int j = i - 1;
        while (j >= 0 && a[j] > v) {
            a[j + 1] = a[j];
            j--;
        }
        a[j + 1] = v;
    }
}

static int bsearch16(const int16_t *a, int n, int16_t key)
{
    int lo = 0, hi = n - 1;
    while (lo <= hi) {
        int mid = (lo + hi) / 2;
        if (a[mid] == key)
            return mid;
        if (a[mid] < key)
            lo = mid + 1;
        else
            hi = mid - 1;
    }
    return -1;
}

static uint32_t crc32(const uint8_t *p, unsigned n)
{
    uint32_t crc = 0xFFFFFFFF;
    while (n--) {
        crc ^= *p++;
        for (int k = 0; k < 8; k++)
            crc = (crc >> 1) ^ (0xEDB88320 & (0 - (crc & 1)));
    }
    return ~crc;
}

static void matmul(const int16_t a[3][3], const int16_t b[3][3], int32_t c[3][3])
{
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            int32_t s = 0;
            for (int k = 0; k < 3; k++)
                s += (int32_t)a[i][k] * b[k][j];
            c[i][j] = s;
        }
}

static uint8_t sieve[200];

static void reverse(uint8_t *s)
{
    uint8_t *e = s;
    while (*e)
        e++;
    while (s < --e) {
        uint8_t t = *s;
        *s++ = *e;
        *e = t;
    }
}

/* Q16.16 fixed point: sqrt by Newton. */
static int32_t fix_mul(int32_t a, int32_t b) { return (int32_t)(((int64_t)a * b) >> 16); }
static int32_t fix_div(int32_t a, int32_t b) { return (int32_t)(((int64_t)a << 16) / b); }
static int32_t fix_sqrt(int32_t x)
{
    int32_t g = x > 0x10000 ? x / 2 : 0x10000;
    for (int i = 0; i < 12; i++)
        g = (g + fix_div(x, g)) / 2;
    return g;
}

void run_tests(void)
{
    uint16_t seed = 12345;
    for (int i = 0; i < 40; i++) {
        seed = (uint16_t)(seed * 25173u + 13849u);
        arr[i] = (int16_t)seed;
    }
    insertion_sort(arr, 40);
    for (int i = 0; i < 40; i += 3)
        RS16(arr[i]);
    RS16(bsearch16(arr, 40, arr[17]));
    RS16(bsearch16(arr, 40, (int16_t)(arr[17] + 1)));

    R32(crc32(msg, sizeof msg - 1));

    static const int16_t A[3][3] = {{1, 2, 3}, {-4, 5, -6}, {700, 800, -900}};
    static const int16_t B[3][3] = {{9, -8, 7}, {6, 5, -4}, {300, 200, 100}};
    int32_t C[3][3];
    matmul(A, B, C);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            R32(C[i][j]);

    for (int i = 2; i < 200; i++)
        sieve[i] = 1;
    for (int i = 2; i * i < 200; i++)
        if (sieve[i])
            for (int j = i * i; j < 200; j += i)
                sieve[j] = 0;
    uint16_t count = 0, last = 0;
    for (int i = 0; i < 200; i++)
        if (sieve[i]) {
            count++;
            last = (uint16_t)i;
        }
    R16(count);
    R16(last);

    reverse(msg);
    for (unsigned i = 0; i < 8; i++)
        R8(msg[i]);

    R32(fix_mul(0x18000, 0x28000));     /* 1.5 * 2.5 */
    R32(fix_div(0x10000, 0x30000));     /* 1/3 */
    R32(fix_sqrt(0x20000));             /* sqrt(2) */
    R32(fix_sqrt(0x900000));            /* sqrt(144) */
}
