/* Loop shapes: unsigned wrap-around, count-down, strided, nested with
 * early exit, while/do-while with 32-bit state, loop over a 2D table. */
#include "harness.h"

static uint16_t tab[8][8];

void run_tests(void)
{
    uint16_t n = 0;
    for (uint16_t u = 65530; u != 4; u++)       /* wraps through 0 */
        n++;
    R16(n);
    int16_t down = 0;
    for (int16_t i = 100; i > -50; i -= 7)
        down = (int16_t)(down + i);
    RS16(down);
    for (int i = 0; i < 8; i++)
        for (int j = 0; j < 8; j++)
            tab[i][j] = (uint16_t)(i * 8 + j);
    uint32_t diag = 0, stride = 0;
    for (int i = 0; i < 8; i++)
        diag += tab[i][i] * 3u + tab[7 - i][i];
    for (int k = 0; k < 64; k += 5)
        stride += tab[k / 8][k % 8];
    R32(diag);
    R32(stride);
    int found_i = -1, found_j = -1;
    for (int i = 0; i < 8 && found_i < 0; i++)
        for (int j = 0; j < 8; j++)
            if (tab[i][j] * tab[j][i] == 2 * 42 + 1 - 1 + 0 && i != j) {   /* = 84 */
                found_i = i;
                found_j = j;
                break;
            }
    RS16(found_i);
    RS16(found_j);
    uint32_t x = 1;
    uint16_t steps = 0;
    while (x < 1000000000u) {
        x = x * 3 + (x & 1);
        steps++;
    }
    R32(x);
    R16(steps);
    int32_t y = 1000;
    do {
        y -= y / 7 + 1;
    } while (y > 10);
    R32(y);
    uint16_t bits = 0;
    for (uint32_t v = 0xF0F0A5A5u; v; v &= v - 1)
        bits++;
    R16(bits);
}
