/* Loops, switch, break/continue, nested conditions. */
#include "harness.h"

static uint16_t classify(int16_t v)
{
    switch (v) {
    case 0: return 10;
    case 1: return 11;
    case 2: return 12;
    case 5: return 15;
    case -1: return 9;
    case 100: return 200;
    case 255: return 300;
    default: return 1;
    }
}

static uint16_t collatz(uint16_t n)
{
    uint16_t steps = 0;
    while (n != 1 && steps < 500) {
        n = (n & 1) ? (uint16_t)(3 * n + 1) : (uint16_t)(n >> 1);
        steps++;
    }
    return steps;
}

static uint32_t primes_sum(uint16_t limit)
{
    uint32_t sum = 0;
    for (uint16_t n = 2; n < limit; n++) {
        uint16_t d;
        for (d = 2; d * d <= n; d++)
            if (n % d == 0)
                break;
        if (d * d > n)
            sum += n;
    }
    return sum;
}

void run_tests(void)
{
    for (unsigned i = 0; i < N_ELEMS(s16v); i++)
        R16(classify(s16v[i]));
    for (uint16_t n = 1; n < 30; n += 3)
        R16(collatz(n));
    R32(primes_sum(200));
    uint16_t acc = 0;
    for (int i = 0; i < 50; i++) {
        if (i % 3 == 0)
            continue;
        if (i > 40)
            break;
        acc += (uint16_t)i;
    }
    R16(acc);
    int16_t k = 10;
    do {
        k -= 3;
    } while (k > 0);
    RS16(k);
}
