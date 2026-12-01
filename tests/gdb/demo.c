/* Program for the dsc-gdb test (tests/gdb/run.py): structs, arrays,
 * pointers, floats, locals in registers and on the stack, nested calls. */
#include <stdint.h>

struct point { int16_t x, y; };
struct shape {
    char name[8];
    struct point pts[3];
    uint8_t n;
    float scale;
};
enum mode { OFF, SLOW, FAST };

volatile int32_t counter;
struct shape tri = {"tri", {{0, 0}, {4, 0}, {0, 3}}, 3, 1.5f};
int16_t table[5] = {10, 20, 30, 40, 50};
enum mode mode = FAST;
const char *greeting = "hello";

static int16_t area2(const struct shape *s)
{
    int16_t a = 0;
    for (int i = 0; i < s->n; i++) {
        const struct point *p = &s->pts[i];
        const struct point *q = &s->pts[(i + 1) % s->n];
        a += p->x * q->y - q->x * p->y;
    }
    return a;
}

static int32_t sum(const int16_t *t, int n)
{
    int32_t s = 0;
    for (int i = 0; i < n; i++)
        s += t[i];
    return s;
}

static int32_t twice(int32_t v)
{
    return sum(table, 2) + 2 * v;
}

int main(void)
{
    int16_t local = 7;
    for (;;) {
        int16_t a = area2(&tri);
        int32_t s = sum(table, 5);
        counter += a + s + local + twice(local);
        local++;
    }
}
