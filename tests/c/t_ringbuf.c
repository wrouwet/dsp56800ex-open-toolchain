/* Ring buffers: byte FIFO with 8-bit wrapping indices, and a FIFO of
 * structs with full/empty handling and peek. */
#include "harness.h"

static uint8_t rb[64];
static uint8_t head, tail;          /* free-running, masked on access */

static int rb_put(uint8_t v)
{
    if ((uint8_t)(head - tail) == sizeof rb)
        return 0;
    rb[head++ & (sizeof rb - 1)] = v;
    return 1;
}

static int rb_get(uint8_t *v)
{
    if (head == tail)
        return 0;
    *v = rb[tail++ & (sizeof rb - 1)];
    return 1;
}

struct msg { uint16_t id; int32_t value; char kind; };
#define QN 5
static struct msg q[QN];
static unsigned qh, qt, qcount;

static int q_push(const struct msg *m)
{
    if (qcount == QN)
        return 0;
    q[qh] = *m;
    qh = (qh + 1) % QN;
    qcount++;
    return 1;
}

static int q_pop(struct msg *m)
{
    if (!qcount)
        return 0;
    *m = q[qt];
    qt = (qt + 1) % QN;
    qcount--;
    return 1;
}

void run_tests(void)
{
    uint16_t sum = 0, puts = 0, gets = 0;
    uint8_t v;
    head = tail = 250;                  /* indices wrap through 255 -> 0 */
    for (int round = 0; round < 40; round++) {
        for (int i = 0; i < (round * 7) % 23; i++)
            puts += (uint16_t)rb_put((uint8_t)(round * 13 + i));
        for (int i = 0; i < (round * 5) % 19; i++)
            if (rb_get(&v)) {
                gets++;
                sum = (uint16_t)(sum * 3 + v);
            }
        if (round % 8 == 7) {
            R16(puts);
            R16(gets);
            R16(sum);
            R8((uint8_t)(head - tail));
        }
    }
    R8(head);
    R8(tail);
    struct msg m;
    for (int i = 0; i < 7; i++) {
        m.id = (uint16_t)(100 + i);
        m.value = (int32_t)i * -123456;
        m.kind = (char)('A' + i);
        R16(q_push(&m));
    }
    for (int i = 0; i < 3; i++) {
        R16(q_pop(&m));
        R16(m.id);
        R32(m.value);
        R8(m.kind);
    }
    m.id = 999;
    R16(q_push(&m));
    while (q_pop(&m)) {
        R16(m.id);
        R8(m.kind);
    }
    R16(qcount);
}
