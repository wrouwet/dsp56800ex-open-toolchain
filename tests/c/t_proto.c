/* Protothreads: stackless coroutines from a switch on a saved __LINE__ (the
 * classic embedded pattern). A producer, a filter and a consumer exchange
 * data through ring buffers under a round-robin scheduler, with yield,
 * wait-until, a restart, and a thread that exits early. */
#include "harness.h"

struct pt { uint16_t lc; };
#define PT_INIT(p)          ((p)->lc = 0)
#define PT_BEGIN(p)         switch ((p)->lc) { case 0:
#define PT_END(p)           } (p)->lc = 0; return 2
#define PT_YIELD(p)         do { (p)->lc = __LINE__; return 0; case __LINE__:; } while (0)
#define PT_WAIT_UNTIL(p, c) do { (p)->lc = __LINE__; case __LINE__: if (!(c)) return 1; } while (0)
#define PT_EXIT(p)          do { (p)->lc = 0; return 3; } while (0)

struct ring { int16_t buf[8]; uint16_t head, tail; };
static uint16_t ring_count(const struct ring *r) { return (uint16_t)(r->head - r->tail); }
static void ring_put(struct ring *r, int16_t v) { r->buf[r->head++ & 7] = v; }
static int16_t ring_get(struct ring *r) { return r->buf[r->tail++ & 7]; }

static struct ring q1, q2;
static struct pt pp, pf, pc, pw;
static int16_t produced, consumed;
static int32_t checksum;
static uint16_t ticks;

static uint16_t producer(struct pt *p)
{
    static int16_t i;
    PT_BEGIN(p);
    for (i = 0; i < 40; i++) {
        PT_WAIT_UNTIL(p, ring_count(&q1) < 8);
        ring_put(&q1, (int16_t)(s16v[i & 15] ^ (int16_t)(i * 37)));
        produced++;
        if ((i & 3) == 3)
            PT_YIELD(p);
    }
    PT_END(p);
}

/* Moving sum of three, then a rectifier. */
static uint16_t filter(struct pt *p)
{
    static int16_t a, b, c;
    static uint16_t n;
    PT_BEGIN(p);
    a = b = c = 0;
    for (n = 0; n < 40; n++) {
        PT_WAIT_UNTIL(p, ring_count(&q1) > 0 && ring_count(&q2) < 8);
        a = b;
        b = c;
        c = ring_get(&q1);
        int32_t s = (int32_t)a + b + c;
        ring_put(&q2, (int16_t)((s < 0 ? -s : s) >> 2));
    }
    PT_END(p);
}

static uint16_t consumer(struct pt *p)
{
    PT_BEGIN(p);
    while (consumed < 40) {
        PT_WAIT_UNTIL(p, ring_count(&q2) > 0);
        checksum = checksum * 31 + ring_get(&q2) + ticks;
        consumed++;
        if (consumed == 25)
            PT_YIELD(p);
    }
    PT_END(p);
}

/* A watchdog thread: counts ticks, exits early when told. */
static uint16_t watcher(struct pt *p, uint16_t *seen)
{
    PT_BEGIN(p);
    for (;;) {
        PT_YIELD(p);
        (*seen)++;
        if (*seen == 17)
            PT_EXIT(p);
    }
    PT_END(p);
}

void run_tests(void)
{
    PT_INIT(&pp); PT_INIT(&pf); PT_INIT(&pc); PT_INIT(&pw);
    uint16_t seen = 0, states = 0, wdone = 0;
    for (ticks = 0; ticks < 400; ticks++) {
        uint16_t a = producer(&pp), b = filter(&pf), c = consumer(&pc);
        uint16_t d = wdone ? 3 : watcher(&pw, &seen);
        if (d == 3)
            wdone = 1;
        states = (uint16_t)(states * 7 + a + 4 * b + 16 * c + 64 * d);
        if (ticks % 20 == 0) {
            R16(states);
            R16(ring_count(&q1) | ring_count(&q2) << 4);
        }
        if (a == 2 && b == 2 && c == 2)
            break;
    }
    R16(ticks);
    R16(produced);
    R16(consumed);
    R32(checksum);
    R16(seen);
    /* Restart one thread and run it alone. */
    PT_INIT(&pw);
    uint16_t again = 0, r = 0;
    for (int16_t k = 0; k < 30 && r != 3; k++)
        r = watcher(&pw, &again);
    R16(again);
    R16(r);
}
