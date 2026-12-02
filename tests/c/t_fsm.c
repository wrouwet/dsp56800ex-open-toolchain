/* Event-driven state machines: a traffic light with timers, a vending
 * machine with a table of handlers (function pointers in a 2D array), and
 * a protocol frame parser (escape bytes, length, checksum) over a byte stream. */
#include "harness.h"

enum light { RED, RED_AMBER, GREEN, AMBER, N_LIGHT };
static const uint8_t dur[N_LIGHT] = {5, 1, 4, 2};

enum ev { COIN, SELECT, REFUND, TICK, N_EV };
enum vst { IDLE, PAID, VEND, N_VST };
struct vm { enum vst st; int16_t credit; int16_t sold; int16_t refunded; uint16_t log; };

typedef enum vst (*handler)(struct vm *, int16_t);
static enum vst idle_coin(struct vm *m, int16_t a) { m->credit += a; return PAID; }
static enum vst paid_coin(struct vm *m, int16_t a) { m->credit += a; return PAID; }
static enum vst paid_sel(struct vm *m, int16_t a)
{
    if (m->credit < a) return PAID;
    m->credit -= a;
    m->sold++;
    return VEND;
}
static enum vst refund(struct vm *m, int16_t a) { (void)a; m->refunded += m->credit; m->credit = 0; return IDLE; }
static enum vst vend_tick(struct vm *m, int16_t a) { (void)a; return m->credit ? PAID : IDLE; }
static enum vst stay(struct vm *m, int16_t a) { (void)a; return m->st; }

static const handler table[N_VST][N_EV] = {
    [IDLE] = {idle_coin, stay, stay, stay},
    [PAID] = {paid_coin, paid_sel, refund, stay},
    [VEND] = {stay, stay, stay, vend_tick},
};

/* Frames: 0x7e LEN payload... SUM 0x7e; 0x7d escapes the next byte (xor 0x20). */
enum pst { HUNT, LEN, DATA, SUM };
struct parser { enum pst st; uint8_t esc, len, n, sum, buf[16]; uint16_t good, bad; uint32_t hash; };

static void feed(struct parser *p, uint8_t b)
{
    if (b == 0x7e) {
        if (p->st == SUM) p->bad++;
        p->st = LEN;
        p->esc = 0;
        return;
    }
    if (p->st == HUNT) return;
    if (b == 0x7d) { p->esc = 1; return; }
    if (p->esc) { b ^= 0x20; p->esc = 0; }
    switch (p->st) {
    case LEN:
        if (b == 0 || b > 16) { p->st = HUNT; p->bad++; break; }
        p->len = b; p->n = 0; p->sum = 0; p->st = DATA;
        break;
    case DATA:
        p->buf[p->n++] = b;
        p->sum += b;
        if (p->n == p->len) p->st = SUM;
        break;
    case SUM:
        if ((uint8_t)(p->sum + b) == 0) {
            uint8_t i;
            p->good++;
            for (i = 0; i < p->len; i++) p->hash = p->hash * 131 + p->buf[i];
        } else {
            p->bad++;
        }
        p->st = HUNT;
        break;
    default:
        break;
    }
}

static volatile const uint8_t stream[] = {
    0x00, 0x7e, 3, 1, 2, 3, 0xfa, 0x7e, 0x7e, 2, 0x7d, 0x5e, 0x7d, 0x5d, 0x05, 0x7e,
    0x7e, 2, 9, 9, 0x00, 0x7e, 0x7e, 0, 0x7e, 4, 0x10, 0x20, 0x30, 0x40, 0x60, 0x11,
    0x7e, 17, 0x7e, 1, 0xff, 0x01, 0x7e, 0x7e, 3, 0x7d};

void run_tests(void)
{
    enum light l = RED;
    uint8_t t = 0;
    uint16_t i, trace = 0;
    struct vm m = {IDLE, 0, 0, 0, 0};
    static const struct { enum ev e; int16_t a; } evs[] = {
        {SELECT, 50}, {COIN, 20}, {SELECT, 50}, {COIN, 50}, {SELECT, 50}, {TICK, 0},
        {SELECT, 30}, {TICK, 0}, {REFUND, 0}, {COIN, 100}, {SELECT, 60}, {TICK, 0},
        {COIN, 5}, {REFUND, 0}, {TICK, 0}, {COIN, 10}, {COIN, 10}, {SELECT, 20}, {TICK, 0}};
    struct parser p = {HUNT, 0, 0, 0, 0, {0}, 0, 0, 0};

    for (i = 0; i < 40; i++) {
        if (++t >= dur[l]) { t = 0; l = (enum light)((l + 1) % N_LIGHT); }
        trace = (uint16_t)(trace * 5 + l);
        if ((i & 7) == 7) R16(trace);
    }
    R16(l);
    for (i = 0; i < N_ELEMS(evs); i++) {
        m.st = table[m.st][evs[i].e](&m, evs[i].a);
        m.log = (uint16_t)(m.log * 3 + m.st);
        RS16(m.credit);
    }
    R16(m.st); R16(m.sold); RS16(m.refunded); R16(m.log);
    for (i = 0; i < N_ELEMS(stream); i++) feed(&p, stream[i]);
    R16(p.good); R16(p.bad); R32(p.hash); R16(p.st);
}
