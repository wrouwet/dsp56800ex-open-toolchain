/* Larger program pieces: base64, FNV-1a, a linked list over a node pool,
 * heap sort with a comparator callback, integer square root. */
#include "harness.h"

static const char b64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

static unsigned base64(const uint8_t *in, unsigned n, char *out)
{
    unsigned o = 0;
    for (unsigned i = 0; i < n; i += 3) {
        uint32_t v = (uint32_t)in[i] << 16;
        if (i + 1 < n) v |= (uint32_t)in[i + 1] << 8;
        if (i + 2 < n) v |= in[i + 2];
        out[o++] = b64[(v >> 18) & 63];
        out[o++] = b64[(v >> 12) & 63];
        out[o++] = i + 1 < n ? b64[(v >> 6) & 63] : '=';
        out[o++] = i + 2 < n ? b64[v & 63] : '=';
    }
    out[o] = 0;
    return o;
}

static uint32_t fnv1a(const char *s)
{
    uint32_t h = 2166136261u;
    while (*s)
        h = (h ^ (uint8_t)*s++) * 16777619u;
    return h;
}

struct node { int16_t key; struct node *next; };
static struct node pool[20];

static struct node *insert_sorted(struct node *head, struct node *n)
{
    struct node **pp = &head;
    while (*pp && (*pp)->key < n->key)
        pp = &(*pp)->next;
    n->next = *pp;
    *pp = n;
    return head;
}

static void heapsort(int32_t *a, int n, int (*less)(int32_t, int32_t))
{
    for (int start = n / 2 - 1, end = n; end > 1;) {
        int root;
        if (start >= 0) {
            root = start--;
        } else {
            int32_t t = a[0];
            a[0] = a[--end];
            a[end] = t;
            root = 0;
        }
        for (;;) {
            int child = 2 * root + 1;
            if (child >= end)
                break;
            if (child + 1 < end && less(a[child], a[child + 1]))
                child++;
            if (!less(a[root], a[child]))
                break;
            int32_t t = a[root];
            a[root] = a[child];
            a[child] = t;
            root = child;
        }
    }
}

static int less_abs(int32_t x, int32_t y) { return (x < 0 ? -x : x) < (y < 0 ? -y : y); }

static uint16_t isqrt(uint32_t v)
{
    uint32_t r = 0, bit = 1UL << 30;
    while (bit > v)
        bit >>= 2;
    while (bit) {
        if (v >= r + bit) {
            v -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    return (uint16_t)r;
}

void run_tests(void)
{
    char out[40];
    static const uint8_t msg[] = "DSP56800EX!";
    for (unsigned n = 9; n <= 11; n++) {
        unsigned len = base64(msg, n, out);
        R16(len);
        for (unsigned i = 0; i < len; i += 3)
            R8(out[i]);
    }
    R32(fnv1a("hello"));
    R32(fnv1a("The quick brown fox"));

    struct node *head = 0;
    for (int i = 0; i < 20; i++) {
        pool[i].key = (int16_t)(((int32_t)i * 7919) % 101 - 50);
        head = insert_sorted(head, &pool[i]);
    }
    for (struct node *n = head; n; n = n->next)
        RS16(n->key);

    int32_t a[16];
    for (int i = 0; i < 16; i++)
        a[i] = s32v[i];
    heapsort(a, 16, less_abs);
    for (int i = 0; i < 16; i += 2)
        R32(a[i]);

    for (unsigned i = 0; i < N_ELEMS(u32v); i++)
        R16(isqrt(u32v[i]));
}
