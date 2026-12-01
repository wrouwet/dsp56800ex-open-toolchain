/* Heapsort on int32, and a priority queue of structs (min-heap by key,
 * ties by insertion order). */
#include "harness.h"

static void sift_down(int32_t *a, int n, int i)
{
    for (;;) {
        int l = 2 * i + 1, r = l + 1, m = i;
        if (l < n && a[l] > a[m])
            m = l;
        if (r < n && a[r] > a[m])
            m = r;
        if (m == i)
            return;
        int32_t t = a[i];
        a[i] = a[m];
        a[m] = t;
        i = m;
    }
}

static void heapsort32(int32_t *a, int n)
{
    for (int i = n / 2 - 1; i >= 0; i--)
        sift_down(a, n, i);
    for (int end = n - 1; end > 0; end--) {
        int32_t t = a[0];
        a[0] = a[end];
        a[end] = t;
        sift_down(a, end, 0);
    }
}

struct item { uint16_t key; uint16_t seq; int8_t tag; };
static struct item pq[24];
static int pq_n;

static int less(const struct item *a, const struct item *b)
{
    return a->key != b->key ? a->key < b->key : a->seq < b->seq;
}

static void pq_push(struct item it)
{
    int i = pq_n++;
    pq[i] = it;
    while (i > 0 && less(&pq[i], &pq[(i - 1) / 2])) {
        struct item t = pq[i];
        pq[i] = pq[(i - 1) / 2];
        pq[(i - 1) / 2] = t;
        i = (i - 1) / 2;
    }
}

static struct item pq_pop(void)
{
    struct item top = pq[0];
    pq[0] = pq[--pq_n];
    int i = 0;
    for (;;) {
        int l = 2 * i + 1, r = l + 1, m = i;
        if (l < pq_n && less(&pq[l], &pq[m]))
            m = l;
        if (r < pq_n && less(&pq[r], &pq[m]))
            m = r;
        if (m == i)
            break;
        struct item t = pq[i];
        pq[i] = pq[m];
        pq[m] = t;
        i = m;
    }
    return top;
}

void run_tests(void)
{
    int32_t a[20];
    for (int i = 0; i < 16; i++)
        a[i] = s32v[i];
    a[16] = 0; a[17] = -1; a[18] = 1; a[19] = s32v[3];
    heapsort32(a, 20);
    for (int i = 0; i < 20; i++)
        R32(a[i]);
    uint16_t x = 4321;
    for (int i = 0; i < 20; i++) {
        x = (uint16_t)(x * 31421u + 6927u);
        pq_push((struct item){(uint16_t)(x % 7), (uint16_t)i, (int8_t)(i - 10)});
    }
    while (pq_n > 4) {
        struct item it = pq_pop();
        R16(it.key);
        R16(it.seq);
        RS8(it.tag);
    }
    R16(pq_n);
}
