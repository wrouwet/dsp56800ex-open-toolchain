/* Pointer-heavy data structures: singly linked list (insert, reverse,
 * merge sort), binary search tree from a node pool, in-order walk with an
 * explicit stack, tree height and checksum. */
#include "harness.h"

struct node { int16_t key; struct node *next; };
static struct node pool[40];
static int used;

static struct node *mk(int16_t k, struct node *next)
{
    struct node *n = &pool[used++];
    n->key = k;
    n->next = next;
    return n;
}

static struct node *reverse(struct node *h)
{
    struct node *prev = 0;
    while (h) {
        struct node *n = h->next;
        h->next = prev;
        prev = h;
        h = n;
    }
    return prev;
}

static struct node *merge(struct node *a, struct node *b)
{
    struct node head, *t = &head;
    while (a && b) {
        if (a->key <= b->key) { t->next = a; a = a->next; }
        else { t->next = b; b = b->next; }
        t = t->next;
    }
    t->next = a ? a : b;
    return head.next;
}

static struct node *msort(struct node *h)
{
    if (!h || !h->next)
        return h;
    struct node *slow = h, *fast = h->next;
    while (fast && fast->next) {
        slow = slow->next;
        fast = fast->next->next;
    }
    struct node *b = slow->next;
    slow->next = 0;
    return merge(msort(h), msort(b));
}

struct tnode { int16_t key; struct tnode *l, *r; };
static struct tnode tpool[32];
static int tused;

static struct tnode *insert(struct tnode *t, int16_t k)
{
    if (!t) {
        struct tnode *n = &tpool[tused++];
        n->key = k;
        n->l = n->r = 0;
        return n;
    }
    if (k < t->key)
        t->l = insert(t->l, k);
    else
        t->r = insert(t->r, k);
    return t;
}

static int height(const struct tnode *t)
{
    if (!t)
        return 0;
    int a = height(t->l), b = height(t->r);
    return 1 + (a > b ? a : b);
}

void run_tests(void)
{
    struct node *h = 0;
    for (int i = 0; i < 16; i++)
        h = mk((int16_t)(s16v[i] / 8), h);
    h = reverse(h);
    RS16(h->key);
    h = msort(h);
    uint16_t sum = 0;
    int16_t prev = -32768, ordered = 1;
    for (struct node *n = h; n; n = n->next) {
        sum = (uint16_t)(sum * 31 + (uint16_t)n->key);
        if (n->key < prev)
            ordered = 0;
        prev = n->key;
    }
    R16(sum);
    RS16(ordered);
    struct tnode *root = 0;
    uint16_t x = 9;
    for (int i = 0; i < 24; i++) {
        x = (uint16_t)(x * 2053 + 13849);
        root = insert(root, (int16_t)(x % 1000));
    }
    RS16(height(root));
    const struct tnode *stack[32];
    int sp = 0;
    const struct tnode *t = root;
    uint16_t walk = 0, count = 0;
    while (t || sp) {
        while (t) { stack[sp++] = t; t = t->l; }
        t = stack[--sp];
        walk = (uint16_t)(walk * 7 + (uint16_t)t->key);
        count++;
        t = t->r;
    }
    R16(walk);
    R16(count);
}
