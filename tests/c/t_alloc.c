/* A first-fit allocator over a static arena with block splitting and
 * coalescing, driven by a pseudo-random alloc/free pattern. Results are
 * offsets and checksums, so they don't depend on pointer size. */
#include "harness.h"

#define ARENA 1600
/* Pointer-free header so the layout is the same on host and DSC. */
struct blk { uint16_t size; uint16_t free; uint16_t next; uint16_t pad; };
#define NONE 0xFFFF
static uint32_t arena_words[ARENA / 4];
static struct blk *heap;
#define AT(off) ((struct blk *)((char *)arena_words + (off)))
#define OFF(b) ((uint16_t)((char *)(b) - (char *)arena_words))
#define NEXT(b) ((b)->next == NONE ? (struct blk *)0 : AT((b)->next))

static void heap_init(void)
{
    heap = (struct blk *)arena_words;
    heap->size = ARENA - sizeof(struct blk);
    heap->free = 1;
    heap->next = NONE;
}

static void *my_alloc(uint16_t n)
{
    n = (uint16_t)((n + 3) & ~3);
    for (struct blk *b = heap; b; b = NEXT(b)) {
        if (!b->free || b->size < n)
            continue;
        if (b->size >= n + sizeof(struct blk) + 4) {
            struct blk *rest = (struct blk *)((char *)(b + 1) + n);
            rest->size = (uint16_t)(b->size - n - sizeof(struct blk));
            rest->free = 1;
            rest->next = b->next;
            b->next = OFF(rest);
            b->size = n;
        }
        b->free = 0;
        return b + 1;
    }
    return 0;
}

static void my_free(void *p)
{
    struct blk *b = (struct blk *)p - 1;
    b->free = 1;
    for (b = heap; b; b = NEXT(b))
        while (b->free && NEXT(b) && NEXT(b)->free) {
            b->size = (uint16_t)(b->size + sizeof(struct blk) + NEXT(b)->size);
            b->next = NEXT(b)->next;
        }
}

static uint16_t offset(const void *p)
{
    return p ? (uint16_t)((const char *)p - (const char *)arena_words) : 0xFFFF;
}

void run_tests(void)
{
    void *slot[12] = {0};
    uint16_t len[12] = {0};
    uint16_t seed = 4321;
    heap_init();
    for (int step = 0; step < 60; step++) {
        seed = (uint16_t)(seed * 25173u + 13849u);
        int k = (seed >> 4) % 12;
        if (slot[k]) {
            uint8_t *q = slot[k];
            uint16_t sum = 0;
            for (uint16_t i = 0; i < len[k]; i++)
                sum = (uint16_t)(sum * 3 + q[i]);
            R16(sum);
            my_free(slot[k]);
            slot[k] = 0;
        } else {
            len[k] = (uint16_t)(8 + (seed >> 8) % 120);
            slot[k] = my_alloc(len[k]);
            R16(offset(slot[k]));
            if (slot[k])
                for (uint16_t i = 0; i < len[k]; i++)
                    ((uint8_t *)slot[k])[i] = (uint8_t)(i * k + step);
        }
    }
    uint16_t nblocks = 0, nfree = 0;
    for (struct blk *b = heap; b; b = NEXT(b)) {
        nblocks++;
        nfree += b->free;
    }
    R16(nblocks);
    R16(nfree);
}
