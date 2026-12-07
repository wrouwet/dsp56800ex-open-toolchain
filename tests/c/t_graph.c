/* Graph algorithms on global arrays: Dijkstra with a binary heap, BFS,
 * union-find (Kruskal's spanning tree) and Kahn's topological sort. Mostly
 * indexed loads and stores into global tables (X:(Rn+N) addressing), data-
 * dependent branches and small structs. */
#include "harness.h"

#define NV 12
#define NE 26
#define INF 0x7fff

struct edge { uint8_t u, v; int16_t w; };

/* A connected graph with a few parallel paths; weights in 1..60. */
static volatile const struct edge edges_in[NE] = {
    {0, 1, 7},  {0, 2, 9},  {0, 5, 14}, {1, 2, 10}, {1, 3, 15}, {2, 3, 11},
    {2, 5, 2},  {3, 4, 6},  {4, 5, 9},  {4, 6, 21}, {5, 7, 30}, {6, 7, 4},
    {6, 8, 13}, {7, 9, 8},  {8, 9, 5},  {8, 10, 60}, {9, 10, 12}, {10, 11, 3},
    {3, 11, 44}, {1, 6, 33}, {2, 9, 41}, {0, 11, 59}, {5, 8, 27}, {4, 7, 18},
    {7, 10, 22}, {6, 11, 37},
};

static struct edge edges[NE];
static int16_t adj_head[NV], adj_next[2 * NE], adj_to[2 * NE], adj_w[2 * NE];
static int16_t dist[NV], prev[NV];

static void build_adj(void)
{
    for (int16_t i = 0; i < NV; i++)
        adj_head[i] = -1;
    int16_t k = 0;
    for (int16_t i = 0; i < NE; i++) {
        edges[i] = (struct edge){edges_in[i].u, edges_in[i].v, edges_in[i].w};
        adj_to[k] = edges[i].v; adj_w[k] = edges[i].w;
        adj_next[k] = adj_head[edges[i].u]; adj_head[edges[i].u] = k++;
        adj_to[k] = edges[i].u; adj_w[k] = edges[i].w;
        adj_next[k] = adj_head[edges[i].v]; adj_head[edges[i].v] = k++;
    }
}

/* Binary min-heap of (distance, vertex), lazy deletion. */
static int16_t heap_d[2 * NE + 1], heap_v[2 * NE + 1], heap_n;

static void heap_push(int16_t d, int16_t v)
{
    int16_t i = heap_n++;
    while (i > 0) {
        int16_t p = (int16_t)((i - 1) / 2);
        if (heap_d[p] <= d)
            break;
        heap_d[i] = heap_d[p]; heap_v[i] = heap_v[p];
        i = p;
    }
    heap_d[i] = d; heap_v[i] = v;
}

static int16_t heap_pop(int16_t *d)
{
    int16_t v = heap_v[0];
    *d = heap_d[0];
    int16_t ld = heap_d[--heap_n], lv = heap_v[heap_n];
    int16_t i = 0;
    for (;;) {
        int16_t c = (int16_t)(2 * i + 1);
        if (c >= heap_n)
            break;
        if (c + 1 < heap_n && heap_d[c + 1] < heap_d[c])
            c++;
        if (ld <= heap_d[c])
            break;
        heap_d[i] = heap_d[c]; heap_v[i] = heap_v[c];
        i = c;
    }
    heap_d[i] = ld; heap_v[i] = lv;
    return v;
}

static uint16_t dijkstra(int16_t src)
{
    uint16_t pops = 0;
    for (int16_t i = 0; i < NV; i++) {
        dist[i] = INF;
        prev[i] = -1;
    }
    dist[src] = 0;
    heap_n = 0;
    heap_push(0, src);
    while (heap_n) {
        int16_t d, u = heap_pop(&d);
        pops++;
        if (d > dist[u])
            continue;
        for (int16_t k = adj_head[u]; k >= 0; k = adj_next[k]) {
            int16_t v = adj_to[k], nd = (int16_t)(d + adj_w[k]);
            if (nd < dist[v]) {
                dist[v] = nd;
                prev[v] = u;
                heap_push(nd, v);
            }
        }
    }
    return pops;
}

static int16_t bfs_level[NV], bfs_order[NV];

static int16_t bfs(int16_t src)
{
    int16_t head = 0, tail = 0;
    for (int16_t i = 0; i < NV; i++)
        bfs_level[i] = -1;
    bfs_level[src] = 0;
    bfs_order[tail++] = src;
    while (head < tail) {
        int16_t u = bfs_order[head++];
        for (int16_t k = adj_head[u]; k >= 0; k = adj_next[k]) {
            int16_t v = adj_to[k];
            if (bfs_level[v] < 0) {
                bfs_level[v] = (int16_t)(bfs_level[u] + 1);
                bfs_order[tail++] = v;
            }
        }
    }
    return tail;
}

static int16_t uf_parent[NV];
static uint8_t uf_rank[NV];

static int16_t uf_find(int16_t x)
{
    while (uf_parent[x] != x) {
        uf_parent[x] = uf_parent[uf_parent[x]];   /* path halving */
        x = uf_parent[x];
    }
    return x;
}

static int uf_union(int16_t a, int16_t b)
{
    a = uf_find(a);
    b = uf_find(b);
    if (a == b)
        return 0;
    if (uf_rank[a] < uf_rank[b]) {
        int16_t t = a; a = b; b = t;
    }
    uf_parent[b] = a;
    if (uf_rank[a] == uf_rank[b])
        uf_rank[a]++;
    return 1;
}

/* Kruskal: sort edge indices by weight (insertion sort, stable), join. */
static int16_t order[NE];

static int32_t kruskal(uint32_t *picked)
{
    for (int16_t i = 0; i < NE; i++) {
        int16_t j = i;
        while (j > 0 && edges[order[j - 1]].w > edges[i].w) {
            order[j] = order[j - 1];
            j--;
        }
        order[j] = i;
    }
    for (int16_t i = 0; i < NV; i++) {
        uf_parent[i] = i;
        uf_rank[i] = 0;
    }
    int32_t total = 0;
    *picked = 0;
    for (int16_t i = 0; i < NE; i++) {
        const struct edge *e = &edges[order[i]];
        if (uf_union(e->u, e->v)) {
            total += e->w;
            *picked |= 1ul << order[i];
        }
    }
    return total;
}

/* Kahn's algorithm on the DAG that orients each edge from lower to higher
 * vertex, smallest ready vertex first (a deterministic order). */
static int16_t indeg[NV], topo[NV];

static int16_t toposort(void)
{
    for (int16_t i = 0; i < NV; i++)
        indeg[i] = 0;
    for (int16_t i = 0; i < NE; i++)
        indeg[edges[i].u > edges[i].v ? edges[i].u : edges[i].v]++;
    int16_t n = 0;
    uint16_t done = 0;
    while (n < NV) {
        int16_t u = -1;
        for (int16_t i = 0; i < NV; i++)
            if (!(done & (1u << i)) && indeg[i] == 0) {
                u = i;
                break;
            }
        if (u < 0)
            break;
        done |= (uint16_t)(1u << u);
        topo[n++] = u;
        for (int16_t k = adj_head[u]; k >= 0; k = adj_next[k])
            if (adj_to[k] > u)
                indeg[adj_to[k]]--;
    }
    return n;
}

void run_tests(void)
{
    build_adj();
    for (int16_t s = 0; s < NV; s += 5) {
        R16(dijkstra(s));
        uint32_t h = 0;
        for (int16_t i = 0; i < NV; i++) {
            RS16(dist[i]);
            h = h * 31u + (uint16_t)prev[i];
        }
        R32(h);
        /* Walk the path back from the farthest vertex. */
        int16_t far = 0;
        for (int16_t i = 1; i < NV; i++)
            if (dist[i] > dist[far])
                far = i;
        int16_t hops = 0;
        for (int16_t v = far; v != s; v = prev[v])
            hops++;
        RS16(far);
        RS16(hops);
    }
    for (int16_t s = 0; s < NV; s += 3) {
        RS16(bfs(s));
        for (int16_t i = 0; i < NV; i++) {
            RS16(bfs_level[i]);
            RS16(bfs_order[i]);
        }
    }
    uint32_t picked;
    R32(kruskal(&picked));
    R32(picked);
    /* Every vertex ends in one set. */
    int16_t root = uf_find(0), same = 0;
    for (int16_t i = 0; i < NV; i++)
        same += uf_find(i) == root;
    RS16(same);
    RS16(toposort());
    for (int16_t i = 0; i < NV; i++)
        RS16(topo[i]);
}
