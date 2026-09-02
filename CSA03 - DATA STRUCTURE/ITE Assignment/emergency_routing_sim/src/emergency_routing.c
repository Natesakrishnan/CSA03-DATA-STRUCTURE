/* =========================================================================
   EMERGENCY VEHICLE ROUTING SYSTEM
   -------------------------------------------------------------------------
   A real-time shortest-path routing engine for ambulances / fire engines
   over a city road network.

   Design constraints (from the problem statement) and how this file
   satisfies each one:

     - > 500 intersections, ~100+ roads, sparse graph
           -> HashMap-based adjacency list (O(V+E) memory, not O(V^2))
     - route must be found in < 200 ms
           -> Dijkstra + binary min-heap, O((V+E) log V)
     - shortest available route
           -> Dijkstra's algorithm (weighted, correct for non-negative
              travel-time weights; BFS would be wrong here since it only
              minimizes hop-count, not travel time)
     - frequent updates to road conditions
           -> HashMap edge_id -> edge pointer(s), O(1) average update,
              no graph rebuild (rules out Floyd-Warshall, whose all-pairs
              table would need an O(V^3) rebuild on every update)
     - moderate memory usage
           -> adjacency list + hash tables sized to the data, not O(V^2)
     - one-to-one AND repeated multi-source queries
           -> dijkstra(graph, source) is a cheap, independent call
              (microseconds at this scale) re-run per source; no stale
              cache to invalidate, which matters because a cached
              ambulance route computed before a road closed would be
              actively dangerous.

   Data structures used, all implemented from scratch (no external deps
   so this compiles anywhere with a C99 compiler):

     - HashMap            : generic int-key -> void* chained hash table
                             used for (a) node_id -> dense index,
                                       (b) node_id -> adjacency list,
                                       (c) edge_id -> list of Edge*
     - HashSet             : built on HashMap, used for Dijkstra's
                             visited-node tracking (O(1) average)
     - MinHeap             : binary heap of (node_id, tentative_dist),
                             used as Dijkstra's priority queue

   Build:
       gcc -O2 -Wall -Wextra -std=c99 -o emergency_routing emergency_routing.c -lm
   Run:
       ./emergency_routing
   ========================================================================= */

#define _POSIX_C_SOURCE 199309L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <stdbool.h>

/* ------------------------------------------------------------------- */
/* Timing helper                                                       */
/* ------------------------------------------------------------------- */
static double now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000.0 + ts.tv_nsec / 1e6;
}

/* ========================================================================
   Generic chained HashMap<int, void*>
   ======================================================================== */
typedef struct HMEntry {
    int key;
    void *value;
    struct HMEntry *next;
} HMEntry;

typedef struct {
    HMEntry **buckets;
    int capacity;
    int count;
} HashMap;

static unsigned hm_hash(int key, int capacity) {
    /* simple integer mix (Knuth multiplicative hash) */
    unsigned h = (unsigned)key * 2654435761u;
    return h % (unsigned)capacity;
}

static HashMap *hm_create(int capacity) {
    HashMap *hm = malloc(sizeof(HashMap));
    hm->capacity = capacity;
    hm->count = 0;
    hm->buckets = calloc((size_t)capacity, sizeof(HMEntry *));
    return hm;
}

static void hm_put(HashMap *hm, int key, void *value) {
    unsigned idx = hm_hash(key, hm->capacity);
    for (HMEntry *e = hm->buckets[idx]; e; e = e->next) {
        if (e->key == key) { e->value = value; return; }
    }
    HMEntry *e = malloc(sizeof(HMEntry));
    e->key = key;
    e->value = value;
    e->next = hm->buckets[idx];
    hm->buckets[idx] = e;
    hm->count++;
}

static void *hm_get(HashMap *hm, int key) {
    unsigned idx = hm_hash(key, hm->capacity);
    for (HMEntry *e = hm->buckets[idx]; e; e = e->next)
        if (e->key == key) return e->value;
    return NULL;
}

static bool hm_contains(HashMap *hm, int key) {
    unsigned idx = hm_hash(key, hm->capacity);
    for (HMEntry *e = hm->buckets[idx]; e; e = e->next)
        if (e->key == key) return true;
    return false;
}

static void hm_free(HashMap *hm) {
    for (int i = 0; i < hm->capacity; i++) {
        HMEntry *e = hm->buckets[i];
        while (e) { HMEntry *n = e->next; free(e); e = n; }
    }
    free(hm->buckets);
    free(hm);
}

/* ========================================================================
   HashSet<int>  (built directly on the HashMap bucket structure, storing
   presence only -- used for Dijkstra's O(1) average visited-node check)
   ======================================================================== */
typedef HashMap HashSet;
static HashSet *hs_create(int capacity) { return hm_create(capacity); }
static void hs_add(HashSet *hs, int key) { hm_put(hs, key, (void *)1); }
static bool hs_contains(HashSet *hs, int key) { return hm_contains(hs, key); }
static void hs_free(HashSet *hs) { hm_free(hs); }

/* ========================================================================
   Graph: intersections (nodes) + roads (directed edges) + traffic index
   ======================================================================== */
typedef struct Edge {
    int edge_id;
    int from_id, to_id;
    double base_time_min;      /* free-flow travel time in minutes */
    double current_time_min;   /* live travel time, mutated on traffic update */
    struct Edge *next;         /* next edge in this node's adjacency list */
} Edge;

typedef struct EdgeRef {
    Edge *edge;
    struct EdgeRef *next;
} EdgeRef;

typedef struct {
    HashMap *id_to_index;   /* node_id       -> dense index (int, via boxed ptr) */
    int     *index_to_id;   /* dense index   -> node_id */
    int      num_nodes;
    int      capacity_nodes;

    HashMap *adjacency;     /* node_id       -> Edge* (linked list, head) */
    HashMap *edge_index;    /* edge_id       -> EdgeRef* (1 or 2 directed edges) */
    int      num_edges;     /* number of road segments (undirected count) */
} Graph;

static Graph *graph_create(int expected_nodes, int expected_edges) {
    Graph *g = malloc(sizeof(Graph));
    int node_table_size = expected_nodes * 2 + 17;
    int edge_table_size = expected_edges * 2 + 17;
    g->id_to_index = hm_create(node_table_size);
    g->index_to_id = malloc(sizeof(int) * (size_t)expected_nodes);
    g->capacity_nodes = expected_nodes;
    g->num_nodes = 0;
    g->adjacency = hm_create(node_table_size);
    g->edge_index = hm_create(edge_table_size);
    g->num_edges = 0;
    return g;
}

static int *box_int(int v) { int *p = malloc(sizeof(int)); *p = v; return p; }

/* Register an intersection (no-op if it already exists). O(1) average. */
static int graph_add_node(Graph *g, int node_id) {
    int *existing = hm_get(g->id_to_index, node_id);
    if (existing) return *existing;

    if (g->num_nodes >= g->capacity_nodes) {
        g->capacity_nodes *= 2;
        g->index_to_id = realloc(g->index_to_id, sizeof(int) * (size_t)g->capacity_nodes);
    }
    int idx = g->num_nodes++;
    g->index_to_id[idx] = node_id;
    hm_put(g->id_to_index, node_id, box_int(idx));
    return idx;
}

static void adjacency_push(Graph *g, int node_id, Edge *e) {
    Edge *head = hm_get(g->adjacency, node_id);
    e->next = head;
    hm_put(g->adjacency, node_id, e);
}

static void edge_index_push(Graph *g, int edge_id, Edge *e) {
    EdgeRef *ref = malloc(sizeof(EdgeRef));
    ref->edge = e;
    ref->next = hm_get(g->edge_index, edge_id);
    hm_put(g->edge_index, edge_id, ref);
}

/* Add a road between two intersections. `bidirectional` roads add two
   directed Edge structs sharing the same edge_id, so a single traffic
   update touches both directions in O(1). */
static void graph_add_road(Graph *g, int edge_id, int from_id, int to_id,
                            double travel_time_min, bool bidirectional) {
    graph_add_node(g, from_id);
    graph_add_node(g, to_id);

    Edge *fwd = malloc(sizeof(Edge));
    fwd->edge_id = edge_id;
    fwd->from_id = from_id;
    fwd->to_id = to_id;
    fwd->base_time_min = travel_time_min;
    fwd->current_time_min = travel_time_min;
    adjacency_push(g, from_id, fwd);
    edge_index_push(g, edge_id, fwd);

    if (bidirectional) {
        Edge *bwd = malloc(sizeof(Edge));
        bwd->edge_id = edge_id;
        bwd->from_id = to_id;
        bwd->to_id = from_id;
        bwd->base_time_min = travel_time_min;
        bwd->current_time_min = travel_time_min;
        adjacency_push(g, to_id, bwd);
        edge_index_push(g, edge_id, bwd);
    }
    g->num_edges++;
}

/* Dynamic traffic update: O(1) average -- hash lookup + direct field
   mutation, no graph rebuild. This is the operation that rules out
   Floyd-Warshall (whose all-pairs table would need an O(V^3) redo here). */
static bool graph_update_traffic(Graph *g, int edge_id, double new_time_min) {
    EdgeRef *refs = hm_get(g->edge_index, edge_id);
    if (!refs) return false;
    for (EdgeRef *r = refs; r; r = r->next)
        r->edge->current_time_min = new_time_min;
    return true;
}

/* ========================================================================
   Binary Min-Heap priority queue for Dijkstra:  (node_id, tentative_dist)
   Lazy deletion is used (stale entries are skipped on pop) since that is
   simpler and just as fast as decrease-key at this graph size.
   ======================================================================== */
typedef struct { int node_id; double dist; } HeapItem;

typedef struct {
    HeapItem *items;
    int size, capacity;
} MinHeap;

static MinHeap *heap_create(int capacity) {
    MinHeap *h = malloc(sizeof(MinHeap));
    h->items = malloc(sizeof(HeapItem) * (size_t)capacity);
    h->size = 0;
    h->capacity = capacity;
    return h;
}

static void heap_ensure_capacity(MinHeap *h) {
    if (h->size >= h->capacity) {
        h->capacity *= 2;
        h->items = realloc(h->items, sizeof(HeapItem) * (size_t)h->capacity);
    }
}

static void heap_push(MinHeap *h, int node_id, double dist) {
    heap_ensure_capacity(h);
    int i = h->size++;
    h->items[i].node_id = node_id;
    h->items[i].dist = dist;
    while (i > 0) {
        int parent = (i - 1) / 2;
        if (h->items[parent].dist <= h->items[i].dist) break;
        HeapItem tmp = h->items[parent];
        h->items[parent] = h->items[i];
        h->items[i] = tmp;
        i = parent;
    }
}

static bool heap_empty(MinHeap *h) { return h->size == 0; }

static HeapItem heap_pop(MinHeap *h) {
    HeapItem top = h->items[0];
    h->items[0] = h->items[--h->size];
    int i = 0;
    for (;;) {
        int left = 2 * i + 1, right = 2 * i + 2, smallest = i;
        if (left < h->size && h->items[left].dist < h->items[smallest].dist) smallest = left;
        if (right < h->size && h->items[right].dist < h->items[smallest].dist) smallest = right;
        if (smallest == i) break;
        HeapItem tmp = h->items[i];
        h->items[i] = h->items[smallest];
        h->items[smallest] = tmp;
        i = smallest;
    }
    return top;
}

static void heap_free(MinHeap *h) { free(h->items); free(h); }

/* ========================================================================
   Dijkstra's algorithm with min-heap + hashset visited tracking
   ======================================================================== */
typedef struct {
    double *dist;      /* dense-index -> shortest travel time from source */
    int    *parent;    /* dense-index -> parent dense-index, -1 if none   */
    int     n;
    int     source_index;
} DijkstraResult;

static DijkstraResult dijkstra(Graph *g, int source_id) {
    DijkstraResult res;
    res.n = g->num_nodes;
    res.dist = malloc(sizeof(double) * (size_t)res.n);
    res.parent = malloc(sizeof(int) * (size_t)res.n);
    for (int i = 0; i < res.n; i++) { res.dist[i] = INFINITY; res.parent[i] = -1; }

    int *src_idx_p = hm_get(g->id_to_index, source_id);
    if (!src_idx_p) { res.source_index = -1; return res; }
    res.source_index = *src_idx_p;
    res.dist[res.source_index] = 0.0;

    HashSet *visited = hs_create(res.n * 2 + 17);
    MinHeap *pq = heap_create(64);
    heap_push(pq, source_id, 0.0);

    while (!heap_empty(pq)) {
        HeapItem cur = heap_pop(pq);
        if (hs_contains(visited, cur.node_id)) continue;   /* stale entry */
        hs_add(visited, cur.node_id);

        int *u_idx_p = hm_get(g->id_to_index, cur.node_id);
        int u_idx = *u_idx_p;

        for (Edge *e = hm_get(g->adjacency, cur.node_id); e; e = e->next) {
            if (hs_contains(visited, e->to_id)) continue;
            int *v_idx_p = hm_get(g->id_to_index, e->to_id);
            int v_idx = *v_idx_p;
            double alt = res.dist[u_idx] + e->current_time_min;
            if (alt < res.dist[v_idx]) {
                res.dist[v_idx] = alt;
                res.parent[v_idx] = u_idx;
                heap_push(pq, e->to_id, alt);
            }
        }
    }

    heap_free(pq);
    hs_free(visited);
    return res;
}

static void dijkstra_result_free(DijkstraResult *r) {
    free(r->dist);
    free(r->parent);
}

/* Reconstruct and print source -> dest path from a DijkstraResult */
static bool print_path(Graph *g, DijkstraResult *r, int dest_id) {
    int *dest_idx_p = hm_get(g->id_to_index, dest_id);
    if (!dest_idx_p || r->source_index < 0) { printf("  (unknown intersection)\n"); return false; }
    int dest_idx = *dest_idx_p;
    if (isinf(r->dist[dest_idx])) { printf("  NO ROUTE AVAILABLE\n"); return false; }

    int path[4096], len = 0;
    int cur = dest_idx;
    while (cur != -1) { path[len++] = cur; cur = r->parent[cur]; }

    printf("  Route (%d hops, %.2f min): ", len - 1, r->dist[dest_idx]);
    for (int i = len - 1; i >= 0; i--) {
        printf("%d", g->index_to_id[path[i]]);
        if (i > 0) printf(" -> ");
    }
    printf("\n");
    return true;
}

/* ========================================================================
   Demo network: a small, readable EMS scenario
   ======================================================================== */
static Graph *build_demo_network(void) {
    /* Intersection IDs 100-110. Station 100 = Fire/EMS Station.
       109 = Hospital, 110 = incident site. */
    Graph *g = graph_create(16, 20);
    graph_add_road(g, 1, 100, 101, 2.0, true);
    graph_add_road(g, 2, 101, 102, 3.0, true);
    graph_add_road(g, 3, 101, 104, 1.5, true);
    graph_add_road(g, 4, 104, 103, 1.0, true);
    graph_add_road(g, 5, 103, 102, 2.5, true);
    graph_add_road(g, 6, 102, 105, 4.0, true);
    graph_add_road(g, 7, 103, 106, 2.0, true);
    graph_add_road(g, 8, 106, 107, 1.5, true);
    graph_add_road(g, 9, 107, 105, 2.0, true);
    graph_add_road(g, 10, 105, 108, 1.0, true);
    graph_add_road(g, 11, 108, 109, 1.5, true);   /* -> hospital */
    graph_add_road(g, 12, 106, 110, 3.0, true);   /* -> incident site */
    graph_add_road(g, 13, 107, 110, 1.0, true);
    return g;
}

/* ========================================================================
   Stress-test network generator: >500 intersections, enough roads to keep
   the network connected, used to confirm the <200ms query budget at scale.
   ======================================================================== */
static Graph *build_stress_network(int num_nodes, int extra_random_edges) {
    Graph *g = graph_create(num_nodes, num_nodes + extra_random_edges);
    srand(42);

    /* Base connectivity: a ring so every node is reachable, mirroring a
       real arterial-road backbone. */
    for (int i = 0; i < num_nodes; i++) {
        int a = 1000 + i;
        int b = 1000 + (i + 1) % num_nodes;
        double t = 0.5 + (rand() % 50) / 10.0;   /* 0.5 - 5.4 min */
        graph_add_road(g, i + 1, a, b, t, true);
    }
    /* Extra random shortcut roads, like cross-streets. */
    for (int i = 0; i < extra_random_edges; i++) {
        int a = 1000 + rand() % num_nodes;
        int b = 1000 + rand() % num_nodes;
        if (a == b) continue;
        double t = 0.5 + (rand() % 80) / 10.0;
        graph_add_road(g, num_nodes + i + 1, a, b, t, true);
    }
    return g;
}

static void graph_free(Graph *g) {
    /* NOTE: for a short-lived demo/CLI process we intentionally skip a
       full deep free of every Edge/EdgeRef/boxed-int to keep the example
       focused; in a long-running service, each allocation site above
       should have a matching owner-tracked free pass. */
    hm_free(g->id_to_index);
    hm_free(g->adjacency);
    hm_free(g->edge_index);
    free(g->index_to_id);
    free(g);
}

/* ========================================================================
   main: demo, live traffic update, and a >500-node timing stress test
   ======================================================================== */
int main(void) {
    printf("=========================================================\n");
    printf(" EMERGENCY VEHICLE ROUTING SYSTEM - DEMO\n");
    printf("=========================================================\n\n");

    /* ---- 1. Small demo network: one-to-one query -------------------- */
    Graph *demo = build_demo_network();
    printf("[Demo network] %d intersections, %d roads\n", demo->num_nodes, demo->num_edges);

    double t0 = now_ms();
    DijkstraResult r1 = dijkstra(demo, 100);
    double t1 = now_ms();
    printf("Query: Station 100 -> Incident 110\n");
    print_path(demo, &r1, 110);
    printf("Query time: %.4f ms\n\n", t1 - t0);
    dijkstra_result_free(&r1);

    /* ---- 2. Live traffic update, O(1), then re-route ----------------- */
    printf("--- Traffic condition update -----------------------------\n");
    printf("Road 12 (106<->110) becomes congested: 3.0 -> 9.0 min\n");
    double u0 = now_ms();
    graph_update_traffic(demo, 12, 9.0);
    double u1 = now_ms();
    printf("Traffic update time: %.4f ms\n", u1 - u0);

    double t2 = now_ms();
    DijkstraResult r2 = dijkstra(demo, 100);
    double t3 = now_ms();
    printf("Re-query: Station 100 -> Incident 110 (post-congestion)\n");
    print_path(demo, &r2, 110);
    printf("Query time: %.4f ms\n\n", t3 - t2);
    dijkstra_result_free(&r2);
    graph_free(demo);

    /* ---- 3. Scale/timing stress test: >500 nodes --------------------- */
    printf("--- Scale test ---------------------------------------------\n");
    int NUM_NODES = 600;
    int EXTRA_EDGES = 900;      /* total roads well above the 100-road floor */
    Graph *big = build_stress_network(NUM_NODES, EXTRA_EDGES);
    printf("[Stress network] %d intersections, %d roads (sparse, connected)\n",
           big->num_nodes, big->num_edges);

    int sources[5] = {1000, 1150, 1300, 1450, 1599};
    int dest = 1075;
    double max_ms = 0.0;
    for (int i = 0; i < 5; i++) {
        double s0 = now_ms();
        DijkstraResult r = dijkstra(big, sources[i]);
        double s1 = now_ms();
        double elapsed = s1 - s0;
        if (elapsed > max_ms) max_ms = elapsed;
        printf("Query %d: %d -> %d  ", i + 1, sources[i], dest);
        print_path(big, &r, dest);
        printf("  Query time: %.4f ms\n", elapsed);
        dijkstra_result_free(&r);
    }
    printf("\nWorst-case query time across %d repeated multi-source queries: %.4f ms\n",
           5, max_ms);
    printf("Budget: 200 ms  ->  %s\n", max_ms < 200.0 ? "PASS (well within budget)" : "FAIL");

    graph_free(big);

    printf("\n=========================================================\n");
    printf(" Complexity summary\n");
    printf("=========================================================\n");
    printf(" Dijkstra + min-heap   : O((V + E) log V) per query\n");
    printf(" Traffic update        : O(1) average (hashmap lookup)\n");
    printf(" Graph memory          : O(V + E)  (adjacency list, not matrix)\n");
    printf(" Node/edge lookup      : O(1) average (hashmap)\n");
    printf(" Visited-node tracking : O(1) average (hashset)\n");
    return 0;
}
