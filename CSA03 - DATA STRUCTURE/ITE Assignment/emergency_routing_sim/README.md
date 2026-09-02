# Emergency Vehicle Routing System — Simulator

A real-time shortest-path routing engine for ambulances/fire engines,
delivered two ways:

1. **`src/emergency_routing.c`** — the actual engine: Dijkstra's algorithm
   + a binary min-heap, hashmap-based adjacency lists, a hashset for
   visited-node tracking, and an O(1) hashmap-indexed traffic-update
   module. Runs as a console program and prints timing.
2. **`web/index.html`** — an interactive **EMS dispatch console** that
   runs the same algorithm design (mirrored in JavaScript) against a
   15-intersection city grid you can see, dispatch on, and congest.
   Open it directly in any browser — no server, build step, or
   dependency required.

---

## Why this design, against the stated constraints

| Constraint | Decision | Why |
|---|---|---|
| >500 intersections, sparse roads | **Adjacency list** (hashmap-backed), not adjacency matrix | A matrix costs O(V²) memory regardless of edge count — wasteful on a sparse graph. The list costs O(V+E). |
| Route within 200 ms | **Dijkstra + binary min-heap**, O((V+E) log V) | At V≈600, this runs in a fraction of a millisecond (measured — see below). Floyd-Warshall's O(V³) all-pairs build is the wrong tool: too slow to redo on every traffic change. BFS is wrong too: it minimizes hop count, not travel time. |
| Shortest available route | Dijkstra (non-negative weighted) | Correct for travel-time-weighted roads. |
| Frequent traffic updates | **HashMap `edge_id -> edge`**, O(1) average mutation | A traffic change is a direct field write through a hash lookup — no rebuild. This is precisely what rules out Floyd-Warshall: its precomputed table would need an O(V³) refresh per update. |
| Moderate memory | Adjacency list + dense index arrays, sized to the data (O(V+E)) | No O(V²) structures anywhere. |
| One-to-one **and** repeated multi-source queries | Independent `dijkstra(graph, source)` calls, no caching layer | Each run is already sub-millisecond at this scale, so a stale-route cache isn't worth the risk — a cached ambulance route computed before a road closed would be actively dangerous. |

## Data structures (all implemented from scratch in the C version, no
external libraries, so it compiles anywhere with a C99 compiler)

- **HashMap** (chained, `int -> void*`) — used for node-id → dense index,
  node-id → adjacency list, and edge-id → edge references.
- **HashSet** (built on the HashMap) — Dijkstra's visited-node tracking,
  O(1) average membership checks.
- **Binary min-heap** — Dijkstra's priority queue, with lazy deletion of
  stale entries (simpler than decrease-key, equally fast at this scale).

The web simulator mirrors this exactly using JavaScript's `Map`/`Set`
(themselves hash-table backed) and a hand-written binary min-heap, so
the browser demo is a faithful visual analogue of the C engine, not a
separate toy implementation.

---

## Running the C engine

```bash
cd src
gcc -O2 -Wall -Wextra -std=c99 -o emergency_routing emergency_routing.c -lm
./emergency_routing
```

What it does:

1. Builds a small 11-intersection demo network (station → incident) and
   times a one-to-one query.
2. Applies a live traffic update to one road (O(1)) and re-queries to
   show the routing layer immediately reflects current conditions.
3. Builds a **600-intersection, 1,500-road** stress network and runs
   **5 repeated queries from different sources**, reporting the
   worst-case query time against the 200 ms budget.

Sample output (varies slightly by machine, all times were sub-millisecond
when this was last run):

```
[Stress network] 600 intersections, 1500 roads (sparse, connected)
Query 1: 1000 -> 1075    Route (2 hops, 9.60 min): 1000 -> 1547 -> 1075
  Query time: 0.1635 ms
...
Worst-case query time across 5 repeated multi-source queries: 0.1635 ms
Budget: 200 ms  ->  PASS (well within budget)
```

## Running the web simulator

Just open `web/index.html` in a browser (double-click it, or
`open web/index.html` / `xdg-open web/index.html`). No server needed.

What you can do:

- **Dispatch** a unit from either station (Engine 7 or Medic 3) to the
  hospital or either incident. Watch the frontier-sweep animation (the
  actual node settle-order Dijkstra produced) and the final route in teal.
- **Simulate congestion** — randomly spikes one road's travel time,
  applies it via the O(1) traffic-update path, and (if a route is
  currently shown) automatically re-dispatches to demonstrate rerouting
  around the new congestion.
- **Clear traffic conditions** — resets every road to its free-flow time.
- Watch the **live stats panel** for the measured query time and traffic
  update time (via `performance.now()`), and the **event log** for a
  timestamped history of dispatches and traffic changes.

---

## Complexity summary

```
Dijkstra + min-heap    : O((V + E) log V)  per route query
Traffic update          : O(1) average       (hashmap lookup + write)
Graph memory             : O(V + E)           (adjacency list, not matrix)
Node / edge lookup      : O(1) average       (hashmap)
Visited-node tracking   : O(1) average       (hashset)
```

## Notes on scaling further

For a genuinely production-scale deployment (tens of thousands of
intersections, live sensor feeds):

- Add **A\*** with a great-circle-distance heuristic (intersections have
  real coordinates) to prune the search further than plain Dijkstra.
- Add a **read-write lock** around the adjacency structure so concurrent
  traffic updates from live feeds don't race with in-flight route
  queries.
- Consider **contraction hierarchies** or similar precomputed speed-up
  techniques if the network becomes large enough that even O((V+E) log V)
  per query is a bottleneck under heavy concurrent query load.
