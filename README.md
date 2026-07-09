# GPLA* Algorithm 

## 1. What Is This Algorithm?

This code implements the **GPLA\* (Generalized Partial Label A\*)** algorithm — a **label-setting, state-space search algorithm** used to solve the **Convoy Movement Problem with Service Vehicles (SV)**.

### The Real-World Problem

Imagine a **military convoy** (a column of trucks/tanks) that must travel from a starting point to a destination through a **road network**. Some roads are **impeded** (blocked by debris, IEDs, fallen trees, etc.) and cannot be crossed by the convoy unless a **service vehicle (SV)** — like a JCB bulldozer — goes there first and **repairs** the road.

The challenge: **You control BOTH the convoy AND the service vehicle simultaneously.** They move independently on the same graph. The SV can travel ahead, repair blocked roads, and make them passable before the convoy arrives. The goal is to get the convoy to its destination as fast as possible, while minimizing total cost (convoy travel time + SV travel time).

> 
> This is a **bi-objective optimization** problem — you're simultaneously planning routes for two agents (convoy + SV) on a shared graph, with the constraint that the convoy can only cross an impeded edge AFTER the SV has finished repairing it.

### Why Not Just Use Regular A\*?

Regular A\* finds the shortest path for **one** agent. Here we have **two** agents with **dependencies** between them — the convoy's path depends on what the SV has repaired. This creates an exponential state space. GPLA\* extends A\* by using **multi-dimensional labels** (not just cost) and **dominance pruning** (not just duplicate detection) to efficiently search this space.

---

## 2. Data Structures

### 2.1 `Edge` Struct

```cpp
struct Edge {
    bool exists;        // Does this edge exist in the graph?
    double c_convoy;    // Time for the convoy to traverse this edge
    double p_convoy;    // Penalty time if convoy crosses WITHOUT repair (very high)
    double c_service;   // Time for the SV (JCB) to traverse this edge
    double repair_time; // Time the SV needs to repair this edge
    bool is_impedded;   // Is this edge blocked/impeded?
};
```

Each edge stores costs for **both** the convoy and the SV, plus whether it's impeded and the repair time.

### 2.2 `Graph` Class

```cpp
class Graph {
    int num_vertices;
    vector<vector<Edge>> adjMatrix;       // Adjacency matrix
    vector<pair<int, int>> edges_list;    // List of impeded edges only
};
```

- **Adjacency Matrix** — A 2D grid `adjMatrix[u][v]` giving the `Edge` between nodes `u` and `v`. Chosen over adjacency list for **O(1) edge lookup**.
- **edges_list** — Only stores **impeded** edges. This is the "todo list" of edges the SV might need to repair.
- `addEdge()` adds edges **in both directions** (undirected graph), and if the edge is impeded, adds it to `edges_list`.

### 2.3 `Label` Struct

```cpp
struct Label {
    int convoy_position;              // Which node the convoy is at
    int service_position;             // Which node the SV (JCB) is at
    double convoy_time;               // Total time elapsed for the convoy
    double service_time;              // Total time elapsed for the SV
    double total_cost;                // Combined cost = Σ(Δconvoy_time + Δservice_time)
    set<ServicedEdges> serviced_edges; // Set of edges already repaired by SV
    bool SV_term;                     // Has the SV been "terminated" (no more moves)?
    bool delta;                       // Is the convoy currently WAITING (stayed in place)?
    double h;                         // Heuristic value (estimated cost to goal)
    double f;                         // f = total_cost + h (A* evaluation function)
    shared_ptr<Label> parent;         // Pointer to parent label (for path reconstruction)
};
```

> 
> A **Label** is NOT just a node — it's a **complete snapshot of the entire system state** at one point in time. It captures where both agents are, how much time has passed, and which edges have been repaired.

#### Key Type Aliases 

| Alias | Type | Meaning |
|-------|------|---------|
| `ServicedEdges` | `tuple<int, int, double>` | A repaired edge: (from_node, to_node, time_completed) |
| `Extension` | `pair<int, pair<int,int>>` | A move: (convoy_next_node, (SV_target_u, SV_target_v)) |
| `StateKey` | `tuple<int, int, bool, bool>` | State identifier: (convoy_pos, SV_pos, delta, SV_term) |
| `LabelList` | `map<StateKey, vector<shared_ptr<Label>>>` | All non-dominated labels per state |

### 2.4 `compareLabels` Struct 

```cpp
struct compareLabels {
    bool operator()(const shared_ptr<Label>& a, const shared_ptr<Label>& b) const {
        return a->f > b->f;  // Min-heap by f-value
    }
};
```

This is the comparator for the **priority queue** — it makes the queue a **min-heap** so the label with the **lowest f-value** (most promising) is expanded first. This is exactly how A\* works.

---

## 3. Helper Functions

### 3.1 `calculate_heuristic()`

**What it does:** Runs **Dijkstra's algorithm** from `start` to `end` using only `c_convoy` (convoy traversal cost), **ignoring all impediments**. This gives the shortest possible convoy travel time if all roads were clear.

**Why it's used:** This is the **h(n)** in A\*. It's an **admissible heuristic** because:
- It never overestimates the true cost (clearing roads can only add time, never reduce it)
- It's consistent (satisfies the triangle inequality)

**Data structure:** Uses a `priority_queue` (min-heap) of `(distance, node)` pairs — standard Dijkstra.

### 3.2 `upper_bound()`

**What it does:** Runs Dijkstra but with a **pessimistic** cost model — if an edge is impeded, the convoy pays `c_convoy + p_convoy` (travel + penalty). The penalty is **500 minutes** in this example.

**Why it's used:** This gives an **upper bound (UB)** on the optimal cost. Any label with `f > UB` can be immediately pruned because we already know a cheaper solution exists. As the algorithm finds better solutions, UB tightens further.

### 3.3 `sv_travel_time()`

**What it does:** Given the SV's current position and a target edge `(target_u, target_v)`, finds the shortest time for the SV to reach **either endpoint** of that edge. Returns `(travel_time, arrival_node)`.

**Why both endpoints?** The SV can approach the edge from either side — it picks whichever is faster. The SV's cost model is different from the convoy: it uses `c_service` and pays `repair_time` for crossing impeded edges.

### 3.4 `get_impedded()`

**What it does:** Returns the list of impeded edges that have **NOT yet been serviced** (repaired). Simply filters `edges_list` against `serviced_edges`.

### 3.5 `get_extensions()`
This is where the **state-space tree branches**. It generates all possible **(convoy_move, SV_move)** combinations from the current label.

#### SV Moves 
```
service_moves = [{-1, -1}]   ← "SV does nothing" (always an option)
```
If SV is NOT terminated (`SV_term == false`), also add every **unrepaired impeded edge** as a possible target:
```
service_moves += all unserviced impeded edges
```

#### Convoy Moves — Two cases based on `delta`:

**Case 1: `delta == true`** (convoy was WAITING in previous step) ([line 230–248](file:///N:/SENA/gpla.cpp#L230-L248))
- The convoy can ONLY move to neighbors through **already-serviced** edges (it was waiting for a reason — there was something blocked ahead)
- It can also STAY in place again (if SV is still active), pushing the convoy_move = current_position
- Skip the parent node to avoid going back

**Case 2: `delta == false`** (convoy was moving normally) ([line 249–271](file:///N:/SENA/gpla.cpp#L249-L271))
- The convoy can move to ANY adjacent neighbor
- But if it encounters an unserviced impeded edge, it can also WAIT (convoy_move = current_position) — this sets `delta = true` in the next label
- Skip the parent node to avoid going back

#### Combining Moves
```
extensions = convoy_moves × service_moves   (Cartesian product)
```

> 
> This is the **branching factor** of the state-space tree. Each state can have `|convoy_moves| × |service_moves|` children. This can be large, which is why pruning (UB + dominance) is critical.

### 3.6 `ref()` — Resource Extension Function

This function creates a **new label (child state)** from a current label + extension. It computes all the new values:

#### SV Update 
- If `target_u == -1`: SV does nothing → set `SV_term = true` (SV terminates)
- Otherwise: SV travels to the target edge, repairs it
  - New service time = old time + travel time to edge + repair time
  - Add the edge (both directions) to `serviced_edges` with the completion timestamp
  - SV ends up at the far endpoint of the edge

#### Convoy Update 
Three sub-cases:

| Condition | Result |
|-----------|--------|
| Convoy stays at same node | `delta = true`, time unchanged (WAITING) |
| Edge is NOT impeded | `convoy_time += c_convoy` (normal travel) |
| Edge IS impeded AND repaired | `convoy_time = max(old_time, repair_finish_time) + c_convoy` (wait for repair if needed, then cross) |
| Edge IS impeded AND NOT repaired | `convoy_time += c_convoy + p_convoy` (pay the massive penalty) |


#### Cost Update 
```
total_cost = old_cost + Δconvoy_time + Δservice_time
```

### 3.7 `is_non_dominated()` 

This is the **key pruning mechanism** that prevents the state space from exploding.

A label `L_new` is **dominated** by an existing label `L_old` (same state key) if **ALL** of these hold:
1. `L_old.convoy_time ≤ L_new.convoy_time`
2. `L_old.service_time ≤ L_new.service_time`
3. For every edge repaired in `L_new`, `L_old` has also repaired it with an **earlier or equal** completion time

If `L_new` is dominated, it's **discarded** — there's no scenario where it could lead to a better solution than `L_old`. This is what "rejects states" in the state-space tree.

If no existing label dominates `L_new`, it's **non-dominated** and gets added to the open list.

---

## 4. The Main Algorithm: `gpla_star()` 

```
function GPLA*(graph, start_convoy, start_SV, destination):
    UB ← upper_bound(start_convoy, destination)       // Pessimistic bound
    h  ← calculate_heuristic(start_convoy, destination) // Optimistic estimate
    
    L_open ← min-priority-queue by f-value             // Labels to explore
    D      ← map of (state → non-dominated labels)     // Explored labels
    
    Create initial label: convoy@start, SV@start, time=0
    Push to L_open and D
    
    while L_open is not empty:
        current ← L_open.pop()                          // Best label (lowest f)
        
        if current.convoy_position == destination:
            FOUND OPTIMAL → print path and return
        
        for each extension in get_extensions(current):
            child ← ref(current, extension)              // Create child label
            child.h ← heuristic(child.convoy_pos, dest)
            child.f ← child.total_cost + child.h
            
            if child.f > UB: SKIP (prune by bound)       // ← Bounding
            
            if is_non_dominated(child, D):                // ← Dominance check
                L_open.push(child)
                D[child.state].add(child)
                
                if child reaches destination AND cost < UB:
                    UB ← child.total_cost                 // Tighten bound
    
    print "No feasible path found"
```

---
