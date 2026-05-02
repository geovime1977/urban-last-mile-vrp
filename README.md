# Urban Last-Mile VRP Solver

A Python implementation of the **Capacitated Vehicle Routing Problem with Time Windows (CVRPTW)** applied to urban last-mile delivery scenarios.

## Problem Statement

Given:
- A central **hub** (depot)
- A **fleet of vehicles**, each with a fixed package capacity
- A set of **customers**, each with a required delivery time window `[a, b]`

**Goal:** Find the minimum-cost set of routes such that:
- Every customer is visited exactly once
- No vehicle exceeds its capacity
- Every delivery happens within the customer's time window
- All vehicles start and end at the hub

## Why is this hard?

CVRPTW is **NP-hard** — a generalization of the Travelling Salesman Problem. For 200 customers, the solution space has on the order of 200! permutations. Exact solvers (CPLEX, Gurobi) are impractical at this scale; we use **metaheuristics** instead.

## Approach

| Phase | Method | Role |
|---|---|---|
| Construction | `PATH_CHEAPEST_ARC` | Greedy initial solution |
| Improvement | `GUIDED_LOCAL_SEARCH` | Penalty-based local search metaheuristic |

OR-Tools handles the constraint programming layer, enforcing capacity and time window feasibility throughout the search.

## Mathematical Model

**Variables:**
- `x_ijk ∈ {0,1}` — 1 if vehicle `k` travels from node `i` to node `j`
- `τ_ik ≥ 0` — service start time of vehicle `k` at node `i`

**Objective:**
```
min Σ_{k} Σ_{i} Σ_{j}  c_ij · x_ijk
```

**Key constraints:**
- Each customer visited exactly once
- Flow conservation at every node
- Vehicle capacity not exceeded
- Service within time window: `a_i ≤ τ_ik ≤ b_i`
- Time precedence: `τ_jk ≥ τ_ik + s_i + t_ij`  (Big-M linearization)

## Default Instance

| Parameter | Value |
|---|---|
| Customers | 200 |
| Vehicles | 15 |
| Capacity per vehicle | 20 packages |
| Coverage area | 15 km radius |
| Average speed | 30 km/h |
| Service time per stop | 3 min |
| Working shift | 8 hours |
| Time window width | 60–120 min |
| Solver time limit | 30 s |

## Sample Output

```
Generating instance: 200 customers, 15 vehicles, capacity 20...
Solving (time limit: 30s)...

======================================================
  CVRPTW SOLUTION REPORT
======================================================
  Vehicles used          : 12 / 15
  Packages delivered     : 200 / 200
  Total distance         : 655.1 km
  Avg distance per route : 54.6 km
  Avg capacity usage     : 83%
======================================================
  Load  min/max : 11 / 20 pkgs
  Dist  min/max : 37.0 / 75.6 km
```

All 200 packages delivered, 3 vehicles left idle (fleet right-sizing insight).

## Usage

```bash
# Install dependencies
pip install -r requirements.txt

# Run solver
python cvrptw_solver.py
```

To change the instance size, edit the constants at the top of `cvrptw_solver.py`:

```python
N_CUSTOMERS  = 200
N_VEHICLES   = 15
CAPACITY     = 20
SOLVER_LIMIT = 30   # seconds
```

## References

- Toth, P.; Vigo, D. (eds). *The Vehicle Routing Problem*. SIAM, 2002.
- Google OR-Tools Routing documentation
- Solomon, M.M. VRPTW benchmark instances (1987)
