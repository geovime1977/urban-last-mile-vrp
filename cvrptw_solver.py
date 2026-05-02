"""
CVRPTW Solver — Capacitated Vehicle Routing Problem with Time Windows
Urban last-mile delivery optimization using Google OR-Tools.

Problem: Given a central hub, a fleet of vehicles with fixed capacity,
and a set of customers each with a delivery time window, find the minimum
cost set of routes that serves all customers within their time windows.

Usage:
    python cvrptw_solver.py

Requirements:
    pip install ortools numpy
"""

import numpy as np
from ortools.constraint_solver import routing_enums_pb2
from ortools.constraint_solver import pywrapcp


# ─────────────────────────────────────────────
# INSTANCE CONFIGURATION
# ─────────────────────────────────────────────

N_CUSTOMERS   = 200    # number of delivery points
N_VEHICLES    = 15     # fleet size
CAPACITY      = 20     # packages per vehicle
SERVICE_TIME  = 3      # minutes per stop (unload + signature)
SPEED_KMH     = 30     # average urban speed (km/h)
AREA_RADIUS   = 15     # km radius from hub
SHIFT_HOURS   = 8      # working shift in hours
TW_MIN_WIDTH  = 60     # minimum time window width (minutes)
TW_MAX_WIDTH  = 120    # maximum time window width (minutes)
SOLVER_LIMIT  = 30     # time limit for solver (seconds)
RANDOM_SEED   = 42


# ─────────────────────────────────────────────
# DATA GENERATION
# ─────────────────────────────────────────────

def generate_instance(seed=RANDOM_SEED):
    """
    Generates a synthetic urban delivery instance.
    Hub is at the origin; customers are scattered within AREA_RADIUS km.
    Distances are in meters (integers for OR-Tools compatibility).
    Time is in seconds.
    """
    np.random.seed(seed)
    n = N_CUSTOMERS + 1  # node 0 = hub

    # Coordinates (km), hub at (0, 0)
    coords = np.random.uniform(-AREA_RADIUS, AREA_RADIUS, (n, 2))
    coords[0] = [0.0, 0.0]

    # Distance matrix in meters (integer)
    def dist_m(i, j):
        return int(np.linalg.norm(coords[i] - coords[j]) * 1000)

    distance_matrix = [[dist_m(i, j) for j in range(n)] for i in range(n)]

    # Demands: 1 package per customer, 0 at hub
    demands = [0] + [1] * N_CUSTOMERS

    # Time windows in seconds
    shift_s = SHIFT_HOURS * 3600
    tw_min_s = TW_MIN_WIDTH * 60
    tw_max_s = TW_MAX_WIDTH * 60
    latest_start = shift_s - tw_max_s

    time_windows = [(0, shift_s)]  # hub is always open
    for _ in range(N_CUSTOMERS):
        start = int(np.random.uniform(0, latest_start))
        width = int(np.random.uniform(tw_min_s, tw_max_s))
        time_windows.append((start, min(start + width, shift_s)))

    # Travel time matrix in seconds (distance / speed + service time at destination)
    speed_ms = SPEED_KMH * 1000 / 3600

    def travel_s(i, j):
        t = int(distance_matrix[i][j] / speed_ms)
        if j != 0:
            t += SERVICE_TIME * 60
        return t

    time_matrix = [[travel_s(i, j) for j in range(n)] for i in range(n)]

    return {
        'n_nodes':            n,
        'distance_matrix':    distance_matrix,
        'time_matrix':        time_matrix,
        'demands':            demands,
        'time_windows':       time_windows,
        'vehicle_capacities': [CAPACITY] * N_VEHICLES,
        'num_vehicles':       N_VEHICLES,
        'depot':              0,
        'shift_s':            shift_s,
    }


# ─────────────────────────────────────────────
# OR-TOOLS MODEL
# ─────────────────────────────────────────────

def build_model(data):
    manager = pywrapcp.RoutingIndexManager(
        data['n_nodes'],
        data['num_vehicles'],
        data['depot']
    )
    routing = pywrapcp.RoutingModel(manager)

    # Objective: minimize total distance
    def dist_cb(fi, ti):
        return data['distance_matrix'][manager.IndexToNode(fi)][manager.IndexToNode(ti)]

    dist_idx = routing.RegisterTransitCallback(dist_cb)
    routing.SetArcCostEvaluatorOfAllVehicles(dist_idx)

    # Capacity dimension
    def demand_cb(fi):
        return data['demands'][manager.IndexToNode(fi)]

    dem_idx = routing.RegisterUnaryTransitCallback(demand_cb)
    routing.AddDimensionWithVehicleCapacity(
        dem_idx,
        slack_max=0,
        vehicle_capacities=data['vehicle_capacities'],
        fix_start_cumul_to_zero=True,
        name='Capacity'
    )

    # Time dimension with time windows
    def time_cb(fi, ti):
        return data['time_matrix'][manager.IndexToNode(fi)][manager.IndexToNode(ti)]

    time_idx = routing.RegisterTransitCallback(time_cb)
    routing.AddDimension(
        time_idx,
        slack_max=3600,            # up to 1h waiting allowed
        capacity=data['shift_s'],
        fix_start_cumul_to_zero=False,
        name='Time'
    )
    time_dim = routing.GetDimensionOrDie('Time')

    for node in range(1, data['n_nodes']):
        idx = manager.NodeToIndex(node)
        a, b = data['time_windows'][node]
        time_dim.CumulVar(idx).SetRange(a, b)

    # Minimize end times (encourage early completion)
    for v in range(data['num_vehicles']):
        routing.AddVariableMinimizedByFinalizer(
            time_dim.CumulVar(routing.End(v))
        )

    return manager, routing


def solve(manager, routing):
    params = pywrapcp.DefaultRoutingSearchParameters()
    params.first_solution_strategy = (
        routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
    )
    params.local_search_metaheuristic = (
        routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
    )
    params.time_limit.FromSeconds(SOLVER_LIMIT)
    return routing.SolveWithParameters(params)


# ─────────────────────────────────────────────
# RESULTS
# ─────────────────────────────────────────────

def extract_results(data, manager, routing, solution):
    if not solution:
        return None

    routes = []
    for v in range(data['num_vehicles']):
        idx = routing.Start(v)
        load = dist = 0
        while not routing.IsEnd(idx):
            node = manager.IndexToNode(idx)
            load += data['demands'][node]
            prev = idx
            idx = solution.Value(routing.NextVar(idx))
            dist += routing.GetArcCostForVehicle(prev, idx, v)
        if load > 0:
            routes.append({'vehicle': v + 1, 'packages': load, 'dist_m': dist})

    return routes


def print_report(data, routes):
    if routes is None:
        print("No feasible solution found.")
        return

    total_dist = sum(r['dist_m'] for r in routes)
    total_pkgs = sum(r['packages'] for r in routes)
    n_used     = len(routes)
    loads      = [r['packages'] for r in routes]
    dists_km   = [r['dist_m'] / 1000 for r in routes]

    print(f"\n{'='*54}")
    print(f"  CVRPTW SOLUTION REPORT")
    print(f"{'='*54}")
    print(f"  Vehicles used          : {n_used} / {data['num_vehicles']}")
    print(f"  Packages delivered     : {total_pkgs} / {N_CUSTOMERS}")
    print(f"  Total distance         : {total_dist/1000:.1f} km")
    print(f"  Avg distance per route : {total_dist/1000/n_used:.1f} km")
    print(f"  Avg capacity usage     : {np.mean(loads)/CAPACITY*100:.0f}%")
    print(f"{'='*54}")
    print(f"\n  {'Vehicle':<10} {'Packages':>10} {'Dist(km)':>10} {'Usage':>7}")
    print(f"  {'-'*40}")
    for r in routes:
        print(f"  {r['vehicle']:<10} {r['packages']:>10} {r['dist_m']/1000:>10.1f} {r['packages']/CAPACITY*100:>6.0f}%")
    print(f"\n  Load  min/max : {min(loads)} / {max(loads)} pkgs")
    print(f"  Dist  min/max : {min(dists_km):.1f} / {max(dists_km):.1f} km")


# ─────────────────────────────────────────────
# MAIN
# ─────────────────────────────────────────────

if __name__ == '__main__':
    print(f"Generating instance: {N_CUSTOMERS} customers, "
          f"{N_VEHICLES} vehicles, capacity {CAPACITY}...")

    data             = generate_instance()
    manager, routing = build_model(data)

    print(f"Solving (time limit: {SOLVER_LIMIT}s)...")
    solution = solve(manager, routing)

    routes = extract_results(data, manager, routing, solution)
    print_report(data, routes)
