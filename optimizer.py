from ortools.constraint_solver import pywrapcp
from ortools.constraint_solver import routing_enums_pb2


# ============================================================
# DATA DAN PARAMETER EKSPERIMEN B (diadaptasi dari Eks.py)
# ============================================================

DISTANCE_MATRIX = [
    [0, 12, 8, 7, 7, 8, 10, 7, 7, 12, 7],
    [12, 0, 8, 13, 10, 11, 7, 8, 12, 18, 13],
    [8, 8, 0, 6, 6, 6, 5, 5, 9, 13, 9],
    [7, 13, 6, 0, 5, 6, 7, 5, 6, 12, 7],
    [7, 10, 6, 5, 0, 5, 7, 6, 8, 11, 8],
    [8, 11, 6, 6, 5, 0, 7, 7, 10, 12, 11],
    [10, 7, 5, 7, 7, 7, 0, 7, 7, 17, 12],
    [7, 8, 5, 5, 6, 7, 7, 0, 6, 13, 7],
    [7, 12, 9, 6, 8, 10, 7, 6, 0, 11, 5],
    [12, 18, 13, 12, 11, 12, 17, 13, 11, 0, 8],
    [7, 13, 9, 7, 8, 11, 12, 7, 5, 8, 0],
]

TIME_MATRIX = [[int(x * 2) for x in row] for row in DISTANCE_MATRIX]

DEMANDS = [
    0, 120, 100, 250, 200, 250,
    220, 200, 250, 300, 250
]

NODE_NAMES = [
    "SPPG",
    "TK Siwi Peni I",
    "TK Aisyiyah Kartoharjo",
    "SDN Oro-Oro Ombo",
    "SD Aisyiyah Kartoharjo",
    "SDN 01 Kartoharjo",
    "SDN 02 Kartoharjo",
    "SDN 03 Kartoharjo",
    "SDN 01 Kanigoro",
    "SD Islam Hudan Linnas",
    "SDK Santo Bavo",
]

TIME_WINDOWS = [(0, 130)] * len(DISTANCE_MATRIX)
DEPOT = 0


def run_optimization(
    vehicle_capacity=1000,
    num_vehicles=3,
    omega1=0.6,
    omega2=0.4,
    carbon_cost=2500,
    emission_factor=0.9,
    beta_original=5000,
    time_limit_seconds=30,
):
    """
    Menjalankan model OR-Tools sesuai struktur Eks.py.

    Catatan:
    - Objective solver tetap total distance (seperti kode asli).
    - Emission cost dan freshness cost dihitung pada tahap evaluasi
      setelah solusi rute ditemukan.
    - vehicle_capacity diterapkan sama untuk setiap kendaraan.
    """

    if vehicle_capacity <= 0:
        raise ValueError("Kapasitas kendaraan harus lebih besar dari 0.")
    if num_vehicles <= 0:
        raise ValueError("Jumlah kendaraan harus lebih besar dari 0.")
    if time_limit_seconds <= 0:
        raise ValueError("Time limit harus lebih besar dari 0.")
    if not (0 <= omega1 <= 1 and 0 <= omega2 <= 1):
        raise ValueError("Bobot omega1 dan omega2 harus berada pada rentang 0–1.")

    vehicle_capacities = [int(vehicle_capacity)] * int(num_vehicles)
    beta = omega2 * beta_original

    manager = pywrapcp.RoutingIndexManager(
        len(DISTANCE_MATRIX), num_vehicles, DEPOT
    )
    routing = pywrapcp.RoutingModel(manager)

    # Biaya perjalanan: jarak
    def distance_callback(from_index, to_index):
        from_node = manager.IndexToNode(from_index)
        to_node = manager.IndexToNode(to_index)
        return DISTANCE_MATRIX[from_node][to_node]

    distance_cb_idx = routing.RegisterTransitCallback(distance_callback)
    routing.SetArcCostEvaluatorOfAllVehicles(distance_cb_idx)

    # Waktu perjalanan
    def time_callback(from_index, to_index):
        from_node = manager.IndexToNode(from_index)
        to_node = manager.IndexToNode(to_index)
        return TIME_MATRIX[from_node][to_node]

    time_cb_idx = routing.RegisterTransitCallback(time_callback)

    routing.AddDimension(
        time_cb_idx,
        15,       # waiting time / slack
        120,      # maximum cumulative time (sesuai Eks.py)
        False,
        "Time",
    )
    time_dimension = routing.GetDimensionOrDie("Time")

    for location_idx, time_window in enumerate(TIME_WINDOWS):
        index = manager.NodeToIndex(location_idx)
        time_dimension.CumulVar(index).SetRange(
            time_window[0], time_window[1]
        )

    # Demand dan kapasitas kendaraan
    def demand_callback(from_index):
        node = manager.IndexToNode(from_index)
        return DEMANDS[node]

    demand_cb_idx = routing.RegisterUnaryTransitCallback(demand_callback)
    routing.AddDimensionWithVehicleCapacity(
        demand_cb_idx,
        0,
        vehicle_capacities,
        False,
        "Capacity",
    )

    # Soft upper bound freshness sesuai Eks.py
    for i in range(len(DISTANCE_MATRIX)):
        index = manager.NodeToIndex(i)
        tw_end = TIME_WINDOWS[i][1]
        time_dimension.SetCumulVarSoftUpperBound(
            index, tw_end, int(beta)
        )

    routing.SetFixedCostOfAllVehicles(0)

    # Objective solver tetap minimasi jarak
    routing.SetArcCostEvaluatorOfAllVehicles(distance_cb_idx)

    # Search parameters: Simulated Annealing
    search_parameters = pywrapcp.DefaultRoutingSearchParameters()
    search_parameters.first_solution_strategy = (
        routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
    )
    search_parameters.local_search_metaheuristic = (
        routing_enums_pb2.LocalSearchMetaheuristic.SIMULATED_ANNEALING
    )
    search_parameters.time_limit.FromSeconds(int(time_limit_seconds))

    solution = routing.SolveWithParameters(search_parameters)

    if not solution:
        return {
            "success": False,
            "message": (
                "OR-Tools tidak menemukan solusi. Periksa kapasitas, "
                "jumlah kendaraan, time window, dan time limit."
            ),
        }

    # ========================================================
    # OUTPUT DAN EVALUASI (mengikuti perhitungan Eks.py)
    # ========================================================
    total_distance = 0
    total_emission = 0.0
    total_emission_cost = 0.0
    total_freshness = 0.0
    route_rows = []
    arc_rows = []
    current_time_offset = 0
    routes = []

    for vehicle_id in range(num_vehicles):
        index = routing.Start(vehicle_id)
        route = []
        remaining_load = vehicle_capacities[vehicle_id]
        vehicle_distance = 0
        vehicle_emission = 0.0
        vehicle_freshness = 0.0
        last_time_val = 0

        while not routing.IsEnd(index):
            node = manager.IndexToNode(index)
            route.append(node)

            time_val = (
                solution.Value(time_dimension.CumulVar(index))
                + current_time_offset
            )

            next_index = solution.Value(routing.NextVar(index))
            next_node = manager.IndexToNode(next_index)
            dist = DISTANCE_MATRIX[node][next_node]

            total_distance += dist
            vehicle_distance += dist

            load_val = remaining_load
            emission = (
                emission_factor
                * dist
                * (load_val / vehicle_capacities[vehicle_id])
            )
            total_emission += emission
            vehicle_emission += emission

            emission_cost = emission * carbon_cost
            total_emission_cost += emission_cost

            if next_node != DEPOT:
                remaining_load -= DEMANDS[next_node]

            # Mengikuti rumus freshness pada Eks.py.
            # TW_end pada kode asli bernilai 130 untuk seluruh node.
            tw_end = TIME_WINDOWS[-1][1]
            freshness = (
                beta * time_val
                + beta * max(0, time_val - tw_end)
            )
            total_freshness += freshness
            vehicle_freshness += freshness

            arc_rows.append({
                "Kendaraan": vehicle_id + 1,
                "Dari": NODE_NAMES[node],
                "Ke": NODE_NAMES[next_node],
                "Jarak (km)": dist,
                "Waktu kumulatif (menit)": time_val,
                "Muatan sebelum perjalanan (porsi)": load_val,
                "Emisi (kg CO2)": emission,
                "Biaya emisi (Rp)": emission_cost,
                "Freshness (Rp)": freshness,
            })

            route_rows.append({
                "Kendaraan": vehicle_id + 1,
                "Node": node,
                "Lokasi": NODE_NAMES[node],
                "Waktu kumulatif (menit)": time_val,
                "Muatan sebelum perjalanan (porsi)": load_val,
                "Freshness (Rp)": freshness,
            })

            last_time_val = time_val
            index = next_index

        route.append(manager.IndexToNode(index))
        routes.append({
            "vehicle": vehicle_id + 1,
            "node_ids": route,
            "locations": [NODE_NAMES[n] for n in route],
            "distance_km": vehicle_distance,
            "emission_kg": vehicle_emission,
            "freshness_cost": vehicle_freshness,
        })

        # Mengikuti offset antar-kendaraan pada kode asli.
        current_time_offset = last_time_val

    objective_value = solution.ObjectiveValue()
    weighted_objective = (
        omega1 * total_emission_cost
        + omega2 * total_freshness
    )

    return {
        "success": True,
        "routes": routes,
        "route_rows": route_rows,
        "arc_rows": arc_rows,
        "summary": {
            "total_demand": sum(DEMANDS),
            "total_distance_km": total_distance,
            "total_emission_kg": total_emission,
            "total_emission_cost_rp": total_emission_cost,
            "total_freshness_cost": total_freshness,
            "weighted_objective": weighted_objective,
            "solver_objective_distance": objective_value,
            "num_vehicles": num_vehicles,
            "vehicle_capacity": vehicle_capacity,
            "omega1": omega1,
            "omega2": omega2,
            "beta": beta,
        },
        "message": "Optimasi selesai.",
    }
