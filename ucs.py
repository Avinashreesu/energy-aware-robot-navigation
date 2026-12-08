
import heapq
import time
from itertools import count

from robot import START, GOAL, get_valid_neighbors


def uniform_cost_search(start=None, goal=None):
    if start is None:
        start = START
    if goal is None:
        goal = GOAL

    start_time = time.perf_counter()
    order = count()

    # Priority queue: (energy_cost, order, state)
    frontier = [(0, next(order), start)]

    best_cost = {start: 0}
    parent = {start: None}
    expanded = set()

    nodes_expanded = 0
    nodes_generated = 1
    max_frontier = 1

    while frontier:
        cost, _, state = heapq.heappop(frontier)

        if cost != best_cost.get(state):
            continue

        if state in expanded:
            continue

        expanded.add(state)
        nodes_expanded += 1

        x, y, z, battery = state

        # Goal test
        if (x, y, z) == goal:
            path = []
            current = state

            while current is not None:
                path.append(current)
                current = parent[current]

            path.reverse()

            elapsed = (
                time.perf_counter() - start_time
            ) * 1000

            return {
                "path": path,
                "path_length": len(path) - 1,
                "energy_cost": cost,
                "remaining_battery": battery,
                "nodes_expanded": nodes_expanded,
                "nodes_generated": nodes_generated,
                "max_frontier": max_frontier,
                "time_ms": elapsed
            }

        # Explore valid 3D movements
        for direction, neighbor, move_cost in get_valid_neighbors(state):
            new_cost = cost + move_cost

            if new_cost < best_cost.get(neighbor, float("inf")):
                best_cost[neighbor] = new_cost
                parent[neighbor] = state

                heapq.heappush(
                    frontier,
                    (new_cost, next(order), neighbor)
                )

                nodes_generated += 1

        max_frontier = max(max_frontier, len(frontier))

    return None



if __name__ == "__main__":
    result = uniform_cost_search()

    if result:
        print("\n3D UCS found a path!")
        print("\nPath:")

        for state in result["path"]:
            print(state)

        print("\nPath Length:", result["path_length"])
        print("Total Energy Cost:", result["energy_cost"])
        print("Remaining Battery:", result["remaining_battery"])
        print("Nodes Expanded:", result["nodes_expanded"])
        print("Nodes Generated:", result["nodes_generated"])
        print("Maximum Frontier Size:", result["max_frontier"])
        print(
            "Execution Time (ms):",
            round(result["time_ms"], 4)
        )

    else:
        print("No feasible 3D path found.")
