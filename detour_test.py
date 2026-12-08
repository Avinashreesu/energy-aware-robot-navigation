
import heapq
from itertools import count

# A small 3D environment with two levels
SIZE_X, SIZE_Y, SIZE_Z = 5, 3, 2

START = (0, 1, 0, 20)
GOAL = (4, 1, 0)

# Expensive cells on the direct route
ROUGH_CELLS = {
    (1, 1, 0),
    (2, 1, 0),
    (3, 1, 0)
}

# Movement costs
MOVES = [
    (1, 0, 0),
    (-1, 0, 0),
    (0, 1, 0),
    (0, -1, 0),
    (0, 0, 1),
    (0, 0, -1)
]


def get_neighbors(state):
    x, y, z, battery = state

    for dx, dy, dz in MOVES:
        nx, ny, nz = x + dx, y + dy, z + dz

        if not (0 <= nx < SIZE_X):
            continue
        if not (0 <= ny < SIZE_Y):
            continue
        if not (0 <= nz < SIZE_Z):
            continue

        # Energy cost depends on destination
        if dz == 1:
            cost = 3
        elif dz == -1:
            cost = 1
        elif (nx, ny, nz) in ROUGH_CELLS:
            cost = 5
        else:
            cost = 1

        if battery >= cost:
            yield (nx, ny, nz, battery - cost), cost


def heuristic(state):
    x, y, z, _ = state
    gx, gy, gz = GOAL

    return (
        abs(x - gx)
        + abs(y - gy)
        + 3 * max(0, gz - z)
        + max(0, z - gz)
    )


def search(use_astar=False):
    order = count()

    frontier = [(heuristic(START) if use_astar else 0,
                 0, next(order), START)]

    best_cost = {START: 0}
    parent = {START: None}
    expanded = set()

    while frontier:
        _, cost, _, state = heapq.heappop(frontier)

        if cost != best_cost.get(state):
            continue

        if state in expanded:
            continue

        expanded.add(state)

        if state[:3] == GOAL:
            path = []
            current = state

            while current is not None:
                path.append(current)
                current = parent[current]

            path.reverse()

            return {
                "path": path,
                "cost": cost,
                "steps": len(path) - 1,
                "battery": state[3],
                "expanded": len(expanded)
            }

        for neighbor, move_cost in get_neighbors(state):
            new_cost = cost + move_cost

            if new_cost < best_cost.get(neighbor, float("inf")):
                best_cost[neighbor] = new_cost
                parent[neighbor] = state

                priority = (
                    new_cost + heuristic(neighbor)
                    if use_astar else new_cost
                )

                heapq.heappush(
                    frontier,
                    (priority, new_cost, next(order), neighbor)
                )

    return None


# Compare with the shortest direct route
direct_path = [
    (0, 1, 0),
    (1, 1, 0),
    (2, 1, 0),
    (3, 1, 0),
    (4, 1, 0)
]

direct_cost = 5 + 5 + 5 + 1

print("DIRECT ROUTE")
print("Steps:", len(direct_path) - 1)
print("Energy:", direct_cost)

print("\nENERGY-OPTIMAL ROUTES")

for name, use_astar in [("UCS", False), ("A*", True)]:
    result = search(use_astar)

    if result is None:
        print(name, ": No path")
        continue

    print(f"\n{name}")
    for state in result["path"]:
        print(state)

    print("Steps:", result["steps"])
    print("Energy:", result["cost"])
    print("Battery Left:", result["battery"])
    print("Nodes Expanded:", result["expanded"])

    assert result["cost"] == 6
    assert result["steps"] == 6

print("\nDETOUR EXPERIMENT PASSED!")
