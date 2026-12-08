
# Energy-Aware Robot Navigation - 3D Version

SIZE_X = 5
SIZE_Y = 5
SIZE_Z = 3

START = (0, 0, 0, 20)
GOAL = (4, 4, 2)

# Blocked cells in the 3D environment
OBSTACLES = {
    (1, 0, 0),
    (1, 1, 0),
    (2, 2, 0),
    (2, 1, 1),
    (3, 3, 1),
    (1, 3, 2)
}

# Movement: (dx, dy, dz, energy cost)
MOVEMENTS = {
    "LEFT":  (-1, 0, 0, 1),
    "RIGHT": (1, 0, 0, 1),
    "BACK":  (0, -1, 0, 1),
    "FRONT": (0, 1, 0, 1),
    "DOWN":  (0, 0, -1, 1),
    "UP":    (0, 0, 1, 3)
}


def get_valid_neighbors(state):
    x, y, z, battery = state

    neighbors = []

    for direction, (dx, dy, dz, cost) in MOVEMENTS.items():
        nx = x + dx
        ny = y + dy
        nz = z + dz

        # Check 3D boundaries
        if not (0 <= nx < SIZE_X):
            continue

        if not (0 <= ny < SIZE_Y):
            continue

        if not (0 <= nz < SIZE_Z):
            continue

        # Check obstacles
        if (nx, ny, nz) in OBSTACLES:
            continue

        # Check battery
        if battery < cost:
            continue

        next_state = (
            nx, ny, nz, battery - cost
        )

        neighbors.append(
            (direction, next_state, cost)
        )

    return neighbors


if __name__ == "__main__":
    print("3D Robot Navigation")
    print("Starting State:", START)
    print("Goal:", GOAL)

    print("\nValid Moves From Start:")

    for direction, state, cost in get_valid_neighbors(START):
        print(
            direction,
            "->",
            state,
            "| Energy Cost:",
            cost
        )