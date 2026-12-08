
import matplotlib.pyplot as plt

from robot import (
    OBSTACLES, SIZE_X, SIZE_Y, SIZE_Z
)
from ucs import uniform_cost_search
from astar import a_star_search


def read_position(name):
    while True:
        try:
            values = input(
                f"Enter {name} X Y Z (example: 0 0 0): "
            ).split()

            if len(values) != 3:
                print("Enter exactly 3 numbers.")
                continue

            x, y, z = map(int, values)

            if not (
                0 <= x < SIZE_X
                and 0 <= y < SIZE_Y
                and 0 <= z < SIZE_Z
            ):
                print("Position is outside the 3D grid.")
                continue

            if (x, y, z) in OBSTACLES:
                print("Position contains an obstacle.")
                continue

            return (x, y, z)

        except ValueError:
            print("Please enter valid whole numbers.")


def read_battery():
    while True:
        try:
            battery = int(input("Enter battery units: "))

            if battery < 0:
                print("Battery cannot be negative.")
                continue

            return battery

        except ValueError:
            print("Enter a valid whole number.")


def show_result(name, result):
    print(f"\n{name} RESULTS")
    print("-" * 40)

    if result is None:
        print("No feasible path found.")
        return

    print("Path:")
    for state in result["path"]:
        print(state)

    print("Path Length:", result["path_length"])
    print("Energy Cost:", result["energy_cost"])
    print("Battery Left:", result["remaining_battery"])
    print("Nodes Expanded:", result["nodes_expanded"])
    print("Nodes Generated:", result["nodes_generated"])
    print("Maximum Frontier:", result["max_frontier"])
    print("Execution Time (ms):",
          round(result["time_ms"], 4))


def visualize(start, goal, result):
    if result is None:
        print("No path available to visualize.")
        return

    fig = plt.figure(figsize=(11, 8))
    ax = fig.add_subplot(111, projection="3d")

    # Draw obstacles
    for x, y, z in OBSTACLES:
        ax.bar3d(
            x - 0.4, y - 0.4, z - 0.4,
            0.8, 0.8, 0.8,
            color="red",
            alpha=0.45
        )

    path = result["path"]

    xs = [s[0] for s in path]
    ys = [s[1] for s in path]
    zs = [s[2] for s in path]

    ax.plot(
        xs, ys, zs,
        color="blue",
        linewidth=3,
        marker="o",
        label="Optimal Path"
    )

    ax.scatter(
        *start[:3],
        color="green",
        s=170,
        label="Start"
    )

    ax.scatter(
        *goal,
        color="orange",
        marker="*",
        s=230,
        label="Goal"
    )

    ax.set_xlim(-0.5, SIZE_X - 0.5)
    ax.set_ylim(-0.5, SIZE_Y - 0.5)
    ax.set_zlim(-0.5, SIZE_Z - 0.5)

    ax.set_xticks(range(SIZE_X))
    ax.set_yticks(range(SIZE_Y))
    ax.set_zticks(range(SIZE_Z))

    ax.set_xlabel("X Coordinate")
    ax.set_ylabel("Y Coordinate")
    ax.set_zlabel("Z Level")

    ax.set_title(
        "Interactive 3D Robot Navigation\n"
        f"Energy: {result['energy_cost']} | "
        f"Battery Left: {result['remaining_battery']}"
    )

    ax.legend()
    plt.tight_layout()
    plt.show()


def main():
    while True:
        print("\n" + "=" * 50)
        print("INTERACTIVE 3D ROBOT NAVIGATION")
        print("=" * 50)

        print(
            f"Grid: {SIZE_X} x {SIZE_Y} x {SIZE_Z}"
        )
        print("Choose positions that are not obstacles.")

        start_pos = read_position("START")
        goal = read_position("GOAL")
        battery = read_battery()

        start = (*start_pos, battery)

        print("\nChoose Algorithm:")
        print("1. UCS")
        print("2. A*")
        print("3. Compare Both")

        choice = input("Enter choice (1/2/3): ").strip()

        if choice == "1":
            result = uniform_cost_search(start, goal)
            show_result("UCS", result)
            visualize(start, goal, result)

        elif choice == "2":
            result = a_star_search(start, goal)
            show_result("A*", result)
            visualize(start, goal, result)

        elif choice == "3":
            ucs = uniform_cost_search(start, goal)
            astar = a_star_search(start, goal)

            show_result("UCS", ucs)
            show_result("A*", astar)

            if ucs is not None and astar is not None:
                assert (
                    ucs["energy_cost"] == astar["energy_cost"]
                ), "UCS and A* returned different energy costs!"

                print("\nBoth algorithms found the same")
                print("minimum energy cost.")

            # Display A* route when available
            visualize(start, goal, astar)

        else:
            print("Invalid algorithm choice.")

        again = input(
            "\nTry another start and goal? (y/n): "
        ).strip().lower()

        if again != "y":
            print("Program finished.")
            break


if __name__ == "__main__":
    main()
