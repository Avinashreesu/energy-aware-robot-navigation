
import matplotlib.pyplot as plt

from robot import (
    START, GOAL, OBSTACLES,
    SIZE_X, SIZE_Y, SIZE_Z
)
from astar import a_star_search


def visualize_3d():
    result = a_star_search()

    if result is None:
        print("No feasible path found.")
        return

    path = result["path"]

    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection="3d")

    # Draw obstacles as red cubes
    for x, y, z in OBSTACLES:
        ax.bar3d(
            x - 0.4, y - 0.4, z - 0.4,
            0.8, 0.8, 0.8,
            color="red", alpha=0.55
        )

    # Draw the optimal path
    xs = [state[0] for state in path]
    ys = [state[1] for state in path]
    zs = [state[2] for state in path]

    ax.plot(
        xs, ys, zs,
        color="blue",
        linewidth=3,
        marker="o",
        label="A* Optimal Path"
    )

    # Start and goal markers
    ax.scatter(
        *START[:3],
        color="green",
        s=180,
        label="Start"
    )

    ax.scatter(
        *GOAL,
        color="orange",
        s=180,
        marker="*",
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
        "Energy-Aware 3D Robot Navigation\n"
        f"Energy: {result['energy_cost']} | "
        f"Battery Left: {result['remaining_battery']}"
    )

    ax.legend()
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    visualize_3d()
