
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

from robot import (
    START, GOAL, OBSTACLES,
    SIZE_X, SIZE_Y, SIZE_Z
)
from astar import a_star_search


def animate_robot():
    result = a_star_search()

    if result is None:
        print("No feasible path found.")
        return

    path = result["path"]

    fig = plt.figure(figsize=(11, 8))
    ax = fig.add_subplot(111, projection="3d")

    # Draw obstacles
    for x, y, z in OBSTACLES:
        ax.bar3d(
            x - 0.4, y - 0.4, z - 0.4,
            0.8, 0.8, 0.8,
            color="red",
            alpha=0.4
        )

    # Draw start and goal
    ax.scatter(*START[:3], color="green",
               s=150, label="Start")

    ax.scatter(*GOAL, color="orange",
               s=200, marker="*", label="Goal")

    # Animated path and robot
    path_line, = ax.plot(
        [], [], [],
        color="blue",
        linewidth=3,
        label="Robot Path"
    )

    robot, = ax.plot(
        [], [], [],
        marker="o",
        color="purple",
        markersize=13,
        linestyle="None",
        label="Robot"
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

    ax.legend()

    def update(frame):
        visited = path[:frame + 1]

        xs = [s[0] for s in visited]
        ys = [s[1] for s in visited]
        zs = [s[2] for s in visited]

        path_line.set_data(xs, ys)
        path_line.set_3d_properties(zs)

        x, y, z, battery = path[frame]

        robot.set_data([x], [y])
        robot.set_3d_properties([z])

        ax.set_title(
            "Animated 3D Robot Navigation\n"
            f"Step: {frame}/{len(path)-1} | "
            f"Battery: {battery}/20"
        )

        return path_line, robot

    animation = FuncAnimation(
        fig,
        update,
        frames=len(path),
        interval=700,
        repeat=True,
        blit=False
    )

    plt.tight_layout()
    plt.show()

    return animation


if __name__ == "__main__":
    animate_robot()
