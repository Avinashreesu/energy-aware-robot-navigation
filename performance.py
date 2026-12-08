
import csv
import time
from statistics import mean

from robot import START, GOAL
from ucs import uniform_cost_search
from astar import a_star_search


RUNS = 100


def benchmark(name, algorithm):
    times = []
    result = None

    for _ in range(RUNS):
        start_time = time.perf_counter()
        result = algorithm(START, GOAL)
        elapsed = (time.perf_counter() - start_time) * 1000

        times.append(elapsed)

    if result is None:
        raise RuntimeError(f"{name} could not find a path")

    return {
        "Algorithm": name,
        "Runs": RUNS,
        "Average Time (ms)": round(mean(times), 6),
        "Energy Cost": result["energy_cost"],
        "Path Length": result["path_length"],
        "Nodes Expanded": result["nodes_expanded"],
        "Nodes Generated": result["nodes_generated"],
        "Max Frontier": result["max_frontier"]
    }


results = [
    benchmark("UCS", uniform_cost_search),
    benchmark("A*", a_star_search)
]

print("\n3D NAVIGATION PERFORMANCE COMPARISON")
print("=" * 55)

for result in results:
    print(f"\nAlgorithm: {result['Algorithm']}")
    print(f"Average Time: {result['Average Time (ms)']} ms")
    print(f"Energy Cost: {result['Energy Cost']}")
    print(f"Nodes Expanded: {result['Nodes Expanded']}")
    print(f"Nodes Generated: {result['Nodes Generated']}")


with open("performance_results.csv", "w", newline="") as file:
    writer = csv.DictWriter(file, fieldnames=results[0].keys())
    writer.writeheader()
    writer.writerows(results)

print("\nResults saved to performance_results.csv")
