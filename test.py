
from robot import START, GOAL, MOVEMENTS
from ucs import uniform_cost_search
from astar import a_star_search


def run_test(name, start, goal, expected_cost):
    print("\n" + "=" * 50)
    print(name)

    ucs = uniform_cost_search(start, goal)
    astar = a_star_search(start, goal)

    for algorithm, result in [("UCS", ucs), ("A*", astar)]:
        if result is None:
            print(f"{algorithm}: No path")
        else:
            print(
                f"{algorithm}: Cost={result['energy_cost']}, "
                f"Battery={result['remaining_battery']}, "
                f"Expanded={result['nodes_expanded']}"
            )

        if expected_cost is None:
            assert result is None, f"{algorithm} unexpectedly found a path"
        else:
            assert result is not None, f"{algorithm} failed to find a path"
            assert result["energy_cost"] == expected_cost, (
                f"{algorithm} returned unexpected cost"
            )

    print("TEST PASSED")


# Test 1: Original 3D environment
run_test("Test 1: Normal Navigation", START, GOAL, 14)

# Test 2: Insufficient battery
run_test(
    "Test 2: Insufficient Battery",
    (0, 0, 0, 13),
    GOAL,
    None
)

# Test 3: Exact battery
run_test(
    "Test 3: Exact Battery",
    (0, 0, 0, 14),
    GOAL,
    14
)

# Test 4: Goal is blocked by obstacles
# In this test the goal cell itself is an obstacle.
# The search must not enter a blocked cell.
run_test(
    "Test 4: Blocked Goal",
    START,
    (1, 0, 0),
    None
)

# Test 5: More expensive upward movement
old_up = MOVEMENTS["UP"]
try:
    MOVEMENTS["UP"] = (0, 0, 1, 5)

    # Minimum cost: 8 horizontal + 2 upward moves
    # = 8 + (2 * 5) = 18
    run_test(
        "Test 5: Expensive Upward Movement",
        START,
        GOAL,
        18
    )
finally:
    MOVEMENTS["UP"] = old_up

print("\nALL 3D TESTS PASSED!")
