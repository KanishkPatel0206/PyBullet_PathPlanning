"""Measures the A* planner on seeded random warehouses. No PyBullet needed.

Usage:  python src/benchmark.py [--layouts 50] [--density 0.25]
"""
import argparse
import random
import statistics
import time

from planner import astar, heuristic

SIZE, CELL_M = 40, 0.5
START, GOAL = (2, 2), (37, 37)


def make_grid(seed, density):
    """Same shelf rule as environment.py: outer walls, plus a clear area around start and goal."""
    rng = random.Random(seed)
    grid = [[r in (0, SIZE - 1) or c in (0, SIZE - 1) for c in range(SIZE)] for r in range(SIZE)]
    for r in range(1, SIZE - 1):
        for c in range(1, SIZE - 1):
            if heuristic((r, c), START) > 2 and heuristic((r, c), GOAL) > 2:
                grid[r][c] = rng.random() < density
    return grid


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--layouts", type=int, default=50)
    ap.add_argument("--density", type=float, default=0.25)
    a = ap.parse_args()
    times, steps = [], []
    for seed in range(a.layouts):
        grid = make_grid(seed, a.density)
        t = time.perf_counter()
        path = astar(grid, START, GOAL)
        ms = (time.perf_counter() - t) * 1000
        if path:
            times.append(ms)
            steps.append(len(path) - 1)
    best = heuristic(START, GOAL)
    print(f"Layouts with a route : {len(steps)} / {a.layouts} ({100 * len(steps) / a.layouts:.1f}%)")
    print(f"Planning time        : median {statistics.median(times):.2f} ms, mean {statistics.mean(times):.2f} ms")
    print(f"Mean route           : {statistics.mean(steps) * CELL_M:.2f} m ({statistics.mean(steps):.1f} moves)")
    print(f"Mean detour          : {statistics.mean(steps) / best:.3f} x the straight grid distance")


if __name__ == "__main__":
    main()
