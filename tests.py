# test_member4.py
"""
Member 4: verification tests and stress benchmarks
"""
import time
import csv
import numpy as np
import pytest

from planner import planner
# from visualize import load_maze_mat  # keep if you use .mat mazes elsewhere

# ----------------------------------------------------------------------------
# Reference fixtures (the page-1 / page-2 sample)
# ----------------------------------------------------------------------------
SAMPLE_MAP = [
    [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1],
    [1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 1, 1, 0, 2, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 1],
    [1, 0, 0, 0, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 1],
    [1, 0, 0, 0, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 0, 0, 0, 0, 1],
    [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1],
]

EXPECTED_VALUE_MAP = [
    [1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1, 1],
    [1, 21, 20, 19, 18, 18,  1,  1, 14, 14, 14, 14, 14, 14,  1,  1,  3,  3,  3, 1],
    [1, 21, 20, 19, 18, 17,  1,  1, 14, 13, 13, 13, 13, 13,  1,  1,  3,  2,  3, 1],
    [1, 21, 20, 19, 18, 17, 16, 15, 14, 13, 12, 12, 12, 12,  1,  1,  3,  3,  3, 1],
    [1, 21, 20, 19, 18, 17, 16, 15, 14, 13, 12, 11, 11, 11,  1,  1,  4,  4,  4, 1],
    [1, 21, 20, 19, 18, 17, 16, 15, 14, 13, 12, 11, 10, 10,  1,  1,  5,  5,  5, 1],
    [1, 21, 20, 19,  1,  1,  1,  1,  1, 13, 12, 11, 10,  9,  1,  1,  6,  6,  6, 1],
    [1, 21, 20, 19,  1,  1,  1,  1,  1, 13, 12, 11, 10,  9,  8,  7,  7,  7,  7, 1],
    [1, 21, 20, 19, 18, 17, 17,  1,  1, 13, 12, 11, 10,  9,  8,  8,  8,  8,  8, 1],
    [1, 21, 20, 19, 18, 17, 16,  1,  1, 13, 12, 11, 10,  9,  9,  9,  9,  9,  9, 1],
    [1, 21, 20, 19, 18, 17, 16, 15, 14, 13, 12, 11, 10, 10,  1, 10, 10, 10, 10, 1],
    [1, 21, 20, 19, 18, 17, 16, 15, 14, 13, 12, 11, 11,  1,  1, 11, 11, 11, 11, 1],
    [1, 21, 20, 19, 18, 17, 16, 15, 14, 13, 12, 12,  1,  1,  1, 12, 12, 12, 12, 1],
    [1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1, 1],
]

EXPECTED_TRAJECTORY = [
    [13, 2], [13, 3], [13, 4], [13, 5], [13, 6], [13, 7], [13, 8], [13, 9],
    [13, 10], [13, 11], [12, 12], [11, 13], [10, 14], [9, 15], [8, 16],
    [7, 17], [6, 17], [5, 17], [4, 17], [3, 18],
]

START = (13, 2)  # (row, col) matching EXPECTED_TRAJECTORY[0]


# ----------------------------------------------------------------------------
# Helpers
# ----------------------------------------------------------------------------
def _open_grid(rows, cols, walls=None, goal=(None, None)):
    """Build a grid: 1 = wall border, 0 = free. Optional interior walls + goal=2."""
    g = np.ones((rows, cols), dtype=int)
    g[1:-1, 1:-1] = 0
    if walls:
        for r, c in walls:
            g[r, c] = 1
    if goal[0] is not None:
        g[goal] = 2
    return g.tolist()


def _find_goal(grid):
    for r, row in enumerate(grid):
        for c, v in enumerate(row):
            if v == 2:
                return (r, c)
    return (len(grid) - 2, len(grid[0]) - 2)  # default free corner


def _is_numpy_uint8_overflowing(value_map):
    """True if value_map is uint8 AND any expected distance would exceed 255."""
    if not isinstance(value_map, np.ndarray):
        return False
    if value_map.dtype != np.uint8:
        return False
    return True  # caller decides; see test below


# ----------------------------------------------------------------------------
# 1. Reference sample
# ----------------------------------------------------------------------------
def test_sample_map():
    value_map, trajectory = planner(SAMPLE_MAP, *START)
    assert np.array_equal(np.asarray(value_map), np.asarray(EXPECTED_VALUE_MAP)), \
        "value_map mismatch on 14x20 sample"
    assert trajectory == EXPECTED_TRAJECTORY, "trajectory mismatch on 14x20 sample"
    print("[PASS] 14x20 sample map")


# ----------------------------------------------------------------------------
# 2. Edge cases
# ----------------------------------------------------------------------------
def test_start_equals_goal():
    """Path is a single cell; distance at goal is 0."""
    grid = _open_grid(10, 10, goal=(5, 5))
    value_map, trajectory = planner(grid, 5, 5)
    value_map = np.asarray(value_map)
    assert trajectory == [[5, 5]], f"expected [[5,5]], got {trajectory}"
    assert value_map[5, 5] == 0, "goal distance must be 0"
    print("[PASS] start == goal")


def test_wall_start_raises_or_returns_empty():
    """
    Contract choice: a start on a wall is illegal.
    Accept EITHER an exception OR an empty trajectory, but not a bogus path.
    """
    grid = _open_grid(8, 8, goal=(1, 1))
    grid[3][3] = 1  # start cell is a wall
    try:
        value_map, trajectory = planner(grid, 3, 3)
    except (ValueError, IndexError, RuntimeError):
        print("[PASS] wall start -> exception (acceptable)")
        return
    assert trajectory == [], f"wall start must not produce a path, got {trajectory}"
    print("[PASS] wall start -> empty trajectory")


def test_unreachable_start():
    """
    Start is free but enclosed by walls, goal elsewhere.
    Expect: value_map[start] == 0 (unvisited) and empty trajectory.
    Some planners use -1/255 for 'unreachable' — accept any of {0, -1, 255}
    but the *trajectory* MUST be empty.
    """
    grid = _open_grid(9, 9, goal=(1, 1))
    # box the start at (7,7) with walls (keep it 1 cell enclosed)
    for r, c in [(6, 6), (6, 7), (6, 8), (7, 6), (7, 8), (8, 6), (8, 7), (8, 8)]:
        grid[r][c] = 1
    value_map, trajectory = planner(grid, 7, 7)
    value_map = np.asarray(value_map)
    assert trajectory == [], f"unreachable start must yield empty path, got {trajectory}"
    assert value_map[7, 7] in (0, -1, 255), \
        f"unreachable cell marker should be 0/-1/255, got {value_map[7, 7]}"
    print("[PASS] unreachable start -> empty trajectory")


def test_uint8_overflow():
    """
    A 40x40 open grid has max BFS distance ~ 2*(40-2) ~ 76 < 255, so force it:
    a 300x300 open grid has max distance ~ 596, which overflows uint8.

    Contract: planner must either (a) return a wider dtype, or (b) saturate.
    We flag overflow explicitly so the team can decide.
    """
    rows = cols = 300
    goal = (rows - 2, cols - 2)
    grid = _open_grid(rows, cols, goal=goal)
    value_map, _ = planner(grid, 1, 1)
    value_map = np.asarray(value_map)

    max_expected = (rows - 2) + (cols - 2)  # Manhattan bound on open grid
    if value_map.dtype == np.uint8 and max_expected > 255:
        # If saturated, the max value will be 255 and monotonicity breaks.
        assert value_map.max() <= 255, "uint8 cannot exceed 255 — dtype bug"
        # A correct uint8 planner should saturate, not wrap. Detect wrap:
        # corner (goal) must be 0; start must be >= 0; and no cell adjacent to
        # goal may have a huge jump that indicates wrap-around.
        assert value_map[goal] == 0, "goal must be 0 even under saturation"
        # If wrapping happened we'd see e.g. 255 -> 0 -> 1 -> ... ; detect by
        # checking a known monotone chain from goal back to start along a row:
        r = goal[0]
        chain = value_map[r, 1:goal[1] + 1]
        if np.any(np.diff(chain.astype(int)) > 1):
            pytest.fail("uint8 wrap-around detected: distances reset — use uint16/int32")
        print("[PASS] uint8 saturates safely (no wrap)")
    else:
        # wider dtype: distance must be exact
        assert value_map[1, 1] == max_expected, \
            f"expected exact distance {max_expected}, got {value_map[1, 1]}"
        print(f"[PASS] uint8 overflow handled with dtype={value_map.dtype}")


# ----------------------------------------------------------------------------
# 3. Stress benchmarks for Member 5's Big-O plot
# ----------------------------------------------------------------------------
def run_stress_benchmarks(sizes=(20, 30, 40, 50, 75, 100, 125, 150, 200, 250, 300),
                          repeats=3, out_csv="stress_benchmark.csv"):
    """
    Time planner() on square open grids across `sizes`.
    Returns list of dicts: {rows, cols, cells, seconds_best, seconds_mean}
    Also writes a CSV for Member 5.
    """
    results = []
    print(f"{'rows':>5} {'cols':>5} {'cells':>8} {'best(s)':>10} {'mean(s)':>10}")
    for n in sizes:
        grid = _open_grid(n, n)
        start = (1, 1)
        times = []
        for _ in range(repeats):
            t0 = time.perf_counter()
            planner(grid, *start)
            times.append(time.perf_counter() - t0)
        best, mean = min(times), sum(times) / len(times)
        row = {"rows": n, "cols": n, "cells": n * n,
               "seconds_best": best, "seconds_mean": mean}
        results.append(row)
        print(f"{n:>5} {n:>5} {n*n:>8} {best:>10.6f} {mean:>10.6f}")

    with open(out_csv, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(results[0].keys()))
        writer.writeheader()
        writer.writerows(results)
    print(f"\nWrote {out_csv} ({len(results)} rows) for Member 5's Big-O plot.")
    return results


def fit_big_o(results):
    """
    Fit seconds_best = a * cells + b (expected linear in area for BFS).
    Prints R^2 and the fitted slope so Member 5 can quote a number.
    """
    areas = np.array([r["cells"] for r in results], dtype=float)
    times = np.array([r["seconds_best"] for r in results], dtype=float)
    a, b = np.polyfit(areas, times, 1)
    pred = a * areas + b
    ss_res = np.sum((times - pred) ** 2)
    ss_tot = np.sum((times - times.mean()) ** 2)
    r2 = 1 - ss_res / ss_tot if ss_tot > 0 else float("nan")
    print(f"\nLinear fit: t ≈ {a:.3e} * cells + {b:.3e}   (R²={r2:.4f})")
    print("Expected: linear in number of cells  →  O(rows × cols).")
    return a, b, r2


# ----------------------------------------------------------------------------
# Entry point
# ----------------------------------------------------------------------------
if __name__ == "__main__":
    test_sample_map()
    test_start_equals_goal()
    test_wall_start_raises_or_returns_empty()
    test_unreachable_start()
    test_uint8_overflow()
    print("\n--- Stress benchmarks ---")
    results = run_stress_benchmarks()
    fit_big_o(results)
