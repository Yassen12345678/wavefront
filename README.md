# Wavefront Path Planner

Python implementation of the 8-connected Wavefront path-planning algorithm built from scratch for **Introduction to Algorithms (Project 01)**, Cairo University — Faculty of Engineering.

## Overview

Given a closed 2D grid map (`0` = free space, `1` = obstacle, `2` = goal) and a starting position, the planner computes:
- `value_map`: wave-propagation distance grid starting from `2` at the goal using 8-point connectivity.
- `trajectory`: an optimal path of `(row, col)` coordinates from start to goal, prioritizing cardinal moves (`Up, Right, Down, Left`) over diagonals on ties.

The core algorithm is implemented from scratch (custom FIFO queue + BFS wave propagation + gradient descent) in $O(R \cdot C)$ time and space.

## Repository Structure

```text
wavefront-planner/
├── planner.py        # Core from-scratch Wavefront algorithm (Queue, BFS, path extraction)
├── visualize.py      # .mat loader and matplotlib visualizations (path + value heatmap)
├── tests.py          # Verification against the 14x20 sample map, edge cases, and stress tests
├── main.py           # Runs the planner on the sample map and data/maze.mat
├── data/
│   └── maze.mat      # 242x242 maze test environment
├── requirements.txt  # External libraries used strictly for .mat I/O and plotting
└── TEAM_GUIDE.md     # Internal team workflow, role split, and I/O contract
```

## Setup & Usage

```bash
pip install -r requirements.txt
python main.py
```

Run tests:

```bash
python tests.py
```

## Function Interface

```python
from planner import planner

value_map, trajectory = planner(map_grid, start_row, start_column)
```

- `start_row`, `start_column`: **1-indexed** start coordinates (matching the assignment specification).
- `value_map`: 2D matrix of integers matching the input map dimensions.
- `trajectory`: list of 1-indexed `[row, col]` steps from start to goal.
