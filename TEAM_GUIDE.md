# Internal Team Guide — Wavefront Planner (6 Members)

**Deadline:** Tuesday, December 8, 2026 at 11:59 PM (Google Classroom)  
**Deliverables:** Python files + PDF report + walkthrough video

This file is our internal contract. Read your section and the I/O contract before writing code so we don't break each other's work or hit merge conflicts.

---

## 1. Team Roles & File Ownership

| Member | Role | Owns | Depends On |
| :--- | :--- | :--- | :--- |
| **Member 1** | Core Data Structure & BFS | `planner.py` (Part 1: `WaveQueue`, `find_goal`, `propagate_wave`) | I/O Contract below |
| **Member 2** | Path Extraction & Wrapper | `planner.py` (Part 2: `extract_trajectory`, `planner`) | Member 1's `propagate_wave` signature |
| **Member 3** | I/O & Visualization | `visualize.py`, `main.py` | `planner()` return format |
| **Member 4** | Verification & Stress Tests | `tests.py` | `planner()` return format |
| **Member 5** | Big-O Analysis & PDF Report | Report (`.pdf`) | Benchmark numbers from Member 4 + plots from Member 3 |
| **Member 6** | Code Review & Video Lead | Final code cleanup + explanation video | Everyone's completed parts |

### Detailed Responsibilities

- **Member 1 (`planner.py` — Part 1):**
  - Implement `WaveQueue` from scratch (e.g., list + `head` index pointer, or circular buffer). Do **not** use `collections.deque` or `list.pop(0)`.
  - Implement `find_goal(grid)` to locate cell `2` (0-indexed).
  - Implement `propagate_wave(map_grid)` to return a **new** 2D Python `list[list[int]]` (do not mutate the caller's input grid).
  - Convert all values to plain Python `int` so `uint8` arrays from `maze.mat` never overflow past 255.

- **Member 2 (`planner.py` — Part 2):**
  - Implement `extract_trajectory(value_map, start_r, start_c)` using 0-indexed coordinates internally.
  - Follow the exact 8-neighbor tie-breaking priority order (see Section 2).
  - Implement `planner(map_grid, start_row, start_column)` converting 1-indexed inputs to 0-indexed, calling Member 1's `propagate_wave`, calling `extract_trajectory`, and returning 1-indexed `trajectory`.
  - Handle edge cases cleanly: start is an obstacle (`1`), start is unreachable (`0`), start == goal (`2`), or out-of-bounds start.

- **Member 3 (`visualize.py` & `main.py`):**
  - Implement `load_maze_mat(path)` using `scipy.io.loadmat` (key is `'map'`), returning a 2D list of Python `int`s.
  - Implement `plot_trajectory(map_grid, trajectory, title, save_path)` showing obstacles, free space, start (blue), goal (green), and trajectory (dark red)—matching the clarity of pages 4–5 of the project PDF.
  - Implement `plot_value_map(value_map, title, save_path)` as a heatmap for the report.
  - Wire `main.py` to run both the $14 \times 20$ sample map (`planner(map, 13, 2)`) and `data/maze.mat` (`planner(map, 45, 4)`), saving figures for Member 5.

- **Member 4 (`tests.py`):**
  - Verify `planner(SAMPLE_MAP, 13, 2)` produces the exact `value_map` and `trajectory` from pages 2–3 of the PDF.
  - Add edge-case tests: unreachable start, start == goal, tight corridors, diagonal vs. straight tie-breaking, and `uint8` input (to prove no overflow at distance > 255).
  - Build stress tests: generate random grids of increasing sizes ($20 \times 20$, $50 \times 50$, $100 \times 100$, $200 \times 200$, $300 \times 300$), measure runtime, and export timings for Member 5's Big-O empirical plot. (Keep stress-testing code documented so it can be included as a comment/appendix as allowed by the instructions.)

- **Member 5 (Complexity Analysis & PDF Report):**
  - Derive theoretical Time and Space Big-O:
    - Why our BFS queue approach is $O(R \cdot C)$ time and $O(R \cdot C)$ space ($V = R \cdot C$, $E \le 8V$).
    - Contrast with naive repeated grid scanning ($O(D \cdot R \cdot C)$, worst-case $O((RC)^2)$) and `list.pop(0)` ($O((RC)^2)$).
  - Assemble the PDF report covering: problem statement, algorithm design, data structures, code structure, plots for both maps, Big-O analysis + empirical runtime chart, and **Problems Found & How We Fixed Them** (`uint8` overflow, 1-based MATLAB indexing, unreachable cell filtering, PDF sample-map typo).

- **Member 6 (Code Quality & Video):**
  - Audit every `.py` file for: consistent naming (`snake_case` functions/vars, `PascalCase` classes), concise comments, zero forbidden built-ins/libraries inside `planner.py`.
  - Coordinate and edit the explanation video (~5–8 min): brief intro to wavefront idea, walkthrough of `planner.py`, live run on sample map + `maze.mat`, Big-O summary, and bugs solved.

---

## 2. Exact Input / Output Contract

Everyone must follow this contract without changing function names or return formats.

### Main Function Signature

```python
value_map, trajectory = planner(map_grid, start_row, start_column)
```

### Inputs
- `map_grid`: 2D sequence (Python `list[list[int]]` or 2D `numpy.ndarray`) of shape `(R, C)`:
  - `0` = free cell
  - `1` = obstacle / wall
  - `2` = goal cell (exactly one)
- `start_row`: `int`, **1-indexed** (`1 <= start_row <= R`)
- `start_column`: `int`, **1-indexed** (`1 <= start_column <= C`)

### Outputs
- `value_map`: `list[list[int]]` of shape `(R, C)`:
  - Obstacles remain `1`.
  - Goal remains `2`.
  - Reachable free cells hold `2 + shortest_8_connected_steps_to_goal`.
  - Unreachable free cells remain `0`.
- `trajectory`: `list[list[int]]` of `[row, col]` pairs, **1-indexed**:
  - First element is `[start_row, start_column]`.
  - Last element is `[goal_row, goal_col]`.
  - If the start is unreachable or invalid, return an empty list `[]`.

### Neighbor Order (8-Point Connectivity)

Check neighbors in this **exact** order (from page 3 of the PDF):

| Priority | Direction | `(dr, dc)` |
| :--- | :--- | :--- |
| 1 | Up | `(-1, 0)` |
| 2 | Right | `(0, 1)` |
| 3 | Down | `(1, 0)` |
| 4 | Left | `(0, -1)` |
| 5 | Up-Right | `(-1, 1)` |
| 6 | Down-Right | `(1, 1)` |
| 7 | Down-Left | `(1, -1)` |
| 8 | Up-Left | `(-1, -1)` |

Using strict `<` (`neighbor_val < best_val`) in this order guarantees cardinal moves win all ties over diagonal moves.

### Internal Split Inside `planner.py`

To let Member 1 and Member 2 work on `planner.py` simultaneously with minimal merge conflicts:
- **Member 1** edits ONLY the top half (`WaveQueue`, `find_goal`, `propagate_wave`).
- **Member 2** edits ONLY the bottom half (`extract_trajectory`, `planner`).
- Neither touches `DIRECTIONS` at the top of the file once locked.

---

## 3. Critical Pitfalls (Read Before Coding!)

1. **`uint8` Overflow in `maze.mat`:**
   - `data/maze.mat` stores `'map'` as a `242 x 242` `uint8` array (max value 255).
   - Wave values in `maze.mat` exceed 255. Always convert to Python `int` (`int(cell)`) when copying into `value_map`.
   - `maze.mat` goal is at 1-indexed `(5, 150)` (0-indexed `[4][149]`), and the required start `(45, 4)` is free space at `[44][3]`.

2. **1-Based vs. 0-Based Indexing:**
   - All coordinates in the assignment (`planner(map, 13, 2)`, `planner(map, 45, 4)`, and `trajectory`) are **1-indexed** (MATLAB convention).
   - Convert `-1` on entry to `planner()` and `+1` when appending to `trajectory`.

3. **Filtering Obstacles & Unreachable Cells During Gradient Descent:**
   - In `value_map`, walls are `1` and unreachable pockets are `0`—both are smaller than wave values (`>= 2`).
   - Only consider neighbors with `val >= 2` when picking the minimum neighbor.

4. **Strict "From Scratch" Rule:**
   - Inside `planner.py`, use **pure Python only** (no `numpy`, `scipy`, `collections.deque`, `heapq`, `networkx`, or `min()` with clever library helpers—write explicit loops and your own queue).
   - `scipy.io.loadmat` and `matplotlib` are only used in `visualize.py` / `main.py` for loading `.mat` and plotting.

5. **Minor Typo in the PDF's Page-1 Sample Matrix:**
   - On page 1 of `Project1_statement.pdf`, rows 12 and 13 of the printed text matrix have the bottom-right obstacle block shifted 1 column right compared to the grey figure (page 1) and the `value_map` grid (page 2).
   - `tests.py` uses the grid that matches the page 1 figure and page 2 `value_map`. Document this discrepancy in the report's "Problems Found" section!

---

## 4. Git Workflow (Zero Merge Pain)

1. `main` is always runnable. Never push broken code directly to `main`.
2. Each member works on their own branch:
   - `member1/bfs-wavefront`
   - `member2/path-extraction`
   - `member3/visualization`
   - `member4/tests-benchmarks`
3. Pull `main` before opening a PR. Member 6 reviews PRs for naming, comments, and from-scratch compliance before merging.

---

## 5. Timeline (Dec 4 – Dec 8, 2026)

- **Fri, Dec 4:** Everyone clones repo and agrees on `TEAM_GUIDE.md`. Members 1 & 2 finish `planner.py`; Member 3 builds `visualize.py` with dummy data; Member 4 finishes `tests.py`.
- **Sat, Dec 5:** Merge `planner.py`, `visualize.py`, and `tests.py`. Verify exact match on $14 \times 20$ sample and visually confirm `maze.mat` trajectory against page 5 of the PDF. Run stress tests & benchmarks.
- **Sun, Dec 6:** Member 5 drafts full PDF report (with plots + Big-O + bugs found). Member 6 audits code and records video segments.
- **Mon, Dec 7:** Full team reviews PDF report, video, and final `.py` files against every rubric item.
- **Tue, Dec 8 (before 11:59 PM):** Final check and submit on Google Classroom.
