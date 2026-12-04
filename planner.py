# Wavefront Planner (pure Python only - no numpy/scipy/deque here)

# Exact tie-breaking order from the PDF: U, R, D, L, UR, DR, DL, UL
DIRECTIONS = [
    (-1, 0),
    (0, 1),
    (1, 0),
    (0, -1),
    (-1, 1),
    (1, 1),
    (1, -1),
    (-1, -1),
]


# ======================================================================
# MEMBER 1 SECTION — Queue & Wave Propagation (edit below this line)
# ======================================================================

class WaveQueue:
    # FIFO queue from scratch (use a list + head index, NOT list.pop(0))

    def __init__(self):
        self._data = []
        self._head = 0

    def push(self, item):
        # TODO (Member 1): append item
        raise NotImplementedError

    def pop(self):
        # TODO (Member 1): return front item and advance self._head
        raise NotImplementedError

    def is_empty(self):
        # TODO (Member 1): return True when no items remain
        raise NotImplementedError


def find_goal(grid):
    # TODO (Member 1): return 0-indexed (row, col) of cell == 2, or None
    raise NotImplementedError


def propagate_wave(map_grid):
    # TODO (Member 1):
    # 1. Copy map_grid into a new 2D list of Python ints (fixes uint8 overflow)
    # 2. Find goal (2) and push it to WaveQueue
    # 3. BFS over DIRECTIONS: unvisited free neighbors (0) get current_val + 1
    # 4. Return value_map
    raise NotImplementedError


# ======================================================================
# MEMBER 2 SECTION — Path Extraction & Wrapper (edit below this line)
# ======================================================================

def extract_trajectory(value_map, start_r, start_c):
    # TODO (Member 2):
    # 1. Return [] if start is out of bounds or value_map[start_r][start_c] < 2
    # 2. Loop until current cell == 2: check DIRECTIONS in order, pick strict min >= 2
    # 3. Return list of 0-indexed [r, c] steps from start to goal
    raise NotImplementedError


def planner(map_grid, start_row, start_column):
    # TODO (Member 2):
    # 1. value_map = propagate_wave(map_grid)
    # 2. Convert 1-indexed (start_row, start_column) -> 0-indexed
    # 3. Call extract_trajectory(...) and convert path back to 1-indexed [r, c]
    # 4. Return value_map, trajectory
    raise NotImplementedError
