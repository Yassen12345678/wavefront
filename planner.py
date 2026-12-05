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


# ============================================
# MEMBER 1 SECTION — Queue & Wave Propagation
# ============================================

class WaveQueue:
    # FIFO queue from scratch (list + head index)

    def __init__(self):
        self._data = []
        self._head = 0

    def push(self, item):
        self._data.append(item)
        

    def pop(self):
        item = self._data[self._head]
        self._head += 1

        # reclaim memory once dead prefix exceeds half the list
        # 1024 is just a threshold, to avoid resizing the queue for small lengths, if it is small just i leave it, and resize only large queues that takes from memory
        if self._head > 1024 and self._head  >= len(self._data) // 2:
            self._data = self._data[self._head:]
            self._head = 0

        return item
    

    def is_empty(self):
        return self._head >= len(self._data)


def find_goal(grid):
    i = 0
    j = 0
    while i < len(grid):
        while j < len(grid[i]):
            if grid[i][j] == 2:
                return (i, j)
            j += 1
        
        i += 1
        j = 0

    return None
    


def propagate_wave(map_grid):
    # to convert numpy uint8 into normal int; avoiding the overflow
    value_map = [[int(cell) for cell in row] for row in map_grid]

    goal = find_goal(value_map)
    if goal is None:
        print("No goal on the map")
        return None

    rows, cols = len(value_map), len(value_map[0])

    q = WaveQueue()
    q.push(goal)

    while not q.is_empty():
        current = q.pop()
        current_val = value_map[current[0]][current[1]]

        for direction in DIRECTIONS:
            neighbor = (current[0] + direction[0], current[1] + direction[1])

            if neighbor[0] < 0 or neighbor[0] >= rows or neighbor[1] < 0 or neighbor[1] >= cols:
                continue        # outside the map, so we skip it

            if value_map[neighbor[0]][neighbor[1]] == 0:
                value_map[neighbor[0]][neighbor[1]] = current_val + 1
                q.push(neighbor)
    
    return value_map


# ======================================================================
# MEMBER 2 SECTION — Path Extraction & Wrapper (edit below this line)
# ======================================================================

def extract_trajectory(value_map, start_r, start_c):
    rows = len(value_map)
    if rows == 0:
        return []

    cols = len(value_map[0])
    if start_r < 0 or start_r >= rows or start_c < 0 or start_c >= cols:
        return []
    if value_map[start_r][start_c] < 2:
        return []

    trajectory = [[start_r, start_c]]
    current_r, current_c = start_r, start_c

    while value_map[current_r][current_c] != 2:
        current_value = value_map[current_r][current_c]
        best_value = current_value
        next_cell = None

        for dr, dc in DIRECTIONS:
            neighbor_r = current_r + dr
            neighbor_c = current_c + dc

            if neighbor_r < 0 or neighbor_r >= rows:
                continue
            if neighbor_c < 0 or neighbor_c >= cols:
                continue

            neighbor_value = value_map[neighbor_r][neighbor_c]
            if 2 <= neighbor_value < best_value:
                best_value = neighbor_value
                next_cell = (neighbor_r, neighbor_c)

        if next_cell is None:
            return []

        current_r, current_c = next_cell
        trajectory.append([current_r, current_c])

    return trajectory


def planner(map_grid, start_row, start_column):
    value_map = propagate_wave(map_grid)
    if value_map is None:
        raise ValueError("map_grid must contain a goal cell (2)")

    start_r = start_row - 1
    start_c = start_column - 1
    zero_indexed_trajectory = extract_trajectory(value_map, start_r, start_c)
    trajectory = [[row + 1, col + 1] for row, col in zero_indexed_trajectory]

    return value_map, trajectory
