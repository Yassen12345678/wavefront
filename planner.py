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
