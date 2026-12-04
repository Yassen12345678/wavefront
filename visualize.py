# Member 3: .mat loader and matplotlib plotting utilities

import scipy.io as sio
import matplotlib.pyplot as plt


def load_maze_mat(filepath):
    # Load 'map' key from .mat file and return as 2D list of Python ints
    mat = sio.loadmat(filepath)
    raw = mat["map"]
    return [[int(cell) for cell in row] for row in raw]


def plot_trajectory(map_grid, trajectory, title="Trajectory Map", save_path=None):
    # TODO (Member 3): plot walls, free space, start, goal, and trajectory (1-indexed)
    # Save figure if save_path is provided, otherwise plt.show()
    raise NotImplementedError


def plot_value_map(value_map, title="Wavefront Value Map", save_path=None):
    # TODO (Member 3): plot value_map as a heatmap (mask walls/0s) for the report
    raise NotImplementedError
