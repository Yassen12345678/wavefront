from planner import planner
from visualize import load_maze_mat, plot_trajectory, plot_value_map
from tests import SAMPLE_MAP


def main():
    # 1. Small 14x20 sample environment
    val_small, traj_small = planner(SAMPLE_MAP, 13, 2)

    print(f"Sample map trajectory length: {len(traj_small)}")

    plot_trajectory(SAMPLE_MAP, traj_small, title="Sample Map Trajectory", save_path="sample_trajectory.png")

    plot_value_map(val_small, title="Sample Value Map", save_path="sample_value_map.png")

    # 2. Big 242x242 maze environment
    big_map = load_maze_mat("data/maze.mat")

    val_big, traj_big = planner(big_map, 45, 4)

    print(f"Big maze trajectory length: {len(traj_big)}")

    plot_trajectory(big_map, traj_big, title="Big Maze Trajectory", save_path="big_maze_trajectory.png")

    plot_value_map(val_big, title="Big Maze Value Map", save_path="big_maze_value_map.png")


if __name__ == "__main__":
    main()
