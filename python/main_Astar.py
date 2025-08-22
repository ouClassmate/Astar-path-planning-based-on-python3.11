import numpy as np
from toolbox import matplotlib_color_to_binary, draw_path
from Astar import node, A_star_env


def main():
    Map, _ = matplotlib_color_to_binary('./map/map.jpg')
    start = np.array([5, 5])
    goal = np.array([45, 45])
    env = A_star_env(Map, start, goal)
    path, open_set, close_set = env.A_star()
    total_coordinate = []   # All nodes in open_set or close_set
    for ele in open_set:
        total_coordinate.append(ele.coordinate)
    for ele in close_set:
        total_coordinate.append(ele.coordinate)
    binary_matrix = 1-Map
    draw_path(start, goal, binary_matrix, path, total_coordinate)

# 按间距中的绿色按钮以运行脚本。
if __name__ == '__main__':
    main()
