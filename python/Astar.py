import numpy as np
from typing import Optional


class node:
    def __init__(self, coordinate:np.ndarray, G_cost:int, H_cost:int, parent:Optional['node']=None):
        self.coordinate = coordinate   # [row, column] in map matrix
        self.parent = parent
        self.G_cost = G_cost
        self.H_cost = H_cost
        self.F_cost = G_cost + H_cost


class A_star_env:
    def __init__(self, Map:np.ndarray, start_coor:np.ndarray, goal_coor:np.ndarray):
        self.start = node(start_coor, 0, self.Mdistance(start_coor, goal_coor))
        self.goal = None
        self.goal_coor = goal_coor
        self.Map = Map
        self.Map_height, self.Map_width = self.Map.shape
        self.open_set = [self.start]
        self.length_of_open_set = 1  # The length of the set will be updated when node is added.
        self.close_set = []
        self.length_of_open_set = 0
        # Coordinate-biases of 8 nodes nearby chosen node
        self.bias_list = [np.array([-1, -1]), np.array([-1, 0]),
                          np.array([-1, 1]), np.array([0, -1]), np.array([0, 1]),
                          np.array([1, -1]), np.array([1, 0]), np.array([1, 1])]
        self.path = [goal_coor]

    def A_star(self)->tuple[list, list, list]:
        while True:
            # print(self.open_set)
            current_parent_node = self.open_set[0]  # The node with minimum F_cost
            # print(current_parent_node.coordinate)
            if all(current_parent_node.coordinate == self.goal_coor):
                self.goal = current_parent_node
                break
            self.open_set.pop(0)
            self.close_set.append(current_parent_node)
            for bias in self.bias_list:
                # Traverse nearby nodes of current_parent_node and add them into the open set
                neighbor_coor = current_parent_node.coordinate + bias
                if any(neighbor_coor < 0) or \
                        neighbor_coor[0] >= self.Map_height or \
                        neighbor_coor[1] >= self.Map_width:
                    # neighbor is outside the map
                    continue
                elif self.Map[neighbor_coor[0]][neighbor_coor[1]]:   # neighbor is inside an obstacle
                    continue
                elif self.find_node(neighbor_coor, self.close_set) >= 0:  # neighbor is inside close set
                    continue
                else:
                    if bias[0] != 0 and bias[1] != 0:
                        delta_G_cost = 14
                    else:
                        delta_G_cost = 10
                    G_cost_neighbor = current_parent_node.G_cost + delta_G_cost
                    H_cost_neighbor = self.Mdistance(neighbor_coor, self.goal_coor)
                    idx = self.find_node(neighbor_coor, self.open_set)
                    if idx >= 0:
                        # neighbor is inside open set
                        if G_cost_neighbor < self.open_set[idx].G_cost:
                            neighbor = node(neighbor_coor, G_cost_neighbor, H_cost_neighbor, current_parent_node)
                            self.open_set.pop(idx)
                            self.insert_sort_F_cost(neighbor, self.open_set)
                    else:
                        neighbor = node(neighbor_coor, G_cost_neighbor, H_cost_neighbor, current_parent_node)
                        self.insert_sort_F_cost(neighbor, self.open_set)

        back_node = self.goal
        while True:
            parent_idx = self.find_node(back_node.parent.coordinate, self.close_set)
            parent_node = self.close_set[parent_idx]
            self.path.insert(0, parent_node.coordinate)
            if parent_node == self.start:
                return self.path, self.open_set, self.close_set
            back_node = parent_node


    def insert_sort_F_cost(self, ele:node, Set:list)->list:
        # insert a node into a sorted list
        if Set == []:
            Set.append(ele)
            return Set
        length_of_set = len(Set)
        mark_low, mark_high = 0, length_of_set-1
        while True:
            if mark_low == mark_high:
                if ele.F_cost < Set[mark_low].F_cost:
                    Set.insert(mark_low, ele)
                else:
                    Set.insert(mark_low+1, ele)
                return Set
            middle_idx = int((mark_high+mark_low)/2)
            if (ele.F_cost >= Set[middle_idx].F_cost) and (ele.F_cost <= Set[middle_idx+1].F_cost):
                Set.insert(middle_idx+1, ele)
                return Set
            elif ele.F_cost < Set[middle_idx].F_cost:
                mark_high = middle_idx
            else:
                mark_low = middle_idx+1

    def find_node(self, Node_coor:np.ndarray, Node_set:list)->int:
        # if the coordinate of someone in Node_set is the same as Node's, Node exists in Node_set
        for idx in range(len(Node_set)):
            if all(Node_set[idx].coordinate == Node_coor):
                return idx

        return -1

    def Mdistance(self, coor1:np.ndarray, coor2:np.ndarray)->int:
        # calculate Manhattan distance
        coor1_2 = coor1 - coor2
        Mdis = abs(coor1_2[0]) + abs(coor1_2[1])

        return int(Mdis*10)

