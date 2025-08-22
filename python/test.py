import matplotlib.pyplot as plt
import matplotlib.image as mpimg
import numpy as np


class node:
    def __init__(self, F_cost:int):
        self.F_cost = F_cost


def insert_sort_F_cost(ele: node, Set: list) -> list:
    # insert a node into a sorted list
    if Set == []:
        Set.append(ele)
        return Set
    length_of_set = len(Set)
    mark_low, mark_high = 0, length_of_set - 1
    while True:
        if mark_low == mark_high:
            if ele.F_cost < Set[mark_low].F_cost:
                Set.insert(mark_low, ele)
            else:
                Set.insert(mark_low + 1, ele)
            return Set
        middle_idx = int((mark_high + mark_low) / 2)
        if (ele.F_cost >= Set[middle_idx].F_cost) and (ele.F_cost <= Set[middle_idx + 1].F_cost):
            Set.insert(middle_idx + 1, ele)
            return Set
        elif ele.F_cost < Set[middle_idx].F_cost:
            mark_high = middle_idx
        else:
            mark_low = middle_idx + 1

if __name__ == '__main__':
    random_array = np.random.randint(1, 100, size=20)
    open_set = []
    for i in range(20):
        n = node(random_array[i])
        open_set = insert_sort_F_cost(n, open_set)

    for ele in open_set:
        print(ele.F_cost)
