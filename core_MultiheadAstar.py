'''
purpose:
'''
import numpy as np


def Multihead_A_Star(SAMPLE_POINT, MAP, mask_search, mask_findNeighbour):
    loop_flag = True  # 用于主循环标志位
    current_grid = [0 for _ in range(10)]  # 保存每轮循环的当前节点
    neighbors = [[] for _ in range(10)]  # 保存邻居节点

    # 构建待访问的节点、已访问的节点
    open_list = [[] for _ in range(10)]
    close_list = [[] for _ in range(10)]

    # 其他
    destination = [[-1, -1, -1, -1] for _ in range(10)]
    loopTimes = 0


    # 起点加入open_list
    for i in range(10):
        open_list[i].append(SAMPLE_POINT[i])

    """主循环, 每一轮检查一个当前方格节点"""
    while loop_flag:        # 后续改进 --> 如果有走不通的，自动删除
        loopTimes += 1
        if loopTimes%500==0:
            print('Loop Times:', loopTimes)

        for i in range(10):  # 如果一点已连接全部其他，则这一点不再搜索。
            if any(mask_findNeighbour[i]) == False:
                mask_search[i] = False

        # Core Progress
        for i in range(10):
            if mask_search[i] == True:
                # 在open_list 中查找 "F值" 最小的节点作为当前节点
                current_grid[i] = find_min_grid(open_list[i], i, mask_findNeighbour)
                # 当前节点从openList中移除
                open_list[i].remove(current_grid[i])
                # 当前节点进入 closeList
                close_list[i].append(current_grid[i])
                # 找到所有邻近节点
                neighbors[i] = find_neighbors(current_grid[i], open_list[i], close_list[i], MAP)  # return list

        for num, neighbor in enumerate(neighbors):
            if mask_search[num] == True:
                for grid in neighbor:
                    # Judge the distance of island to choose 'c'.
                    # c = distance_of_island(grid, MAZE)
                    # Maybe you need to calculate another risk factor.

                    # 标记父亲、G、H、F，并放入openList
                    grid.init_grid(current_grid[num], 0, SAMPLE_POINT)  # 改进 --> 这里得大改了，应该每个点对应另外9个的代价值。
                    # 让每个grid包含9个代价函数。在这9*8邻域=72个点里面找最小值。
                    open_list[num].append(grid)

        # 如果终点在openList中,直接返回终点节点
        for i in range(10):
            for j, point in enumerate(SAMPLE_POINT):
                if i != j:
                    for grid_i in open_list[i]:
                        if (grid_i.x == point.x) and (grid_i.y == point.y):
                            destination[i] = [i, j, grid_i]
                            mask_search[i] = False
                            # 下一轮时，可能会用到
                            mask_findNeighbour[i][j] = False
                            mask_findNeighbour[j][i] = False

        if any(mask_search) == False:
            return destination, mask_findNeighbour

        # Judge Loop Condition - All open_list is cleared.
        sumLenTemp = 0
        for i in range(10):
            sumLenTemp += len(open_list[i])
            if sumLenTemp <= 0:
                loop_flag = False

    """All openList is exhausted,仍然找不到终点,说明有终点不可到达,返回当前 """
    return destination, mask_findNeighbour


# 寻找代价最小的临近点 - 面向其他9个点的最小值。
def find_min_grid(open_list, num, mask_findNeighbour):
    temp_grid = open_list[0]
    temp_min = temp_grid.f[0]
    for grid in open_list:
        for i in range(10):
            if mask_findNeighbour[num][i] == True:
                if grid.f[i] < temp_min:
                    temp_grid = grid
                    temp_min = grid.f[i]
    return temp_grid


# 以当前为中心寻找临近点，8个 -> ★optimize2. only stay 5-direction.
def find_neighbors(grid_i, open_list_i, close_list_i, MAP):
    grid_list = []
    if is_valid_grid(grid_i.x, grid_i.y - 1, open_list_i, close_list_i, MAP):
        grid_list.append(Grid(grid_i.x, grid_i.y - 1))
    if is_valid_grid(grid_i.x, grid_i.y + 1, open_list_i, close_list_i, MAP):
        grid_list.append(Grid(grid_i.x, grid_i.y + 1))
    if is_valid_grid(grid_i.x - 1, grid_i.y, open_list_i, close_list_i, MAP):
        grid_list.append(Grid(grid_i.x - 1, grid_i.y))
    if is_valid_grid(grid_i.x + 1, grid_i.y, open_list_i, close_list_i, MAP):
        grid_list.append(Grid(grid_i.x + 1, grid_i.y))
    if is_valid_grid(grid_i.x - 1, grid_i.y + 1, open_list_i, close_list_i, MAP):
        grid_list.append(Grid(grid_i.x - 1, grid_i.y + 1))
    if is_valid_grid(grid_i.x + 1, grid_i.y + 1, open_list_i, close_list_i, MAP):
        grid_list.append(Grid(grid_i.x + 1, grid_i.y + 1))
    if is_valid_grid(grid_i.x - 1, grid_i.y - 1, open_list_i, close_list_i, MAP):
        grid_list.append(Grid(grid_i.x - 1, grid_i.y - 1))
    if is_valid_grid(grid_i.x + 1, grid_i.y - 1, open_list_i, close_list_i, MAP):
        grid_list.append(Grid(grid_i.x + 1, grid_i.y - 1))
    return grid_list


# 查看节点是否可用
def is_valid_grid(x, y, open_list, close_list, MAP):
    # 是否超过边界
    if x < 0 or x >= MAP.shape[0] or y < 0 or y >= MAP.shape[1]:
        return False
    # 是否有障碍物
    if MAP[x][y] == 1:
        return False
    # 是否在open_list中(若不能走对角线，此判断块儿需删除)
    if contain_grid(open_list, x, y):
        return False
    # 是否在closeList中
    if contain_grid(close_list, x, y):
        return False
    return True


# 判断节点是否已在相关集合中存在
def contain_grid(grids, x, y):
    for grid in grids:
        if (grid.x == x) and (grid.y == y):
            return True
    return False


# 定义一个节点类型，包括 f、g、h 等属性
class Grid:
    def __init__(self, x, y):
        self.x = x
        self.y = y
        self.f = [0 for i in range(10)]
        self.g = 0
        self.h = [0 for i in range(10)]
        self.c = 0
        self.parent = None

    def init_grid(self, parent, risk, SAMPLE_POINT):

        self.parent = parent

        if self.x == parent.x or self.y == parent.y:
            self.g = parent.g + 1  # length passed
        else:
            self.g = parent.g + np.sqrt(2)  # length passed

        # Euclidean distance, Manhattan distance, pathfinding distance
        self.h1 = [0 for i in range(10)]
        self.h2 = [0 for i in range(10)]
        w = 0.5
        for i in range(10):  # 目标路径点的距离
            self.h[i] = np.sqrt((self.x - SAMPLE_POINT[i].x) ** 2 + (self.y - SAMPLE_POINT[i].y) ** 2)

        self.c = risk

        ###★★★★★★★★★★★★★★★★ 改进思路1 self.h前面乘w系数 次优A*算法
        # 我们可以认为，终点在狭窄地带是最差结果，在开阔地带是最优结果。再来看看双向A * 算法的寻址：
        for i in range(10):
            self.f[i] = self.g + self.h[i] + self.c


def distance_of_island(grid, MAZE):
    # NNN = 1  # Maybe not necessary.
    #     # for i in range(1, NNN + 1):  # only consider 3m. if you want to consider more, you can adjust there.
    #     #     if grid.x + NNN < 300 and grid.x - NNN >= 0 and grid.y + NNN < 200 and grid.y - NNN >= 0:
    #     #         if MAZE[grid.x - i][grid.y] == 1 or MAZE[grid.x + i][grid.y] == 1 \
    #     #                 or MAZE[grid.x][grid.y - i] == 1 or MAZE[grid.x][grid.y + i] == 1:
    #     #             return (NNN) * 2 - i ** 2
    return 0


# 运行


# 运行
if __name__ == '__main__':

    ### 开始寻路规划
    print('开始寻路...')

    exit()