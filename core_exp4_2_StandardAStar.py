import numpy as np


def A_Star_Search(start, end, MAZE):
    # 待访问的节点
    open_list = []
    # 已访问的节点
    close_list = []
    # 把起点加入open_list
    open_list.append(start)
    """主循环,每一轮检查一个当前方格节点"""
    while len(open_list) > 0:
        # 在open_list中查找F值最小的节点作为当前节点
        current_grid = Find_Min_Grid(open_list)
        # 当前节点从openList中移除
        open_list.remove(current_grid)
        # 当前节点进入 closeList
        close_list.append(current_grid)
        # 找到所有邻近节点
        neighbors = Find_Neighbors(current_grid, open_list, close_list, MAZE)
        for grid in neighbors:
            # judge the distance of island to choose 'c'.
            c = Distance_of_Island(grid, MAZE)

            # 标记父亲、G、H、F，并放入openList
            grid.Init_Grid(current_grid, end, c)
            open_list.append(grid)
            # 用其他颜色标注搜索节点
            # MAZE[grid.x, grid.y] = 2
        # 如果终点在openList中,直接返回终点节点
        for grid in open_list:
            if (grid.x == end.x) and (grid.y == end.y):
                return grid
    """openList用尽,仍然找不到终点,说明终点不可到达,返回空"""
    return None


# 寻找代价最小的临近点
def Find_Min_Grid(open_list):
    temp_grid = open_list[0]
    for grid in open_list:
        if grid.f < temp_grid.f:
            temp_grid = grid
    return temp_grid


# 以当前为中心寻找临近点，8个 -> ★optimize2. only stay 5-direction.
def Find_Neighbors(grid, open_list, close_list, MAZE):
    grid_list = []
    if is_Valid_Grid(grid.x, grid.y - 1, open_list, close_list, MAZE):
        grid_list.append(Grid(grid.x, grid.y - 1))
    if is_Valid_Grid(grid.x, grid.y + 1, open_list, close_list, MAZE):
        grid_list.append(Grid(grid.x, grid.y + 1))
    if is_Valid_Grid(grid.x - 1, grid.y, open_list, close_list, MAZE):
        grid_list.append(Grid(grid.x - 1, grid.y))
    if is_Valid_Grid(grid.x + 1, grid.y, open_list, close_list, MAZE):
        grid_list.append(Grid(grid.x + 1, grid.y))
    if is_Valid_Grid(grid.x - 1, grid.y + 1, open_list, close_list, MAZE):
        grid_list.append(Grid(grid.x - 1, grid.y + 1))
    if is_Valid_Grid(grid.x + 1, grid.y + 1, open_list, close_list, MAZE):
        grid_list.append(Grid(grid.x + 1, grid.y + 1))
    if is_Valid_Grid(grid.x - 1, grid.y - 1, open_list, close_list, MAZE):
        grid_list.append(Grid(grid.x - 1, grid.y - 1))
    if is_Valid_Grid(grid.x + 1, grid.y - 1, open_list, close_list, MAZE):
        grid_list.append(Grid(grid.x + 1, grid.y - 1))
    return grid_list


# 查看节点是否可用
def is_Valid_Grid(x, y, open_list, close_list, MAZE):
    # 是否超过边界
    if x < 0 or x >= len(MAZE) or y < 0 or y >= len(MAZE[0]):
        return False
    # 是否有障碍物
    if MAZE[x][y] == 1:
        return False
    # 是否在open_list中(若不能走对角线，此判断块儿需删除)
    if is_Contain_Grid(open_list, x, y):
        return False
    # 是否在closeList中
    if is_Contain_Grid(close_list, x, y):
        return False
    return True


# 判断节点是否已在相关集合中存在
def is_Contain_Grid(grids, x, y):
    for grid in grids:
        if (grid.x == x) and (grid.y == y):
            return True
    return False


# 定义一个节点类型，包括 f、g、h 等属性
class Grid:
    def __init__(self, x, y):
        self.x = x
        self.y = y
        self.f = 0
        self.g = 0
        self.h = 0
        self.c = 0
        self.parent = None

    def Init_Grid(self, parent, end, c):
        self.parent = parent

        if self.x == parent.x or self.y == parent.y:
            self.g = parent.g + 1  # length passed
        else:
            self.g = parent.g + 2  # length passed

        # Choose one from Euclidean distance, Chebyshev distance and Manhattan distance
        # self.h = np.sqrt((self.x - end.x) ** 2 + (self.y - end.y) ** 2)
        self.h = np.abs(self.x - end.x) + np.abs(self.y - end.y)

        self.c = c

        self.f = self.g + self.h + self.c


def Distance_of_Island(grid, MAZE):
    a = [9999 for _ in range(200)]
    for i in range(200):
        a[i] *= 2
    a.clear()
    # NNN = 1  # Maybe not necessary.
    # for i in range(1, NNN + 1):  # only consider 3m. if you want to consider more, you can adjust there.
    #     if grid.x + NNN < 300 and grid.x - NNN >= 0 and grid.y + NNN < 200 and grid.y - NNN >= 0:
    #         if MAZE[grid.x - i][grid.y] == 1 or MAZE[grid.x + i][grid.y] == 1 \
    #                 or MAZE[grid.x][grid.y - i] == 1 or MAZE[grid.x][grid.y + i] == 1:
    #             return (NNN) * 2 - i ** 2
    return 0

