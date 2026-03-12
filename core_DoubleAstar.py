'''
purpose:
    The Optimization of A* as below:
    一  1. 8-direction simply -> only stay 5-direction to destination.
            -> Improve the algorithm efficiency.
            -> 根据实际问题的情况分析，USV一般情况下不会出现超过90的转弯角度，为了进一步提高路径规划效率，我们采用5方向的A*，舍弃了大角度转弯的3个方向。
    二  2. Try USV's best to follow a straight line by adjust F=G+H+C(Cost Function).
            -> Convenient for the operation of USV in the future.
        3. Combining the gravitational potential field to determine the danger index.
            -> try to far away the island. Further increase ship speed with confidence.
            -> 出于安全考虑，我们对USV到海岛距离进行判断，并进行算法设计使得USV尽量不紧贴海岛，尽管这会使增加最终的路径长度，但这可以让USV处于更安全的位置，便于后续PID控制的调整。
    三    4. 考虑DB压缩算法，找出相应的直线路径点。方便后续PID控制

'''
# from PythonDll import MyPythonDll
import numpy as np


def doubleAstar(start, end, MAZE):
    start_raw = start; end_raw = end
    # 待访问的节点
    open_list_A = []; open_list_B = []
    # 已访问的节点
    close_list_A = []; close_list_B = []
    # 把起点加入open_list
    open_list_A.append(start); open_list_B.append(end)
    """主循环,每一轮检查一个当前方格节点"""
    while len(open_list_A) > 0 and len(open_list_B) > 0:
        # 在open_list中查找F值最小的节点作为当前节点
        current_grid_A = find_min_grid(open_list_A)
        current_grid_B = find_min_grid(open_list_B)
        # 当前节点从openList中移除
        open_list_A.remove(current_grid_A)
        open_list_B.remove(current_grid_B)
        # 当前节点进入 closeList
        close_list_A.append(current_grid_A)
        close_list_B.append(current_grid_B)
        # 找到所有邻近节点
        neighbors_A = find_neighbors(current_grid_A, open_list_A, close_list_A, MAZE)
        neighbors_B = find_neighbors(current_grid_B, open_list_B, close_list_B, MAZE)

        for grid in neighbors_A:
            # judge the distance of island to choose 'c'.
            # c = distance_of_island(grid, MAZE)

            # 标记父亲、G、H、F，并放入openList
            grid.init_grid(current_grid_A, current_grid_B, 0, end_raw)
            open_list_A.append(grid)

        for grid in neighbors_B:
            # judge the distance of island to choose 'c'.
            # c = distance_of_island(grid, MAZE)

            # 标记父亲、G、H、F，并放入openList
            grid.init_grid(current_grid_B, current_grid_A, 0, start_raw)
            open_list_B.append(grid)

        # 如果终点在openList中,直接返回终点节点
        for grid_A in open_list_A:
            for grid_B in open_list_B:
                if (grid_A.x == grid_B.x) and (grid_A.y == grid_B.y):
                    return grid_A, grid_B
    """openList用尽,仍然找不到终点,说明终点不可到达,返回空"""
    return None


# 寻找代价最小的临近点
def find_min_grid(open_list):
    temp_grid = open_list[0]
    for grid in open_list:
        if grid.f < temp_grid.f:
            temp_grid = grid
    return temp_grid


# 以当前为中心寻找临近点，8个 -> ★optimize2. only stay 5-direction.
def find_neighbors(grid, open_list, close_list, MAZE):
    grid_list = []
    if is_valid_grid(grid.x, grid.y - 1, open_list, close_list, MAZE):
        grid_list.append(Grid(grid.x, grid.y - 1))
    if is_valid_grid(grid.x, grid.y + 1, open_list, close_list, MAZE):
        grid_list.append(Grid(grid.x, grid.y + 1))
    if is_valid_grid(grid.x - 1, grid.y, open_list, close_list, MAZE):
        grid_list.append(Grid(grid.x - 1, grid.y))
    if is_valid_grid(grid.x + 1, grid.y, open_list, close_list, MAZE):
        grid_list.append(Grid(grid.x + 1, grid.y))
    if is_valid_grid(grid.x - 1, grid.y + 1, open_list, close_list, MAZE):
        grid_list.append(Grid(grid.x - 1, grid.y + 1))
    if is_valid_grid(grid.x + 1, grid.y + 1, open_list, close_list, MAZE):
        grid_list.append(Grid(grid.x + 1, grid.y + 1))
    if is_valid_grid(grid.x - 1, grid.y - 1, open_list, close_list, MAZE):
        grid_list.append(Grid(grid.x - 1, grid.y - 1))
    if is_valid_grid(grid.x + 1, grid.y - 1, open_list, close_list, MAZE):
        grid_list.append(Grid(grid.x + 1, grid.y - 1))
    return grid_list


# 查看节点是否可用
def is_valid_grid(x, y, open_list, close_list, MAZE):
    # 是否超过边界
    if x < 0 or x >= len(MAZE) or y < 0 or y >= len(MAZE[0]):
        return False
    # 是否有障碍物
    if MAZE[x][y] == 1:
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
        self.f = 0
        self.g = 0
        self.h = 0
        self.c = 0
        self.parent = None

    def init_grid(self, parent, end, c, point_raw):
        self.parent = parent

        if self.x == parent.x or self.y == parent.y:
            self.g = parent.g + 1  # length passed
        else:
            self.g = parent.g + np.sqrt(2)  # length passed

        # Euclidean distance, Manhattan distance, pathfinding distance
        self.h = np.sqrt((self.x - end.x) ** 2 + (self.y - end.y) ** 2)
        # self.h = np.abs(self.x - end.x) + np.abs(self.y - end.y)
        # self.h = (self.x-end.x)-(self.y-end.y) + (self.y-end.y)*np.sqrt(2) if (self.x-end.x)>(self.y-end.y) else (self.y - end.y) - (self.x - end.x) + (self.x - end.x) * np.sqrt(2)
        # Consider the Euclidean distance of the end point and the opposite candidate point at once
        g1 = end.g
        h1 = np.sqrt((self.x - point_raw.x) ** 2 + (self.y - point_raw.y) ** 2)
        w = 0.8
        self.h = w * self.h + (1 - w) * h1

        self.h = self.h + g1

        self.c = c

        ###★★★★★★★★★★★★★★★★ 改进思路1 self.h前面乘w系数 次优A*算法
        # 我们可以认为，终点在狭窄地带是最差结果，在开阔地带是最优结果。再来看看双向A * 算法的寻址：
        self.f = self.g + self.h + self.c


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
    import matplotlib.pyplot as plt
    from init_Map import *
    from tool_DrawFig import *
    from tool_CV2 import *
    import cv2

    ### 地图信息导入
    MAP = Get_Sample_Point('material/ice_radar_roi_path.png', is_Show=False)
    print('MAP Shape: ', MAP.shape)
    # tool_CV2 -> SAMPLE_POINT : 采样点即未来的寻路起点 (9)
    # 0 : Valid Path 1: Obstacle, 9: Sample Point

    ### 创建起点终点
    sample_point = [Grid(SAMPLE_POINT[i][0], SAMPLE_POINT[i][1]) for i in range(10)]

    ### 显示地图起始信息
    fig, ax = draw_fig2img(fig_list=MAP,
                           fig_title='Sea Ice Distribution and Sampling Deployment')
    ax.scatter([sample_point[i].y for i in range(10)], [sample_point[i].x for i in range(10)], color='red')
    plt.show()

    ### 开始寻路
    print('Start Path Planning ...')

    ### 创建起点终点
    MAP[SAMPLE_POINT[0][0]][SAMPLE_POINT[0][1]] = 7
    MAP[SAMPLE_POINT[1][0]][SAMPLE_POINT[1][1]] = 8
    start = Grid(SAMPLE_POINT[0][0], SAMPLE_POINT[0][1])
    end = Grid(SAMPLE_POINT[1][0], SAMPLE_POINT[1][1])

    import matplotlib
    import matplotlib.pyplot as plt
    from matplotlib import colors
    # 创建一个新的figure
    fig, ax = plt.subplots()
    cmap1 = colors.ListedColormap(['none', 'black', 'white', 'magenta',
                                   'yellow', 'cyan', 'green', 'red', 'blue'])
    # MAZE info.
    plt.imshow(list(map(list, zip(*MAP))), cmap=cmap1, origin='lower', interpolation='nearest',
               vmin=0, vmax=8, aspect='auto')
    plt.scatter([start.x, end.x], [start.y, end.y], color='red')
    plt.show()

    for i in range(1):
        ### 开始寻路规划
        print('开始寻路...')
        import time
        startT = time.perf_counter()
        result_grid_A, result_grid_B = doubleAstar(start, end, MAP)
        endT = time.perf_counter()
        print('Running time:{} s'.format(round((endT-startT), 3)))

    # 回溯地图路径
    pathA_x = []
    pathA_y = []
    while result_grid_A is not None:
        pathA_x.append(result_grid_A.x)
        pathA_y.append(result_grid_A.y)
        result_grid_A = result_grid_A.parent
    pathB_x = []
    pathB_y = []
    while result_grid_B is not None:
        pathB_x.append(result_grid_B.x)
        pathB_y.append(result_grid_B.y)
        result_grid_B = result_grid_B.parent

    ### 绘图
    # for i in range(len(path_x)):
    #     MAZE[path_x[i]][path_y[i]] = 4  ## 这是路线标记

    # 创建一个新的figure
    print('Start drawing final path')
    fig, ax = plt.subplots()
    cmap1 = colors.ListedColormap(['none', 'black', 'white', 'magenta',
                                   'yellow', 'cyan', 'green', 'red', 'blue'])
    # MAZE info.
    plt.imshow(list(map(list, zip(*MAP))), cmap=cmap1, origin='lower', interpolation='nearest',
               vmin=0, vmax=8, aspect='auto')
    plt.plot(pathA_x, pathA_y, color='green')
    plt.plot(pathB_x, pathB_y, color='yellow')
    plt.show()


    exit()