"""
用于介绍旅行商问题相关算法，TSP
"""
import numpy as np
import gurobipy as gbp
# [[1, 3, grid8, grid9], [0, 9, grid12, grid11], ..., [-1, -1, -1, -1]]


def TSP_solve(adjMax_distance):
    N = adjMax_distance.shape[0]

    model = gbp.Model("question1")
    model.setParam('OutputFlag', 0)  # Mute Func
    # 定义变量
    x = model.addMVar(adjMax_distance.shape, lb=0, ub=1, vtype=gbp.GRB.BINARY)  # lb变量下限， ub变量上限
    u = model.addMVar((N), vtype=gbp.GRB.CONTINUOUS)  # lb变量下限， ub变量上限
    model.update()

    # 构造目标函数
    obj = 0
    for i in range(N):
        for j in range(N):
            obj += x[i][j] * adjMax_distance[i][j]
    model.setObjective(obj, gbp.GRB.MINIMIZE)

    # 构造约束条件
    # 流入约束
    for i in range(N):
        constrsum = sum(x[i, :])
        model.addConstr(constrsum == 1)
    # 流出约束
    for j in range(N):
        constrsum1 = sum(x[:, j])
        model.addConstr(constrsum1 == 1)

    # 破子圈约束
    for i in range(1, N):
        for j in range(1, N):
            if i != j:
                model.addConstr(u[i] - u[j] + N * x[i][j] <= N - 1)

    model.optimize()

    # 结果
    best = (x.X).astype(int)
    print(f"最优目标值为: {model.ObjVal}")
    # print(f"最优分配为:\n{best}")

    # 输出路径：
    ans = np.where(best == 1)
    ans_x = ans[0]
    ans_y = ans[1]
    x = ans_x[0]
    print("最优路径：", end=' ')
    print(x, end=' ')
    for i in range(N):
        print('->', ans_y[x], end=' ')
        x = ans_y[x]
    print()

    return model.ObjVal


def is_min_TSP(graph):
    adjMtx_dst = np.ones((10, 10))*99999  # 距离无限远，不可达。和自己到自己一样。
    for subgraph in graph:
        for edge in subgraph:
            if edge[0] != -1:
                adjMtx_dst[edge[0], edge[1]] = edge[2].g
                adjMtx_dst[edge[1], edge[0]] = edge[2].g

    return False if TSP_solve(adjMtx_dst)>=99999 else True



if __name__ == '__main__':
    adjMax_distance = np.array([[99999,1,1,99999],[1,99999,1,1],[1,1,99999,1],[99999,1,1,99999]])
    N = adjMax_distance.shape[0]

    model = gbp.Model("question1")
    # 定义变量
    x = model.addMVar(adjMax_distance.shape, lb=0, ub=1, vtype=gbp.GRB.BINARY)  # lb变量下限， ub变量上限
    u = model.addMVar((N), vtype=gbp.GRB.CONTINUOUS)  # lb变量下限， ub变量上限
    model.update()

    # 构造目标函数
    obj = 0
    for i in range(N):
        for j in range(N):
            obj += x[i][j] * adjMax_distance[i][j]
    model.setObjective(obj, gbp.GRB.MINIMIZE)

    # 构造约束条件
    # 流入约束
    for i in range(N):
        constrsum = sum(x[i, :])
        model.addConstr(constrsum == 1)
    # 流出约束
    for j in range(N):
        constrsum1 = sum(x[:, j])
        model.addConstr(constrsum1 == 1)

    # 破子圈约束
    for i in range(1, N):
        for j in range(1, N):
            if i != j:
                model.addConstr(u[i]-u[j]+N*x[i][j]<=N-1)

    model.optimize()

    # 结果
    best = (x.X).astype(int)
    print(f"最优目标值为: {model.ObjVal}")
    print(f"最优分配为:\n{best}")

    # 输出路径：
    ans = np.where(best==1)
    ans_x = ans[0]
    ans_y = ans[1]
    x = ans_x[0]
    print("最优路径：", end=' ')
    print(x, end=' ')
    for i in range(N):
        print('->', ans_y[x], end=' ')
        x = ans_y[x]

