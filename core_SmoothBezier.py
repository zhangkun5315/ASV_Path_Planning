import numpy as np
import matplotlib.pyplot as plt
from bezier import Curve


def bezier_curve(x, y, order):
    # 定义控制点
    control_points = np.asfortranarray([x, y])
    # 创建贝塞尔曲线对象
    curve = Curve(control_points, degree=order)
    # 计算曲线上的点
    x_curve, y_curve = curve.evaluate_multi(np.linspace(0.0,1.0,10))
    return x_curve, y_curve

def splice_bezier(x, y):
    '''
    拼接，必须要两个点为直线的位置才可以拼接，我们就找3个点以后是直线的进行。
    :return:
    '''
    x_curve = []
    y_curve = []
    flag = 0
    end_flag = 0
    while flag < len(x):
        flag = end_flag
        start_flag = flag
        flag += 3
        for i in range(len(x)-flag-1):
            dis2grand = np.sqrt((x[flag+i+1]-x[flag+i-1])**2 + (y[flag+i+1]-y[flag+i-1])**2)
            dis2parent = np.sqrt((x[flag+i+1]-x[flag+i])**2 + (y[flag+i+1]-y[flag+i])**2)
            if 1.9 < dis2grand / dis2parent < 2.1:
                # 说明flag+i是一个可选择的点。
                end_flag = flag+i
                break

        x_curve_t, y_curve_t = bezier_curve(x[start_flag:(end_flag+1)], y[start_flag:(end_flag+1)], end_flag-start_flag)
        x_curve.append(x_curve_t)
        y_curve.append(y_curve_t)



    return np.array(x_curve), np.array(y_curve)