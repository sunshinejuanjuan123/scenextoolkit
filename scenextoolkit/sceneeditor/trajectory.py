#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-03-05 10:07:00
@Desc: 
"""

import numpy as np
import matplotlib.pyplot as plt


def dlon_func_cutin(idx):
    if idx >= 50:
        return min(idx, 120)

    return min(idx, 30)


def dlat_func_cutin(idx):
    if idx <= 30:
        return 4
    return max(4 - (idx-30)/10, 0)


def dyaw_func_cutin(idx):
    if idx <= 30 or idx >= 70:
        return 0
    if idx <= 50:
        return -(idx - 30) * 0.0075

    if idx <= 70:
        return -(70 - idx) * 0.0075

    # import math
    # return math.atan2(dlat_func_cutin(idx)-dlat_func_cutin(0), dlon_func_cutin(idx)-dlon_func_cutin(0),)


def lane_change_tanh(L=3.5, T=6, v_x=10, k=3, dt=0.1):
    import numpy as np

    t = np.arange(0, T, dt)
    x = v_x * t  # 纵向位置，假设恒速行驶
    y = (L / 2) * (1 + np.tanh(k * (t / T - 0.5)))

    v_y = (L / 2) * k / T * (1 / np.cosh(k * (t / T - 0.5)))**2  # 横向速度
    theta = np.arctan2(v_y, v_x)  # 航向角（弧度）

    return t, x, y, theta


def dlon_func_cutin_tanh(idx):
    if idx >= 60:
        return min(idx, 120)
    return idx
    return min(idx, 30)


def dlat_func_cutin_tanh(idx):
    if idx <= 30:
        return 4
    if idx >= 60:
        return 0
    t, x, y, theta = lane_change_tanh(4, 3, 10, 3, 0.1)
    return max(4 - float(y[idx-30]), 0)


def dyaw_func_cutin_tanh(idx):
    if idx <= 30 or idx >= 60:
        return 0
    t, x, y, theta = lane_change_tanh(4, 3, 10, 3, 0.1)
    return -float(theta[idx-30])


def lane_change_tanh(L=3.5, T=6, v_x=10, k=3, dt=0.1):
    t = np.arange(0, T, dt)
    x = v_x * t  # 纵向位置，假设恒速行驶
    y = (L / 2) * (1 + np.tanh(k * (t / T - 0.5)))

    v_y = (L / 2) * k / T * (1 / np.cosh(k * (t / T - 0.5)))**2  # 横向速度
    theta = np.arctan2(v_y, v_x)  # 航向角（弧度）

    return t, x, y, theta


def plot_results(t, x, y, theta):
    fig, axes = plt.subplots(2, 1, figsize=(8, 6))

    # 轨迹
    axes[0].plot(x, y, label="Lane Change Path")
    axes[0].set_xlabel("Longitudinal Position x (m)")
    axes[0].set_ylabel("Lateral Position y (m)")
    axes[0].set_title("Lane Change Trajectory")
    axes[0].grid()
    axes[0].legend()

    # 航向角
    axes[1].plot(t, np.degrees(theta), label="Heading Angle")
    axes[1].set_xlabel("Time (s)")
    axes[1].set_ylabel("Heading Angle θ (degrees)")
    axes[1].set_title("Heading Angle Over Time")
    axes[1].grid()
    axes[1].legend()

    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    # 运行仿真
    t, x, y, theta = lane_change_tanh(4, 3, 10, 3, 0.1)
    plot_results(t, x, y, theta)
