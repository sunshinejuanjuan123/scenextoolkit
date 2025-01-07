#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-01-07 14:28:12
@Desc: 
"""

import os
import numpy as np
import open3d as o3d


def transform_pcd_to_vehicle_frame(pcd, t, r):
    """
    将点云从激光雷达坐标系转换到自车坐标系。

    参数：
    - pcd: open3d.geometry.PointCloud 对象
    - t: 平移向量 (3,) numpy 数组
    - r: 旋转向量 (3,) numpy 数组（旋转矩阵的罗德里格斯表示）

    返回：
    - transformed_pcd: 转换到自车坐标系后的 PointCloud 对象
    """
    theta = np.linalg.norm(r)
    if theta > 0:
        k = r / theta
        K = np.array([
            [0, -k[2], k[1]],
            [k[2], 0, -k[0]],
            [-k[1], k[0], 0]
        ])
        rotation_matrix = np.eye(3) + np.sin(theta) * K + (1 - np.cos(theta)) * (K @ K)
    else:
        rotation_matrix = np.eye(3)

    # 获取点云的 numpy 数据
    points = np.asarray(pcd.points)

    # 进行坐标变换
    transformed_points = (rotation_matrix @ points.T).T + t

    # 创建新的点云对象
    transformed_pcd = o3d.geometry.PointCloud()
    transformed_pcd.points = o3d.utility.Vector3dVector(transformed_points)
    transformed_pcd.colors = pcd.colors

    return transformed_pcd


def visualize_point_cloud_and_bboxes(pcd_files):
    """
    绘制点云和 3D bounding boxes，支持点云转换到自车坐标系。

    参数：
    - pcd_files: 点云文件路径列表
    - t_list: 平移向量列表，对应每个激光雷达的外参
    - r_list: 旋转向量列表，对应每个激光雷达的外参
    """

    geometries = []

    for pcd_file in pcd_files:
        # 读取点云文件
        pcd = o3d.io.read_point_cloud(pcd_file)
        t, r = get_transform_and_rotation_vector(pcd_file)

        # 转换到自车坐标系
        transformed_pcd = transform_pcd_to_vehicle_frame(pcd, t, r)

        geometries.append(transformed_pcd)

    # 可视化
    o3d.visualization.draw_geometries(geometries)


def get_transform_and_rotation_vector(pcd_path: str) -> tuple:
    """ ./lidar_fu_1734914717935253544.pcd """
    pcd_name = os.path.basename(pcd_path)
    lidar_name = pcd_name.split("_")[1]
    return lidar_extrinsic[lidar_name]["t_s2b"], lidar_extrinsic[lidar_name]["r_s2b"]


lidar_extrinsic = {
    "fu":  {
        "t_s2b": [1.90775, 0.0137659, 1.44344],
        "r_s2b": [0.00256162, -0.00456432, -0.00686266]
    },
    "ml":  {
        "t_s2b": [1.7472748101378628e+00, 5.5989910931376796e-01, 1.5037373794285567e+00],
        "r_s2b": [-7.1426420967590143e-03, 4.6565198322823711e-03, np.pi/2 + 1.6466187879599588e+00]
    },
    "mr":  {
        "t_s2b": [1.7420559847687946e+00, -5.3884479496072035e-01, 1.5009161534805986e+00],
        "r_s2b": [4.9337859545361563e-03, 2.9721745144532076e-03, np.pi/2 + np.pi + -1.6678247100160950e+00]
    },
    "ru": {
        "t_s2b": [3.1965549978397118e-01, -1.4530702719792843e-02, 1.4497656214578054e+00],
        "r_s2b": [-4.5841909942434473e-03, 3.9583780214948157e-03, np.pi + -3.1377641365730642e+00]
    },
}

if __name__ == '__main__':
    pcd_folder = "/data/e2e/ZhiJi/1734914478"
    pcd_folder = "/data/e2e/ZhiJi/1734914597"
    pcd_folder = "/data/e2e/ZhiJi/1734914598"
    pcd_folder = "/data/e2e/ZhiJi/1734914717"

    pcd_paths = [os.path.join(pcd_folder, file) for file in os.listdir(pcd_folder)]

    visualize_point_cloud_and_bboxes(pcd_paths)
