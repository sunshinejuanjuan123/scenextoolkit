#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2024-12-19 17:29:00
@Desc: 

notice: 暂时只支持 nuscenes 的数据格式，后续以模式方式支持pvbGt。

"""

import os
import json
import time
import numpy as np
import open3d as o3d


class PointCloudVisualizer:

    def __init__(self) -> None:
        self._visualizer = o3d.visualization.VisualizerWithKeyCallback()
        self._visualizer.create_window("Point Cloud", width=1280, height=720)

        self._point_cloud = None
        self._bounding_boxes = []

        self._view_controller = self._visualizer.get_view_control()
        self._view_flag = False

        coordinate_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(
            size=5.0, origin=[0, 0, 0]
        )
        self._visualizer.add_geometry(coordinate_frame)

    def plot(self, pcd_files, objects_sequence, index=0):
        print(f"Updating to frame {index + 1}", end="\r")
        self._add_pcd(pcd_files[index])
        self._add_bbox(objects_sequence[index])
        self._set_view()
        self._refresh()
        self._register_key_callback()

    def dynamic_plot(self, pcd_files, objects_sequence, update_interval=1.0):
        """
        动态绘制点云和 3D bounding boxes。

        Parameters:
            pcd_files: list - 每帧点云文件路径列表。
            objects_sequence: list - 每帧的对象列表。
            update_interval: float - 每帧之间的时间间隔（秒）。
        """
        self._register_key_callback(run=False)
        frame_count = len(pcd_files)
        frame_idx = 0

        def update_frame(vis):
            nonlocal frame_idx
            if frame_idx >= frame_count:
                self._finish()
                return False
            self._add_pcd(pcd_files[frame_idx])
            self._add_bbox(objects_sequence[frame_idx])
            self._set_view()
            self._refresh()
            frame_idx += 1
            time.sleep(update_interval)  # 控制帧率
            return True

        self._visualizer.register_animation_callback(update_frame)
        self._visualizer.run()

    def _set_view(self, only_once: bool = False):
        """
        红色箭头表示 X 轴。
        绿色箭头表示 Y 轴。
        蓝色箭头表示 Z 轴。
        """
        if self._view_flag and only_once:
            return

        # 设置目标位置（观察的中心点）
        self._view_controller.set_lookat([0, 0, 0])

        # 设置上方向为 Z 轴方向
        self._view_controller.set_up([0, 0, 1])

        # 设置前方向为略微倾斜的方向 (假设 45 度的俯视角度)
        # 这里设定相机从某个角度（例如，x=-1, y=-1, z=1）俯视目标
        front_direction = np.array([-1, -1, 1])  # 俯视的前方向
        front_direction = front_direction / np.linalg.norm(front_direction)  # 归一化

        self._view_controller.set_front(front_direction)
        self._view_controller.set_zoom(0.25)          # 缩放比例

        self._view_flag = True

    def _refresh(self):
        self._visualizer.poll_events()
        self._visualizer.update_renderer()

    def _finish(self):
        if self._visualizer:
            self._visualizer.destroy_window()

    def _add_pcd(self, pcd_path: str):
        if self._point_cloud is None:
            self._point_cloud = load_pcd_data(pcd_path)
            self._visualizer.add_geometry(self._point_cloud)
            return

        new_pcd = load_pcd_data(pcd_path)
        self._point_cloud.points = new_pcd.points
        self._point_cloud.colors = new_pcd.colors
        self._visualizer.update_geometry(self._point_cloud)

    def _add_bbox(self, bboxes: list):
        for box in self._bounding_boxes:
            self._visualizer.remove_geometry(box, reset_bounding_box=False)

        self._bounding_boxes = []
        for bbox3d in bboxes:  # 第一帧的 bounding boxes
            x, y, z = bbox3d[:3]
            width, length, height = bbox3d[3:6]
            roll, pitch, yaw = bbox3d[6:9]

            # 左手系转右手系
            center = np.array([y, -x, z])
            size = [length, width, height]

            rotation = rotation_matrix_from_euler(yaw, pitch, roll)
            bbox = create_bbox(center, size, rotation)
            self._bounding_boxes.append(bbox)
            self._visualizer.add_geometry(bbox)  # 添加 bounding box

    def _register_key_callback(self, run=True):
        # 定义按键回调函数
        def close_window(*args, **kwargs):
            self._visualizer.destroy_window()

        # 绑定按键 'Q' 关闭窗口
        self._visualizer.register_key_callback(ord("Q"), close_window)

        # 运行交互
        if run:
            self._visualizer.run()


def create_bbox(center, size, rotation_matrix):
    """
    根据中心点、尺寸和旋转矩阵生成一个 3D bounding box。
    """
    half_size = np.array(size) / 2
    corners = np.array([
        [-1, -1, -1],
        [1, -1, -1],
        [1, 1, -1],
        [-1, 1, -1],
        [-1, -1, 1],
        [1, -1, 1],
        [1, 1, 1],
        [-1, 1, 1],
    ]) * half_size

    rotated_corners = (rotation_matrix @ corners.T).T + center

    bbox = o3d.geometry.LineSet()
    bbox.points = o3d.utility.Vector3dVector(rotated_corners)
    bbox.lines = o3d.utility.Vector2iVector([
        [0, 1], [1, 2], [2, 3], [3, 0],
        [4, 5], [5, 6], [6, 7], [7, 4],
        [0, 4], [1, 5], [2, 6], [3, 7]
    ])
    return bbox


def rotation_matrix_from_euler(yaw, pitch, roll):
    """
    根据欧拉角生成旋转矩阵，并修正偏差。
    """
    yaw = -yaw  # 左手系转右手系
    cy, sy = np.cos(yaw), np.sin(yaw)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cr, sr = np.cos(roll), np.sin(roll)

    R = np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]
    ])
    return R


def load_pcd_data(bin_file: str):
    """
    读取 .bin 文件并转换为 Open3D 的点云格式。
    假设每个点包含 (x, y, z) 以及可能的强度。
    """

    if bin_file.endswith(".pcd"):
        return o3d.io.read_point_cloud(bin_file)
    # 加载二进制文件 (假设每行包含 x, y, z, intensity)
    point_cloud = np.fromfile(bin_file, dtype=np.float32).reshape(-1, 5)
    points = point_cloud[:, :3]  # 取 x, y, z

    # 将点云从左手系转换为右手系
    points = (np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]]) @ points.T).T

    # 创建 Open3D 点云
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)

    import matplotlib.pyplot as plt

    # 获取强度值
    intensity = point_cloud[:, 4]

    # 归一化强度值到 [0, 1]
    normalized_intensity = (intensity - intensity.min()) / (intensity.max() - intensity.min())
    # normalized_intensity = 1 - normalized_intensity

    # 使用彩虹色 colormap 映射强度
    colormap = plt.cm.rainbow  # 使用彩虹色
    colors = colormap(normalized_intensity)[:, :3]  # 获取 RGB 值（忽略 alpha 通道）

    # 将 RGB 颜色设置到点云
    pcd.colors = o3d.utility.Vector3dVector(colors)

    return pcd


def get_data(data_path: str):

    data_folder = os.path.dirname(data_path)

    if data_path.endswith(".json"):
        with open(data_path) as f:
            datas = json.load(f)['infos']
    else:
        with open(data_path, "r") as f:
            datas = f.readlines()

    pcd_files = []
    objects_sequence = []

    for datastr in datas:

        if isinstance(datastr, str):
            data = json.loads(datastr)
        else:
            data = datastr

        if "sensors" in data:
            pcd_file = data["sensors"]["lidar"]["car_center"]["data_path"]
            bbox3ds = [obj["bbox3d"] for obj in data['Objects']]
            pcd_file = os.path.join(data_folder, pcd_file)

        elif "lidar_path" in data:
            pcd_file = data["lidar_path"]  # .lstrip("/home/mnt/lihan1/nuscenes/").lstrip("/data/sets/nuscenes/")
            bbox3ds = [[*obj[:6], 0, 0, obj[6]] for obj in data['gt_boxes']]
            # nuscenes存的绝对路径

        pcd_files.append(pcd_file)
        objects_sequence.append(bbox3ds)

    return pcd_files, objects_sequence


if __name__ == "__main__":

    # pvbgt
    # data_path = "/data/e2e/test_uniscene/2024_07_19_10_45_21_j6eGtParser/pvbGt/gt.jsonl"
    # data_path = "/data/e2e/test_uniscene/2024_07_19_22_43_17_j6eGtParser/pvbGt/gt.jsonl"
    # data_path = "/data/e2e/test_uniscene/2024_07_29_08_29_43_j6eGtParser/pvbGt/gt.jsonl"
    # data_path = "/data/e2e/test_uniscene/2024_09_09_13_05_01_pilotGtParser/pvbGt/gt.jsonl"

    # nuscenes
    # data_path = "/data/sets/nuscenes/nuscenes_infos_temporal_1_info.json"
    # data_path = "/data/sets/nuscenes/nuscenes_infos_temporal_train.pkl.json"
    # data_path = "/data/sets/nuscenes/nuscenes_infos_temporal_train.json"
    # data_path = "/data/sets/nuscenes/nuscenes_infos_temporal_val.pkl.json"
    data_path = "/data/nuscene/data/nuscenes_infos_temporal_val.json"

    pcd_files, objects_sequence = get_data(data_path)

    visualizer = PointCloudVisualizer()
    visualizer.dynamic_plot(pcd_files, objects_sequence, update_interval=0.1)
    # visualizer.plot(pcd_files, objects_sequence, index=5)
