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
import cv2
from scenextoolkit.scenequery.elements import SensorFrames, Scenario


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
        self._video_writer = None

    def plot(self, pcd_files, objects_sequence, index=0):
        print(f"Updating to frame {index + 1}", end="\r")
        self._add_pcd(pcd_files[index])
        self._add_bbox(objects_sequence[index])
        self._set_view()
        self._refresh()
        self._register_key_callback()

    def dynamic_plot(self, pcd_files, objects_sequence, update_interval=1.0, output_video_path=None):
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
        if output_video_path:
            self._video_writer = cv2.VideoWriter(output_video_path, cv2.VideoWriter_fourcc(*'XVID'), 10, (1280, 720))

        def update_frame(vis):
            nonlocal frame_idx
            view_status = self._visualizer.get_view_status()
            if frame_idx >= frame_count:
                self._finish()
                return False
            self._add_pcd(pcd_files[frame_idx])
            self._add_bbox(objects_sequence[frame_idx])
            view_status_init = self._set_view(only_once=True)
            frame_idx += 1
            self._visualizer.set_view_status(view_status) if view_status_init is None \
                else self._visualizer.set_view_status(view_status_init)
            self._refresh()
            if self._video_writer:
                image = self._visualizer.capture_screen_float_buffer(False)
                image = (255 * np.asarray(image)).astype(np.uint8)
                image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
                self._video_writer.write(image)
            time.sleep(update_interval)  # 控制帧率
            return True

        self._visualizer.register_animation_callback(update_frame)
        self._visualizer.run()

        if self._video_writer:
            self._video_writer.release()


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

        return self._visualizer.get_view_status()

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
            length, width, height = bbox3d[3:6]
            roll, pitch, yaw = bbox3d[6:9]

            # 左手系转右手系
            center = np.array([x, y, z])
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

    # # 将点云从左手系转换为右手系
    # points = (np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]]) @ points.T).T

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

    data_folder = os.path.dirname(os.path.dirname(data_path))

    with open(data_path) as f:
        datas = json.load(f)

    scenario = Scenario.from_proto_info(datas)
    sensor_data = SensorFrames.from_proto_info(datas['sensor_frames'])

    pcd_files = []
    objects_sequence = []

    for timestamp in datas["timestamps_seconds"]:
        # pcd_files.append(os.path.join(data_folder, sensor_data.get_lidar_by_timestamp(timestamp)))
        pcd_files.append( os.path.join('/home/SENSETIME/yuqian/simulation/scenextoolkit/data/v1.0-mini/', sensor_data.get_lidar_by_timestamp(timestamp)))
        objects_sequence.append([obj.get_bbox() for obj in scenario.get_tracks_by_time(timestamp).values()])

    return pcd_files, objects_sequence


if __name__ == "__main__":

    # data_path = '/home/SENSETIME/yuqian/simulation/scenextoolkit/data/2024_07_05_14_59_49_j6eGtParser/plannerGt/unisceneproto.json'
    data_path = '/home/SENSETIME/yuqian/simulation/scenextoolkit/data/uniscenes/nuscenes_v1.0-mini_d25718445d89453381c659b9c8734939/plannerGt/unisceneproto.json'

    pcd_files, objects_sequence = get_data(data_path)

    visualizer = PointCloudVisualizer()
    visualizer.dynamic_plot(pcd_files, objects_sequence, update_interval=0.1,output_video_path='/home/SENSETIME/yuqian/simulation/output.avi')
    # visualizer.plot(pcd_files, objects_sequence, index=5)
