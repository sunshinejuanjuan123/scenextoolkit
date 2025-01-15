#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2024-12-18 16:27:12
@Desc:

notice: 暂时只支持 nuscenes 的数据格式，后续以模式方式支持pvbGt。

"""

import os
import cv2
import json
import numpy as np
import open3d as o3d

from scipy.spatial.transform import Rotation as R

import matplotlib as mpl
import matplotlib.cm as cm

from enum import Enum, unique

from scenextoolkit.scenequery.elements import Camera as CameraObj
from scenextoolkit.scenequery.elements import Lidar as LidarObj
from scenextoolkit.scenequery.elements import ObjectState as ObjectStateObj
from scenextoolkit.scenequery.elements import Track as TrackObj
from scenextoolkit.scenequery.elements import Scenario as ScenarioObj
from scenextoolkit.scenequery.elements import Cameras as CamerasObj
from scenextoolkit.scenequery.elements import SensorFrames as ImagesObj


@unique
class AvailableSource(Enum):
    PVBGT = "PVBGT"
    NUSCENES = "NUSCENES"


class Actor:
    def __init__(self, obj) -> None:

        self._init_from_uniscene(obj)

        self.rotation_matrix: np.ndarray = R.from_euler('z', self.yaw).as_matrix()

        # 计算 3D 边界框的8个顶点
        self.corner_points: np.ndarray = get_bbox_corners(self.dx, self.dy, self.dz)

    def _init_from_uniscene(self, obj: ObjectStateObj):
        self.x, self.y, self.z = obj._position_from_ego['x'], obj._position_from_ego['y'], obj._position_from_ego['z']
        self.dx, self.dy, self.dz = obj._shape
        self.roll, self.pitch, self.yaw = 0, 0, obj._heading_from_ego


def rotation_matrix_from_euler(roll, pitch, yaw, radian: bool = True):
    """
    通过 roll, pitch, yaw 角度计算旋转矩阵
    :param roll: 绕 X 轴的旋转角度 (Roll)
    :param pitch: 绕 Y 轴的旋转角度 (Pitch)
    :param yaw: 绕 Z 轴的旋转角度 (Yaw)
    :return: 3x3 旋转矩阵
    """

    if not radian:
        roll = np.radians(roll)
        pitch = np.radians(pitch)
        yaw = np.radians(yaw)

    # 绕 X 轴 (Roll)
    R_x = np.array([
        [1, 0, 0],
        [0, np.cos(roll), -np.sin(roll)],
        [0, np.sin(roll), np.cos(roll)]
    ])

    # 绕 Y 轴 (Pitch)
    R_y = np.array([
        [np.cos(pitch), 0, np.sin(pitch)],
        [0, 1, 0],
        [-np.sin(pitch), 0, np.cos(pitch)]
    ])

    # 绕 Z 轴 (Yaw)
    R_z = np.array([
        [np.cos(yaw), -np.sin(yaw), 0],
        [np.sin(yaw), np.cos(yaw), 0],
        [0, 0, 1]
    ])

    # 最终旋转矩阵：先绕 Z 轴旋转，再绕 Y 轴旋转，最后绕 X 轴旋转
    R = np.dot(R_z, np.dot(R_y, R_x))
    return R


def get_bbox_corners(dx: float, dy: float, dz: float) -> np.ndarray:
    """ 计算8个定点，对应关系
    ```py
    zip(
        [0, 1, 2, 3, 0, 1, 2, 3, 4, 5, 6, 7],
        [1, 2, 3, 0, 4, 5, 6, 7, 5, 6, 7, 4]
    )
    ```
    """
    corners = np.array([
        [-dx / 2, -dy / 2, -dz / 2],
        [dx / 2, -dy / 2, -dz / 2],
        [dx / 2, dy / 2, -dz / 2],
        [-dx / 2, dy / 2, -dz / 2],
        [-dx / 2, -dy / 2, dz / 2],
        [dx / 2, -dy / 2, dz / 2],
        [dx / 2, dy / 2, dz / 2],
        [-dx / 2, dy / 2, dz / 2],
    ])
    corners *= 1.5
    return corners


def project_to_image(points_3d: np.ndarray, intrinsic: np.ndarray, extrinsic: np.ndarray, pcd=False) -> np.ndarray:
    """ 投影3D点到2D图像 """
    points_3d_h = np.hstack((points_3d, np.ones((points_3d.shape[0], 1))))  # 转换为齐次坐标
    # 世界系转相机系
    points_cam = (extrinsic @ points_3d_h.T).T
    points_cam = points_cam[:, :3]  # 去掉齐次坐标
    # 仅保留在相机前方的点
    in_front = points_cam[:, 2] > 0
    points_cam = points_cam[in_front]

    if len(points_cam) == 0:  # 如果所有点都在相机后方
        return None, None

    if not all(in_front) and not pcd:
        return None, None

    points_2d_h = (intrinsic @ points_cam.T).T  # 相机坐标到像素坐标
    points_2d = points_2d_h[:, :2] / points_2d_h[:, 2:]  # 齐次归一化
    return points_2d, in_front


def is_within_image(points_2d, image_width, image_height):
    """ 检查点是否在图像范围内 """
    if points_2d is None or len(points_2d) == 0:
        return False
    return np.all((0 <= points_2d[:, 0]) & (points_2d[:, 0] < image_width) &
                  (0 <= points_2d[:, 1]) & (points_2d[:, 1] < image_height))


def process_one_frame(timestamp, cameras: CamerasObj, images: ImagesObj, scenario: ScenarioObj, camera_names: list[str], data_folder):

    # ========== CAMERA ==========

    for camera_name in camera_names:
        print(f"Processing {camera_name}...")
        camera = cameras._cameras[camera_name]
        # 加载图像
        image_name = images.get_image_by_id_and_timestamp(camera._camera_id, timestamp)
        image = cv2.imread(os.path.join(data_folder, image_name))
        image_height, image_width = image.shape[:2]

        # 遍历每个对象并绘制边界框
        objs = scenario.get_tracks_by_time(timestamp)
        for obj_id, obj in objs.items():

            actor = Actor(obj)

            center_ego = np.array([actor.x, actor.y, actor.z])  # 世界坐标中心点

            # 计算 3D 边界框的8个顶点
            rotated_corners = (actor.rotation_matrix @ actor.corner_points.T).T + center_ego  # 旋转并平移到中心点

            # 将顶点投影到图像平面
            points_2d, _ = project_to_image(rotated_corners, camera._intrinsic_matrix, np.linalg.inv(camera.get_camera_coordinate_extrinsic_camera_to_ego()))

            if points_2d is None:
                continue

            # 过滤掉相机后方或图像范围外的目标
            if not is_within_image(points_2d, image_width, image_height):
                continue

            # 在图像上绘制3D边界框
            points_2d = points_2d.astype(int)
            if len(points_2d) != 8:
                continue

            minx, miny = np.min(points_2d, axis=0)
            maxx, maxy = np.max(points_2d, axis=0)

            os.makedirs(os.path.join(data_folder, "vehicle_img", str(obj_id)), exist_ok=True)
            cv2.imwrite(os.path.join(data_folder, "vehicle_img", str(obj_id), str(timestamp) + '_' + camera_name + '.png'), image[miny:maxy, minx:maxx])


def main(data_path: str, camera_names: list[str], index: int = None, interval: int = 100):
    # 加载 JSON 文件

    data_folder = os.path.dirname(os.path.dirname(data_path))

    with open(data_path) as f:
        datas = json.load(f)

    scenario = ScenarioObj.from_proto_info(datas)
    cameras = CamerasObj.from_proto_info(datas)
    images = ImagesObj.from_proto_info(datas['sensor_frames'])

    for timestamp in datas["timestamps_seconds"]:
        process_one_frame(timestamp, cameras, images, scenario, camera_names, data_folder)


if __name__ == '__main__':

    data_path = '/data/pvbconverter_wenbo2/2024_11_05_10_08_42_pilotGtParser/plannerGt/unisceneproto.json'
    camera_names = ['center_camera_fov120', 'center_camera_fov30', 'left_front_camera', 'left_rear_camera',
                    'rear_camera', 'right_front_camera', 'right_rear_camera']
    main(data_path, camera_names, index=None, interval=100)
