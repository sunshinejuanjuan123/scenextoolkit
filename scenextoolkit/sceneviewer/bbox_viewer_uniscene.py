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

from scipy.spatial.transform import Rotation as R

from enum import Enum, unique

from scenextoolkit.scenequery.elements import Camera as CameraObj
from scenextoolkit.scenequery.elements import Lidar as LidarObj
from scenextoolkit.scenequery.elements import ObjectState as ObjectStateObj
from scenextoolkit.scenequery.elements import Track as TrackObj
from scenextoolkit.scenequery.elements import Scenario as ScenarioObj
from scenextoolkit.scenequery.elements import Cameras as CamerasObj
from scenextoolkit.scenequery.elements import Images as ImagesObj


@unique
class AvailableSource(Enum):
    PVBGT = "PVBGT"
    NUSCENES = "NUSCENES"


class Actor:
    def __init__(self, obj) -> None:

        self._init_from_uniscene(obj)

        self.rotation_matrix: np.ndarray = rotation_matrix_from_euler(self.roll, self.pitch, self.yaw)

        # 计算 3D 边界框的8个顶点
        self.corner_points: np.ndarray = get_bbox_corners(self.dx, self.dy, self.dz)

    def _init_from_uniscene(self, obj: ObjectStateObj):
        self.x, self.y, self.z = obj._position_from_ego['x'], obj._position_from_ego['y'], obj._position_from_ego['z']
        self.dx, self.dy, self.dz = obj._shape
        self.roll, self.pitch, self.yaw = 0, 0, obj._heading_from_ego


class Camera:
    def __init__(self, data: dict, camera_name: str, source: AvailableSource, data_folder: str = None) -> None:
        source = AvailableSource(source)

        if source == AvailableSource.PVBGT:
            self._init_from_pvbgy(data, data_folder, camera_name)

        elif source == AvailableSource.NUSCENES:
            self._init_from_nuscenes(data, data_folder, camera_name)

    def _init_from_pvbgy(self, data, data_folder, camera_name):
        self.intrinsic: np.ndarray = np.array(data["sensors"]["cameras"][camera_name]["camera_intrinsic"])
        self.extrinsic: np.ndarray = np.array(data["sensors"]["cameras"][camera_name]["extrinsic"])

        self.image_path = data["sensors"]["cameras"][camera_name]["data_path"]
        if data_folder is not None:
            self.image_path = os.path.join(data_folder, self.image_path)

    def _init_from_nuscenes(self, data, data_folder, camera_name):
        cam_data = data["cams"][camera_name]
        self.image_path = cam_data["data_path"]

        if data_folder is not None:
            self.image_path = os.path.join(data_folder, '..', self.image_path)

        self.intrinsic = np.array(cam_data["cam_intrinsic"])

        # 使用 sensor2lidar
        sensor2ego_translation = np.array(cam_data["sensor2lidar_translation"])
        rotation_matrix = np.array(cam_data["sensor2lidar_rotation"])
        extrinsic = np.eye(4)
        extrinsic[:3, :3] = rotation_matrix
        extrinsic[:3, 3] = sensor2ego_translation

        # 转为世界坐标系下的sensor2lidar
        cor_matrix = np.identity(4)
        cor_matrix[:3, :3] = R.from_euler('x', 90, degrees=True).as_matrix()
        odom_extr = cor_matrix @ extrinsic
        odom_extr[:3, 3] = np.array([extrinsic[1, 3], -extrinsic[0, 3], extrinsic[2, 3]])
        cam_extr = odom_extr
        cam_extr[:3, :3] = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]]) @ cam_extr[:3, :3]
        self.extrinsic = np.linalg.inv(cam_extr)  # 相机到世界坐标的变换矩阵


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
        [dx / 2,  dy / 2, -dz / 2],
        [-dx / 2,  dy / 2, -dz / 2],
        [-dx / 2, -dy / 2,  dz / 2],
        [dx / 2, -dy / 2,  dz / 2],
        [dx / 2,  dy / 2,  dz / 2],
        [-dx / 2,  dy / 2,  dz / 2],
    ])
    return corners


def project_to_image(points_3d: np.ndarray, intrinsic: np.ndarray, extrinsic: np.ndarray) -> np.ndarray:
    """ 投影3D点到2D图像 """
    points_3d_h = np.hstack((points_3d, np.ones((points_3d.shape[0], 1))))  # 转换为齐次坐标
    # 世界系转相机系
    points_cam = (extrinsic @ points_3d_h.T).T
    points_cam = points_cam[:, :3]  # 去掉齐次坐标
    # 仅保留在相机前方的点
    in_front = points_cam[:, 2] > 0
    points_cam = points_cam[in_front]

    if len(points_cam) == 0:  # 如果所有点都在相机后方
        return None

    if not all(in_front):
        return None

    points_2d_h = (intrinsic @ points_cam.T).T  # 相机坐标到像素坐标
    points_2d = points_2d_h[:, :2] / points_2d_h[:, 2:]  # 齐次归一化
    return points_2d


def is_within_image(points_2d, image_width, image_height):
    """ 检查点是否在图像范围内 """
    if points_2d is None or len(points_2d) == 0:
        return False
    return np.all((0 <= points_2d[:, 0]) & (points_2d[:, 0] < image_width) &
                  (0 <= points_2d[:, 1]) & (points_2d[:, 1] < image_height))


def process_one_frame(timestamp, cameras: CamerasObj, images: ImagesObj, scenario: ScenarioObj, camera_name: str, data_folder):

    # ========== CAMERA ==========
    camera = cameras._cameras[camera_name]

    # 加载图像
    image_name = images._images_by_timestamp[timestamp][camera._camera_id]
    image = cv2.imread(os.path.join(data_folder, image_name))
    image_height, image_width = image.shape[:2]

    bounding_lines = []

    # 遍历每个对象并绘制边界框
    for obj in scenario.get_tracks_by_time(timestamp):
        actor = Actor(obj)

        center_ego = np.array([actor.x, actor.y, actor.z])  # 世界坐标中心点

        # 计算 3D 边界框的8个顶点
        rotated_corners = (actor.rotation_matrix @ actor.corner_points.T).T + center_ego  # 旋转并平移到中心点

        # 将顶点投影到图像平面
        points_2d = project_to_image(rotated_corners, camera._intrinsic_matrix, np.linalg.inv(camera.get_camera_coordinate_extrinsic_camera_to_ego()))
        if points_2d is None:
            continue

        # 过滤掉相机后方或图像范围外的目标
        if not is_within_image(points_2d, image_width, image_height):
            continue

        # 在图像上绘制3D边界框
        points_2d = points_2d.astype(int)
        if len(points_2d) != 8:
            continue

        for i, j in zip(
            [0, 1, 2, 3, 0, 1, 2, 3, 4, 5, 6, 7],
            [1, 2, 3, 0, 4, 5, 6, 7, 5, 6, 7, 4]
        ):
            bounding_lines.append((tuple(points_2d[i]), tuple(points_2d[j])))

    for start_, end_ in bounding_lines:
        cv2.line(image, start_, end_, (0, 255, 0), 2)

    # 缩小图像尺寸到原来的50%
    # image = cv2.resize(image, (image_width // 2, image_height // 2))

    return image


def main(data_path: str, camera_name: str, index: int = None, interval: int = 100):
    # 加载 JSON 文件

    data_folder = os.path.dirname(os.path.dirname(data_path))

    with open(data_path) as f:
        datas = json.load(f)

    # if index is not None:
    #     datas = datas[index:index+1]

    cv2.namedWindow("3D Bounding Boxes", cv2.WINDOW_NORMAL)  # 创建可调整大小的窗口

    start = True
    scenario = ScenarioObj.from_proto_info(datas)
    cameras = CamerasObj.from_proto_info(datas)
    images = ImagesObj.from_proto_info(datas)

    for timestamp in datas["timestamps_seconds"]:

        image = process_one_frame(timestamp, cameras, images, scenario, camera_name, data_folder)
        cv2.imshow("3D Bounding Boxes", image)  # 显示图像

        if start:
            cv2.waitKey(0)
            start = False

        if cv2.waitKey(interval) & 0xFF == ord('q'):  # 每帧间隔1秒，按'q'退出
            break

    cv2.waitKey(0)
    cv2.destroyAllWindows()


if __name__ == '__main__':
    # # ========== MODE 1: PVBGT ==========
    # # 即 PVB 交付原始数据
    # source = AvailableSource.PVBGT
    # data_path = "/data/e2e/test_uniscene/2024_07_19_10_45_21_j6eGtParser/pvbGt/gt.jsonl"
    # data_path = "/data/e2e/test_uniscene/2024_07_19_22_43_17_j6eGtParser/pvbGt/gt.jsonl"
    # data_path = "/data/e2e/test_uniscene/2024_07_29_08_29_43_j6eGtParser/pvbGt/gt.jsonl"
    # # data_path = "/data/e2e/test_uniscene/2024_09_09_13_05_01_pilotGtParser/pvbGt/gt.jsonl"

    # # 'center_camera_fov120', 'center_camera_fov30',
    # # 'front_camera_fov195', 'left_camera_fov195',
    # # 'left_front_camera', 'left_rear_camera',
    # # 'rear_camera', 'rear_camera_fov195',
    # # 'right_camera_fov195', 'right_front_camera',
    # # 'right_rear_camera'
    # camera_name = "center_camera_fov30"

    # # ========== MODE 2: NUSCENES ==========
    # # 当前指的是通过 uniad_nuscenes_converter 转出的数据
    # # 数据地址
    # # s3://scenex-data-nuscenes.aoss-v2.st-sh-01.sensecoreapi-oss.cn/v1.0-mini
    # source = AvailableSource.NUSCENES
    # # data_path = "/data/sets/nuscenes/nuscenes_infos_temporal_1_info.json"
    # # data_path = "/data/sets/nuscenes/nuscenes_infos_temporal_train.pkl.json"
    # # data_path = "/data/sets/nuscenes/nuscenes_infos_temporal_val.pkl.json"
    # data_path = "/data/nuscene/data/nuscenes_infos_temporal_val.json"

    # # 'CAM_FRONT', 'CAM_FRONT_RIGHT', 'CAM_FRONT_LEFT',
    # # 'CAM_BACK', 'CAM_BACK_LEFT', 'CAM_BACK_RIGHT'
    # camera_name = "CAM_FRONT"

    # ========== MODE 3: UNISCENE ==========

    data_path = '/data/pvbconverter_wenbo/2024_09_02_12_21_40_pilotGtParser/plannerGt/unisceneproto.json'
    camera_name = 'center_camera_fov120'
    main(data_path, camera_name, index=None, interval=100)
