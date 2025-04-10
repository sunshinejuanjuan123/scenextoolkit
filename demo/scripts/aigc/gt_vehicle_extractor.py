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


def process_one_frame(timestamp, cameras: CamerasObj, images: ImagesObj, scenario: ScenarioObj, camera_names: list[str], data_folder, target_folder):

    # ========== CAMERA ==========

    case_name = os.path.basename(data_folder)

    for camera_name in camera_names:
        print(f"Processing {camera_name}...")
        camera = cameras.get_camera_by_name(camera_name)
        # 加载图像
        image_name = images.get_image_by_id_and_timestamp(camera.id, timestamp)
        image = cv2.imread(os.path.join(data_folder, image_name))
        image_height, image_width = image.shape[:2]

        # 遍历每个对象并绘制边界框
        objs = scenario.get_tracks_by_time(timestamp)

        obj_ids = []
        rotated_corners_array = np.zeros((0, 8, 3))
        for obj_id, obj in objs.items():

            actor = obj.get_viewer_actor()
            if not obj.parent._object_type in [1, 4]:  # 只绘制车辆
                continue

            center_ego = np.array([actor.x, actor.y, actor.z])  # 世界坐标中心点

            actor.corner_points *= 1.2  # 扩大边界框

            # 计算 3D 边界框的8个顶点
            rotated_corners = (actor.rotation_matrix @ actor.corner_points.T).T + center_ego  # 旋转并平移到中心点

            obj_ids.append(obj_id)
            rotated_corners_array = np.vstack((rotated_corners_array, rotated_corners.reshape((1, 8, 3))))
        sorted_index = np.argsort(np.hypot(rotated_corners_array[:, :, 0], rotated_corners_array[:, :, 1]).mean(axis=1))  # 按z轴排序

        blank_image = np.zeros((image_height, image_width), dtype=np.uint8)
        for index in sorted_index:
            rotated_corners = rotated_corners_array[index]
            obj_id = obj_ids[index]

            # 将顶点投影到图像平面
            points_2d, _ = project_to_image(rotated_corners, camera.intrinsic_matrix, np.linalg.inv(camera.get_camera_coordinate_extrinsic_camera_to_ego()))

            if points_2d is None:
                continue

            # 在图像上绘制3D边界框
            points_2d = points_2d.astype(int)

            minx, miny = np.min(points_2d, axis=0)
            maxx, maxy = np.max(points_2d, axis=0)
            minx = np.clip(minx, 0, image_width - 1)
            miny = np.clip(miny, 0, image_height - 1)
            maxx = np.clip(maxx, 0, image_width - 1)
            maxy = np.clip(maxy, 0, image_height - 1)
            if (maxx - minx) * (maxy - miny) < 1e4:
                continue

            obj_img = np.zeros_like(blank_image)
            obj_img[miny:maxy, minx:maxx] = 1

            # print(index)
            # cv2.rectangle(image, (minx, miny), (maxx, maxy), 1, -1)
            # image2 = image.copy()
            # image2 = image[::2, ::2]
            # cv2.imshow('image', image2)
            # cv2.waitKey(0)

            filtered = False
            if filtered:
                if (obj_img & blank_image).sum() / obj_img.sum() > 0.2:
                    blank_image[miny:maxy, minx:maxx] = 1
                    continue

                xy_ratio = (maxy - miny) / (maxx - minx)
                if (xy_ratio > 2 or xy_ratio < 0.5) and (miny == 0 or maxy == image_height - 1 or minx == 0 or maxx == image_width - 1):
                    continue
                if (xy_ratio > 4 or xy_ratio < 0.25):
                    continue

                blank_image[miny:maxy, minx:maxx] = 1

            os.makedirs(os.path.join(target_folder, f"vehicle_imgs_{case_name}", str(obj_id)), exist_ok=True)
            cv2.imwrite(os.path.join(target_folder, f"vehicle_imgs_{case_name}", str(obj_id), str(timestamp) + '_' + camera_name + '.png'), image[miny:maxy, minx:maxx])


def main(data_path: str, camera_names: list[str], index: int = None, interval: int = 100):
    # 加载 JSON 文件

    with open(os.path.join(data_path, 'plannerGt/unisceneproto.json')) as f:
        datas = json.load(f)

    scenario = ScenarioObj.from_proto_info(datas)
    cameras = CamerasObj.from_proto_info(datas['cameras'])
    images = ImagesObj.from_proto_info(datas['sensor_frames'])

    for timestamp in datas["timestamps_seconds"]:
        process_one_frame(timestamp, cameras, images, scenario, camera_names, data_path, '/data/vehicles')


if __name__ == '__main__':
    import sys
    if len(sys.argv) > 1:
        data_path = sys.argv[1]
    else:
        data_path = '/data/pvbconverter_wenbo2/2024_11_05_10_08_42_pilotGtParser'
    # camera_names = ['center_camera_fov120', 'center_camera_fov30', 'left_front_camera', 'left_rear_camera',
    #                 'rear_camera', 'right_front_camera', 'right_rear_camera']
    camera_names = ['center_camera_fov120', 'left_front_camera', 'left_rear_camera',
                    'rear_camera', 'right_front_camera', 'right_rear_camera']
    main(data_path, camera_names, index=None, interval=100)
