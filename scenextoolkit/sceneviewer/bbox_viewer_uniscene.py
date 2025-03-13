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
import matplotlib as mpl
import matplotlib.cm as cm

from enum import Enum, unique
from scipy.spatial.transform import Rotation as R

from scenextoolkit.scenequery.elements import Camera as CameraObj
from scenextoolkit.scenequery.elements import Lidar as LidarObj
from scenextoolkit.scenequery.elements import ObjectState as ObjectStateObj
from scenextoolkit.scenequery.elements import Track as TrackObj
from scenextoolkit.scenequery.elements import Scenario as ScenarioObj
from scenextoolkit.scenequery.elements import Cameras as CamerasObj
from scenextoolkit.scenequery.elements import SensorFrames as ImagesObj
from scenextoolkit.sceneviewer.lidar_viewer import load_pcd_data as load_pcd_data
from nuscenes.utils.data_classes import LidarPointCloud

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


def process_one_frame(timestamp, cameras: CamerasObj, images: ImagesObj, scenario: ScenarioObj, camera_name: str, data_folder,nuscenes=False):

    # ========== CAMERA ==========
    camera = cameras.get_camera_by_name(camera_name)

    # 加载图像
    image_name = images.get_image_by_id_and_timestamp(camera.id, timestamp)
    image = cv2.imread(os.path.join('/home/SENSETIME/yuqian/simulation/scenextoolkit/data/v1.0-mini/', image_name))
    # image = cv2.imread(os.path.join(data_folder, image_name))
    image_height, image_width = image.shape[:2]

    bounding_lines = []

    pcd_file = os.path.join('/home/SENSETIME/yuqian/simulation/scenextoolkit/data/v1.0-mini/', images.get_lidar_by_timestamp(timestamp))
    # pcd_file = os.path.join(data_folder, images.get_lidar_by_timestamp(timestamp))

       # 判断文件格式
    pcd=load_pcd_data(pcd_file)
    print(camera._extrinsic_matrix)

    pcd2d, indicate1 = project_to_image(np.array(pcd.points), camera.intrinsic_matrix,
                                        np.linalg.inv(camera.get_camera_coordinate_extrinsic_camera_to_ego()), pcd=True)
    print(camera.get_camera_coordinate_extrinsic_camera_to_ego())
    print(np.linalg.inv(camera.get_camera_coordinate_extrinsic_camera_to_ego())) 
    indicate2 = ((0 <= pcd2d[:, 0]) & (pcd2d[:, 0] < image_width) &
                 (0 <= pcd2d[:, 1]) & (pcd2d[:, 1] < image_height))
    pcd2d = pcd2d[indicate2]

    norm = mpl.colors.Normalize(vmin=0, vmax=100)
    cmap = cm.hot
    m = cm.ScalarMappable(norm=norm, cmap=cmap)
    distances = np.linalg.norm(np.array(pcd.points), axis=1)[indicate1][indicate2]

    pcd2d_color = m.to_rgba(distances)
    for point, color in zip(pcd2d, pcd2d_color):
        cv2.circle(image, tuple(point.astype(int)), 1, color=tuple(color[:3] * 255), thickness=1)

    # 遍历每个对象并绘制边界框
    for obj_id, obj in scenario.get_tracks_by_time(timestamp).items():

        actor = obj.get_viewer_actor()

        center_ego = np.array([actor.x, actor.y, actor.z])  # 世界坐标中心点

        center_ego_h = np.array([actor.x, actor.y, actor.z, 1])


        # 计算 3D 边界框的8个顶点
        rotated_corners = (actor.rotation_matrix @ actor.corner_points.T).T + center_ego  # 旋转并平移到中心点
        # 将顶点投影到图像平面
        points_2d, _ = project_to_image(rotated_corners, camera.intrinsic_matrix, np.linalg.inv(camera.get_camera_coordinate_extrinsic_camera_to_ego()))
        # points_2d, _ = project_to_image(rotated_corners, camera.intrinsic_matrix, camera.extrinsic_matrix)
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


def main(data_path: str, camera_name: str, output_video_path: str, index: int = None, interval: int = 100):
    # 加载 JSON 文件

    data_folder = os.path.dirname(os.path.dirname(data_path))

    with open(data_path) as f:
        datas = json.load(f)

    # if index is not None:
    #     datas = datas[index:index+1]

    cv2.namedWindow("3D Bounding Boxes", cv2.WINDOW_NORMAL)  # 创建可调整大小的窗口
    start = True
    scenario = ScenarioObj.from_proto_info(datas)
    cameras = CamerasObj.from_proto_info(datas['cameras'])
    images = ImagesObj.from_proto_info(datas['sensor_frames'])
    first_frame = process_one_frame(datas["timestamps_seconds"][0], cameras, images, scenario, camera_name, data_folder)
    image_height, image_width = first_frame.shape[:2]

    # 设置视频输出格式：文件名、编码格式、帧率和分辨率
    fourcc = cv2.VideoWriter_fourcc(*'XVID')  # 或者选择其他编码（例如 'MJPG'、'MP4V'等）
    video_writer = cv2.VideoWriter(output_video_path, fourcc, 20.0, (image_width, image_height))  # 20.0 是帧率

    for timestamp in datas["timestamps_seconds"]:

        image = process_one_frame(timestamp, cameras, images, scenario, camera_name, data_folder)
        cv2.imshow("3D Bounding Boxes", image)  # 显示图像
        video_writer.write(image)
        if start:
            cv2.waitKey(0)
            start = False

        if cv2.waitKey(interval) & 0xFF == ord('q'):  # 每帧间隔1秒，按'q'退出
            break
    video_writer.release()
    cv2.waitKey(0)
    cv2.destroyAllWindows()


if __name__ == '__main__':

    # data_path = '/home/SENSETIME/yuqian/simulation/scenextoolkit/data/2024_07_05_14_59_49_j6eGtParser/plannerGt/unisceneproto.json'
    # camera_name = 'rear_camera'
    data_path = '/home/SENSETIME/yuqian/simulation/scenextoolkit/data/uniscenes/nuscenes_v1.0-mini_fcbccedd61424f1b85dcbf8f897f9754/plannerGt/unisceneproto.json'
    camera_name = 'CAM_FRONT'
    main(data_path, camera_name, index=None, interval=100,output_video_path='/home/SENSETIME/yuqian/simulation/output_bbox.avi')
