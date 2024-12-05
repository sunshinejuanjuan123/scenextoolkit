#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2024/12/04 17:39:50
@Desc:

'''

import os
import numpy as np
import pandas as pd

from PIL import Image

from scenextoolkit.utils.file_utils import load_jsonl, save_json
from scenextoolkit.utils.time_utils import get_beijing_mstimestamp_from_gpsstr, get_datetime_from_mstimestamp, get_yaw_from_azimuth
from scenextoolkit.utils.proto_utils import get_params_from_intrinsic_matrix, get_extrinsics_params_from_matrix

# CAMERA_LIST = ["center_camera_fov30", "center_camera_fov120", "front_camera_fov195",\
#                 "left_camera_fov195", "left_front_camera", "left_rear_camera",\
#                 "rear_camera_fov195", "rear_camera", "right_camera_fov195",\
#                 "right_front_camera", "right_rear_camera"]

VEHICLE_WLH_DICT = {"A02-548": [1.842, 4.928, 1.528], "A02-528": [1.842, 4.928, 1.528], \
                    "A02-048": [1.842, 4.928, 1.528], "default": [1.842, 4.928, 1.528]}


def calculate_body_velocity(global_velocity, roll, pitch, yaw):
    """
    将全局速度转换为车体坐标系速度（纵向、横向、垂直分量）
    :param global_velocity: [v_x, v_y, v_z] 全局速度分量
    :param roll: 横滚角（单位：弧度）
    :param pitch: 俯仰角（单位：弧度）
    :param yaw: 偏航角（单位：弧度）
    :return: [v_longitudinal, v_lateral, v_vertical] 车体速度分量
    """
    # 定义旋转矩阵
    R_x = np.array([[1, 0, 0], [0, np.cos(roll), -np.sin(roll)], [0, np.sin(roll), np.cos(roll)]])

    R_y = np.array([[np.cos(pitch), 0, np.sin(pitch)], [0, 1, 0], [-np.sin(pitch), 0, np.cos(pitch)]])

    R_z = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])

    # 综合旋转矩阵
    R = R_z @ R_y @ R_x

    # 速度转换
    body_velocity = np.dot(R.T, global_velocity)

    return body_velocity


def parser_ego_state_fro_csv(csv_data):
    """从csv中解析出 ego_state:
    llh: 经纬度坐标
    velocity: 速度  主车坐标系下的速度
    pose: 姿态   rpy

    # 输入:
    gps_time gps_seconds lat(deg) log(deg) alt(m) vn(m/s) ve(m/s) vu(m/s) roll(rad) pitch(rad) yaw(rad) ins_status
    2024-07-13 22:33:15.999	1405377196	31.3387170523599	121.264591442037	14.4772086059675	-5.41583843143189	3.5905701480687	-0.00550986510367	0.022241010065712	0.013127746162564	2.54428185801468	INS_SOLUTION_GOOD
    """
    result = {}

    for i in range(1, len(csv_data)):
        timestammp = get_beijing_mstimestamp_from_gpsstr(csv_data["gps_time"][i])
        llh = [csv_data["log(deg)"][i], csv_data["lat(deg)"][i], csv_data["alt(m)"][i]]
        enu_velocity = [csv_data["ve(m/s)"][i], csv_data["vn(m/s)"][i], csv_data["vu(m/s)"][i]]
        rpy = [csv_data["roll(rad)"][i], csv_data["pitch(rad)"][i], csv_data["yaw(rad)"][i]]
        rpy[-1] = get_yaw_from_azimuth(rpy[-1])
        velocity = calculate_body_velocity(enu_velocity, rpy[0], rpy[1], rpy[2])

        result[timestammp] = {
            "llh": list(llh),
            "velocity": list(velocity),  # 无需转换
            "enu_velocity": list(enu_velocity),  # 无需转换
            "pose": list(rpy)
        }
    return result


def convert_to_e2e_format(line_data, gps_info):
    """将line_data 转换成 e2e的格式, 并加入 gps_info,
    同时获取 所有sensors存储位置（方便存储）
    bbox_index: 记录每一个bbox对应的 number index
    """

    timmestamp_str = get_datetime_from_mstimestamp(int(line_data["timestamp"] / 1e6))
    camera_list = list(line_data["sensors"]["cameras"].keys())
    lidar_list = list(line_data["sensors"]["lidar"].keys())

    e2e_result = {
        "meta_info": {
            "sensor2lidar": {
                cam: np.linalg.inv(line_data["sensors"]["cameras"][cam]["extrinsic"]).tolist()
                for cam in camera_list
            },
            "sensor2img": {
                cam: line_data["sensors"]["cameras"][cam]["camera_intrinsic"]
                for cam in camera_list
            },
            "cam_path": {
                cam: os.path.join("parsed_data", "cameras", cam, timmestamp_str + ".jpg")
                for cam in camera_list
            },
            "lidar_path": {
                lidar: os.path.join("parsed_data", "lidars", lidar, timmestamp_str + ".pcd")
                for lidar in lidar_list
            },
            "timestamp": timmestamp_str,
            "ex2ey": np.identity(4).tolist(),
            "ego2lidar": np.identity(4).tolist(),
            "lidar2global": line_data["ego2global_transformation_matrix"],
            "vehicle_id": line_data["vehicle_id"],
            "case_name": line_data["case_name"],
            "lidar_pose": [*gps_info["llh"], *gps_info["pose"]],
            "scene_name": f"{timmestamp_str}_shanghai_{line_data['vehicle_id']}"
        },
        "detection_info": {
            "gt_boxes": [[*obj_dict["bbox3d"][:6], obj_dict["bbox3d"][-1]] for obj_dict in line_data["Objects"]] if line_data["Objects"] is not None else [],
            "gt_names": [obj_dict["label"] for obj_dict in line_data["Objects"]] if line_data["Objects"] is not None else [],
            "gt_velocity": [obj_dict["velocity"] for obj_dict in line_data["Objects"]] if line_data["Objects"] is not None else [] if line_data["Objects"] is not None else [],
            "gt_inds": [obj_dict["id"] for obj_dict in line_data["Objects"]] if line_data["Objects"] is not None else [],
            "visible": [not obj_dict["attribute"]["SHIELD"] for obj_dict in line_data["Objects"]] if line_data["Objects"] is not None else [],
            "attributes": [obj_dict["attribute"] for obj_dict in line_data["Objects"]] if line_data["Objects"] is not None else [],
        },
        "ego": {
            "sdc_wlh": VEHICLE_WLH_DICT[line_data["vehicle_id"]] if line_data["vehicle_id"] in VEHICLE_WLH_DICT else VEHICLE_WLH_DICT["default"],
            "sdc_velocity": gps_info["velocity"],
            "sdc_acceleration": None,
            "sdc_angularVelocity": None,
            "sdc_throttle": None,
            "sdc_brake": None,
            "sdc_steer": None
        },
        "mapping": {},
        "scene_tags": None,
    }

    # sensor_path_dict = {}  # 从 原始路径 到 存储路径的映射  （都是相对路径）

    # for cam in camera_list:
    #     src_path = line_data["sensors"]["cameras"][cam]["data_path"]
    #     sensor_path_dict[src_path] = e2e_result["meta_info"]["cam_path"][cam]

    # for lidar in lidar_list:
    #     src_path = line_data["sensors"]["lidar"][lidar]["data_path"]
    #     sensor_path_dict[src_path] = e2e_result["meta_info"]["lidar_path"][lidar]

    return e2e_result


def process_one_scene_papgt2uniscene(root_path):
    """获取meta_json，然后从中得到inspva的路径，然后得到inspva的数据"""
    parser_path = os.path.join(root_path, "pilotGtParser")
    pvb_path = os.path.join(root_path, "pvbGt")
    csv_path = os.path.join(parser_path, "ved", "bynav_inspva.csv")
    anno_path = os.path.join(pvb_path, "gt.jsonl")
    save_path = os.path.join(root_path, "e2e_data.json")

    data_dict = {}
    data_dict["scenario_id"] = root_path.split("/")[-1]
    data_dict["sdc_track_index"] = 0
    data_dict["data_source"] = "pvbGt"
    data_dict["cordinate_system"] = 1  # enu
    data_dict["crs"] = 1  # WGS84
    data_dict["tracks"] = {}
    data_dict["ego_status"] = []
    data_dict["timestamps_seconds"] = []
    data_dict["sensor_frames"] = []

    init = False

    csv_data = pd.read_csv(csv_path)
    anno_gts = load_jsonl(anno_path)

    # 获取索引
    gps_result = parser_ego_state_fro_csv(csv_data)

    # 将 每个 anno_gt 找到 csv_data 中的 最近的时间戳
    timestamp_np = np.array(list(gps_result.keys()))

    for frame_data in anno_gts:
        timestamp = int(frame_data["timestamp"] / 1e6)

        # 找到最近的时间戳
        timestamp_diff = np.abs(timestamp_np - timestamp)
        min_index = timestamp_diff.argmin()
        min_timestamp = timestamp_np[min_index]
        gps_data = gps_result[min_timestamp]

        # 检查 velocity 是否 相近
        gps_enu_velocity = gps_data["enu_velocity"]
        line_enu_velocity = frame_data["ego_velocity"]

        if abs(gps_enu_velocity[0] - line_enu_velocity[0]) > 1 or abs(gps_enu_velocity[1] - line_enu_velocity[1]) > 1:
            continue

        if not init:
            # 使用第一帧信息进行初始化
            init = True
            data_dict["enu_origin"] = gps_data["llh"]
            # 相机外参使用自车坐标系而不是相机坐标系
            data_dict["cameras"] = {}
            for i, (cam_name, cam_info) in enumerate(frame_data["sensors"]["cameras"].items()):
                cam_dict = {}
                cam_dict["camera_id"] = i
                cam_dict["camera_name"] = cam_name
                cam_dict["camera_model"] = "PINHOLE" if not "fov195" in cam_name else "FISHEYE"
                img = Image.open(os.path.join(pvb_path, cam_info["data_path"]))
                cam_dict["width"] = img.size[0]
                cam_dict["height"] = img.size[1]
                cam_dict["intrinsic"] = get_params_from_intrinsic_matrix(cam_info["camera_intrinsic"])
                cam_dict["intrinsic"]["distortion"] = np.array(cam_info["camera_dist"]).flatten().tolist()
                # pvb world2cam => cam2world under cam => cam2world under ego
                extrinsics = np.identity(4)
                cam_info["extrinsic"] = np.array(cam_info["extrinsic"])
                cam_info["extrinsic"] = np.linalg.inv(cam_info["extrinsic"])
                extrinsics[:3, :3] = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]]) @ cam_info["extrinsic"][:3, :3]
                extrinsics[:3, 3] = cam_info["extrinsic"][:3, 3]
                cam_dict["extrinsic"] = get_extrinsics_params_from_matrix(extrinsics)
                # cam_dict["extrinsic_matrix"] = extrinsics.tolist()
                data_dict["cameras"][cam_name] = cam_dict
            # process lidar
            data_dict["lidars"] = {}
            for i, (lidar_name, lidar_info) in enumerate(frame_data["sensors"]["lidar"].items()):
                lidar_dict = {}
                lidar_dict["lidar_id"] = i
                lidar_dict["lidar_name"] = lidar_name
                data_dict["lidars"][lidar_name] = lidar_dict

    data_dict["cameras"] = list(data_dict["cameras"].values())
    data_dict["lidars"] = list(data_dict["lidars"].values())
    data_dict["tracks"] = list(data_dict["tracks"].values())

    save_json(save_path, data_dict)


if __name__ == "__main__":

    root_path = "/data/pvbconverter_test/uniscene"

    # sequential processing for testing

    for case in os.listdir(root_path):
        if os.path.isdir(os.path.join(root_path, case)):

            print("Processing:", case)

            process_one_scene_papgt2uniscene(os.path.join(root_path, case))
