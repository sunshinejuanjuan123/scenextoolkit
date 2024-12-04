#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author:
@Date: 2024-12-04 16:01:57
@Desc: 

在这个notebook中，我们会记录 如何 从 pvbparser 中 主车状态，然后存储到 gt中去

1. 获取 gt真值
2. 将 gt 真值 转换成 uniad格式
3. 从 datapro pvbparser中获取到 对应时刻的 主车状态
4. 存储 meta_json
5. 将对应的imgs+lidar进行存储

"""

import os
import numpy as np
import pandas as pd

from scenextoolkit.utils.file import load_jsonl, save_json
from scenextoolkit.utils.time_utils import get_beijing_mstimestamp_from_gpsstr, get_datetime_from_mstimestamp, get_yaw_from_azimuth


CAMERA_LIST = [
    "center_camera_fov30", "center_camera_fov120", "front_camera_fov195", "left_camera_fov195",
    "left_front_camera", "left_rear_camera", "rear_camera_fov195", "rear_camera",
    "right_camera_fov195", "right_front_camera", "right_rear_camera"
]

VEHICLE_WLH_DICT = {
    "A02-548": [1.842, 4.928, 1.528],
    "A02-528": [1.842, 4.928, 1.528],
    "A02-048": [1.842, 4.928, 1.528],
    "default": [1.842, 4.928, 1.528]
}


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

        # t = Transform(*llh)

        # pose_enu = np.eye(4)
        # pose_enu[:3, :3] = np.array(R.from_euler("xyz", rpy, degrees=False).as_matrix()).reshape(
        #     (3, 3))
        # pose_enu[:3, 3] = np.array(t.LLH2ENU(llh))
        # lidar2enu = pose_enu @ lidar2ego
        # rpy = R.from_matrix(lidar2enu[:3, :3]).as_euler("xyz", degrees=False)
        # llh = t.ENU2LLH(lidar2enu[:3, 3])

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
            "gt_boxes":
            [[*obj_dict["bbox3d"][:6], obj_dict["bbox3d"][-1]]
                for obj_dict in line_data["Objects"]] if line_data["Objects"] is not None else [],
            "gt_names":
            [obj_dict["label"]
                for obj_dict in line_data["Objects"]] if line_data["Objects"] is not None else [],
            "gt_velocity": [obj_dict["velocity"]
                            for obj_dict in line_data["Objects"]] if line_data["Objects"]
            is not None else [] if line_data["Objects"] is not None else [],
            "gt_inds":
            [obj_dict["id"]
                for obj_dict in line_data["Objects"]] if line_data["Objects"] is not None else [],
            "visible":
            [not obj_dict["attribute"]["SHIELD"]
                for obj_dict in line_data["Objects"]] if line_data["Objects"] is not None else [],
            "attributes":
            [obj_dict["attribute"]
                for obj_dict in line_data["Objects"]] if line_data["Objects"] is not None else [],
        },
        "ego": {
            "sdc_wlh":
            VEHICLE_WLH_DICT[line_data["vehicle_id"]]
            if line_data["vehicle_id"] in VEHICLE_WLH_DICT else VEHICLE_WLH_DICT["default"],
            "sdc_velocity":
            gps_info["velocity"],
            "sdc_acceleration":
            None,
            "sdc_angularVelocity":
            None,
            "sdc_throttle":
            None,
            "sdc_brake":
            None,
            "sdc_steer":
            None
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


def process_one_scene(csv_path, anno_path, save_path):
    """获取meta_json，然后从中得到inspva的路径，然后得到inspva的数据"""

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
            # print("timestamp: ", timestamp)
            # print("find timestemp: ", min_timestamp)
            # print('anno_path: ', anno_path)
            # print('scene_path: ', scene_path)
            # print(f"velocity not match: {gps_enu_velocity} vs {line_enu_velocity}")
            continue

        # 解析 meta_json数据
        e2e_frame_json = convert_to_e2e_format(frame_data, gps_data)

        # 存储 meta_json  通过aoss_client存储
        if e2e_frame_json is None:
            continue

        save_clip_path = os.path.join(save_path, e2e_frame_json["meta_info"]["vehicle_id"],  e2e_frame_json["meta_info"]["case_name"])
        if not os.path.exists(save_clip_path):
            os.makedirs(save_clip_path)

        # save ese_frame_json into temp_dir
        frame_tmp_path = os.path.join(save_clip_path, f"{e2e_frame_json['meta_info']['timestamp']}.json")

        save_json(frame_tmp_path, e2e_frame_json)


if __name__ == "__main__":

    root_path = "/data/e2e/step_00000014_rank_00_b0_originalinfo_0"

    save_path = os.path.join(root_path, "data")
    csv_path = os.path.join(root_path, "bynav_inspva.csv")
    anno_path = os.path.join(root_path, "gt.jsonl")

    process_one_scene(csv_path, anno_path, save_path)
