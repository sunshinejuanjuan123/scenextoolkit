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
import json

from enum import Enum
from PIL import Image
from scipy.spatial.transform import Rotation
from mapxtoolkit.utils.transform import Transform

from scenextoolkit.utils.log import get_uniscene_logger
from scenextoolkit.utils.file import load_jsonl, save_json, load_json
from scenextoolkit.utils.time import get_beijing_mstimestamp_from_gpsstr, get_datetime_from_mstimestamp, get_yaw_from_azimuth
from scenextoolkit.utils.proto import pvb_intrinsics_matrix_to_params, pvb_extrinsics_matrix_to_params, pvb_label_to_type, list_to_point, list_to_quaternion
from scenextoolkit.config.sceneconverter import PapGt2UnisceneConfig
from scenextoolkit.utils.miner import generate_e2e_uniscene as mining
# from scenextoolkit.sceneconverter.uniscene2detr3d import proc_one_case_pvbgt2detr3d, dump_train_json_local
from scenextoolkit.utils.exception import exception_handler
from scenextoolkit.scenequery.elements import Camera
from scenextoolkit.utils.distortion_mask import generate_dist_mask


def calculate_body_velocity(global_velocity: np.ndarray, roll: float, pitch: float, yaw: float):
    """
    将全局速度转换为车体坐标系速度（纵向、横向、垂直分量）
    :param global_velocity: [v_x, v_y, v_z] 全局速度分量
    :param roll: 横滚角（单位：弧度）
    :param pitch: 俯仰角（单位：弧度）
    :param yaw: 偏航角（单位：弧度）
    :return: [v_longitudinal, v_lateral, v_vertical] 车体速度分量
    """
    # 定义旋转矩阵
    R_x = np.array([[1, 0, 0], [0, np.cos(roll), -np.sin(roll)],
                   [0, np.sin(roll), np.cos(roll)]])

    R_y = np.array([[np.cos(pitch), 0, np.sin(pitch)], [
                   0, 1, 0], [-np.sin(pitch), 0, np.cos(pitch)]])

    R_z = np.array([[np.cos(yaw), -np.sin(yaw), 0],
                   [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])

    # 综合旋转矩阵
    R = R_z @ R_y @ R_x

    # 速度转换
    body_velocity = np.dot(R.T, global_velocity)

    return body_velocity


def parser_ego_state_fro_csv(csv_data: pd.DataFrame, use_GCJ02: bool = False):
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
        if PapGt2UnisceneConfig.USE_AZIMUTH:
            rpy[-1] = get_yaw_from_azimuth(rpy[-1])
        velocity = calculate_body_velocity(enu_velocity, rpy[0], rpy[1], rpy[2])

        result[timestammp] = {
            "llh": Transform().WGS2GCJ(list(llh)) if use_GCJ02 else list(llh),
            "velocity": list(velocity),  # 无需转换
            "enu_velocity": list(enu_velocity),  # 无需转换
            "pose": list(rpy)
        }
    return result


def parser_ego_state_fro_csv_slam(csv_data: pd.DataFrame, use_GCJ02: bool = False):
    """从csv中解析出 ego_state:
    llh: 经纬度坐标
    velocity: 速度  主车坐标系下的速度
    pose: 姿态   rpy

    # 输入:
    timestamp, lat, lon, height, roll, pitch, yaw
    1743669362227354480	31.3387170523599 121.264591442037 14.4772086059675 0.022241010065712 0.013127746162564 2.54428185801468
    """
    result = {}

    for i in range(1, len(csv_data)):
        timestammp = csv_data["timestamp"][i] // int(1e6)
        llh = [csv_data["lon"][i], csv_data["lat"][i], csv_data["height"][i]]
        enu_velocity = [.0, .0, .0]
        rpy = [csv_data["roll"][i], csv_data["pitch"][i], csv_data["yaw"][i]]
        velocity = calculate_body_velocity(enu_velocity, rpy[0], rpy[1], rpy[2])

        result[timestammp] = {
            "llh": Transform().WGS2GCJ(list(llh)) if use_GCJ02 else list(llh),
            "velocity": list(velocity),  # 无需转换
            "enu_velocity": list(enu_velocity),  # 无需转换
            "pose": list(rpy)
        }
    return result


def papgt_sensor_info_init(data_dict: dict, pvb_path: str, frame_data: dict):
    """初始化传感器信息"""
    # 相机外参使用自车坐标系而不是相机坐标系
    data_dict["cameras"] = {}
    for i, (cam_name, cam_info) in enumerate(frame_data["sensors"]["cameras"].items()):

        if PapGt2UnisceneConfig.IS_PRELABEL:
            cam_info["data_path"] = os.path.join(*cam_info["data_path"].split("/")[-3:])

        folder = "/".join(os.path.join(pvb_path, cam_info["data_path"]).split("/")[:-1])

        img = Image.open(os.path.join(folder, os.listdir(folder)[0]))

        cam_obj = Camera.from_pvbgt(i, cam_name, cam_info, img.size[0], img.size[1])

        data_dict["cameras"][cam_name] = cam_obj.get_proto_info()

    # process lidar
    data_dict["lidars"] = {}
    for i, (lidar_name, lidar_info) in enumerate(frame_data["sensors"]["lidar"].items()):
        lidar_dict = {}
        lidar_dict["lidar_id"] = i
        lidar_dict["lidar_name"] = lidar_name
        lidar_dict["extrinsic"] = {"translation": {"x": 0, "y": 0, "z": 0},
                                   "rotation": {"w": 1, "x": 0, "y": 0, "z": 0}}
        data_dict["lidars"][lidar_name] = lidar_dict

    return data_dict


def papgt_sensor_frame_extract(data_dict: dict, frame_data: dict, sensor_frame_id: int, timestamp_uni: float):
    """提取每一帧的传感器数据"""
    sensor_frame = {}
    sensor_frame["frame_id"] = sensor_frame_id
    sensor_frame["timestamp"] = timestamp_uni
    sensor_frame["camera_data"] = []
    for cam in frame_data["sensors"]["cameras"].keys():
        cam_obj = Camera.from_pvbgt(data_dict["cameras"][cam]["camera_id"], cam, frame_data["sensors"]["cameras"][cam],
                                    data_dict["cameras"][cam]["width"], data_dict["cameras"][cam]["height"])
        if PapGt2UnisceneConfig.IS_PRELABEL:
            frame_data["sensors"]["cameras"][cam]["data_path"] = os.path.join(*frame_data["sensors"]["cameras"][cam]["data_path"].split("/")[-3:])

        sensor_frame["camera_data"].append({"sensor_id": data_dict["cameras"][cam]["camera_id"],
                                            "file_path": os.path.join("pvbGt", frame_data["sensors"]["cameras"][cam]["data_path"]),
                                            "camera": cam_obj.get_proto_info()})
    sensor_frame["lidar_data"] = []
    for lidar in frame_data["sensors"]["lidar"].keys():
        if PapGt2UnisceneConfig.IS_PRELABEL:
            frame_data["sensors"]["lidar"][lidar]["data_path"] = os.path.join(*frame_data["sensors"]["lidar"][lidar]["data_path"].split("/")[-3:])

        sensor_frame["lidar_data"].append({"sensor_id": data_dict["lidars"][lidar]["lidar_id"],
                                           "file_path": os.path.join("pvbGt", frame_data["sensors"]["lidar"][lidar]["data_path"])})
    data_dict["sensor_frames"].append(sensor_frame)


def papgt_flow_frame_extract(data_dict: dict, frame_data: dict, timestamp_uni: float, gps_data: dict, sdc_track_index: int, t: Transform):
    """处理自车及交通流数据"""
    # update ego信息
    ego_frame = {}
    ego_frame["ego_position"] = list_to_point(t.LLH2ENU(gps_data["llh"]))
    ego_frame["ego_velocity"] = list_to_point(gps_data["enu_velocity"])
    ego_frame["ego_acceleration"] = list_to_point(np.zeros(3))
    ego_frame["timestamp"] = timestamp_uni
    ego_frame["gps_position"] = {
        "longitude": gps_data["llh"][0],
        "latitude": gps_data["llh"][1],
        "elevation": gps_data["llh"][2]
    }
    ego_frame["ego_orientation"] = list_to_quaternion(Rotation.from_euler("xyz", gps_data["pose"], False).as_quat())
    data_dict["ego_status"].append(ego_frame)

    ego_position = t.LLH2ENU(gps_data["llh"])
    ego_velocity = np.array(gps_data["enu_velocity"])
    ego_quaternion = Rotation.from_euler("xyz", gps_data["pose"], False).as_quat()

    ego_matrix = np.identity(4)
    ego_matrix[:3, 3] = ego_position
    ego_matrix[:3, :3] = Rotation.from_quat(ego_quaternion).as_matrix()

    obj_frame = {}
    obj_frame["timestamp"] = timestamp_uni
    obj_frame["center_x"] = ego_position[0]
    obj_frame["center_y"] = ego_position[1]
    obj_frame["center_z"] = ego_position[2]
    obj_frame["length"] = PapGt2UnisceneConfig.SDC_SHAPE_DIMENSIONS["length"]
    obj_frame["width"] = PapGt2UnisceneConfig.SDC_SHAPE_DIMENSIONS["width"]
    obj_frame["height"] = PapGt2UnisceneConfig.SDC_SHAPE_DIMENSIONS["height"]
    obj_frame["heading"] = gps_data["pose"][2]
    obj_frame["velocity_x"] = ego_velocity[0]
    obj_frame["velocity_y"] = ego_velocity[1]
    obj_frame["acceleration_x"] = 0
    obj_frame["acceleration_y"] = 0
    obj_frame["valid"] = True
    obj_frame["position_from_ego"] = list_to_point(np.zeros(3))
    obj_frame["velocity_from_ego"] = list_to_point(np.zeros(3))
    obj_frame["heading_from_ego"] = 0
    obj_frame["pvb_attributes"] = "{}"
    obj_frame["quaternion"] = list_to_quaternion(Rotation.from_euler("xyz", gps_data["pose"], False).as_quat())

    data_dict["tracks"][sdc_track_index]["object_states"].append(obj_frame)

    # update 环境车信息
    for obj in frame_data["Objects"]:
        if not obj["id"] in data_dict["tracks"]:
            object_type = obj["label"]
            data_dict["tracks"][obj["id"]] = {"object_id": obj["id"], "object_states": [],
                                              "object_type": pvb_label_to_type(object_type).value,
                                              "agent_quality": PapGt2UnisceneConfig.AGENT_QUALITY,
                                              "roads_on_route": [],
                                              "pvb_label": object_type,
                                              "obj_color_name": "UNKNOWN",
                                              "obj_color_hex": "UNKNOWN",
                                              "obj_asset": "UNKNOWN",
                                              }

        px, py, pz, l, w, h, er, ep, ey = obj["bbox3d"]
        obj_velocity_odom = obj["velocity"]
        obj_velocity = np.dot(ego_matrix[:3, :3], obj_velocity_odom)
        obj_matrix_odom = np.identity(4)
        obj_matrix_odom[:3, 3] = [px, py, pz]
        obj_matrix_odom[:3, :3] = Rotation.from_euler("xyz", [er, ep, ey], False).as_matrix()
        obj_matrix = np.dot(ego_matrix, obj_matrix_odom)
        px, py, pz = obj_matrix[:3, 3]
        er, ep, ey = Rotation.from_matrix(obj_matrix[:3, :3]).as_euler("xyz", False)
        l, w, h = l, w, h
        obj_frame = {}

        obj_frame["timestamp"] = timestamp_uni
        obj_frame["center_x"] = px
        obj_frame["center_y"] = py
        obj_frame["center_z"] = pz
        obj_frame["length"] = l
        obj_frame["width"] = w
        obj_frame["height"] = h
        obj_frame["heading"] = ey
        obj_frame["velocity_x"] = obj_velocity[0]
        obj_frame["velocity_y"] = obj_velocity[1]
        obj_frame["acceleration_x"] = 0
        obj_frame["acceleration_y"] = 0
        obj_frame["valid"] = True
        obj_frame["position_from_ego"] = list_to_point(np.dot(np.linalg.inv(ego_matrix), np.array([px, py, pz, 1]))[:3])
        obj_frame["velocity_from_ego"] = list_to_point(np.dot(np.linalg.inv(ego_matrix[:3, :3]), np.array(obj_velocity)))
        obj_frame["heading_from_ego"] = ey - Rotation.from_quat(ego_quaternion).as_euler("xyz", False)[2]
        obj_frame["pvb_attributes"] = json.dumps(obj["attribute"])
        obj_frame["quaternion"] = list_to_quaternion(Rotation.from_euler("xyz", [er, ep, ey], False).as_quat())
        data_dict["tracks"][obj["id"]]["object_states"].append(obj_frame)


#############################################
# 缺少字段
# Scenario: tracks_to_predict objects_of_interest city dynamic_map_states
# Track: destination roads_on_route vehicle_light_statu vehicle_door_statu
# EgoObjectState: 油刹转 ego_acceleration gear ego_vehicle_light takeover
##############################################

from shapely.geometry import Point, Polygon


@exception_handler
def process_one_scene_papgt2uniscene(root_path: str, s3_path: str = "", anno_slice=slice(0, None), boundary=None):

    try:
        # if "_convert_failure" in root_path:
        #     new_path = root_path.replace("_convert_failure", "")
        #     os.rename(root_path, new_path)
        #     root_path = new_path
        # else:
        #     return

        """获取meta_json，然后从中得到inspva的路径，然后得到inspva的数据"""
        logger = get_uniscene_logger(root_path)

        parser_path = os.path.join(root_path, "pilotGtParser")
        pvb_path = os.path.join(root_path, "pvbGt")

        if os.path.exists(os.path.join(parser_path, "ved", "slam_pose.csv")) and PapGt2UnisceneConfig.USE_LIDAR_POSE == True:
            logger.info("using slam pose")
            csv_path = os.path.join(parser_path, "ved", "slam_pose.csv")
            csv_data = pd.read_csv(csv_path)
            # 获取索引
            gps_result = parser_ego_state_fro_csv_slam(csv_data)
        else:
            logger.info("using bynav_inspva")
            csv_path = os.path.join(parser_path, "ved", "bynav_inspva.csv")
            csv_data = pd.read_csv(csv_path)
            # 获取索引
            gps_result = parser_ego_state_fro_csv(csv_data)

        anno_path = os.path.join(pvb_path, "gt.jsonl")
        save_path = os.path.join(root_path, "plannerGt", "unisceneproto.json")

        sensor_frame_id = 0

        data_dict = {}
        data_dict["scenario_id"] = root_path.split("/")[-1]
        data_dict["sdc_track_index"] = PapGt2UnisceneConfig.SDC_TRACK_INDEX
        sdc_track_index = data_dict["sdc_track_index"]
        data_dict["data_source"] = "pvbGt"
        data_dict["coordinate_system"] = PapGt2UnisceneConfig.COORDINATE_SYSTEM
        data_dict["crs"] = PapGt2UnisceneConfig.CRS
        data_dict["tracks"] = {}
        data_dict["ego_status"] = []
        data_dict["timestamps_seconds"] = []
        data_dict["sensor_frames"] = []

        init = False

        anno_gts = load_jsonl(anno_path)

        if anno_slice is not None:
            anno_gts = anno_gts[anno_slice]

        # 将 每个 anno_gt 找到 csv_data 中的 最近的时间戳
        timestamp_np = np.array(list(gps_result.keys()))

        # gcj_bourderline = [[121.174488656357383, 31.266998079785207], [121.178476815330185, 31.270781226178375], [121.180197197632197, 31.268749307750067], [
        #     121.177538424983666, 31.263936694815648], [121.176318517533161, 31.263909957391526], [121.174504296196503, 31.266957974947299], [121.174488656357383, 31.266998079785207]]
        # wgs_bourderline = [Transform().GCJ2WGS(llh + [0]) for llh in gcj_bourderline]
        if not boundary == None:
            wgs_polygon = Polygon(boundary)

        for frame_data in anno_gts:

            if "valid" in frame_data and not frame_data["valid"]:
                continue
            if frame_data["timestamp"] < int(1e18):
                frame_data["timestamp"] *= int(1e6)

            timestamp = int(frame_data["timestamp"] / 1e6)

            # 找到最近的时间戳
            timestamp_diff = np.abs(timestamp_np - timestamp)
            min_index = timestamp_diff.argmin()
            min_timestamp = timestamp_np[min_index]
            gps_data = gps_result[min_timestamp]

            # 检查 velocity 是否 相近
            gps_enu_velocity = gps_data["enu_velocity"]
            line_enu_velocity = frame_data["ego_velocity"]
            if np.linalg.norm(np.array(gps_enu_velocity) - np.array(line_enu_velocity)) > PapGt2UnisceneConfig.SPEED_ERR_THRESHOLD or timestamp_diff.min() > 300:
                logger.info("skip frame" + repr(gps_enu_velocity) + repr(line_enu_velocity))
                continue

            wgs_llh = Point(gps_data["llh"])
            if not boundary == None:
                if not wgs_polygon.contains(wgs_llh):
                    logger.info("skip frame out of bourder")
                    continue
            # 按需跳过静止帧
            if not boundary == None and (frame_data["ego_velocity"][0]**2 + frame_data["ego_velocity"][1]**2) ** 0.5 < 1.0:
                logger.info("skip frame freezing")
                continue

            timestamp_uni = frame_data["timestamp"] / 1e9 if frame_data["timestamp"] > int(1e18) else int(frame_data["timestamp"] / 1e3)

            if not init:
                # 使用第一帧信息进行初始化
                init = True
                # t = Transform(*gps_data["llh"])
                # use clip_map enu_origin
                clipmap_file = os.path.join(parser_path, "clip_hdmap.json")
                if os.path.exists(clipmap_file):
                    enu_origin = load_json(clipmap_file)["value0"]["header"]["origin"]
                    data_dict["enu_origin"] = {
                        "longitude": enu_origin["lon"],
                        "latitude": enu_origin["lat"],
                        "elevation": enu_origin["height"]
                    }
                    t = Transform(origin_lon=enu_origin["lon"], origin_lat=enu_origin["lat"], origin_height=enu_origin["height"])
                else:
                    enu_origin = [gps_data["llh"][0], gps_data["llh"][1], gps_data["llh"][2]]
                    data_dict["enu_origin"] = {
                        "longitude": enu_origin[0],
                        "latitude": enu_origin[1],
                        "elevation": enu_origin[2]
                    }
                    t = Transform(*enu_origin)

                papgt_sensor_info_init(data_dict, pvb_path, frame_data)
                data_dict["tracks"][sdc_track_index] = {
                    "object_id": sdc_track_index,
                    "object_type": 1, "object_states": [],
                    "agent_quality": PapGt2UnisceneConfig.AGENT_QUALITY,
                    "roads_on_route": [],
                    "pvb_label": PapGt2UnisceneConfig.EGO_PVB_LABEL,
                    "obj_color_name": "UNKNOWN",
                    "obj_color_hex": "UNKNOWN",
                    "obj_asset": "UNKNOWN",
                }
            # per frame_data 更新
            data_dict["timestamps_seconds"].append(timestamp_uni)

            papgt_sensor_frame_extract(data_dict, frame_data, sensor_frame_id, timestamp_uni)
            sensor_frame_id += 1
            papgt_flow_frame_extract(data_dict, frame_data, timestamp_uni, gps_data, sdc_track_index, t)

        data_dict["cameras"] = list(data_dict["cameras"].values())
        data_dict["lidars"] = list(data_dict["lidars"].values())
        for track in data_dict["tracks"].values():
            last_state = track["object_states"][-1]
            track["destination"] = {"x": last_state["center_x"], "y": last_state["center_y"], "z": last_state["center_z"]}
        data_dict["tracks"] = list(data_dict["tracks"].values())

        # dump unisceneproto
        os.makedirs(os.path.dirname(save_path), exist_ok=True)
        save_json(save_path, data_dict)

        mining(root_path)

        generate_dist_mask(root_path)

        # dataset = proc_one_case_pvbgt2detr3d(root_path, os.path.join(s3_path, "pvbGt"))
        # dump_train_json_local(dataset, os.path.join(root_path, "pvbTrain"), 0, os.path.join(s3_path, "pvbTrain"))

        return True

    except Exception as e:
        print("Processing Error", e)
        cmd = f"mv {root_path} {root_path}_convert_failure"
        print(cmd)
        os.system(cmd)
        raise e


def process_one_scene_papgt2uniscene_muti(args):
    return process_one_scene_papgt2uniscene(*args)


def process_scenes_by_folder(root_path: str, use_multithread: bool = False, s3_path: str = ""):
    if not use_multithread:
        for case in os.listdir(root_path):
            if os.path.isdir(os.path.join(root_path, case)):
                process_one_scene_papgt2uniscene(os.path.join(root_path, case), os.path.join(s3_path, case))
    else:
        import multiprocessing as mp
        from tqdm import tqdm

        cases = []
        for case in os.listdir(root_path):
            if os.path.isdir(os.path.join(root_path, case)):
                cases.append(case)

        pool = mp.Pool(8)

        args = [(os.path.join(root_path, case), os.path.join(s3_path, case))
                for case in cases]
        for res in tqdm(pool.imap_unordered(process_one_scene_papgt2uniscene_muti, args),
                        total=len(args), desc='Processing Scene'):
            pass

        pool.close()


if __name__ == "__main__":

    root_path = "/data/e2e/PVB_CHEZHAN_DEMO_18CASE_OPT"

    # # set productline
    # from scenextoolkit.config.sceneconverter import update_productline
    # update_productline("papgt_prelabel")

    # sequential processing for testing

    for case in os.listdir(root_path):
        if os.path.isdir(os.path.join(root_path, case)):

            print("Processing:", case)

            # # mock hdmap
            # os.system(f'cp {os.path.join(root_path, "clip_hdmap.json")} {os.path.join(root_path, case, "pilotGtParser/clip_hdmap.json")}')

            process_one_scene_papgt2uniscene(os.path.join(root_path, case))
