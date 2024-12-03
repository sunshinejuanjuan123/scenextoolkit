# 在这个notebook中，我们会记录 如何 从 pvbparser 中 主车状态，然后存储到 gt中去

# 1. 获取 gt真值
# 2. 将 gt 真值 转换成 uniad格式
# 3. 从 datapro pvbparser中获取到 对应时刻的 主车状态
# 4. 存储 meta_json
# 5. 将对应的imgs+lidar进行存储

import os
import json
from aoss_client.client import Client
import yaml
import numpy as np
import pandas as pd
from io import StringIO
from aoss_client.version import version
from scipy.spatial.transform import Rotation as R
from mapxtoolkit.utils.transform import Transform
import multiprocessing as mp

import sys

from scenextoolkit.utils.time_utils import get_beijing_mstimestamp_from_gpsstr, get_datetime_from_mstimestamp, get_yaw_from_azimuth
from scenextoolkit.utils.aoss_utils import WarpedClient

# CAMERA_LIST = [
#     "center_camera_fov30", "center_camera_fov120", "front_camera_fov195", "left_camera_fov195",
#     "left_front_camera", "left_rear_camera", "rear_camera_fov195", "rear_camera",
#     "right_camera_fov195", "right_front_camera", "right_rear_camera"
# ]


def load_yaml(yaml_file):
    with open(yaml_file, 'r') as f:
        return yaml.load(f, Loader=yaml.FullLoader)


def load_json(json_file):
    with open(json_file, 'r') as f:
        return json.load(f)


def save_json(json_file, data):
    with open(json_file, 'w') as f:
        json.dump(data, f, indent=4)


def load_jsonl(jsonl_file):
    with open(jsonl_file, 'r') as f:
        return [json.loads(line) for line in f]


def save_line_to_jsonl(jsonl_file, data):
    with open(jsonl_file, 'a') as f:
        f.write(json.dumps(data) + '\n')


def filter_yaml_dict(yaml_dict):
    """筛选出来 含有 pvbGt 的数据"""
    filtered_yaml_dict = {}
    for key in yaml_dict.keys():
        if 'pvbGt' not in key:
            continue
        # 剔除 parking
        if "scene" in yaml_dict[key]:
            continue
        filtered_yaml_dict[key] = yaml_dict[key]
    return filtered_yaml_dict


# load all meta json by  ads-cli
import tempfile
from datetime import datetime, timedelta, timezone
import subprocess


def get_data_from_adscli(meta_path, client):
    file_name = meta_path.split("/")[-1]
    # print(file_name)
    if file_name.endswith(".json"):
        data = json.loads(client.get(meta_path))
    elif file_name.endswith(".jsonl"):
        data = []
        with client.get_text_file_by_s3_key(meta_path) as f:
            for line in f:
                data.append(json.loads(line))
    return data


def get_bynav_inspva(pva_path, client: WarpedClient):
    return pd.read_csv(client.get_text_file_by_s3_key(pva_path))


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

    R_y = np.array([[np.cos(pitch), 0, np.sin(pitch)], [0, 1, 0],
                    [-np.sin(pitch), 0, np.cos(pitch)]])

    R_z = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])

    # 综合旋转矩阵
    R = R_z @ R_y @ R_x

    # 速度转换
    body_velocity = np.dot(R.T, global_velocity)
    return body_velocity


def parser_ego_state_fro_csv(csv_data, s3Root, client):
    """从csv中解析出 ego_state:
    llh: 经纬度坐标
    velocity: 速度  主车坐标系下的速度
    pose: 姿态   rpy
    
    # 输入:
    gps_time gps_seconds lat(deg) log(deg) alt(m) vn(m/s) ve(m/s) vu(m/s) roll(rad) pitch(rad) yaw(rad) ins_status
    2024-07-13 22:33:15.999	1405377196	31.3387170523599	121.264591442037	14.4772086059675	-5.41583843143189	3.5905701480687	-0.00550986510367	0.022241010065712	0.013127746162564	2.54428185801468	INS_SOLUTION_GOOD
    """
    result = {}
    # lidar2ego = np.array(load_extrinsic(client, s3Root, "top_center_lidar"))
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


## 输入输入都是 ceph 上的数据
## 输出位置是 公有云上的位置
import numpy as np
import tempfile
import subprocess
from tqdm import tqdm
import traceback
import logging


def convert_to_e2e_format(line_data, gps_info, scene_tags, vehicle_wlh_dict):
    """将line_data 转换成 e2e的格式, 并加入 gps_info,
    同时获取 所有sensors存储位置（方便存储）
    bbox_index: 记录每一个bbox对应的 number index
    """
    try:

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
                vehicle_wlh_dict[line_data["vehicle_id"]]
                if line_data["vehicle_id"] in vehicle_wlh_dict else vehicle_wlh_dict["default"],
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
            "scene_tags": scene_tags
        }
        sensor_path_dict = {}  # 从 原始路径 到 存储路径的映射  （都是相对路径）
        for cam in camera_list:
            src_path = line_data["sensors"]["cameras"][cam]["data_path"]
            sensor_path_dict[src_path] = e2e_result["meta_info"]["cam_path"][cam]
        for lidar in lidar_list:
            src_path = line_data["sensors"]["lidar"][lidar]["data_path"]
            sensor_path_dict[src_path] = e2e_result["meta_info"]["lidar_path"][lidar]
        return e2e_result, sensor_path_dict
    except Exception as e:
        print(e)
        print(f"error :{e} in process: {line_data['case_name']}")
        return None, None


def load_extrinsic(client, s3Root, sensor):
    """
    load extrinsic of a sensor.
    """
    data = json.loads(
        client.get(os.path.join(s3Root,
                                "calib/{0}/{0}-to-car_center-extrinsic.json".format(sensor))))
    return data[list(data.keys())[0]]["param"]["sensor_calib"]["data"]


def load_intrinsic(client, s3Root, sensor):
    """
    load intrinsic of a sensor.
    """
    data = json.loads(
        client.get(os.path.join(s3Root, "calib/{0}/{0}-intrinsic.json".format(sensor))))
    return data[list(data.keys())[0]]["param"]["cam_K"]["data"], data[list(
        data.keys())[0]]["param"]["cam_dist"]["data"]


def process_one_scene(args):
    """获取meta_json，然后从中得到inspva的路径，然后得到inspva的数据"""
    # 生成 clip_path
    clip_data, vehicle_wlh_dict, dest_dir_path, save_path, cmd_path, meta_cmd_path, client = args
    # 获取索引
    try:
        meta_path = clip_data["meta_json"].replace("ad_system_common_auto:", "ad_system_common:")
        meta_data = get_data_from_adscli(meta_path, client)
        # ! 不同类型的 meta_json 字段存储信息不同
        # scene_path = meta_data['data_parsed']
        # scene_path = "s3://sdc3-adas-3/data_collection/gt_data/pilotGtParser/drive_gt_collection/A02-548/2024_07/2024_07_05/2024_07_05_15_00_49_pilotGtParser/"
        # scene_path = os.path.dirname(os.path.dirname(meta_data['data_parsed']))
        scene_path = os.path.dirname(os.path.dirname(meta_data["data_structure"]['config']))
        s3Root = "ad_system_common:" + scene_path
        # 获取 所有数据的全局坐标系点 和 主车pose
        # print(np.array(load_extrinsic(client, s3Root, "top_center_lidar")))
        pva_path = os.path.join(s3Root, "ved", "bynav_inspva.csv").replace("{", "").replace("}", "")
        print("pva path: ", pva_path)
        csv_data = get_bynav_inspva(pva_path, client)
        gps_result = parser_ego_state_fro_csv(csv_data, s3Root, client)
        # 获取 anno 文件
        anno_path = clip_data["anno"].replace("ad_system_common_auto:", "ad_system_common:")
        clip_path = os.path.dirname(anno_path)
        anno_gts = get_data_from_adscli(anno_path, client)
        # 将 每个 anno_gt 找到 csv_data 中的 最近的时间戳
        timestamp_np = np.array(list(gps_result.keys()))

        ads_path = "/mnt/iag/gaoziyan/ads-cli"
        threads_num = 100
        ads_signal = "cp"
        src_ak = "45DJ69SBDGDFITJT9PCD"
        src_sk = "oiWI7NP3O3g1UOkEzuzJSZLWkBJpv2a5mcuShCRd"
        src_bucket = "sdc3-gt-label-2"
        src_IP = "auto-internal.st-sh-01.sensecoreapi-oss.cn"

        dest_ak = "D437E36DC7DA427BB81C99F2988754A5"
        dest_sk = "AFD96B6197EA401C90CA9CC2C519819A"
        dest_bucket = "wmflow"
        dest_IP = "aoss-internal.cn-sh-01.sensecoreapi-oss.cn"

        template = "s3://{ak}:{sk}@{bucket}.{IP}{path}"
        first = True

        # lidar2ego = load_extrinsic(client, s3Root, "top_center_lidar")
        # CAMERA_LIST = []
        # for sensor in client.list(os.path.join(s3Root, "calib")):
        #     if "camera" in sensor and sensor.endswith("/"):
        #         CAMERA_LIST.append(sensor[:-1])
        # dict_template = {
        #     "sensor2lidar": {
        #         cam: (np.linalg.inv(np.array(lidar2ego)) @ np.array(
        #             load_extrinsic(client, s3Root, cam))).tolist()
        #         for cam in CAMERA_LIST
        #     },
        #     "sensor2img": {
        #         cam: np.array(load_intrinsic(client, s3Root, cam)[0]).tolist()
        #         for cam in CAMERA_LIST
        #     },
        #     "ego2lidar": np.identity(4).tolist()
        # }

        for frame_i, frame_data in enumerate(anno_gts):
            timestamp = int(frame_data["timestamp"] / 1e6)

            # 找到最近的时间戳
            timestamp_diff = np.abs(timestamp_np - timestamp)
            min_index = timestamp_diff.argmin()
            min_timestamp = timestamp_np[min_index]
            gps_data = gps_result[min_timestamp]

            # 检查 velocity 是否 相近
            gps_enu_velocity = gps_data["enu_velocity"]
            line_enu_velocity = frame_data["ego_velocity"]
            if abs(gps_enu_velocity[0] - line_enu_velocity[0])>1 or \
                abs(gps_enu_velocity[1] - line_enu_velocity[1])>1:
                # print("timestamp: ", timestamp)
                # print("find timestemp: ", min_timestamp)
                # print('anno_path: ', anno_path)
                # print('scene_path: ', scene_path)
                # print(f"velocity not match: {gps_enu_velocity} vs {line_enu_velocity}")
                continue

            # 解析 meta_json数据
            e2e_frame_json, sensor_path_dict = convert_to_e2e_format(
                frame_data, gps_data, clip_data.get("scene_tag", None), vehicle_wlh_dict)
            # 存储 meta_json  通过aoss_client存储
            if e2e_frame_json is None:
                return
            if first:
                # 创建 clip path for dest path
                dest_clip_path = os.path.join(dest_dir_path,
                                              e2e_frame_json["meta_info"]["vehicle_id"],
                                              e2e_frame_json["meta_info"]["case_name"])

                save_clip_path = os.path.join(save_path, e2e_frame_json["meta_info"]["vehicle_id"],
                                              e2e_frame_json["meta_info"]["case_name"])
                if not os.path.exists(save_clip_path):
                    os.makedirs(save_clip_path)
                first = False

            # save ese_frame_json into temp_dir
            frame_tmp_path = os.path.join(save_clip_path,
                                          f"{e2e_frame_json['meta_info']['timestamp']}.json")
            with open(frame_tmp_path, 'w') as f:
                json.dump(e2e_frame_json, f, indent=4)
            # 存储到 aoss
            dest_path = os.path.join(dest_clip_path, "meta_json",
                                     f"{e2e_frame_json['meta_info']['timestamp']}.json")

            dest_temp = template.format(ak=dest_ak,
                                        sk=dest_sk,
                                        bucket=dest_bucket,
                                        IP=dest_IP,
                                        path=dest_path)
            cmd = f"{ads_path} --threads {threads_num} {ads_signal} {frame_tmp_path} {dest_temp}"
            # print(cmd)
            save_line_to_jsonl(meta_cmd_path, cmd)

            # 存储 imgs + lidar
            for src_rel_path, dest_rel_path in sensor_path_dict.items():
                src_path = os.path.join(clip_path, src_rel_path).replace(
                    "ad_system_common_auto:s3://sdc3-gt-label-2", "")
                dest_path = os.path.join(dest_clip_path, dest_rel_path)

                src_temp = template.format(ak=src_ak,
                                           sk=src_sk,
                                           bucket=src_bucket,
                                           IP=src_IP,
                                           path=src_path)
                dest_temp = template.format(ak=dest_ak,
                                            sk=dest_sk,
                                            bucket=dest_bucket,
                                            IP=dest_IP,
                                            path=dest_path)

                cmd = f"{ads_path} --threads {threads_num} {ads_signal} {src_temp} {dest_temp}"
                a = os.path.join(clip_path, src_rel_path).replace("ad_system_common_auto",
                                                                  "ad_system_common")
                b = f"./{dest_path}"
                # save_line_to_jsonl(cmd_path, f"{a} {b}")
                # print(cmd)
    except Exception as e:
        print(e)
        logging.error(f"Error processing clip data: {clip_data['meta_json']}")
        logging.error(f"Exception: {e}")
        logging.error(f"Traceback: {traceback.format_exc()}")


if __name__ == "__main__":

    yaml_path = 'test/pvbyaml/temp.yaml'
    # yaml_path = "/mnt/iag/wmflow/zhangjiahao/241120_1951_rm_dup_and_to_dict.yaml"
    yaml_dict = load_yaml(yaml_path)
    # yaml_dict = filter_yaml_dict(yaml_dict)
    # yaml_dict = {list(yaml_dict.keys())[0]: yaml_dict[list(yaml_dict.keys())[0]]}

    root_path = "/data/pvbconverter_test"
    aoss_path = '/home/SENSETIME/zhangjiahao1/Desktop/Project/uniad_data/aoss.conf'

    client = WarpedClient(aoss_path)
    dest_path = "/pvb_20241127"

    vehicle_wlh_dict = {
        "A02-548": [1.842, 4.928, 1.528],
        "A02-528": [1.842, 4.928, 1.528],
        "A02-048": [1.842, 4.928, 1.528],
        "default": [1.842, 4.928, 1.528]
    }

    save_path = os.path.join(root_path, "data")
    cmd_path = os.path.join(root_path, "cmd_case.jsonl")
    meta_cmd_path = os.path.join(root_path, "meta_cmds_case.jsonl")

    # clip_i = 0

    # for clip_data in tqdm(yaml_dict.values()):
    #     process_one_scene(clip_data, vehicle_wlh_dict, dest_path, save_path, cmd_path,
    #                       meta_cmd_path, client)
    pool = mp.Pool(16)
    for res in tqdm(pool.imap_unordered(
            process_one_scene,
        [(clip_data, vehicle_wlh_dict, dest_path, save_path, cmd_path, meta_cmd_path, client)
         for clip_data in yaml_dict.values()]),
                    total=len(yaml_dict.values()),
                    desc='Processing files'):
        pass
    pool.close()
