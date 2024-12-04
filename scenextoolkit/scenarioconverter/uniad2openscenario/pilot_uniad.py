import os
import math
import datetime
import numpy as np
import json
from typing import Union, Dict, List
import pandas as pd
import sys
from mapxtoolkit.mapeditor import SenseAutoEditor

sys.path.append(os.path.join(os.path.dirname(__file__), ".."))

from scenextoolkit.scenarioconverter.uniad2openscenario.utils.logparser import LogParser
from scenextoolkit.scenarioconverter.uniad2openscenario.coordTransform_py.coordTransform_utils import wgs84_to_gcj02
from mapxtoolkit.mapquery import HDMapQuery

from scenextoolkit.utils.fix_tencent_map import fix_tencent_map

CAM_NAMES = [
    'center_camera_fov120', 'left_camera_fov195', 'right_camera_fov195', 'front_camera_fov195',
    'rear_camera_fov195', 'center_camera_fov30', 'right_front_camera', 'left_front_camera',
    'rear_camera', 'left_rear_camera', 'right_rear_camera'
]


def inverse_transform(Tf: np.ndarray) -> np.ndarray:
    """Inverse transform matrix
    """
    R = Tf[:3, :3]
    T = Tf[:3, 3]
    inv_R = R.T
    Tf_inv = np.zeros_like(Tf)
    Tf_inv[:3, :3] = inv_R
    Tf_inv[:3, 3] = -inv_R @ T
    Tf_inv[3, 3] = 1
    return Tf_inv


def expand_rotation_into_trasnform(rotation: np.ndarray) -> np.ndarray:
    """Expand rotation into transform matrix
    """
    Tf = np.eye(4).astype(np.float32)
    Tf[:3, :3] = rotation
    return Tf


def get_timestampe_from_name(name: str):
    " 从名字中获取timestampe "
    """2024-01-29-15-24-45-200"""
    name = os.path.basename(name).split(".")[0]
    # name 格式为 2024-01-29-15-24-45-200
    # 创建为datetime
    date = datetime.datetime.strptime(name, "%Y-%m-%d-%H-%M-%S-%f")
    return date.timestamp()


def get_2d_rotation_matrix(yaw):
    """
    根据 Yaw 角计算二维旋转矩阵（绕 Z 轴）。
    
    :param yaw: Yaw 角，单位为弧度
    :return: 2x2 旋转矩阵
    """
    cos_theta = np.cos(yaw)
    sin_theta = np.sin(yaw)
    return np.array([[cos_theta, -sin_theta], [sin_theta, cos_theta]])


# 这个最重要，从meta_json中获取所有信息
def get_json_data(json_path: Union[Dict, str], hdmp=None):
    """将主车与周围车辆转换到enu视角下"""
    if isinstance(json_path, str):
        with open(json_path, 'r') as f:
            meta_data = json.load(f)
    else:
        meta_data = json_path

    cam_configs = {}
    cam_configs["sensor2lidar"] = meta_data["meta_info"]["sensor2lidar"]  # ? 暂时不知道什么数据
    cam_configs["sensor2img"] = meta_data["meta_info"]["sensor2img"]

    # TODO: 目前都假设 lidar 和 ego 完全重合

    meta_info = meta_data["meta_info"]  # 基本转换数据
    ego_info = meta_data["ego"]  # 主车信息，bbox，速度，加速度，主车坐标?
    meta_agents_info = meta_data["detection_info"]  # agent的所有信息

    coord = {}

    # 转到enu坐标系

    ego_wgs = meta_info['lidar_pose'][:3]  # wgs84坐标

    ego_gcj = wgs84_to_gcj02(ego_wgs[0], ego_wgs[1])  # gcj02坐标
    ego_wgs[:2] = ego_gcj

    ego_enu = hdmp.LLH2ENU(tuple(ego_wgs))  # llh 转 enu

    Tf_ego2lidar = np.array(meta_info["ego2lidar"]).astype(np.float32)

    # TODO: We suppose the coordinate some new data in UNIAD  is not X front + Y left. Need to check!
    # Tf_lidar2global = np.array(meta_info["lidar2enu"]).astype(np.float32) # 转换到全局坐标系
    # Tf_ego2global = Tf_lidar2global@Tf_ego2lidar
    # coord["ego2global"] = Tf_ego2global

    Tf_lidar2ego = inverse_transform(Tf_ego2lidar)
    coord["lidar2ego"] = Tf_lidar2ego

    ## 获取主车信息
    ego_location = np.array(ego_enu).astype(np.float32)  # 有转换矩阵就能直接转到全局坐标
    ego_whl = ego_info["sdc_wlh"]
    ego_velocity = ego_info["sdc_velocity"]
    ego_acceleration = ego_info["sdc_acceleration"]

    # 计算 ego 的heading
    ego_heading = meta_info['lidar_pose'][-1]
    # 根据主车的旋转角度算出agent的enu相对坐标
    R_2d = get_2d_rotation_matrix(ego_heading)

    # -1就是主车信息，都是全局坐标系
    agents_info = dict()
    agents_info[-1] = {}
    agents_info[-1]["x"] = ego_location[0]
    agents_info[-1]["y"] = ego_location[1]
    agents_info[-1]["z"] = ego_location[2]
    agents_info[-1]["rel_x"] = 0  # 相对主车的坐标？
    agents_info[-1]["rel_y"] = 0
    agents_info[-1]["v_x"] = ego_velocity[0]
    agents_info[-1]["v_y"] = ego_velocity[1]
    agents_info[-1]["a_x"] = None
    agents_info[-1]["a_y"] = None
    agents_info[-1]["heading"] = ego_heading
    agents_info[-1]["rel_heading"] = 0
    agents_info[-1]["width"] = ego_whl[1]
    agents_info[-1]["length"] = ego_whl[0]
    agents_info[-1]["height"] = ego_whl[2]
    agents_info[-1]["type"] = "ScenarioObjectType.VEHICLE"

    # 获取周围车辆信息

    # for cat_i, cat in enumerate(meta_agents_info["gt_names"]):
    #     agent_type = cat.lower()
    #     if agent_type == "pedestrian" or agent_type == "pedestrain":
    #         agent_type = "ScenarioObjectType.PEDESTRAIN"
    #     elif agent_type == "car":
    #         agent_type = "ScenarioObjectType.VEHICLE"
    #     elif agent_type == "truck":
    #         agent_type = "ScenarioObjectType.VEHICLE"
    #     elif agent_type == "obstacle":
    #         agent_type = "ScenarioObjectType.OBSTACLE"
    #     elif agent_type == "cyclist" or agent_type == "bicycle" or agent_type == "bike":
    #         agent_type = "ScenarioObjectType.BIKE"

    for cat_i, cat in enumerate(meta_agents_info["gt_names"]):
        agent_type = cat.lower()
        if agent_type == "cyclist_motor" or agent_type == "cyclist_bicycle":
            agent_type = "ScenarioObjectType.BIKE"
        elif agent_type == "vehicle_suv" or agent_type == "vehicle_car" or agent_type == "vehicle_trailer" or agent_type == "vehicle_bus" or agent_type == "vehicle_truck" or agent_type == "vehicle_special":
            agent_type = "ScenarioObjectType.VEHICLE"
        elif agent_type == "pedestrian_normal":
            agent_type = "ScenarioObjectType.PEDESTRAIN"
        elif "vehicle" in agent_type:
            agent_type = "ScenarioObjectType.VEHICLE"

        agent_id = meta_agents_info["gt_inds"][cat_i]
        agent_location_ego = meta_agents_info["gt_boxes"][cat_i][:3]  # bbox中有坐标和bbox和yaw信息，一串就够了
        enu_agent_location = ego_location[:2] + R_2d @ np.array(agent_location_ego[:2])
        agent_location_ego[:2] = list(enu_agent_location)
        agent_velocity_ego = meta_agents_info["gt_velocity"][cat_i][:3]
        agent_lwh = meta_agents_info["gt_boxes"][cat_i][3:]
        agent_yaw_ego = meta_agents_info["gt_boxes"][cat_i][-1]  # 这个yaw角是相对主车的

        # 转换为global坐标系
        agent_location_global = agent_location_ego
        agent_velocity_global = agent_velocity_ego
        agent_yaw_global = agent_yaw_ego + ego_heading

        agents_info[agent_id] = {
            "x": agent_location_global[0],
            "y": agent_location_global[1],
            "z": agent_location_global[2],
            "rel_x": agent_location_global[0] - ego_location[0],
            "rel_y": agent_location_global[1] - ego_location[1],
            "v_x": agent_velocity_global[0],
            "v_y": agent_velocity_global[1],
            "a_x": 0,
            "a_y": 0,
            "heading": agent_yaw_global,
            "rel_heading": agent_yaw_ego,
            "width": agent_lwh[0],
            "length": agent_lwh[1],
            "height": agent_lwh[2],
            "type": agent_type
        }
    return agents_info, cam_configs


def create_csv_for_meta_dir(meta_dir,
                            min_frame_len=10,
                            max_frame_len=600,
                            ref_img_interval=1,
                            hdmp=None) -> List[pd.DataFrame]:
    """在这个函数中，我们将为Uniad的一个scene创建csv文件
    此处不区分时长. 但是会根据时间戳进行排序，并切分
    meta_dir是 meta_json路经
    min_frame_len是最小帧长
    ref_img_interval是参考帧长度
    """

    scene_dir = os.path.dirname(meta_dir)
    # parsed_data_dir = os.path.join(scene_dir, "parsed_data")
    parsed_data_dir = os.path.join(scene_dir, "parsed_data", "cameras")  # pilot:加一层cameras

    # 排序之后
    meta_list = os.listdir(meta_dir)
    meta_list = [x for x in meta_list if x.endswith('.json')]
    meta_list.sort(key=lambda x: get_timestampe_from_name(x))  # 按时间进行排序
    if len(meta_list) < min_frame_len:  # 如何整体长度小于最小frame，就返回None
        return []

    # 切分，这里就是把不符合的去掉而已
    every_scene = [[meta_list[0]]]
    for i in range(1, len(meta_list)):
        last_timestamp = get_timestampe_from_name(every_scene[-1][-1])

        timestamp = get_timestampe_from_name(meta_list[i])

        # if math.isclose(round((timestamp - last_timestamp),1),0.1):
        #     every_scene[-1].append(meta_list[i])
        # else:
        #     every_scene.append([meta_list[i]])
        # pilot 这个逻辑暂时去掉
        every_scene[-1].append(meta_list[i])

    # 对于小于min_frame_len的scene进行删除
    every_scene = [x for x in every_scene if len(x) >= min_frame_len]

    # pilot：这里的切分手段暂时去掉，没必要
    # final_scene = []
    # # 对于大于max_frame_len的scene进行切分
    # # 多余的不要
    # for i in range(len(every_scene)):
    #     if len(every_scene[i]) > max_frame_len:
    #         num = len(every_scene[i])//max_frame_len
    #         for j in range(num):
    #             final_scene.append(every_scene[i][j*max_frame_len:(j+1)*max_frame_len])
    # every_scene = final_scene

    # 创建csv
    ref_imgs = []
    csv_list = []
    map_center_list = []
    cam_config_list = []

    for scene in every_scene:
        # 加入参考图片
        ref_img_list = []  # 含有多帧多视角的img, 不同帧采用list循序排列， 不同视角采用dict
        # 这里添加ref img
        for meta in scene[:ref_img_interval]:
            frame_img = dict()
            for cam in CAM_NAMES:
                frame_img[cam] = os.path.join(parsed_data_dir, cam, meta.replace("json", "jpg"))
            ref_img_list.append(frame_img)
        ref_imgs.append(ref_img_list)

        # 获取数据
        clip_data = []
        num = 0
        for interval, meta in enumerate(scene[ref_img_interval:]):
            meta_data, cam_config = get_json_data(os.path.join(meta_dir, meta),
                                                  hdmp)  # 这里有了一帧的meta信息
            if interval == 0:
                cam_config_list.append(cam_config)
            for agent_id, agent_data in meta_data.items():
                clip_data.append([
                    num,
                    agent_id,
                    agent_data['x'],  # abs
                    agent_data['y'],  # abs
                    agent_data['z'],  # abs
                    0,  # lon 
                    0,  # lat
                    agent_data['rel_x'],
                    agent_data['rel_y'],
                    math.sqrt(agent_data['rel_x']**2 + agent_data['rel_y']**2),
                    agent_data['v_x'],
                    agent_data['v_y'],
                    math.sqrt(agent_data['v_x']**2 + agent_data['v_y']**2),
                    agent_data['a_x'],
                    agent_data['a_y'],
                    agent_data["heading"],
                    agent_data["rel_heading"],
                    agent_data["length"],
                    agent_data["width"],
                    agent_data["height"],
                    interval * 0.1,
                    agent_data["type"],
                ])
                num += 1
        df = pd.DataFrame(clip_data,
                          columns=[
                              "id",
                              "track_id",
                              "x",
                              "y",
                              "z",
                              "lng",
                              "lat",
                              "rel_x",
                              "rel_y",
                              "rel_dis",
                              "speed_x",
                              "speed_y",
                              "s",
                              "acc_x",
                              "acc_y",
                              "yaw",
                              "rel_yaw",
                              "size_x",
                              "size_y",
                              "size_z",
                              "interval",
                              "obj_type",
                          ])
        df.loc[df["track_id"] == -1, "track_id"] = "ego"
        csv_list.append(df)

        # 获取地图中心 : 地图中心点是 主车中间时刻的位置
        map_center = dict()
        ego_df = df.loc[df["track_id"] == "ego"]
        map_center["x"] = ego_df.iloc[len(ego_df) // 2]["x"]  # 主车运行轨迹的中点作为地图中心坐标
        map_center["y"] = ego_df.iloc[len(ego_df) // 2]["y"]
        map_center_list.append(map_center)

    return csv_list, ref_imgs, map_center_list, cam_config_list, ego_df


def create_cases_from_meta_dir(meta_dir, save_path, hdmap_path, hdmp):
    map_region = 200  # 200M
    half_map_region = map_region * 0.5

    # file_name = os.path.basename(os.path.dirname(meta_dir))
    file_name = os.path.basename(meta_dir)

    csv_list, ref_imgs, map_center_list, cam_config_list, ego_df = create_csv_for_meta_dir(
        meta_dir, min_frame_len=10, hdmp=hdmp)

    if len(csv_list) == 0:
        return
    for i, csv in enumerate(csv_list):  # 每一个场景是一个clip
        case_name = f"{file_name}_{i}"
        # 在这里转openx文件

        os.makedirs(os.path.join(save_path, case_name), exist_ok=True)
        # 主车轨迹储存一下
        ego_df.to_csv(os.path.join(save_path, case_name, "ego_df.csv"))

        log_parser = LogParser(case_name, csv, {}, mode="no_ego")
        log_parser.case_transfer(os.path.join(save_path, case_name), [], [], [], None)
        # 加入 hdmap 子图
        hdmap_editor = SenseAutoEditor(hdmap_path)
        map_center = map_center_list[i]
        hdmap_editor.select(selected_boundary=[
            map_center["x"] - half_map_region, map_center["x"] + half_map_region,
            map_center["y"] - half_map_region, map_center["y"] + half_map_region
        ])  # 以map中心进行切片
        map_path = os.path.join(save_path, case_name, "HDMap.json")
        hdmap_editor.to_dict(map_path)

        # 加入 图片
        ## 图片按照  cam_name>_p<N>.png  N表示帧数 , 表示往前的第N帧 .  cam_name 序列在 agent_list中查找
        cam = False
        if cam:
            cam_view_list = list(ref_imgs[i][0].keys())
            ref_img_len = len(ref_imgs[i])
            ref_imgs[i].reverse()
            for j, ref_img in enumerate(ref_imgs[i]):
                for cam_name, img_path in ref_img.items():
                    new_img_name = f"{cam_name}_p{j+1}.jpg"
                    img_save_path = os.path.join(save_path, case_name, "assets", "imgs",
                                                 new_img_name)
                    os.makedirs(os.path.dirname(img_save_path), exist_ok=True)
                    os.system(f"cp {img_path} {img_save_path}")

        ## 修改 agent_list文件
        agent_list_path = os.path.join(save_path, case_name, "agent_list.json")
        with open(agent_list_path, "r") as f:
            agent_list = json.load(f)
        # 添加 图像视角
        if cam:
            agent_list["CameraViewList"] = cam_view_list
            # 添加 参考帧长度
            agent_list["CameraRefImageLength"] = ref_img_len
            # 相机内外参数 与 lidar2ego
            agent_list["CameraConfigs"] = cam_config_list[i]

        with open(agent_list_path, "w") as f:
            json.dump(agent_list, f)


# if __name__ == "__main__":
#     hdmap_path = "/data/pvbconverter_test/clipmap/20240729090641_20240729090845-ShangHai-A02-548.json"
#     meta_dir = "/data/pvbconverter_test/data/A02-548/20240729090641_20240729090845-ShangHai-A02-548"  # 底下全是json文件
#     save_path = "/data/pvbconverter_test/openx"
#     hdmp = HDMapQuery(map_path=hdmap_path)
#     create_cases_from_meta_dir(meta_dir, save_path, hdmap_path, hdmp)
#     print("Done!")

if __name__ == "__main__":
    for file in os.listdir("/data/pvbconverter_test/clipmap/"):
        case_name = file.split(".")[0]
        vehicle_name = "-".join(case_name.split("-")[-2:])
        meta_dir = os.path.join("/data/pvbconverter_test/data", vehicle_name, case_name)
        save_path = os.path.join("/data/pvbconverter_test/openx")
        fix_tencent_map(os.path.join("/data/pvbconverter_test/clipmap", file))
        hdmp = HDMapQuery(map_path=os.path.join("/data/pvbconverter_test/clipmap", file))
        create_cases_from_meta_dir(meta_dir, save_path,
                                   os.path.join("/data/pvbconverter_test/clipmap", file), hdmp)
        print("done")

    # hdmap_path = "/data/pvbconverter_test/clipmap/20240729090641_20240729090845-ShangHai-A02-548.json"
    # meta_dir = "/data/pvbconverter_test/data/A02-548/20240729090641_20240729090845-ShangHai-A02-548"  # 底下全是json文件
    # save_path = "/data/pvbconverter_test/openx"
    # hdmp = HDMapQuery(map_path=hdmap_path)
    # create_cases_from_meta_dir(meta_dir, save_path, hdmap_path, hdmp)
    # print("Done!")
