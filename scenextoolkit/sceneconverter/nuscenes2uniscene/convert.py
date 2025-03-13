#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2024/12/24 11:28:23
@Desc:

'''

import os
import re
import shutil
import  copy
import numpy as np
from scipy.spatial.transform import Rotation
from mapxtoolkit.utils.transform import Transform, DEFAULT_ORIGIN_HEIGHT, DEFAULT_ORIGIN_LATITUDE, DEFAULT_ORIGIN_LONGITUDE

from scenextoolkit.sceneconverter.nuscenes2uniscene.uniad_nuscenes_converter import create_nuscenes_infos
from scenextoolkit.utils.file import load_json, json
from scenextoolkit.utils.exception import exception_handler
from scenextoolkit.config.sceneconverter import NuScenes2UnisceneConfig

from PIL import Image
from scenextoolkit.scenequery.elements import Camera, Lidar
from nuscenes.nuscenes import NuScenes
from scenextoolkit.utils.proto import pvb_intrinsics_matrix_to_params, pvb_extrinsics_matrix_to_params, pvb_label_to_type, list_to_point, list_to_quaternion

def create_init_input_nuscenes2uniscne(nuscene_root, uniscene_root, data_version):

    # create_nuscenes_infos(*[nuscene_root]*3, 'nuscenes', version=data_version)
    file_names = ['nuscenes_infos_temporal_train.json', 'nuscenes_infos_temporal_val.json']
    for file_name in file_names:
        print('Loading {}'.format(file_name))
        data = load_json(os.path.join(nuscene_root, file_name))
        infos = data['infos']
        version = data['metadata']['version']
        scenes_infos = {}
        for info in infos:
            scene_token = info['scene_token']
            if scene_token not in scenes_infos:
                scenes_infos[scene_token] = [info]
            else:
                scenes_infos[scene_token].append(info)
        for scene_token in scenes_infos:
            uniscene_name = 'nuscenes_{}_{}'.format(version, scene_token)
            uniscene_path = os.path.join(uniscene_root, uniscene_name)
            os.makedirs(uniscene_path, exist_ok=True)
            os.makedirs(os.path.join(uniscene_path, 'nuscenesGt'), exist_ok=True)
            os.makedirs(os.path.join(uniscene_path, 'nuscenesParser'), exist_ok=True)
            json.dump(scenes_infos[scene_token], open(os.path.join(uniscene_path, 'nuscenesParser/info.json'), 'w'))


def nuscenes_sensor_info_init(data_dict: dict, pvb_path: str, frame_data: dict):
    """初始化传感器信息"""
    # 相机外参使用自车坐标系而不是相机坐标系
    data_dict["cameras"] = []
    for i, (cam_name, cam_info) in enumerate(frame_data["cams"].items()):
        print(os.path.join(pvb_path, cam_info["data_path"].replace('/data/sets/nuscenes', '').lstrip('/')))
        camera = Camera.from_nuscenes(i, cam_name, cam_info,0,0)  
        Camera.from_proto_info(camera.get_proto_info())
        # img = Image.open(os.path.join(pvb_path, cam_info["data_path"]))
        img = Image.open(os.path.join(pvb_path, cam_info["data_path"].replace('/data/sets/nuscenes', '').lstrip('/')))
        camera.set_shape(img.size[0], img.size[1])
        data_dict["cameras"].append( camera.get_proto_info())

    # 处理激光雷达
    data_dict["lidars"] = []
    lidar_dict = {}
    lidar_dict["lidar_id"] = 0
    lidar_dict["lidar_name"] = re.search(r'/samples/([^/]+)/', frame_data["lidar_path"]).group(1)
    lidar_dict["extrinsic"] = {}  # 初始化 extrinsic
    lidar_dict["extrinsic"]["transform"] = frame_data["lidar2ego_translation"]
    lidar_dict["extrinsic"]["rotation"] = frame_data["lidar2ego_rotation"]

    data_dict["lidars"].append(lidar_dict)
    return data_dict

def nuscenes_sensor_frame_extract(data_dict: dict, frame_data: dict, sensor_frame_id: int, timestamp_uni: float, camera_name_mapping: dict):
    """提取每一帧的传感器数据"""
    sensor_frame = {}
    sensor_frame["frame_id"] = sensor_frame_id
    sensor_frame["timestamp"] = timestamp_uni
    sensor_frame["camera_data"] = []
    for cam in frame_data["cams"].keys():
        cam_info = next((item for item in data_dict["cameras"] if item["camera_name"] == cam),None)
        cam_obj = Camera.from_nuscenes(cam_info["camera_id"], cam, frame_data["cams"][cam],
                                       cam_info["width"], cam_info["height"])
        obj_info = cam_obj.get_proto_info() # 获取返回的字典副本
        obj_info['camera_name'] = camera_name_mapping[cam]  # 修改副本中的值
        if obj_info["camera_name"] == "center_camera_fov30":
            new_obj_info = copy.deepcopy(obj_info)
            new_obj_info["camera_name"] =  "center_camera_fov120"
            sensor_frame["camera_data"].append({"sensor_id":cam_info["camera_id"],
                                        "file_path": frame_data["cams"][cam]["data_path"].split('/data/sets/nuscenes/', 1)[-1],
                                        "camera": new_obj_info})
        sensor_frame["camera_data"].append({"sensor_id": cam_info["camera_id"],
                                            "file_path": frame_data["cams"][cam]["data_path"].split('/data/sets/nuscenes/', 1)[-1],
                                            "camera": obj_info})
    sensor_frame["lidar_data"] = []
    lidar = re.search(r'/samples/([^/]+)/', frame_data["lidar_path"]).group(1)
    lidar_info = next(item for item in data_dict["lidars"] if item["lidar_name"] == lidar)
    sensor_frame["lidar_data"].append({"sensor_id": lidar_info["lidar_id"],
                                       "file_path": frame_data["lidar_path"].split('/data/sets/nuscenes/', 1)[-1]})
    data_dict["sensor_frames"].append(sensor_frame)

def nuscenes_flow_frame_extract(data_dict: dict, frame_data: dict, timestamp_uni: float, t: Transform):
    """处理自车及交通流数据"""
    # update ego信息
    ego_frame = {}
    ego_frame["ego_position"] = list_to_point(frame_data["ego2global_translation"])
    ego_frame["ego_velocity"] =np.zeros(3)
    ego_frame["ego_acceleration"] = list_to_point(np.zeros(3))
    ego_frame["timestamp"] = timestamp_uni
    ego_frame["gps_position"] = {
        "longitude": t.ENU2LLH(frame_data["ego2global_translation"])[0],
        "latitude":t.ENU2LLH(frame_data["ego2global_translation"])[1],
        "elevation": t.ENU2LLH(frame_data["ego2global_translation"])[2]
    }
    ego_frame["ego_orientation"] = list_to_quaternion(frame_data["ego2global_rotation"])
    data_dict["ego_status"].append(ego_frame)
    print(data_dict["ego_status"])
    ego_position = frame_data["ego2global_translation"]
    ego_velocity = np.zeros(3)
    ego_quaternion = frame_data["ego2global_rotation"]

    ego_matrix = np.identity(4)
    ego_matrix[:3, 3] = ego_position
    ego_matrix[:3, :3] = Rotation.from_quat(ego_quaternion).as_matrix()

    obj_frame = {}
    obj_frame["timestamp"] = timestamp_uni
    obj_frame["center_x"] = ego_position[0]
    obj_frame["center_y"] = ego_position[1]
    obj_frame["center_z"] = ego_position[2]
    obj_frame["length"] =NuScenes2UnisceneConfig.SDC_SHAPE_DIMENSIONS["length"]
    obj_frame["width"] =NuScenes2UnisceneConfig.SDC_SHAPE_DIMENSIONS["width"]
    obj_frame["height"] =NuScenes2UnisceneConfig.SDC_SHAPE_DIMENSIONS["height"]
    obj_frame["heading"] = 0
    obj_frame["velocity_x"] = ego_velocity[0]
    obj_frame["velocity_y"] = ego_velocity[1]
    obj_frame["acceleration_x"] = 0
    obj_frame["acceleration_y"] = 0
    obj_frame["valid"] = True
    obj_frame["position_from_ego"] = list_to_point(np.zeros(3))
    obj_frame["velocity_from_ego"] = list_to_point(np.zeros(3))
    obj_frame["heading_from_ego"] = 0
    obj_frame["pvb_attributes"] = "{}"
    obj_frame["quaternion"] = list_to_quaternion(frame_data["ego2global_rotation"])

    # data_dict["tracks"]["object_states"].append(obj_frame)

    # update 环境车信息
    for index,label in enumerate(frame_data["gt_names"]):
        object_id = frame_data["gt_inds"][index]
        # 检查 object_id 是否已存在，如果不存在，则添加新的物体
        if not any(track["object_id"] == object_id for track in data_dict["tracks"]):
                object_type = label
                data_dict["tracks"].append( {"object_id": object_id, "object_states": [],
                                                "object_type": pvb_label_to_type(object_type).value,
                                                "agent_quality":NuScenes2UnisceneConfig.AGENT_QUALITY,
                                                "roads_on_route": [], 
                                                "destination": {}})
                                            

        py, px, pz, w, l, h, ey = frame_data["gt_boxes"][index]
        py = -py
        ey = -ey
        er, ep=0,0
        obj_velocity_odom = frame_data["gt_velocity"][index]
        # 如果是 2D 向量，则添加 z 轴速度为 0
        if len(obj_velocity_odom) == 2:
            obj_velocity_odom = np.append(obj_velocity_odom, 0) 
        obj_velocity = np.dot(ego_matrix[:3, :3], obj_velocity_odom)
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
        obj_frame["position_from_ego"] = list_to_point(np.array([px, py, pz]))
        obj_frame["velocity_from_ego"] = list_to_point(np.dot(np.linalg.inv(ego_matrix[:3, :3]), np.array(obj_velocity)))
        obj_frame["heading_from_ego"] = ey
        obj_frame["pvb_attributes"] = json.dumps({})
        obj_frame["quaternion"] = list_to_quaternion(Rotation.from_euler("xyz", [er, ep, ey], False).as_quat())
        # 使用 for 循环和条件表达式更新数据
        for inx, track in enumerate(data_dict["tracks"]):
            if track["object_id"] == object_id:
                data_dict["tracks"][inx]["object_states"].append(obj_frame)
                break  # 如果找到了匹配的对象就可以跳出循环，避免不必要的遍历
        

def convert_ndarray_to_list(obj):
    if isinstance(obj, dict):
        return {k: convert_ndarray_to_list(v) for k, v in obj.items()}
    elif isinstance(obj, list):
        return [convert_ndarray_to_list(i) for i in obj]
    elif isinstance(obj, np.ndarray):
        return obj.tolist()
    else:
        return obj

# 你的其他代码...

@exception_handler
def nuscenes2uniscene_onecase(root_path, src_path):
    parser_path = os.path.join(root_path, "nuscenesParser")
    nuscene_path = os.path.join(root_path, "nuscenesGt")
    anno_path = os.path.join(parser_path, "info.json")
    save_path = os.path.join(root_path, "plannerGt", "unisceneproto.json")

    sensor_frame_id = 0

    data_dict = {}
    gps_data={}
    data_dict["scenario_id"] = root_path.split("/")[-1]
    data_dict["sdc_track_index"] = NuScenes2UnisceneConfig.SDC_TRACK_INDEX
    sdc_track_index = data_dict["sdc_track_index"]
    data_dict["data_source"] = "nuscenes"
    data_dict["coordinate_system"] = NuScenes2UnisceneConfig.COORDINATE_SYSTEM
    data_dict["crs"] = NuScenes2UnisceneConfig.CRS
    data_dict["tracks"] = []
    data_dict["ego_status"] = []
    data_dict["timestamps_seconds"] = []
    data_dict["sensor_frames"] = []
    camera_name_mapping={
        "CAM_FRONT": "center_camera_fov30",
        "CAM_FRONT_LEFT": "left_front_camera",
        "CAM_FRONT_RIGHT": "right_front_camera",
        "CAM_BACK": "rear_camera",
        "CAM_BACK_LEFT": "left_rear_camera",
        "CAM_BACK_RIGHT": "right_rear_camera",
    }

    init = False
    anno_gts = load_json(anno_path)

    for frame_data in anno_gts:
        timestamp_uni = int(frame_data["timestamp"] / 1e6)

        if not init:
            # 使用第一帧信息进行初始化
            init = True

            data_dict["enu_origin"] = {
                "longitude": DEFAULT_ORIGIN_LONGITUDE, "latitude": DEFAULT_ORIGIN_LATITUDE,
                "elevation": DEFAULT_ORIGIN_HEIGHT}
            t = Transform()
            nuscenes_sensor_info_init(data_dict, src_path, frame_data)
        data_dict["timestamps_seconds"].append(timestamp_uni)
        nuscenes_sensor_frame_extract(data_dict, frame_data, sensor_frame_id, timestamp_uni,camera_name_mapping)
        sensor_frame_id += 1
        nuscenes_flow_frame_extract(data_dict, frame_data, timestamp_uni, t)

    for track in data_dict["tracks"]:
        last_state = track["object_states"][-1]
        track["destination"] = {"x": last_state["center_x"], "y": last_state["center_y"], "z": last_state["center_z"]}
    
    for index,cam in enumerate(data_dict["cameras"]):
        data_dict["cameras"][index]["camera_name"]=camera_name_mapping[cam["camera_name"]]
        if cam["camera_name"] == "center_camera_fov30":
            new_cam = copy.deepcopy(cam)
            new_cam["camera_name"] =  "center_camera_fov120"
    data_dict["cameras"].append(new_cam)

    data_dict["sdc_track_index"] = data_dict["tracks"][0]["object_id"]
    data_dict = convert_ndarray_to_list(data_dict)
    os.makedirs(os.path.join(root_path, "plannerGt"), exist_ok=True)
    json.dump(data_dict, open(save_path, 'w'))


if __name__ == '__main__':

    nuscene_root = '/home/SENSETIME/yuqian/simulation/scenextoolkit/data/v1.0-mini'
    data_version = 'v1.0-mini'
    uniscene_root = '/home/SENSETIME/yuqian/simulation/scenextoolkit/data/uniscenes'
    nusc = NuScenes(version='v1.0-mini', dataroot=nuscene_root, verbose=True)
    nusc.list_scenes()
    create_init_input_nuscenes2uniscne(nuscene_root, uniscene_root, data_version)
    # 获取 source_dir 中的所有子目录或文件
    nuscene_subdirs = os.listdir(nuscene_root)

    # 遍历每个子目录或文件
    for case in os.listdir(uniscene_root):
        nuscenes2uniscene_onecase(os.path.join(uniscene_root, case), nuscene_root)
        # 目标路径是 uniscenes 目录下相应的子目录
        destination_path = os.path.join(uniscene_root, case)
        
        # 如果目标路径不存在，创建目标路径
        if not os.path.exists(destination_path):
            os.makedirs(destination_path)
        
        # 如果源路径是目录，递归复制目录及其内容
        if os.path.isdir(nuscene_root):
            # 使用 shutil.copytree 复制整个目录
            shutil.copytree(nuscene_root, destination_path, dirs_exist_ok=True)
        elif os.path.isfile(nuscene_root):
            # 如果是文件，直接复制
            shutil.copy(nuscene_root, destination_path)

        print(f"Copied {nuscene_root} to {destination_path}")

    print("File copy process completed.")



