#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2024/12/24 11:28:23
@Desc:

'''

import os

from mapxtoolkit.utils.transform import Transform, DEFAULT_ORIGIN_HEIGHT, DEFAULT_ORIGIN_LATITUDE, DEFAULT_ORIGIN_LONGITUDE

from scenextoolkit.sceneconverter.nuscenes2uniscene.uniad_nuscenes_converter import create_nuscenes_infos
from scenextoolkit.utils.file import load_json, json
from scenextoolkit.utils.exception import exception_handler
from scenextoolkit.config.sceneconverter import NuScenes2UnisceneConfig

from PIL import Image
from scenextoolkit.scenequery.elements import Camera, Lidar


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
    data_dict["cameras"] = {}
    for i, (cam_name, cam_info) in enumerate(frame_data["cams"].items()):

        camera = Camera.from_nuscenes_uniad(i, cam_name, cam_info)
        Camera.from_proto_info(camera.get_proto_info())
        img = Image.open(os.path.join(pvb_path, cam_info["data_path"]))
        camera.set_shape(img.size[0], img.size[1])
        data_dict["cameras"][cam_name] = camera.get_proto_info()

    # # process lidar
    # data_dict["lidars"] = {}
    # for i, (lidar_name, lidar_info) in enumerate(frame_data["sensors"]["lidar"].items()):
    #     lidar_dict = {}
    #     lidar_dict["lidar_id"] = i
    #     lidar_dict["lidar_name"] = lidar_name
    #     data_dict["lidars"][lidar_name] = lidar_dict

    return data_dict


@exception_handler
def nuscenes2uniscene_onecase(root_path, src_path):
    parser_path = os.path.join(root_path, "nuscenesParser")
    nuscene_path = os.path.join(root_path, "nuscenesGt")
    anno_path = os.path.join(parser_path, "info.json")
    save_path = os.path.join(root_path, "plannerGt", "unisceneproto.json")

    sensor_frame_id = 0

    data_dict = {}
    data_dict["scenario_id"] = root_path.split("/")[-1]
    data_dict["sdc_track_index"] = NuScenes2UnisceneConfig.SDC_TRACK_INDEX
    sdc_track_index = data_dict["sdc_track_index"]
    data_dict["data_source"] = "nuscenes"
    data_dict["coordinate_system"] = NuScenes2UnisceneConfig.COORDINATE_SYSTEM
    data_dict["crs"] = NuScenes2UnisceneConfig.CRS
    data_dict["tracks"] = {}
    data_dict["ego_status"] = []
    data_dict["timestamps_seconds"] = []
    data_dict["sensor_frames"] = []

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
            data_dict["tracks"][sdc_track_index] = {
                "object_id": sdc_track_index,
                "object_type": 1, "object_states": [],
                "agent_quality": NuScenes2UnisceneConfig.AGENT_QUALITY,
                "roads_on_route": []
            }
    os.makedirs(os.path.join(root_path, "plannerGt"), exist_ok=True)
    json.dump(data_dict, open(save_path, 'w'))


if __name__ == '__main__':

    nuscene_root = '/data/nuscene/data'
    data_version = 'v1.0-mini'
    uniscene_root = '/data/nuscene/uniscenes'

    # create_init_input_nuscenes2uniscne(nuscene_root, uniscene_root, data_version)

    for case in os.listdir(uniscene_root):
        nuscenes2uniscene_onecase(os.path.join(uniscene_root, case), nuscene_root)
        break
