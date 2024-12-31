import pickle
import os
import sys
import io
import json
import bisect
import math
import copy
from posixpath import split
import numpy as np
import scipy.spatial as spt
from shapely.geometry import Polygon
from datetime import datetime
# from petrel_client.client import Client
from scipy.spatial.transform import Rotation
from tqdm import tqdm
# from utils import to_pap
import easydict
import yaml
from datetime import datetime
from tqdm import tqdm

from scenextoolkit.utils.aoss import WarpedClient
from scenextoolkit.utils.file import load_jsonl, load_json
from scenextoolkit.sceneconverter.uniscene2detr3d.papgt import dump_train_json_local
from scenextoolkit.utils.proto import extract_matrix_from_proto_cam_ue, proto_type_to_pvb_label


def proc_one_case_uniscene2detr3d(data_root, dst_path=None):

    ceph_root = data_root

    uniscene_file = load_json(os.path.join(data_root, 'plannerGt', 'unisceneproto.json'))

    camera_map = {'front_wide_camera': 'center_camera_fov120',
                  'front_main_camera': 'center_camera_fov30', 'fisheye_right_camera': 'right_camera_fov195',
                  'left_front_camera': 'left_front_camera', 'left_rear_camera': 'left_rear_camera',
                  'right_front_camera': 'right_front_camera', 'right_rear_camera': 'right_rear_camera',
                  'rear_main_camera': 'rear_camera', 'fisheye_left_camera': 'left_camera_fov195',
                  'fisheye_rear_camera': 'rear_camera_fov195', 'fisheye_front_camera': 'front_camera_fov195'}

    datasets = {'infos': []}
    cam_list = uniscene_file['cameras']
    sensor_frames = uniscene_file['sensor_frames']
    sdc_track_index = uniscene_file['sdc_track_index']

    obj_frames = {str(int(round(timestamp * 1e9, 0))): {} for timestamp in uniscene_file['timestamps_seconds']}
    for track in uniscene_file['tracks']:
        if track['object_id'] == sdc_track_index:
            continue
        for obj_state in track['object_states']:
            timestamp = str(int(round(obj_state['timestamp'] * 1e9, 0)))
            obj_frame = obj_frames[timestamp]
            if track['object_id'] not in obj_frame:
                obj_frame[track['object_id']] = {}
            obj = obj_frame[track['object_id']]
            obj['label'] = proto_type_to_pvb_label(track['object_type'])
            pos_to_ego = obj_state['position_from_ego']
            vel_to_ego = obj_state['velocity_from_ego']
            # obj['bbox3d'] = [-pos_to_ego['y']/100, -pos_to_ego['x']/100, -pos_to_ego['z']/100,
            #                  obj_state['length'], obj_state['width'], obj_state['height'],
            #                  -obj_state['heading_from_ego']]
            obj['xyz'] = [obj_state['center_x'], obj_state['center_y'], obj_state['center_z']]
            obj['lwh'] = [obj_state['length'], obj_state['width'], obj_state['height']]
            obj['heading'] = obj_state['heading']
            obj['velocity'] = [vel_to_ego['x'], vel_to_ego['y'], vel_to_ego['z']]
            try:
                obj['attribute'] = json.loads(obj_state['pvb_attributes'])
            except json.decoder.JSONDecodeError:
                obj['attribute'] = {}

    cam_infos = {}
    for cam in cam_list:
        print(cam['camera_name'])
        intr, dist, extr = extract_matrix_from_proto_cam_ue(cam)
        cam['intr'] = intr
        cam['dist'] = dist
        cam['extr'] = np.array(extr)
        cam['extr'][:3, :3] = np.linalg.inv(np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]])) @ cam['extr'][:3, :3]
        cam['extr'] = np.linalg.inv(cam['extr'])
        cam_infos[cam['camera_id']] = cam

    for index in range(len(uniscene_file['timestamps_seconds'])):
        timestamp = str(int(round(uniscene_file['timestamps_seconds'][index] * 1e9, 0)))
        frame_info = dict(
            timestamp=int(timestamp[:-3]) * 1000,
            vehicle_id='uniscene_dummy',
            case_name=os.path.basename(data_root),
            tag={},
            gt_boxes=[],
            gt_names=[],
            gt_scores3d=[],
            gt_qualities=[],
            velocity=[],
            track_id=[],
            attribute=[],
            center2lidar=np.eye(4).tolist(),
            radars=None,
            cams=dict(),
            scene=''
        )
        ego_status = uniscene_file['ego_status'][index]
        ego_pos = ego_status['ego_position']

        ego_obj_state = uniscene_file['tracks'][sdc_track_index]['object_states'][index]
        ego_pos = {'x': ego_obj_state['center_x'], 'y': ego_obj_state['center_y'],
                   'z': ego_obj_state['center_z']}

        if 'ego_orientation' in ego_status:
            ego_quat = ego_status['ego_orientation']
        else:
            ego_quat = Rotation.from_euler('z', uniscene_file['tracks'][sdc_track_index]['object_states'][index]['heading']).as_quat()
            ego_quat = {'x': ego_quat[0], 'y': ego_quat[1], 'z': ego_quat[2], 'w': ego_quat[3]}
        ego_vel = ego_status['ego_velocity']
        frame_info['ego2global_translation'] = [ego_pos['x'], ego_pos['y'], ego_pos['z']]
        frame_info['ego2global_rotation'] = [ego_quat['x'], ego_quat['y'], ego_quat['z'], ego_quat['w']]
        frame_info['radars'] = {}
        frame_info['ego_velocity'] = [ego_vel['x'], ego_vel['y'], ego_vel['z']]
        frame_info['valid'] = True
        frame_info['manual'] = True

        sensor_frame = sensor_frames[index]
        for img_info in sensor_frame['camera_data']:

            img_file_path = img_info['file_path']

            cam_info = cam_infos[img_info['sensor_id']]

            cam_name = cam_info['camera_name']
            if cam_name in camera_map.keys():
                cam_name = camera_map[cam_name]

            # cam_timestamp = os.path.basename(img_file_path).split('.')[0]
            # if cam_timestamp.startswith('camera'):
            #     cam_timestamp = cam_timestamp.split('_')[1]
            # cam_timestamp += '0' * (19 - len(cam_timestamp))
            # cam_timestamp += '0' * 9
            cam_timestamp = int(sensor_frame['timestamp']*1e9)

            if dst_path is None:
                image_path = os.path.join(ceph_root, img_file_path)
            else:
                image_path = os.path.join(dst_path, img_file_path)

            gt_cam_dict = dict(
                data_path='',
                aws_path=image_path,
                type=cam_name,
                timestamp=cam_timestamp,  # 19, ns
                boxes_2d=[],
                boxes_2d_label=[],
                boxes_2d_score=[],
                boxes_2d_index=[],
                visible=[],
                gt_match_scores=[],
                ego_velocity=[],
                cam_intrinsic=cam_info['intr'],
                cam_dist=None if len(cam_info['dist']) == 0 else cam_info['dist'],
                extrinsic=cam_info['extr'].tolist())
            frame_info['cams'][cam_name] = gt_cam_dict

        ego_rotation = Rotation.from_euler('z', ego_obj_state['heading'])
        ego_matrix = np.identity(4)
        ego_matrix[:3, :3] = ego_rotation.as_matrix()
        ego_matrix[:3, 3] = np.array([ego_obj_state['center_x'], ego_obj_state['center_y'], ego_obj_state['center_z']])

        for obj_id, obj_info in obj_frames[timestamp].items():
            # frame_info['gt_boxes'].append(obj_info['bbox3d'])

            obj_xyz = np.array(obj_info['xyz'] + [1.0])
            obj_xyz = np.linalg.inv(ego_matrix) @ obj_xyz
            # print(obj_xyz)
            xyz = np.array([obj_xyz[0], -obj_xyz[1], obj_xyz[2]])
            # print(xyz)
            # shift_under_obj = np.array([-obj_info['lwh'][2]*3 / 2, obj_info['lwh'][2] * 3 / 2, obj_info['lwh'][2] / 2, 0])
            # obj_matrix = np.identity(4)
            # obj_matrix[:3, :3] = Rotation.from_euler('z', obj_info['heading'] - ego_obj_state['heading']).as_matrix()
            # xyz = xyz + (obj_matrix @ shift_under_obj)[:3]
            # print(xyz)
            # print(obj_info['heading'] - ego_obj_state['heading'])
            frame_info['gt_boxes'].append(xyz.tolist() + obj_info['lwh'] + [obj_info['heading'] - ego_obj_state['heading']])
            frame_info['gt_names'].append(obj_info['label'])
            frame_info['gt_scores3d'].append(1.0)
            frame_info['velocity'].append(obj_info['velocity'])
            frame_info['track_id'].append(obj_id)
            frame_info['attribute'].append(obj_info['attribute'])
            frame_info['gt_qualities'].append({})

        datasets['infos'].append(frame_info)

    return datasets


def prepare_single_case_training_data(data_path, s3_path):

    dataset = proc_one_case_uniscene2detr3d(data_path, s3_path)
    # dataset['infos'] = dataset['infos'][-201:-1]
    dump_train_json_local(dataset, os.path.join(data_path, 'pvbTrain'), 0, os.path.join(s3_path, 'pvbTrain'))


if __name__ == '__main__':

    data_path = sys.argv[1]
    s3_path = sys.argv[2]
    prepare_single_case_training_data(data_path, s3_path)
