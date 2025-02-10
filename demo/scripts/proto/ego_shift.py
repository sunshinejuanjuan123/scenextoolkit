#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2025/02/08 16:53:16
@Desc:

'''


import numpy as np
import json
import os
import time

from scenextoolkit.scenequery.elements import *
from scipy.spatial.transform import Rotation
from mapxtoolkit.utils.transform import Transform

import matplotlib.pyplot as plt
import functools


def shift_uniscene_proto(uniscene_proto, output_filename, xyz_shift, rpy_shift, shift_transform="local"):
    """
    Shift the pose of a UniScene proto
    :param uniscene_proto: The path to the UniScene proto
    :param xyz_shift: The shift in XYZ coordinates
    :param rpy_shift: The shift in RPY coordinates
    :param shift_transform: The shift type in [local, global]
    """
    with open(uniscene_proto, "r") as f:
        uniscene_proto_str = f.read()
    uniscene_data = json.loads(uniscene_proto_str)

    enu_origin = uniscene_data["enu_origin"]
    t = Transform(enu_origin["longitude"], enu_origin["latitude"], enu_origin["elevation"])

    # 1 EgoObjectState
    ego_status = uniscene_data["ego_status"]

    ego_track = uniscene_data["tracks"][uniscene_data["sdc_track_index"]]

    # oldposs = []
    # newposs = []
    for index, ego_stat in enumerate(ego_status):
        ego_shift_under_ego = np.eye(4)
        ego_shift_under_ego[:3, :3] = Rotation.from_euler("xyz", rpy_shift).as_matrix()
        ego_shift_under_ego[:3, 3] = xyz_shift

        ego_world_old = np.eye(4)
        old_quat = ego_stat["ego_orientation"]
        old_pos = ego_stat["ego_position"]
        ego_world_old[:3, :3] = Rotation.from_quat([old_quat["x"], old_quat["y"], old_quat["z"], old_quat["w"]]).as_matrix()
        ego_world_old[:3, 3] = np.array([old_pos["x"], old_pos["y"], old_pos["z"]])

        ego_shift_under_world = ego_shift_under_ego.copy()
        ego_shift_under_world[:3, 3] = ego_world_old[:3, :3] @ ego_shift_under_ego[:3, 3]
        ego_world_new = ego_shift_under_world @ ego_world_old

        # ENU Pose
        new_quat = Rotation.from_matrix(ego_world_new[:3, :3]).as_quat()
        new_pos = ego_world_new[:3, 3]
        ego_stat["ego_orientation"] = {"x": new_quat[0], "y": new_quat[1], "z": new_quat[2], "w": new_quat[3]}
        ego_stat["ego_position"] = {"x": new_pos[0], "y": new_pos[1], "z": new_pos[2]}
        # LLH Pose
        gps_postion = t.ENU2LLH(new_pos)
        ego_stat["gps_position"] = {"latitude": gps_postion[0], "longitude": gps_postion[1], "elevation": gps_postion[2]}
        # vel / acc
        velocity = ego_stat["ego_velocity"]
        old_velocity = np.array([velocity["x"], velocity["y"], velocity["z"], 0])
        new_velocity = ego_shift_under_ego @ old_velocity
        ego_stat["ego_velocity"] = {"x": new_velocity[0], "y": new_velocity[1], "z": new_velocity[2]}

        acceleration = ego_stat["ego_acceleration"]
        old_acceleration = np.array([acceleration["x"], acceleration["y"], acceleration["z"], 0])
        new_acceleration = ego_shift_under_ego @ old_acceleration
        ego_stat["ego_acceleration"] = {"x": new_acceleration[0], "y": new_acceleration[1], "z": new_acceleration[2]}

        # ego track
        track_state = ego_track["object_states"][index]
        track_state["center_x"] = new_pos[0]
        track_state["center_y"] = new_pos[1]
        track_state["center_z"] = new_pos[2]
        track_state["heading"] = Rotation.from_quat([new_quat[0], new_quat[1], new_quat[2], new_quat[3]]).as_euler("xyz")[2]
        track_state["velocity_x"] = new_velocity[0]
        track_state["velocity_y"] = new_velocity[1]
        track_state["acceleration_x"] = new_acceleration[0]
        track_state["acceleration_y"] = new_acceleration[1]
        track_state["quaternion"] = {"x": new_quat[0], "y": new_quat[1], "z": new_quat[2], "w": new_quat[3]}

    #     print("old pos:", old_pos, "new pos:", new_pos)
    #     oldposs.append([old_pos["x"], old_pos["y"]])
    #     newposs.append([new_pos[0], new_pos[1]])

    # oldposs = np.array(oldposs)
    # newposs = np.array(newposs)
    # plt.plot(oldposs[:, 0], oldposs[:, 1], color="r")
    # plt.plot(newposs[:, 0], newposs[:, 1], color="b")
    # plt.show()

    uniscene_data["ego_status"] = ego_status
    uniscene_data["tracks"][uniscene_data["sdc_track_index"]] = ego_track

    ego_track = Track.from_proto_info(ego_track)
    # Other Track
    for track in uniscene_data["tracks"]:
        for index, track_state in enumerate(track["object_states"]):
            obj = ObjectState.from_proto_info(track_state)
            ego_obj = ego_track.get_object_status_by_timestamp(obj.timestamp)
            obj.calulate_state_rel_ego(ego_obj)
            track["object_states"][index] = obj.get_proto_info()

    if output_filename == uniscene_proto:
        os.rename(uniscene_proto,
                  uniscene_proto + ".{}.before_shift".format(time.strftime("%Y%m%d_%H%M%S")))

    with open(output_filename, "w") as f:
        json.dump(uniscene_data, f, indent=4)


if __name__ == "__main__":

    import argparse

    def parse_floats(arg, length=3):  # length is the number of floats to parse
        try:
            # 尝试将输入的字符串分割成float数组
            floats = list(map(float, arg.split(',')))
            if len(floats) != length:  # 假设我们期望的数组长度是3
                raise ValueError
            return floats
        except ValueError:
            raise argparse.ArgumentTypeError("Expected a comma-separated list of 3 floats.")

    parser = argparse.ArgumentParser(description='Shift the pose of a UniScene proto')
    parser.add_argument('-u', '--uniscene_proto', type=str, help='The UniScene proto',
                        default="/data/pvbconverter_18_dummy/2024_07_05_15_10_35_pilotGtParser/plannerGt/unisceneproto.json")
    parser.add_argument('-o', '--output', type=str, help='The output filename of the shifted UniScene proto', default=None)
    parser.add_argument('-t', '--shift-transform', type=str, help='The shift type in [local, global(TBD)]', default="local")
    parser.add_argument('-p', '--position-translation', type=functools.partial(parse_floats, length=3), help='The translation in XYZ coordinates', default=[0.0, -1.0, 0.0])
    args = parser.parse_args()

    if args.output is None:
        args.output = args.uniscene_proto

    if args.shift_transform == "local":
        xyz_shift = np.array(args.position_translation)
        rpy_shift = np.array([0.0, 0.0, 0.0])
    else:
        raise NotImplementedError

    shift_uniscene_proto(args.uniscene_proto, args.output, xyz_shift, rpy_shift, args.shift_transform)
