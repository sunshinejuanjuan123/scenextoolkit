#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-02-26 17:52:56
@Desc: 
"""

import os
import json
import math

import numpy as np

from typing import Callable
from scipy.spatial.transform import Rotation as R

from mapxtoolkit.utils.transform import Transform

from scenextoolkit.utils.log import logger
from scenextoolkit.scenequery.elements import Track, ObjectState
from scenextoolkit.sceneeditor.trajectory import lane_change_tanh


class UnisceneEditor:
    def __init__(self, uniscene_path: str):

        self.uniscene_path = uniscene_path

        with open(uniscene_path, "r") as f:
            self.uniscene = json.load(f)

        self.max_agent_id = max([track["object_id"] for track in self.uniscene["tracks"]])

    def add_agent_from_ego(self,
                           dlon_func: Callable = None,
                           dlat_func: Callable = None,
                           dyaw_func: Callable = None
                           ):
        self.max_agent_id += 1
        track = {
            "object_id": self.max_agent_id,
            "object_type": 1,
            "object_states": [],
            "agent_quality": 3,
            "roads_on_route": [],
            "destination": {
                "x": 0,
                "y": 0,
                "z": 0
            }
        }

        for idx, ego_status in enumerate(self.uniscene["ego_status"]):

            if dlon_func is not None:
                dlon = dlon_func(idx)
            else:
                dlon = 0

            if dlat_func is not None:
                dlat = dlat_func(idx)
            else:
                dlat = 0

            if dyaw_func is not None:
                dyaw = dyaw_func(idx)
            else:
                dyaw = 0

            agent = generate_agent_from_ego(ego_status, dlon=dlon, dlat=dlat, dyaw=dyaw)
            track["object_states"].append(agent)

        track["destination"]["x"] = agent["center_x"]
        track["destination"]["y"] = agent["center_y"]
        track["destination"]["z"] = agent["center_z"]

        self.uniscene["tracks"].append(track)

        logger.info("add agent {}".format(self.max_agent_id))

    def modify_agent(self,
                     agent_id: int,
                     dlon_func: Callable = None,
                     dlat_func: Callable = None,
                     dyaw_func: Callable = None
                     ):
        agent_idx = None

        for i, agent in enumerate(self.uniscene["tracks"]):
            if agent["object_id"] == agent_id:
                agent_idx = i

        if agent_idx is None:
            return

        for idx, track in enumerate(self.uniscene["tracks"][agent_idx]["object_states"]):
            if dlon_func is not None:
                dlon = dlon_func(idx)
            else:
                dlon = 0

            if dlat_func is not None:
                dlat = dlat_func(idx)
            else:
                dlat = 0

            if dyaw_func is not None:
                dyaw = dyaw_func(idx)
            else:
                dyaw = 0

            modify_agent_track(self.uniscene["tracks"][agent_idx]["object_states"][idx], dlon=dlon, dlat=dlat, dyaw=dyaw)

    def modify_ego(self,
                   dlon_func: Callable = None,
                   dlat_func: Callable = None,
                   dyaw_func: Callable = None
                   ):
        enu_origin = self.uniscene["enu_origin"]
        t = Transform(enu_origin["longitude"], enu_origin["latitude"], enu_origin["elevation"])
        ego_status = self.uniscene["ego_status"]
        ego_track_proto = self.uniscene["tracks"][self.uniscene["sdc_track_index"]]
        ego_track = Track.from_proto_info(ego_track_proto)

        transforms = {}

        # _, dlons, dlats, dyaws = lane_change_tanh(4, 8, 1.5, 3, 0.1)

        for idx, timestamp in enumerate(self.uniscene["timestamps_seconds"]):
            ego_state = ego_track.get_object_status_by_timestamp(timestamp)
            if dlon_func is not None:
                dlon = dlon_func(idx)
            else:
                dlon = 0

            if dlat_func is not None:
                dlat = dlat_func(idx)
            else:
                dlat = 0

            if dyaw_func is not None:
                dyaw = dyaw_func(idx)
            else:
                dyaw = 0

            # idx_s = idx
            # if idx > len(dlons) - 1:
            #     idx_s = len(dlons) - 1
            # dlon = dlons[idx_s]
            # dlat = dlats[idx_s]
            # dyaw = dyaws[idx_s]

            # camera shift info
            tran = get_transform(dlon=dlon, dlat=dlat, dyaw=dyaw, enu_trans=ego_state.obj_state_to_transform_matrix)
            transforms[timestamp] = tran.tolist()

            # ego_shift
            ego_stat = ego_status[idx]
            old_quat = ego_stat["ego_orientation"]
            old_pos = ego_stat["ego_position"]
            ego_world_old = np.eye(4)
            ego_world_old[:3, :3] = R.from_quat([old_quat["x"], old_quat["y"], old_quat["z"], old_quat["w"]]).as_matrix()
            ego_world_old[:3, 3] = np.array([old_pos["x"], old_pos["y"], old_pos["z"]])
            ego_world_new = ego_world_old.copy()
            ego_world_new[:3, :3] = tran[:3, :3] @ ego_world_new[:3, :3]
            ego_world_new[:3, 3] = ego_world_new[:3, 3] + tran[:3, 3]
            # ENU Pose
            new_quat = R.from_matrix(ego_world_new[:3, :3]).as_quat()
            new_pos = ego_world_new[:3, 3]
            ego_stat["ego_orientation"] = {"x": new_quat[0], "y": new_quat[1], "z": new_quat[2], "w": new_quat[3]}
            ego_stat["ego_position"] = {"x": new_pos[0], "y": new_pos[1], "z": new_pos[2]}
            # LLH Pose
            gps_postion = t.ENU2LLH(new_pos)
            ego_stat["gps_position"] = {"latitude": gps_postion[0], "longitude": gps_postion[1], "elevation": gps_postion[2]}
            # vel / acc
            velocity = ego_stat["ego_velocity"]
            old_velocity = np.array([velocity["x"], velocity["y"], velocity["z"], 0])
            new_velocity = tran @ old_velocity
            ego_stat["ego_velocity"] = {"x": new_velocity[0], "y": new_velocity[1], "z": new_velocity[2]}

            acceleration = ego_stat["ego_acceleration"]
            old_acceleration = np.array([acceleration["x"], acceleration["y"], acceleration["z"], 0])
            new_acceleration = tran @ old_acceleration
            ego_stat["ego_acceleration"] = {"x": new_acceleration[0], "y": new_acceleration[1], "z": new_acceleration[2]}

            # ego track
            track_state = ego_track_proto["object_states"][idx]
            track_state["center_x"] = new_pos[0]
            track_state["center_y"] = new_pos[1]
            track_state["center_z"] = new_pos[2]
            track_state["heading"] = R.from_quat([new_quat[0], new_quat[1], new_quat[2], new_quat[3]]).as_euler("xyz")[2]
            track_state["velocity_x"] = new_velocity[0]
            track_state["velocity_y"] = new_velocity[1]
            track_state["acceleration_x"] = new_acceleration[0]
            track_state["acceleration_y"] = new_acceleration[1]
            track_state["quaternion"] = {"x": new_quat[0], "y": new_quat[1], "z": new_quat[2], "w": new_quat[3]}

        ego_track_proto = self.uniscene["tracks"][self.uniscene["sdc_track_index"]]
        ego_track = Track.from_proto_info(ego_track_proto)
        # Other Track
        for track in self.uniscene["tracks"]:
            for index, track_state in enumerate(track["object_states"]):
                obj = ObjectState.from_proto_info(track_state)
                ego_obj = ego_track.get_object_status_by_timestamp(obj.timestamp)
                obj.calulate_state_rel_ego(ego_obj)
                track["object_states"][index] = obj.get_proto_info()

        self.uniscene["transforms"] = transforms
        logger.info("modified ego")

    def save(self, save_path: str = None, indent=None, separators=(',', ':')):
        if save_path is None:
            save_path = os.path.join(os.path.dirname(self.uniscene_path), "unisceneproto_modify.json")

        with open(save_path, "w") as f:
            json.dump(self.uniscene, f, indent=indent, separators=separators)

        logger.info("save to {}".format(save_path))


def get_transform(dlon, dlat, dyaw, enu_trans):

    trans = np.eye(4)
    trans[0, 3] = dlon
    trans[1, 3] = dlat
    trans[:3, :3] = R.from_euler('z', dyaw, degrees=False).as_matrix()

    shift_under_world = trans.copy()
    shift_under_world[:3, 3] = enu_trans[:3, :3] @ trans[:3, 3]

    return shift_under_world


def quaternion_to_yaw(quaternion: dict):
    r = R.from_quat([quaternion["x"], quaternion["y"], quaternion["z"], quaternion["w"]])  # XYZW 顺序
    yaw = r.as_euler('zyx', degrees=False)[0]  # 提取 Z 轴旋转角（yaw）
    return yaw


def offset_position(x, y, yaw, p, q):
    """
    计算沿航向角 yaw 方向偏移 p 米、横向偏移 q 米后的新位置

    参数:
        x, y   - 原始坐标
        yaw    - 航向角（单位：弧度）
        p      - 沿前进方向的偏移（单位：米）
        q      - 横向（垂直）方向的偏移（单位：米）

    返回:
        (x', y') - 偏移后的新坐标
    """
    yaw_rad = yaw  # 角度转换为弧度
    x_new = x + p * math.cos(yaw_rad) - q * math.sin(yaw_rad)
    y_new = y + p * math.sin(yaw_rad) + q * math.cos(yaw_rad)

    return x_new, y_new


def generate_agent_from_ego(ego: dict, dlon=0, dlat=0, dvert=0, dyaw=0) -> dict:
    x = ego["ego_position"]["x"]
    y = ego["ego_position"]["y"]
    yaw = quaternion_to_yaw(ego["ego_orientation"])
    x_offset, y_offset = offset_position(x, y, yaw, dlon, dlat)

    half_height = 0.9

    return {
        "timestamp": ego.get("timestamp", 0),
        "center_x": x_offset,
        "center_y": y_offset,
        "center_z": ego["ego_position"]["z"] + dvert + half_height,
        "length": 4.928,
        "width": 1.842,
        "height": 1.528,
        "heading": yaw + dyaw,
        "velocity_x": ego["ego_velocity"]["x"],
        "velocity_y": ego["ego_velocity"]["y"],
        "acceleration_x": 0,
        "acceleration_y": 0,
        "valid": True,
        "position_from_ego": {
            "x": dlon,
            "y": dlat,
            "z": dvert + half_height
        },
        "velocity_from_ego": {
            "x": 0.0,
            "y": 0.0,
            "z": 0.0
        },
        "heading_from_ego": dyaw,
        "pvb_attributes": "{}",
        "quaternion": ego["ego_orientation"]
    }


def modify_agent_track(agent: dict, dlon=0, dlat=0, dvert=0, dyaw=0) -> dict:
    x = agent["center_x"]
    y = agent["center_y"]
    yaw = agent["heading"]
    x_offset, y_offset = offset_position(x, y, yaw, dlon, dlat)

    agent["center_x"] = x_offset
    agent["center_y"] = y_offset
    agent["center_z"] += dvert
    agent["heading"] += dyaw

    agent["position_from_ego"]["x"] += dlon
    agent["position_from_ego"]["y"] += dlat
    agent["position_from_ego"]["z"] += dvert

    agent["heading_from_ego"] += dyaw
    # agent.pop("quaternion")


def test_add_cutin():
    uniscene_path = "/data/e2e/pvb18/2024_07_05_14_59_49_j6eGtParser/plannerGt/unisceneproto.json"
    uniscene_path = "/data/e2e/pvb18/2024_07_05_15_01_19_pilotGtParser/plannerGt/unisceneproto.json"

    editor = UnisceneEditor(uniscene_path)

    from scenextoolkit.sceneeditor.trajectory import dlon_func_cutin_tanh, dlat_func_cutin_tanh, dyaw_func_cutin_tanh

    editor.add_agent_from_ego(dlon_func=dlon_func_cutin_tanh, dlat_func=dlat_func_cutin_tanh, dyaw_func=dyaw_func_cutin_tanh)
    editor.add_agent_from_ego(dlon_func=lambda x: min(x * 5, 120), dlat_func=lambda x: -4)
    editor.add_agent_from_ego(dlon_func=lambda x: 80, dlat_func=lambda x: 4)

    editor.save()


def test_modify_cutin():
    uniscene_path = "/data/pvbconverter_18_dummy/2024_07_05_14_59_49_j6eGtParser/plannerGt/unisceneproto.json"
    editor = UnisceneEditor(uniscene_path)

    def dlat_func_cutin(idx):
        MAX_OFFSET = 3
        if idx <= 20:
            return 0
        if idx <= 40:
            return min((idx - 20) / 5, MAX_OFFSET)
        if idx <= 60:
            return MAX_OFFSET
        if idx <= 100:
            return min(4 - (idx - 60) / 10, MAX_OFFSET)
        return 0

    editor.modify_agent(3, dlat_func=dlat_func_cutin)

    editor.save()


def test_modify_ego():
    from scenextoolkit.scenequery.slicer import uniscene_proto_slicer
    uniscene_path = "/data/e2e/ZHIJI_14_badcase/2025_03_17_14_46_57_pilotGtParser/plannerGt/unisceneproto.bak.json"
    # uniscene_proto_slicer(uniscene_path, slice(40, 160))

    # def dlon_func_1(idx):
    #     idx = idx + 40
    #     if idx <= 60:
    #         return 0
    #     if idx <= 100:
    #         return -(idx - 60) / 2
    #     if idx <= 140:
    #         return (idx - 140) / 2
    #     return 0

    # def dlon_func_2(idx):
    #     idx = idx + 40
    #     if idx <= 60:
    #         return 0
    #     if idx <= 100:
    #         return (idx - 60) / 2
    #     if idx <= 140:
    #         return -(idx - 140) / 2
    #     return 0

    # def dlat_func_1(idx):
    #     idx = idx + 40
    #     if idx <= 60:
    #         return 0
    #     if idx <= 100:
    #         return -(idx - 60) / 10
    #     if idx <= 140:
    #         return (idx - 140) / 10
    #     return 0

    # def dlat_func_2(idx):
    #     idx = idx + 40
    #     if idx <= 60:
    #         return 0
    #     if idx <= 100:
    #         return (idx - 60) / 10
    #     if idx <= 140:
    #         return -(idx - 140) / 10
    #     return 0

    # def dlon_func_1(idx):
    #     if idx <= 50:
    #         return 0
    #     return (idx - 50) / 5

    # def dlat_func_2(idx):
    #     if idx <= 50:
    #         return 0
    #     return min((idx - 50) / 5, 4)

    # def dlon_func_1(idx):
    #     if idx <= 50:
    #         return 0
    #     return (idx - 50) / 4

    # def dlat_func_2(idx):
    #     if idx <= 120:
    #         return 0
    #     return max(-(idx - 120) / 10, -4)

    _, dlons, dlats, dyaws = lane_change_tanh(4, 8, 1.5, 3, 0.1)

    def dyaw_func_lc(idx):
        try:
            return dyaws[idx] * 0.5
        except:
            return dyaws[-1] * 0.5

    def dlat_func_lc(idx):
        try:
            return dlats[idx]
        except:
            return dlats[-1]

    editor = UnisceneEditor(uniscene_path)
    editor.add_agent_from_ego()

    editor.modify_ego(dlat_func=dlat_func_lc, dyaw_func=dyaw_func_lc)
    # editor.modify_ego()

    editor.save(save_path=os.path.join(os.path.dirname(uniscene_path), os.path.basename(uniscene_path).replace(".bak.json", ".json")))

    # editor = UnisceneEditor(uniscene_path)
    # editor.modify_ego(dlon_func=dlon_func_1)
    # editor.save(save_path=os.path.join(os.path.dirname(editor.uniscene_path), "unisceneproto_modify_back.json"))

    # editor = UnisceneEditor(uniscene_path)
    # editor.modify_ego(dlon_func=dlon_func_2)
    # editor.save(save_path=os.path.join(os.path.dirname(editor.uniscene_path), "unisceneproto_modify_forward.json"))

    # editor = UnisceneEditor(uniscene_path)
    # editor.modify_ego(dlat_func=dlat_func_1)
    # editor.save(save_path=os.path.join(os.path.dirname(editor.uniscene_path), "unisceneproto_modify_right.json"))

    # editor = UnisceneEditor(uniscene_path)
    # editor.modify_ego(dlat_func=dlat_func_2)
    # editor.save(save_path=os.path.join(os.path.dirname(editor.uniscene_path), "unisceneproto_modify_left.json"))


if __name__ == "__main__":
    # test_add_cutin()
    # test_modify_cutin()
    test_modify_ego()
