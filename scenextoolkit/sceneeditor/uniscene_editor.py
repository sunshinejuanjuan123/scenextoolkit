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

from scenextoolkit.utils.log import logger
from scenextoolkit.scenequery.elements import Track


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

    def apply_transform(self,
                        dlon_func: Callable = None,
                        dlat_func: Callable = None,
                        dyaw_func: Callable = None
                        ):
        ego_track = Track.from_proto_info(self.uniscene["tracks"][self.uniscene["sdc_track_index"]])

        transforms = {}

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

            tran = get_transform(dlon=dlon, dlat=dlat, dyaw=dyaw, enu_trans=ego_state.obj_state_to_transform_matrix)
            transforms[timestamp] = tran.tolist()

        self.uniscene["transforms"] = transforms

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


def test_apply_transform():
    from scenextoolkit.scenequery.slicer import uniscene_proto_slicer
    uniscene_path = "scenextoolkit/sceneeditor/uni.json"
    # uniscene_proto_slicer(uniscene_path, slice(40, 160))

    def dlon_func_1(idx):
        idx = idx + 40
        if idx <= 60:
            return 0
        if idx <= 100:
            return -(idx - 60) / 2
        if idx <= 140:
            return (idx - 140) / 2
        return 0

    def dlon_func_2(idx):
        idx = idx + 40
        if idx <= 60:
            return 0
        if idx <= 100:
            return (idx - 60) / 2
        if idx <= 140:
            return -(idx - 140) / 2
        return 0

    def dlat_func_1(idx):
        idx = idx + 40
        if idx <= 60:
            return 0
        if idx <= 100:
            return -(idx - 60) / 10
        if idx <= 140:
            return (idx - 140) / 10
        return 0

    def dlat_func_2(idx):
        idx = idx + 40
        if idx <= 60:
            return 0
        if idx <= 100:
            return (idx - 60) / 10
        if idx <= 140:
            return -(idx - 140) / 10
        return 0

    editor = UnisceneEditor(uniscene_path)
    editor.apply_transform(dlon_func=dlon_func_1)
    editor.save(save_path=os.path.join(os.path.dirname(editor.uniscene_path), "unisceneproto_modify_back.json"))

    editor = UnisceneEditor(uniscene_path)
    editor.apply_transform(dlon_func=dlon_func_2)
    editor.save(save_path=os.path.join(os.path.dirname(editor.uniscene_path), "unisceneproto_modify_forward.json"))

    editor = UnisceneEditor(uniscene_path)
    editor.apply_transform(dlat_func=dlat_func_1)
    editor.save(save_path=os.path.join(os.path.dirname(editor.uniscene_path), "unisceneproto_modify_right.json"))

    editor = UnisceneEditor(uniscene_path)
    editor.apply_transform(dlat_func=dlat_func_2)
    editor.save(save_path=os.path.join(os.path.dirname(editor.uniscene_path), "unisceneproto_modify_left.json"))


if __name__ == "__main__":
    # test_add_cutin()
    # test_modify_cutin()
    test_apply_transform()
