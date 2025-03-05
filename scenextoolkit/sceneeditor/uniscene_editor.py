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

from typing import Callable
from scipy.spatial.transform import Rotation as R

from scenextoolkit.utils.log import logger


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

    def save(self, save_path: str = None, indent=None, separators=(',', ':')):
        if save_path is None:
            save_path = os.path.join(os.path.dirname(self.uniscene_path), "unisceneproto_modify.json")

        with open(save_path, "w") as f:
            json.dump(self.uniscene, f, indent=indent, separators=separators)

        logger.info("save to {}".format(save_path))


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
        "heading": yaw+dyaw,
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


def test_add_cutin():
    uniscene_path = "/data/e2e/pvb18/2024_07_05_14_59_49_j6eGtParser/plannerGt/unisceneproto.json"
    uniscene_path = "/data/e2e/pvb18/2024_07_05_15_01_19_pilotGtParser/plannerGt/unisceneproto.json"

    editor = UnisceneEditor(uniscene_path)

    from scenextoolkit.sceneeditor.trajectory import dlon_func_cutin_tanh, dlat_func_cutin_tanh, dyaw_func_cutin_tanh

    editor.add_agent_from_ego(dlon_func=dlon_func_cutin_tanh, dlat_func=dlat_func_cutin_tanh, dyaw_func=dyaw_func_cutin_tanh)
    editor.add_agent_from_ego(dlon_func=lambda x:  min(x*5, 120), dlat_func=lambda x: -4)
    editor.add_agent_from_ego(dlon_func=lambda x:  80, dlat_func=lambda x: 4)

    editor.save()


if __name__ == "__main__":
    test_add_cutin()
