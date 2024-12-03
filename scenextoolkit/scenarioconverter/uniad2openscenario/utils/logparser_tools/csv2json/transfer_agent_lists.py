#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@author: zhuyuanqi@senseauto.com
@file: gen_agent_list.py
@time: 2022/8/31
@desc:
"""

import json
import os.path
import sys


def parse_scenarios(scenarios_json: str):
    with open(scenarios_json, "r") as f:
        scenarios = json.load(f)
    return scenarios


def get_ego_route(scenarios):
    head = scenarios['ego_vehicle']['location']
    head['yaw'] = scenarios['ego_vehicle']['rotation']['yaw']
    rear = scenarios['route'][-1]
    return head, rear


def get_ego_speed(scenarios):
    return float(scenarios['ego_vehicle']['speed'])


def get_agent_list_json(
    head, rear, speed,
    _is_out_of_time_limit_detection_enabled=True,
    _is_reach_destination_detection_enabled=True
):
    default_json = {
        "AgentList": [],
        "EgoCar": {
            "destinationR": 10,
            "destinationX": 397033.26015086123,
            "destinationY": 3420135.3060324476,
            "initialAcc": 0,
            "initialVelocity": 12.999474394981942,
            "initialX": 396858.87502852804,
            "initialY": 3419892.6068224739,
            "initialYaw": 1.0324249856465681
        },
        "EgoCarInvolved": 1,
        "MapConfig": {
            "map_init_utm_x": 396198,
            "map_init_utm_y": 3415274
        },
        "Metric": {
            "is_TTC_detection_enabled": True,
            "is_abrupt_brake_detection_enabled": True,
            "is_collision_detection_enabled": True,
            "is_hard_acc_detection_enabled": True,
            "is_hard_brake_detection_enabled": True,
            "is_lateral_acc_detection_enabled": True,
            "is_lateral_jerk_detection_enabled": True,
            "is_light_violation_detection_enabled": True,
            "is_long_time_stop_detection_enabled": True,
            "is_out_of_freespace_detection_enable": True,
            "is_out_of_roadside_detection_enabled": True,
            "is_out_of_time_limit_detection_enabled": _is_out_of_time_limit_detection_enabled,
            "is_reach_destination_detection_enabled": _is_reach_destination_detection_enabled,
            "max_acceleration": 2.2,
            "max_deceleration": -4,
            "max_lateral_acc": 3,
            "max_lateral_jerk": 4,
            "max_long_jerk": 30,
            "min_TTC": 0.8,
            "min_collision_distance": 0.3,
            "out_of_time_limit": 300,
            "reach_destination_distance_thres": 5,
            "reach_destination_vehicle_speed": 0.1,
            "stop_time_limit": 300
        },
        "ScenarioInfo": {
            "caseDescription": "",
            "caseDescriptionTags": [],
            "caseName": "scenario_segment_case",
            "place": "SH-LG",
            "path": ""
        },
        "mode": "logcase",
        "TrafficLightSchedule": []
    }

    default_json['EgoCar']["initialX"] = head['utm_x']
    default_json['EgoCar']["initialY"] = head['utm_y']
    default_json['EgoCar']["initialYaw"] = head['yaw'] / 180 * 3.1415926
    default_json["EgoCar"]['initialVelocity'] = speed
    default_json['EgoCar']["destinationX"] = rear['utm_x']
    default_json['EgoCar']["destinationY"] = rear['utm_y']
    return default_json


def save_agent_list(obj, path):
    with open(path, "w") as f:
        json.dump(obj, f)


if __name__ == '__main__':

    print("[ SumoPy ] generating agent_list.json by config in scenarios.json")
    scenarios_json_path = os.path.abspath(sys.argv[1])
    scenarios_mode = sys.argv[2]
    case_folder = os.path.dirname(scenarios_json_path)
    agent_list_path = os.path.join(case_folder, "agent_list.json")
    sc = parse_scenarios(scenarios_json_path)
    h, r = get_ego_route(sc)

    # default config
    is_reach_destination_detection_enabled = True
    is_out_of_time_limit_detection_enabled = True
    if scenarios_mode == "continuous:endless":
        r = {"utm_x": 1e8, "utm_y": 1e8}
        print("[ SumoPy] setting ego destination to an invalid pos.")
        is_reach_destination_detection_enabled = False
        is_out_of_time_limit_detection_enabled = False

    init_speed = get_ego_speed(sc)
    al = get_agent_list_json(h, r, init_speed, is_reach_destination_detection_enabled,
                             is_out_of_time_limit_detection_enabled)
    save_agent_list(al, agent_list_path)
