#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2024/10/15 11:06:30
@Desc: check agentlist and add missing default or force update key-values 

'''

import json


def load_json(filename: str):
    with open(filename, "r") as f:
        agent_list = json.load(f)
    return agent_list


def save_json(filename: str, agent_list: dict):
    with open(filename, "w") as f:
        json.dump(agent_list, f)


def add_default(agent_list: dict, agent_list_default: dict):
    # 只在没有缺省值时补全
    for key, value in agent_list_default.items():
        if not key in agent_list:
            agent_list.update({key: value})
        else:
            if isinstance(value, dict):
                add_default(agent_list[key], value)


def add_update(agent_list: dict, agent_list_update: dict):
    # 使用updatejson强制覆盖键值对，应保留树状结构
    # 除非确定不应该包含list类型
    for key, value in agent_list_update.items():
        if key not in agent_list:
            agent_list.update({key: value})
        else:
            if isinstance(value, dict):
                add_update(agent_list[key], value)
            else:
                agent_list.update({key: value})


DEFAULT_JSON = {
    "Metric": {
        "is_TTC_detection_enabled": False,
        "is_abrupt_brake_detection_enabled": False,
        "is_collision_detection_enabled": False,
        "is_hard_acc_detection_enabled": False,
        "is_hard_brake_detection_enabled": False,
        "is_lateral_acc_detection_enabled": False,
        "is_lateral_jerk_detection_enabled": False,
        "is_light_violation_detection_enabled": False,
        "is_out_of_freespace_detection_enable": False,
        "is_out_of_roadside_detection_enabled": False,
        "is_out_of_time_limit_detection_enabled": False,
        "is_reach_destination_detection_enabled": False,
        "is_long_time_stop_detection_enabled": True,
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
        "stop_time_limit": 300,
        "sumo_mode": "LOG",
        "sumo_step_length": 0.1,
        "take_over_time": 0.0,
        "critical_agents": [],
        "function_scenario": None
    },
    "EgoCar": {
        "destinationYaw": 0
    }
}


class CaseChecker:

    def run(self, args):
        self.checker(args.input, args.output, args.default, args.update)

    def checker(self, input, output, default, update):

        agent_list = load_json(input)

        if not default == None:
            agent_list_default = load_json(default)
        else:
            agent_list_default = DEFAULT_JSON

        add_default(agent_list, agent_list_default)

        if not update == None:
            agent_list_update = load_json(update)
            add_update(agent_list, agent_list_update)

        save_json(output, agent_list)
