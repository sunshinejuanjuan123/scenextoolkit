from .logparser_tools.csv2openscenario.logcase_generator import LogCaseGenerator
from .logparser_tools.csv2json.gene_agent_lists import AgentListConfig
from .logparser_tools.geometry import *
from .logparser_tools.progress_thread import ProgressThread
import os
import json
import warnings
import pandas as pd
import multiprocessing


class CriticalEgoInfo:
    def __init__(self):
        # 初始加速度
        self.init_acc = None
        # 动作者id
        self.actor_id = 0
        # 规划路径
        self.planning_path = None
        # 停止点
        self.stop_point = None
        # 初速度
        self.init_velocity = 0
        # 路径
        self.path = []
        # 速度轨迹
        self.speed_trajectory = []
        # 接管时间
        self.takeover_time = int()
        # 接管时刻的速度
        self.over_taking_speed = float()
        # extent
        self.extent = Location(2.5, 0.9, 0)
        # 方向角
        self.heading = 0
        # 道路状态
        self.road_state = []
        # 转向角
        self.turning_angle = 0
        # 车道id
        self.plane_lane_id = None
        # 预期横向距离
        self.intention_lateral_distance = None

    def parse_from_csv(self, csv):
        self.takeover_time = csv.shape[0] - 1

        # 对csv文件进行解析，得到坐标和速度
        for ind in range(csv.shape[0]):
            # 坐标点
            pos_x, pox_y = csv.iloc[ind]["x"], csv.iloc[ind]["y"]
            # 速度
            speed_x, speed_y = csv.iloc[ind]["speed_x"], csv.iloc[ind]["speed_y"]
            # 方向角
            rad = csv.iloc[ind]["yaw"]

            self.path.append(Transform(Location(pos_x, pox_y, 0), Rotation(rad, 0, 0)))
            self.speed_trajectory.append(Location(speed_x, speed_y, 0))

        # 初速度
        self.init_velocity = self.speed_trajectory[0].abs()
        # 初始加速度
        self.init_acc = (
            self.speed_trajectory[1].abs() - self.speed_trajectory[0].abs()
        ) / 0.1


class LogParser:
    # track_id,x,y,z,lng,lat,rel_x,rel_y,rel_dis,speed_x,speed_y,s,acc_x,acc_y,obj_type,obj_position,yaw,rel_yaw,size_x,size_y,size_z,interval
    def __init__(
        self,
        name,
        trajectory_csv,
        env_info_json,
        scenario_tag="take_over",
        mode="no_ego",
        is_transition_case=False,
    ):
        """
        name: logcase name: 2022_07_27_15_26_06
        env:  SumoSimulation Env
        kernel: SumoSimulation kernel
        label_name: traci label_name
        """

        # 开始时间
        self.start_time = None
        # 关键路口id
        self.critical_junction_id = None
        # 红绿灯信息
        self.light_info = None
        # [新增] agent_list 中的红绿灯信息
        self.traffic_light_schedule = []
        self.v2x_traffic_light_schedule = []
        self.vru_warner = None
        self.veh_warner = None
        self.predictor = None
        self.final_issue = None
        self.collision_agent = None
        # 环境
        self.env = None
        # 场景生成器
        self.scene_generator = None
        # 关键车辆信息
        self.ego_info = CriticalEgoInfo()
        # 接管时间
        self.takeover_time = -1
        # 场景标签
        self.scenario_tag = scenario_tag
        # 关键时间点信息
        self.critical_time_info = None
        # 行动者列表配置
        self.actor_list_config = AgentListConfig()
        # 场景名称
        self.scenario_name = name
        # 标签
        self.tagger = None
        # 方向
        self.direction = None
        # 原始数据
        self.raw_data = trajectory_csv
        # 补充配置信息
        other_info = env_info_json
        # 自车数据
        ego_info = self.raw_data.loc[self.raw_data["track_id"] == "ego", :]
        if ego_info.shape[0] == 0:
            raise ValueError("ego info is empty, skip this case")
        # self.start_time = int(ego_info.iloc[0]["interval"].item())
        # 第一个交通参与者出现的时间作为开始时间
        self.start_time = int(self.raw_data.iloc[0]["interval"].item())
        self.raw_data.loc[:, "interval"] -= self.start_time
        self.raw_data.loc[:, "interval"].astype(int)
        ego_info.loc[:, "interval"] -= self.start_time
        ego_info.loc[:, "interval"].astype(int)

        if "tk_time" not in other_info:
            self.takeover_time = self.start_time
        else:
            self.takeover_time = int(other_info["tk_time"] - self.start_time)

        # 解析自车数据(初始化)
        self.ego_info.parse_from_csv(ego_info)

        # 解析json文件中的红绿灯信息
        if "light_info" in other_info:
            self.light_info = self.process_raw_light(other_info["light_info"])

        if "TrafficLightSchedule" in other_info:
            self.traffic_light_schedule = other_info["TrafficLightSchedule"]

        if "V2XTrafficLightSchedule" in other_info:
            self.v2x_traffic_light_schedule = other_info["V2XTrafficLightSchedule"]

        self.ego_info.takeover_time = self.takeover_time
        self.critical_time_info = self.raw_data.loc[
            self.raw_data["interval"] == self.takeover_time,
            ["track_id", "x", "y", "size_x", "size_y", "yaw", "s"],
        ]
        self.scene_generator = LogCaseGenerator(self.scenario_name, self.raw_data, mode)
        if "point_array" in other_info:
            self.ego_info.planning_path = other_info["point_array"]
        if "final_target" in other_info:
            self.ego_info.stop_point = other_info["final_target"]
        else:
            self.ego_info.stop_point = {
                "x": ego_info.iloc[-1]["x"],
                "y": ego_info.iloc[-1]["y"],
                "z": 0,
            }
        
        self.is_transition_case = is_transition_case

    def simulator_setup(self, critical_agents, data_mining=None):
        # set_up the simulator start config json file
        self.actor_list_config.modify_obstacle_info(self.raw_data)
        self.actor_list_config.modify_ego_info(self.ego_info)
        self.actor_list_config.modify_scenario_info(
            self.scenario_name, critical_agents, data_mining, self.is_transition_case
        )
        self.actor_list_config.modify_traffic_light_schedule(
            self.traffic_light_schedule
        )
        self.actor_list_config.modify_v2x_traffic_light_schedule(
            self.v2x_traffic_light_schedule
        )

    def case_transfer(
        self,
        output_path,
        parameters,
        critical_agents=[],
        main_agent=[],
        data_mining=None,
        ego_location=None,
        max_speed=None
    ):
        # transfer logcase2 xosc
        self.scene_generator.do_step(parameters, main_agent)
        # transfer logcase2 agent_list
        self.simulator_setup(critical_agents, data_mining)
        self.set_ego_location(ego_location)
        if max_speed is not None:
            self.actor_list_config.limit_ego_speed(max_speed)
        self.write(output_path)

    def write(self, output_path):
        if not os.path.exists(output_path):
            os.mkdir(output_path)
        xosc_path = os.path.join(output_path, "assets")
        if not os.path.exists(xosc_path):
            os.mkdir(xosc_path)
        sce_path = os.path.join(xosc_path, self.scenario_name) + ".xosc"
        route_path = os.path.join(output_path, "agent_list") + ".json"
        self.scene_generator.write(sce_path)
        self.actor_list_config.write(route_path)

    def process_raw_light(self, light_info):
        rscl_type = False
        for light_id, info in light_info.items():
            if info[0]["turn_type"][0].find("turntype") != -1:
                rscl_type = True
                break

        def process_turntype(s):
            new_s = s[8::]
            if new_s.find("Turn") != -1:
                return new_s[4::].lower()
            else:
                return new_s.lower()

        def process_signal(s):
            return s[6::].lower()

        new_light_info = {}
        for light_id, info_group in light_info.items():
            new_infos = []
            for info in info_group:
                if info["interval"] - self.start_time < 0:
                    continue
                if rscl_type:
                    turn_type = [process_turntype(info["turn_type"][0])]
                    signal_from = process_signal(info["from"])
                    signal_to = process_signal(info["to"])
                else:
                    turn_type = info["turn_type"]
                    signal_from = info["from"]
                    signal_to = info["to"]
                new_infos.append(
                    {
                        "interval": info["interval"] - self.start_time,
                        "turn_type": turn_type,
                        "from": signal_from,
                        "to": signal_to,
                        "x": info["x"],
                        "y": info["y"],
                    }
                )
            if len(new_infos) == 0:
                continue
            new_light_info[light_id] = new_infos
        return new_light_info

    def get_ego(self):
        return self.ego_info

    def get_traffic(self):
        return self.raw_data

    def get_critical_info(self):
        return self.critical_time_info

    def get_light_info(self):
        return self.light_info

    def get_predictor(self):
        return self.predictor, self.veh_warner, self.vru_warner

    def set_ego_location(self,ego_info):
        if ego_info is None:
            return
        for key in ["initialX","initialY","initialYaw","destinationX","destinationY","destinationYaw"]:
            if key in ego_info:
                self.actor_list_config.default_config['EgoCar'][key] = ego_info[key]