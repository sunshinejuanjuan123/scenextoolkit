from scenariogeneration import xosc
import copy
import json
import numpy as np
import pandas as pd
from scenariogeneration.xosc import entities
from .scenario_generator_base import ScenarioBase
from .maneuver import TrajectoryManeuver


config = {
    "name": "log_case",
    "global": {
        "road_file": "",
        "scene_graph": "Cutin",
        "ego_color": "red",
        "adversary_color": "white",
    },
    "VEHICLE": {
        "bounding_box": {
            "width": 2,
            "length": 5,
            "height": 1.8,
            "x_center": 2,
            "y_center": 0,
            "z_center": 0.9,
        },
        "front_axle": {
            "maxsteer": 0.5,
            "wheeldia": 0.8,
            "track_width": 1.68,
            "xpos": 2.98,
            "zpos": 0.4,
        },
        "rear_axle": {
            "maxsteer": 0.5,
            "wheeldia": 0.8,
            "track_width": 1.68,
            "xpos": 0,
            "zpos": 0.4,
        },
        "max_speed": 15,
        "max_acceleration": 5,
        "max_deceleration": 5,
    },
    "PEDESTRAIN": {
        "bounding_box": {
            "width": 0.25,
            "length": 0.5,
            "height": 1.8,
            "x_center": 2,
            "y_center": 0,
            "z_center": 0.9,
        },
        "mass": 75,
    },
    "BIKE": {
        "bounding_box": {
            "width": 2,
            "length": 5,
            "height": 1.8,
            "x_center": 2,
            "y_center": 0,
            "z_center": 0.9,
        },
        "front_axle": {
            "maxsteer": 0.5,
            "wheeldia": 0.8,
            "track_width": 1.68,
            "xpos": 2.98,
            "zpos": 0.4,
        },
        "rear_axle": {
            "maxsteer": 0.5,
            "wheeldia": 0.8,
            "track_width": 1.68,
            "xpos": 0,
            "zpos": 0.4,
        },
        "max_speed": 15,
        "max_acceleration": 5,
        "max_deceleration": 5,
    },
    "OBSTACLE": {
        "bounding_box": {
            "width": 2,
            "length": 5,
            "height": 1.8,
            "x_center": 2,
            "y_center": 0,
            "z_center": 0.9,
        },
        "mass": 100,
    },
    "UNKNOWN": {
        "bounding_box": {
            "width": 2,
            "length": 5,
            "height": 1.8,
            "x_center": 2,
            "y_center": 0,
            "z_center": 0.9,
        },
        "mass": 100,
    },
}


class LogCaseGenerator(ScenarioBase):
    FPS = 10
    IssueList = {
        "ParameterCondition": [
            "DISTANCE_TOO_CLOSE",
            "SLOW_BYPASS",
            "TIME_TO_COLLISION",
        ],
        "ValueCondition": [
            "ABNORMAL_STOP",
            "LOW_SPEEDING",
            "SLOW_STARTING",
            "OVER_LATERAL_SPEEDING",
            "UNREASONABLE_LANE_CHANGE",
            "OFF_CENTERLINE",
            "EMERGENCY_BRAKE",
        ],
        "RelativeLocationCondition": ["UNTIMELY_BYPASS", "UNTIMELY_LANE_CHANGE"],
    }

    def __init__(self, name, traj, mode):
        super().__init__(name, config)
        self.critical_agent = []
        self.mode = mode
        self.traj = copy.deepcopy(traj)
        self.traj["track_id"] = self.traj["track_id"].astype(dtype="str")
        self.traj["interval"] /= self.FPS
        self.ego_traj = copy.deepcopy(self.traj[self.traj["track_id"] == "ego"])
        # eliminate the ego time gap
        self.ego_time_gap = min(self.ego_traj["interval"])
        self.ego_end_time = max(self.ego_traj["interval"])
        # self.ego_traj["interval"] -= self.ego_time_gap
        # self.traj["interval"] -= self.ego_time_gap
        self.object_types = {}
        self.traffic_objects = {}
        # 静态障碍物初始化Action
        self.static_obstacle_action = {}

    def do_step(self, criterias, critical_agent=[]):
        for criteria in criterias:
            name = criteria["name"]
            parameter = criteria["parameter"]
            for condition_type, issues in LogCaseGenerator.IssueList.items():
                if name in issues:
                    func = getattr(LogCaseGenerator, "create{}".format(condition_type))
                    self.running_stop_test_trigger = func(name, parameter)
                    if condition_type == "ParameterCondition":
                        self.critical_agent.append(str(parameter["agent"]))
        self.critical_agent.extend(critical_agent)
        self.data_prep(if_shrink=False)
        self.generate()

    def data_prep(self, use_slides=None, if_shrink=False):
        for track_name, track_traj in self.traj.groupby(by=["track_id"]):
            if use_slides is not None:
                start, end = use_slides
                track_traj = track_traj[
                    (start <= track_traj["interval"]) & (track_traj["interval"] <= end)
                ]

            if len(track_traj) == 0:
                continue

            # 解析obj_type字段，截取VEHICLE、PEDESTRAIN、BIKE、OBSTACLE、UNKNOWN
            if isinstance(list(track_traj["obj_type"])[0], str):
                obj_type = list(track_traj["obj_type"])[0].split(".")[1]
            else:
                obj_type = list(track_traj["obj_type"])[0].name

            # 解析size_x、size_y、size_z字段，截取bounding_box的width、length、height
            size_x = list(track_traj["size_x"])[0]
            size_y = list(track_traj["size_y"])[0]
            size_z = list(track_traj["size_z"])[0]
            s = max(list(track_traj["s"]))

            self.object_types.setdefault(obj_type, {})
            self.object_types[obj_type]["width"] = size_x
            self.object_types[obj_type]["length"] = size_y
            self.object_types[obj_type]["height"] = size_z

            # type_key: default "VEHICLE", 用来修改config
            type_key = obj_type if obj_type in self.config else "VEHICLE"
            self.config[type_key]["bounding_box"]["width"] = size_x
            self.config[type_key]["bounding_box"]["length"] = size_y
            self.config[type_key]["bounding_box"]["height"] = size_z

            # todo: 修改bounding_box的x_center、y_center、z_center

            # 解析x,y,yaw字段
            x = list(track_traj["x"])[0]
            y = list(track_traj["y"])[0]
            yaw = list(track_traj["yaw"])[0]
            # 高度取值为bounding_box的size_z
            z = size_z

            # 去掉小数点及后面的数字
            if isinstance(track_name, str):
                track_name = track_name.split(".")[0]
            elif isinstance(track_name, tuple):
                track_name = track_name[0].split(".")[0]

            if track_name == "ego":
                if self.mode == "no_ego":
                    continue
                self.create_vehicles(
                    "ego_vehicle", track_name, "", self.config["VEHICLE"]
                )
            elif obj_type == "VEHICLE":
                # 加上前缀 vehicle
                track_name = "vehicle" + track_name
                self.create_vehicles(
                    "adversary_vehicle", track_name, "", self.config["VEHICLE"]
                )
            elif obj_type == "PEDESTRAIN":
                # 加上前缀 pedestrian
                track_name = "pedestrian" + track_name
                self.create_pedestrian(
                    "adversary_pedestrian", track_name, "", self.config["PEDESTRAIN"]
                )
            elif obj_type == "BIKE":
                # 加上前缀 bike
                track_name = "bike" + track_name
                self.create_vru("adversary_bike", track_name, "", self.config["BIKE"])
            elif obj_type == "OBSTACLE":
                # 加上前缀 obstacle
                track_name = "obstacle" + track_name
                self.create_obstacle(
                    "obstacle", track_name, "", self.config["OBSTACLE"]
                )
                self.static_obstacle_action[track_name] = {
                    "x": x,
                    "y": y,
                    "z": z,
                    "yaw": yaw,
                }
            elif obj_type == "UNKNOWN":
                if track_name not in self.critical_agent:
                    continue
                else:
                    # 加上前缀 obstacle
                    track_name = "obstacle" + track_name
                    self.create_obstacle(
                        "obstacle", track_name, "", self.config["OBSTACLE"]
                    )

                    self.static_obstacle_action[track_name] = {
                        "x": x,
                        "y": y,
                        "z": z,
                        "yaw": yaw,
                    }
            else:
                if track_name not in self.critical_agent:
                    continue
                else:
                    self.create_vehicles(
                        f"adversary_{obj_type}", track_name, "", self.config["VEHICLE"]
                    )
            self.traffic_objects[track_name] = {}
            traj = []
            vertex = []
            speed_x = []
            speed_y = []
            shrink_flag = if_shrink and (len(track_traj) >= 20)
            if track_name in self.critical_agent and s < 1:
                for i in range(int(self.ego_end_time * 10)):
                    row = track_traj.iloc[0]
                    pos = xosc.WorldPosition(x=row["x"], y=row["y"], z=0, h=row["yaw"])
                    traj.append(pos)
                    vertex.append(i / 10)
                    speed_x.append(row["speed_x"])
                    speed_y.append(row["speed_y"])
            for i, (index, row) in enumerate(
                track_traj.loc[
                    :, ["x", "y", "speed_x", "speed_y", "yaw", "interval"]
                ].iterrows()
            ):
                if i % 10 == 0 or (not shrink_flag):
                    pos = xosc.WorldPosition(x=row["x"], y=row["y"], z=0, h=row["yaw"])
                    traj.append(pos)
                    vertex.append(row["interval"])
                    speed_x.append(row["speed_x"])
                    speed_y.append(row["speed_y"])
            self.traffic_objects[track_name]["traj"] = traj
            self.traffic_objects[track_name]["vertex"] = vertex
            self.traffic_objects[track_name]["speed_x"] = speed_x
            self.traffic_objects[track_name]["speed_y"] = speed_y
            # if track_name == "ego":
            #     final_time = vertex[-1]

    def create_init(self):
        self.entities = xosc.Entities()
        self.init = xosc.Init()
        for name in self.user_defined_entities:
            self.entities.add_scenario_object(name, self.user_defined_entities[name])

        # 添加静态障碍物的初始位置
        for name in self.static_obstacle_action:
            self.init.add_init_action(
                name,
                xosc.TeleportAction(
                    xosc.WorldPosition(
                        x=self.static_obstacle_action[name]["x"],
                        y=self.static_obstacle_action[name]["y"],
                        z=self.static_obstacle_action[name]["z"],
                        h=self.static_obstacle_action[name]["yaw"],
                    ),
                ),
            )

    def create_params(self):
        super(LogCaseGenerator, self).create_params()
        ego_init_speed_x = list(self.ego_traj["speed_x"])[0]
        ego_init_speed_y = list(self.ego_traj["speed_y"])[0]
        ego_init_speed = abs(np.linalg.norm((ego_init_speed_x, ego_init_speed_y)))
        self.param_declarations.add_parameter(
            xosc.Parameter("EgoInitSpeed", xosc.ParameterType.double, ego_init_speed)
        )

    def create_story(self):
        for obj_name in self.traffic_objects:
            if not isinstance(
                self.user_defined_entities[obj_name], entities.MiscObject
            ):
                maneuver_name = "{}-TrajectoryManeuver".format(obj_name)
                if len(self.traffic_objects[obj_name]["traj"]) <= 1:
                    continue
                maneuver = TrajectoryManeuver(
                    self.name,
                    maneuver_name,
                    obj_name,
                    self.traffic_objects[obj_name]["traj"],
                    self.traffic_objects[obj_name]["vertex"],
                    self.traffic_objects[obj_name]["speed_x"],
                    self.traffic_objects[obj_name]["speed_y"],
                ).maneuver
                maneuver_group_name = "{}-ManeuverSequence".format(obj_name)
                self.create_maneuver_group(maneuver_group_name, obj_name, (maneuver,))
        start_triggers = self.create_default_start_triggers()
        self.create_act(
            "{}-Behavior".format(self.name), self.maneuver_groups, start_triggers
        )
        self.story = xosc.Story("{}-MyStory".format(self.name))
        self.story.add_act(self.acts["{}-Behavior".format(self.name)])

    def create_stop_triggers(self):
        stop_triggers = xosc.ConditionGroup(triggeringpoint="stop")
        stop_triggers.add_condition(self.running_stop_test_trigger)
        return stop_triggers

    @staticmethod
    def createParameterCondition(name, parameter):
        running_stop_test = xosc.ParameterCondition(
            parameter=str(parameter["agent"]),
            value=parameter["value"],
            rule=xosc.Rule.lessThan,
        )
        running_stop_test_trigger = xosc.ValueTrigger(
            name,
            delay=0,
            conditionedge=xosc.ConditionEdge.rising,
            valuecondition=running_stop_test,
            triggeringpoint="stop",
        )
        return running_stop_test_trigger

    @staticmethod
    def createValueCondition(name, parameter):
        running_stop_test = xosc.ParameterCondition(
            parameter="", value=parameter["value"], rule=xosc.Rule.lessThan
        )
        running_stop_test_trigger = xosc.ValueTrigger(
            name,
            delay=0,
            conditionedge=xosc.ConditionEdge.rising,
            valuecondition=running_stop_test,
            triggeringpoint="stop",
        )
        return running_stop_test_trigger

    @staticmethod
    def createRelativeLocationCondition(name, parameter):
        position = xosc.WorldPosition(x=parameter["x"], y=parameter["y"])
        running_stop_test = xosc.DistanceCondition(
            value="", rule=xosc.Rule.lessThan, position=position
        )
        running_stop_test_trigger = xosc.EntityTrigger(
            name,
            delay=0,
            conditionedge=xosc.ConditionEdge.rising,
            entitycondition=running_stop_test,
            triggerentity="wp",
        )
        return running_stop_test_trigger
