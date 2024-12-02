import copy
import json
from ..geometry import *
from .projection import Transform

tf = Transform()
tf.set_origin((121.93246779294896, 30.895136130451355, 0))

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
        "is_TTC_detection_enabled": False,
        "is_abrupt_brake_detection_enabled": False,
        "is_collision_detection_enabled": False,
        "is_hard_acc_detection_enabled": False,
        "is_hard_brake_detection_enabled": False,
        "is_lateral_acc_detection_enabled": False,
        "is_lateral_jerk_detection_enabled": False,
        "is_light_violation_detection_enabled": False,
        # "is_long_time_stop_detection_enabled": False,
        "is_out_of_freespace_detection_enable": False,
        "is_out_of_roadside_detection_enabled": False,
        # "is_out_of_time_limit_detection_enabled": False,
        # "is_reach_destination_detection_enabled": False,
        # "is_TTC_detection_enabled": True,
        # "is_abrupt_brake_detection_enabled": True,
        # "is_collision_detection_enabled": True,
        # "is_hard_acc_detection_enabled": True,
        # "is_hard_brake_detection_enabled": True,
        # "is_lateral_acc_detection_enabled": True,
        # "is_lateral_jerk_detection_enabled": True,
        # "is_light_violation_detection_enabled": True,
        "is_long_time_stop_detection_enabled": True,
        # "is_out_of_freespace_detection_enable": True,
        # "is_out_of_roadside_detection_enabled": True,
        "is_out_of_time_limit_detection_enabled": True,
        "is_reach_destination_detection_enabled": True,
        "max_acceleration": 2.2,
        "max_deceleration": -4,
        "max_lateral_acc": 3,
        "max_lateral_jerk": 4,
        "max_long_jerk": 30,
        "min_TTC": 0.8,
        "min_collision_distance": 0.3,
        "out_of_time_limit": 8,
        "reach_destination_distance_thres": 5,
        "reach_destination_vehicle_speed": 0.1,
        "stop_time_limit": 8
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

traffic_light = {
    "junction_id": 0,
    "road_pair_list": [],
    "section_time": [],
    "schedule": []
}

obstacle_info = {
    "type": "obstacle",
    "enu_base_path": [
        {
            "enu_x": -12931.20,
            "enu_y": -1439.73
        },
        {
            "enu_x": -12927.81,
            "enu_y": -1439.80
        },
        {
            "enu_x": -12927.88,
            "enu_y": -1443.04
        },
        {
            "enu_x": -12930.85,
            "enu_y": -1443.25
        }
    ],
    "height": 3,
    "label": "obstacle1",
    "perception_distance": 100,
    "trigger_type": "by_time"
}


class AgentListConfig:

    def __init__(self, js=None):
        if not js:
            self.default_config = default_json
        else:
            self.default_config = js
        self.ego_info = None

    def parse_from_old_version(self):
        pass

    def gene_obstacle(self):
        pass

    # 修改ego车辆信息
    def modify_ego_info(self, ego_info):
        self.ego_info = ego_info
        head = (ego_info.path[0].location.x, ego_info.path[0].location.y, 0)
        tail = (ego_info.stop_point['x'], ego_info.stop_point['y'], ego_info.stop_point['z'])
        self.default_config['EgoCar']["initialX"] = head[0]
        self.default_config['EgoCar']["initialY"] = head[1]
        self.default_config['EgoCar']["initialYaw"] = ego_info.path[0].rotation.yaw
        self.default_config["EgoCar"]['initialVelocity'] = ego_info.speed_trajectory[0].abs()
        self.default_config['EgoCar']["destinationX"] = tail[0]
        self.default_config['EgoCar']["destinationY"] = tail[1]
        self.default_config['EgoCar']['initialAcc'] = self.ego_info.init_acc

    # 限制主车最大速度
    def limit_ego_speed(self, max_speed):
        self.default_config["EgoCar"]['initialVelocity'] = min(self.default_config["EgoCar"]['initialVelocity'], max_speed)

    # 修改障碍物信息
    def modify_obstacle_info(self, scenario_info):
        obstacles = scenario_info.loc[scenario_info['obj_type'] == "ScenarioObjectType.OBSTACLE"]
        obstacle_ids = obstacles['track_id'].unique()
        agent_list = []

        def compute_base_path(cen_x, cen_y, yaw, length, width):
            heading_x, heading_y = math.cos(yaw), math.sin(yaw)
            corrected_vehicle_head = [length * heading_x,
                                      length * heading_y]

            sumo_loc = Location(cen_x, cen_y, 0)

            corrected_vehicle_edge = (width * heading_y, width * heading_x)
            # back_right, back_left, head_left, head_right
            obstacle_vehicle_bbx_array = [[sumo_loc.x - corrected_vehicle_head[0] + corrected_vehicle_edge[0],
                                           sumo_loc.y - corrected_vehicle_head[1] - corrected_vehicle_edge[1]],

                                          [sumo_loc.x - corrected_vehicle_head[0] - corrected_vehicle_edge[0],
                                           sumo_loc.y - corrected_vehicle_head[1] + corrected_vehicle_edge[1]],

                                          [sumo_loc.x + corrected_vehicle_head[0] - corrected_vehicle_edge[0],
                                           sumo_loc.y + corrected_vehicle_head[1] + corrected_vehicle_edge[1]],

                                          [sumo_loc.x + corrected_vehicle_head[0] + corrected_vehicle_edge[0],
                                           sumo_loc.y + corrected_vehicle_head[1] - corrected_vehicle_edge[1]]
                                          ]
            return obstacle_vehicle_bbx_array

        for ob_id in obstacle_ids:
            obstacle = obstacles.loc[obstacles['track_id'] == ob_id]
            if obstacle.shape[0] < 10:
                """
                In real world, the perception module always percepts some unreal obstacle flashing for 0.1 second,
                we should delete these obstacle in simulation
                """
                continue
            center_x, center_y = obstacle['x'].mean(), obstacle['y'].mean()
            size_x, size_y, height = obstacle['size_x'].mean(), obstacle['size_y'].mean(), obstacle['size_z'].mean()
            yaw = obstacle['yaw'].round(3).mode()[0].item()
            label = ob_id
            obs_info = copy.deepcopy(obstacle_info)
            obs_info['label'] = label
            obs_info['height'] = height
            obs_info['type'] = 'obstacle'
            obstacle_vehicle_bbx = compute_base_path(center_x, center_y, yaw, size_y / 2, size_x / 2)
            obs_info['enu_base_path'] = [{'enu_x': corner[0], 'enu_y': corner[1]} for corner in obstacle_vehicle_bbx]
            agent_list.append(obs_info)
        self.default_config["AgentList"] = agent_list

    # 修改场景信息
    def modify_scenario_info(self, scenario_info, critical_agents, function_scenario,is_transition_case):
        self.default_config['ScenarioInfo']["path"] = scenario_info
        self.default_config['Metric']['sumo_mode'] = "LOG"
        self.default_config['Metric']['sumo_step_length'] = 0.1
        self.default_config['Metric']['take_over_time'] = self.ego_info.takeover_time / 10
        self.default_config['Metric']['critical_agents'] = critical_agents
        self.default_config['Metric']['function_scenario'] = function_scenario
        self.default_config['ScenarioInfo']["transitionCase"] = is_transition_case

    # 搜索ego路径
    def search_ego_path(self, _map):
        path = self.ego_info.path
        pass_junction_dict = {}
        prev_wp = None
        for interval, point in enumerate(path):
            try:
                wp = _map.get_waypoint(Location(point.location.x, point.location.y, 0))
            except Exception as e:
                print(e)
                continue
            if wp.is_junction():
                junction_id = wp.wp.junction_ID
                jk_type = _map.check_junction_shape(junction_id)
                if jk_type not in ["straight_road", "bottle_neck"]:
                    pass_junction_dict.setdefault(junction_id, {"in_wp": None,
                                                                "out_wp": None,
                                                                "interval": None,
                                                                "last_location": None,
                                                                "direction": None})
                    if pass_junction_dict[junction_id]["in_wp"] is None:
                        pass_junction_dict[junction_id]["in_wp"] = prev_wp
                        pass_junction_dict[junction_id]["interval"] = interval
            else:
                if prev_wp and prev_wp.is_junction():
                    junction_id = prev_wp.wp.junction_ID
                    jk_type = _map.check_junction_shape(junction_id)
                    if jk_type not in ["straight_road", "bottle_neck"]:
                        if pass_junction_dict[junction_id]["out_wp"] is None:
                            pass_junction_dict[junction_id]["out_wp"] = wp
                        if pass_junction_dict[junction_id]["last_location"] is None:
                            pass_junction_dict[junction_id]["last_location"] = prev_wp.transform.location
                        if pass_junction_dict[junction_id]["direction"] is None:
                            in_wp = pass_junction_dict[junction_id]["in_wp"]
                            pass_junction_dict[junction_id]["direction"] = self.search_direction(in_wp, wp)
            prev_wp = wp
        return pass_junction_dict

    # 修改红绿灯信息
    def new_modify_traffic_light_info(self, traffic_light_info, _kernel, _map):
        pass_junction_dict = self.search_ego_path(_map)
        tk = self.ego_info.takeover_time
        traffic_light_schedules = []
        for junction_id in pass_junction_dict:
            info = pass_junction_dict[junction_id]
            out_location = info["last_location"]
            direction = info["direction"]
            in_edge_wp = info["in_wp"]
            out_edge_wp = info["out_wp"]
            interval = info["interval"]
            for light, info in traffic_light_info.items():
                useful = True
                if info[0]['interval'] > tk:
                    continue
                turn_type = info[0]['turn_type']
                if direction not in turn_type:
                    continue
                x = info[0]['x']
                y = info[0]['y']
                light_location = Location(x, y, 0)
                distance = compute_distance(light_location, out_location)
                if distance > 100:
                    continue
                new_light = copy.deepcopy(traffic_light)
                new_light["junction_id"] = junction_id
                in_edge = in_edge_wp.road_id
                out_edge = out_edge_wp.road_id
                in_edge_center = self.find_edge_center(in_edge, _kernel)
                out_edge_center = self.find_edge_center(out_edge, _kernel)
                new_light["road_pair_list"].append(
                    {
                        "from": ",".join([str(f) for f in in_edge_center]),
                        "to": ",".join([str(f) for f in out_edge_center])
                    }
                )

                section_time = []
                schedule = []
                for schedule_info in info:
                    state_list = schedule_info['from']
                    schedule.append(
                        {
                            "state_list": state_list
                        }
                    )
                    end_time = schedule_info["interval"]
                    if interval < end_time:
                        if not state_list or state_list == "black":
                            useful = False
                            break
                    section_time.append(
                        {
                            "end_time": end_time / 10
                        }
                    )
                if useful:
                    new_light["section_time"] = section_time
                    new_light["schedule"] = schedule
                    new_light["schedule_mode"] = "by_time"
                    traffic_light_schedules.append(new_light)
                else:
                    continue
        self.default_config['TrafficLightSchedule'] = traffic_light_schedules

    def modify_traffic_light_schedule(self, traffic_light_schedule):
        # 直接使用原始红绿灯信息
        self.default_config["TrafficLightSchedule"] = traffic_light_schedule

    def modify_v2x_traffic_light_schedule(self, traffic_light_schedule):
        self.default_config["V2XTrafficLightSchedule"] = traffic_light_schedule

    def modify_traffic_light_info(self, traffic_light_info, _kernel, _map):
        # self.default_config["TrafficLightSchedule"] = traffic_light_info
        tk = self.ego_info.takeover_time
        traffic_light_schedules = []
        for light, info in traffic_light_info.items():
            new_light = copy.deepcopy(traffic_light)
            interval = info[0]['interval']
            location = self.ego_info.path[interval].location
            turn_type = info[0]['turn_type']
            x = info[0]['x']
            y = info[0]['y']
            try:
                wp = _map.get_waypoint(Location(x, y, 0))
            except AttributeError:
                print("the wp find error")
                continue
            junction_ID = wp.wp.junction_ID
            new_light["junction_id"] = junction_ID
            # straight_out_edge
            out_edge = wp.next(5)[0].road_id
            out_edge_center = self.find_edge_center(out_edge, _kernel)
            h = _map.get_waypoint(Location(location.x, location.y, 0))
            # find vehicle_in_edge
            while h.wp.junction_ID != junction_ID:
                h_lists = h.next(5)
                if len(h_lists) == 0:
                    break
                else:
                    h = h_lists[0]
            in_edge_wp = h.previous(10)[0]
            in_edge = in_edge_wp.road_id
            in_edge_center = self.find_edge_center(in_edge, _kernel)
            if "straight" in turn_type:
                new_light["road_pair_list"].append(
                    {
                        "from": ",".join([str(f) for f in in_edge_center]),
                        "to": ",".join([str(f) for f in out_edge_center])
                    }
                )

            # if "left" in turn_type:
            #     # find left edge
            #     while in_edge_wp.get_left_lane():
            #         in_junction_wp = in_edge_wp.next(30)
            #         left_wp = self.judge_direction(in_edge_wp, in_junction_wp)
            #         h = h.get_left_lane()
            #         if left_wp:
            #             # find out left_edge
            #             while left_wp.wp.junction_ID != junction_ID:
            #                 left_wp = left_wp.next(10)[0]
            #             left_edge = left_wp.lane_id
            #             left_edge_center = self.find_edge_center(left_edge, _kernel)
            #             new_light["road_pair_list"].append(
            #                 {
            #                     "from": ",".join([str(f) for f in left_edge_center]),
            #                     "to": ",".join([str(f) for f in out_edge_center])
            #                 }
            #             )
            #             break
            section_time = []
            schedule = []
            for schedule_info in info:
                state_list = schedule_info['from']
                schedule.append(
                    {
                        "state_list": state_list
                    }
                )
                end_time = schedule_info["interval"]
                section_time.append(
                    {
                        "end_time": end_time / 10
                    }
                )
            new_light["section_time"] = section_time
            new_light["schedule"] = schedule
            new_light["schedule_mode"] = "by_time"
            traffic_light_schedules.append(new_light)
            # the position ego see light
        self.default_config['TrafficLightSchedule'] = traffic_light_schedules

    def judge_direction(self, in_edge_wp, in_junction_wp):
        left_wp = None
        for wp in in_junction_wp:
            norm_target, d_angle = distance_angle(wp.transform.location, in_edge_wp.transform.location,
                                                  in_edge_wp.transform.rotation.yaw)
            if d_angle < -5:
                left_wp = wp
                break
        return left_wp

    def search_direction(self, in_edge_wp, out_wp):
        norm_target, d_angle = distance_angle(out_wp.transform.location, in_edge_wp.transform.location,
                                              math.radians(90 - in_edge_wp.transform.rotation.yaw))
        if abs(d_angle) < 10:
            direction = "straight"
        elif d_angle <= -10:
            if d_angle < -120:
                direction = "left_round"
            else:
                direction = "left"
        else:
            if d_angle > 120:
                direction = "right_round"
            else:
                direction = "right"
        return direction

    def find_edge_center(self, edge_id, _kernel):
        edge = _kernel.sumo_input.net_xml.sumolibNet.getEdge(edge_id)
        edge_shape = edge.getShape()
        pt = edge_shape[int(len(edge_shape) / 2)]
        op = tf.ENU2LLH((pt[0], pt[1], 0))
        return op[0], op[1]

    def write(self, path):
        with open(path, 'w') as f:
            json.dump(self.default_config, f)


def get_agent_list_json(
        head, rear, speed,
        _is_out_of_time_limit_detection_enabled=True,
        _is_reach_destination_detection_enabled=True
):
    default_json['EgoCar']["initialX"] = head['utm_x']
    default_json['EgoCar']["initialY"] = head['utm_y']
    default_json['EgoCar']["initialYaw"] = head['yaw'] / 180 * 3.1415926
    default_json["EgoCar"]['initialVelocity'] = speed
    default_json['EgoCar']["destinationX"] = rear['utm_x']
    default_json['EgoCar']["destinationY"] = rear['utm_y']
    return default_json