from .geometry import *
from functools import wraps
from enum import Enum
from collections import defaultdict, deque
import numpy as np
import math
from easydict import EasyDict as edict


def vector(location_1, location_2):
    """
    Returns the unit vector from location_1 to location_2

        :param location_1, location_2: carla.Location objects
    """
    x = location_2.x - location_1.x
    y = location_2.y - location_1.y
    z = location_2.z - location_1.z
    norm = np.linalg.norm([x, y, z]) + np.finfo(float).eps

    return [x / norm, y / norm, z / norm]


def choose_at_junction(current_waypoint, next_choices):
    """
    This function chooses the appropriate waypoint from next_choices based on direction
    """
    current_transform = current_waypoint.transform
    current_location = current_transform.location
    projected_location = current_location + \
                         Location(
                             x=math.sin(math.radians(current_transform.rotation.yaw)),
                             y=math.cos(math.radians(current_transform.rotation.yaw)),
                             z=0)
    current_vector = vector(current_location, projected_location)
    direction = []
    for waypoint in next_choices:
        if waypoint.next(20):
            waypoint = waypoint.next(30)[0]
        elif waypoint.next(10):
            waypoint = waypoint.next(10)[0]
        select_vector = vector(current_location, waypoint.transform.location)
        cross = np.cross(current_vector, select_vector)[2]
        inner = np.dot(current_vector, select_vector)
        if cross > 0.05:
            direction.append(1) # zuo
        elif cross < -0.05:
            direction.append(2) # you
        else:
            if inner > 0:
                direction.append(0) # direct
            else:
                direction.append(3) # diaotou
    return direction


class LaneChange(Enum):
    # no doc
    def __init__(self, *args, **kwargs):  # real signature unknown
        pass

    Both = 3
    Left = 2
    names = {
        'Both': 3,
        'Left': 2,
        'NONE': 0,
        'Right': 1,
    }
    NONE = 0
    Right = 1
    values = {
        0: 0,
        1: 1,
        2: 2,
        3: 3,
    }
    __slots__ = ()


def get_lane_change(lane_change):
    if lane_change == 0:
        return LaneChange.NONE
    elif lane_change == 1:
        return LaneChange.Right
    elif lane_change == 2:
        return LaneChange.Left
    else:
        return LaneChange.Both


JunctionOption = {
    1: "LEFT",
    2: "RIGHT",
    0: "DIRECT",
    3: "TURN"
}


RoadDirection = {
    0: "SELF",
    1: "RIGHT",
    2: "OPPO",
    3: "LEFT"
}


class RoadOption(Enum):
    """
    RoadOption represents the possible topological configurations when moving from a segment of lane to other.
    """
    VOID = -1
    LEFT = 1
    RIGHT = 2
    STRAIGHT = 3
    LANEFOLLOW = 4
    CHANGELANELEFT = 5
    CHANGELANERIGHT = 6


def fix(func):
    @wraps(func)
    def with_logging(*args, **kwargs):
        try:
            return func(*args, **kwargs)
        except Exception:
            return None

    return with_logging


class T_Junction:

    def __init__(self, junction):
        self.hash_road = junction.road_hash
        self.ego_pos = None
        self.find_direct()

    def find_direct(self):
        ego_wp = self.hash_road[0][next(iter(self.hash_road[0]))]
        left_wp = self.hash_road[1][next(iter(self.hash_road[1]))]
        right_wp = self.hash_road[2][next(iter(self.hash_road[2]))]
        yaw_diff = abs(left_wp.transform.rotation.yaw - ego_wp.transform.rotation.yaw)
        yaw_diff2 = abs(left_wp.transform.rotation.yaw - right_wp.transform.rotation.yaw)
        yaw_diff3 = abs(ego_wp.transform.rotation.yaw - right_wp.transform.rotation.yaw)
        if abs(math.cos(math.radians(yaw_diff2))) > abs(math.cos(math.radians(yaw_diff))):
            if abs(math.cos(math.radians(yaw_diff2))) > abs(math.cos(math.radians(yaw_diff3))):
                self.ego_pos = "edge"
            else:
                self.ego_pos = "have_left"
        else:
            if abs(math.cos(math.radians(yaw_diff))) > abs(math.cos(math.radians(yaw_diff3))):
                self.ego_pos = "have_right"
            else:
                self.ego_pos = "have_left"

    def road_direction(self):
        """
        Return the available direction in the junction
        """
        directions = set()
        for road in self.hash_road:
            if road == 0:
                continue
            if road == 1:
                if self.ego_pos == "edge":
                    real_road = 1
                elif self.ego_pos == "have_left":
                    real_road = 1
                else:
                    real_road = 2
            if road == 2:
                if self.ego_pos == "edge":
                    real_road = 3
                elif self.ego_pos == "have_left":
                    real_road = 2
                else:
                    real_road = 3

            edges = self.hash_road[road]
            for edge in edges:
                if edge == -1:
                    continue
                wp = edges[edge]
                road_direction = set()
                while wp.get_left_lane():
                    wp = wp.get_left_lane()
                ind = 0
                while wp:
                    wp_list = wp.next(2)
                    optional_direction = choose_at_junction(wp, wp_list)
                    for direction in optional_direction:
                        road_direction.add(direction)
                        directions.add(real_road * 100 + edge * 10 + direction)
                    ind += 1
                    wp = wp.get_right_lane()
        return directions


class Junction:

    def __init__(self, current_wp, topology):
        self.wp = current_wp
        self.tp = topology
        ego_fv = get_forward_vector(current_wp.transform.rotation)
        self.ego_fv = [ego_fv.x, ego_fv.y, ego_fv.z]
        self.road_hash = None
        self._create_intersection()

    def _create_intersection(self):
        cross_to_waypoint = {}
        less_to_waypoint = {}
        road_id_set = set()
        # use cross and dot to calculate the road forward_vector relation
        for connection in self.tp:
            for index, wp in enumerate(connection):
                if index == 1:
                    start_wp = wp.next(1)[0]
                    while start_wp.get_junction():
                        start_wp = start_wp.next(1)[0]
                    current_vector = get_forward_vector(start_wp.transform.rotation)
                    current_vector = [-current_vector.x, -current_vector.y, -current_vector.z]
                    section_id = -1
                else:
                    start_wp = wp.previous(1)[0]
                    while start_wp.get_junction():
                        start_wp = start_wp.previous(1)[0]
                    current_vector = get_forward_vector(start_wp.transform.rotation)
                    current_vector = [current_vector.x, current_vector.y, current_vector.z]
                    section_id = 1
                start_wp.section_id = section_id
                if start_wp.road_id in road_id_set:
                    continue
                cross = np.cross(current_vector, self.ego_fv)[2]
                inner = np.dot(current_vector, self.ego_fv)
                if inner > 0:
                    cross_to_waypoint[cross] = start_wp
                else:
                    less_to_waypoint[cross] = start_wp
                road_id_set.add(start_wp.road_id)

        # To get the timeround rank
        road_id_rank1 = [value for key, value in sorted(cross_to_waypoint.items(), key=lambda x: x[0], reverse=True)]
        road_id_rank2 = [value for key, value in sorted(less_to_waypoint.items(), key=lambda x: x[0])]
        road_id_rank1.extend(road_id_rank2)
        road_id_rank1 = deque(road_id_rank1)
        # The ego road may not rank first in the list
        index = 0
        while road_id_rank1[0].road_id != self.wp.road_id and not 200 > abs(road_id_rank1[0].transform.rotation.yaw - self.wp.transform.rotation.yaw) > 160:
            index += 1
            s = road_id_rank1.popleft()
            if 20 > abs(s.transform.rotation.yaw - self.wp.transform.rotation.yaw) > -20:
                continue
            road_id_rank1.append(s)
            if index > len(road_id_rank1):
                break
        hash_road = defaultdict(dict)
        index = 0

        # make the road_section hash
        prev_road = road_id_rank1.popleft()
        while len(road_id_rank1) != 0:
            road = road_id_rank1.popleft()
            if prev_road.section_id < 0:
                section = -1
                hash_road[index][section] = prev_road
            else:
                section = 1
                hash_road[index][section] = prev_road
            if not 200 > abs(road.transform.rotation.yaw - prev_road.transform.rotation.yaw) > 160:
                index += 1
            prev_road = road

        if prev_road.section_id < 0:
            section = -1
            hash_road[index][section] = prev_road
        else:
            section = 1
            hash_road[index][section] = prev_road
        self.road_hash = hash_road
        return hash_road

    def road_direction(self):
        """
        Return the available direction in the junction
        """
        directions = set()
        for road in self.road_hash:
            if road == 0:
                continue
            edges = self.road_hash[road]
            for edge in edges:
                if edge == -1:
                    continue
                wp = edges[edge]
                road_direction = set()
                while wp.get_left_lane():
                    wp = wp.get_left_lane()
                ind = 0
                while wp:
                    wp_list = wp.next(2)
                    optional_direction = choose_at_junction(wp, wp_list)
                    for direction in optional_direction:
                        road_direction.add(direction)
                        directions.add(road * 100 + edge * 10 + direction)
                    ind += 1
                    wp = wp.get_right_lane()
        return directions


class MarkRecord:

    def __init__(self, road_mark_id=None, type=None, weight=None, color=None, material=None, width=None,
                 lane_change=None, height=None, type_name=None, type_width=None):
        """
        :param road_mark_id: Unique identifer for the road mark
        :param type: Type of the road mark
        :param weight: Weight of the road mark.
        :param color: Color of the road mark.
        :param material: Material of the road mark (identifiers to be defined, use "standard" for the moment
        :param width: Width of the road mark –optional
        :param lane_change: Check LaneChange definition
        :param height:Physical distance of top edge of road mark from reference plane of the lane
        :param type_name: Name of the road mark type if it has one.
        :param type_width: Width of the road mark type if it has one.
        """
        self.road_mark_id = road_mark_id
        self.type = type
        self.weight = weight
        self.color = color
        self.material = material
        self.width = width
        self.lane_change = get_lane_change(lane_change)
        self.height = height
        self.type_name = type_name
        self.type_width = type_width


class FakeWaypoint:

    def __init__(self, transform):
        self.transform = transform


class Waypoint:

    def __init__(self, waypoint, transform, _map, mark_record):
        self.transform = transform
        self.wp = waypoint
        self.map = _map
        self.lane_id = waypoint.lane_id
        self.road_id = waypoint.edge_id
        self.section_id = None
        self.mark_record = mark_record

    @staticmethod
    def from_transform(transform, _map):
        try:
            wp = _map.get_waypoint(transform.location)
            wp.transform = transform
        except AttributeError:
            wp = FakeWaypoint(transform)
        return wp

    def get_lane_id(self):
        return self.wp.lane_id

    def next(self, dis):
        return self.map.get_next(self, dis)

    def previous(self, dis):
        return self.map.get_previous(self, dis)

    def get_right_lane(self):
        return self.map.get_right(self)

    def get_left_lane(self):
        return self.map.get_left(self)

    @property
    def lane_change(self):
        return self.mark_record.lane_change

    def is_junction(self):
        return self.wp.is_in_junction

    def get_junction(self):
        return self.wp.junction_ID


class SumoMap:

    def __init__(self, kernel):
        self._kernel = kernel
        self.nava_api = self._kernel.navi_api
        self.xosc_map = self._kernel.sumo_input.xosc_map
        self.map_csv = self.xosc_map.get_road_info()

    def check_junction_shape(self, junction_id):
        return self.map_csv.loc[self.map_csv["junction_id"] == junction_id]['junction_type'].item()

    def trace_route(self, origin, destination):
        route = self.nava_api.traci_route(origin.wp, destination.wp)
        return [self.transfer_waypoint(res) for res in route]

    def get_next_junction(self, wp):
        edge_id = wp.road_id
        lane_id = wp.lane_id
        lane = self._kernel.sumo_input.net_xml.sumolibNet.getLane(lane_id)
        length = lane.getLength()
        edge = self._kernel.sumo_input.net_xml.sumolibNet.getEdge(edge_id)
        next_node = edge.getToNode()
        prev_dis = wp.wp.s
        remain_dis = length - prev_dis
        return next_node._id, remain_dis

    def get_previous_junction(self, wp):
        edge_id = wp.road_id
        lane_id = wp.lane_id
        edge = self._kernel.sumo_input.net_xml.sumolibNet.getEdge(edge_id)
        prev_node = edge.getIncoming().getToNode()
        prev_dis = wp.wp.s
        return prev_node._id, prev_dis

    def get_previous_edge(self, wp):
        pass

    def get_next_edge(self, wp):
        pass

    def get_waypoint(self, location):
        """
        :param location:
        :param lane_type: Driving, walking so on
        :return:
        """
        res = self.nava_api.get_waypoint(location.x, location.y)
        try:
            res = self.transfer_waypoint(res)
        except AttributeError:
            print('navi_api can not find the location')
            # with open("/home/SENSETIME/gaoziyan/Sensetime/scenarioplayer/logs/navi_wrong_point/failure_scenario.txt", 'a') as f:
            #     f.write('location_x{}'.format(location.x) + 'location_y{}'.format(location.y) + '\n')
            raise AttributeError
            # location_x-2348.7433678224897location_y-2220.6953312477535
        return res

    def get_waypoint_xodr(self, lane_id, s):
        res = self.nava_api.get_waypoint_xodr(lane_id, s)
        res = self.transfer_waypoint(res)
        return res

    def build_junction_topo(self, wp):
        junction_wp = wp.next(2)[0]
        while not junction_wp.is_junction():
            junction_wp = junction_wp.next(2)[0]
        topo = self.get_junction_waypoints(junction_wp.get_junction())
        junction = Junction(wp, topo)
        return junction

    def get_junction_waypoints(self, junction_id):
        topo = self.nava_api.get_junction_waypoints(junction_id)
        new_topo = []
        for segment in topo:
            head = self.transfer_waypoint(segment[0])
            tail = self.transfer_waypoint(segment[1])
            new_topo.append((head, tail))
        return new_topo

    def generate_topology(self):
        topology = self.nava_api.generate_topology()
        new_topo = []
        for segment in topology:
            head = self.transfer_waypoint(segment[0])
            tail = self.transfer_waypoint(segment[1])
            new_topo.append((head, tail))
        return new_topo

    def get_next(self, wp, dis):
        res = self.nava_api.get_next(wp.wp, dis)
        res = self.transfer(res)
        return res

    @fix
    def get_previous(self, wp, dis):
        res = self.nava_api.get_previous(wp.wp, dis)
        res = self.transfer(res)
        return res

    def transfer_position(self, junction, road, edge, dire, lane, s, offset):
        wp = junction.road_hash[road][edge]
        if edge == -1:
            while wp.get_left_lane():
                wp = wp.get_left_lane()
            for _ in range(lane):
                wp = wp.get_right_lane()
            real_wp = self.get_waypoint_xodr(wp.lane_id, s)
        else:
            road_direction = defaultdict(list)

            while wp.get_left_lane():
                wp = wp.get_left_lane()
            ind = 0

            while wp:
                wp_list = wp.next(2)
                optional_direction = choose_at_junction(wp, wp_list)
                for direction in optional_direction:
                    road_direction[direction].append(wp)
                ind += 1
                wp = wp.get_right_lane()

            try:
                real_wp = road_direction[dire][lane]
            except Exception:
                for dire in road_direction:
                    if len(road_direction[dire]) != 0:
                        real_wp = road_direction[dire][lane]
                        break
                print('No such direction or the number of lane in this road, please check the parameter')
            real_wp_ls = real_wp.previous(s)
            if real_wp_ls:
                real_wp = real_wp_ls[0]
            else:
                raise AttributeError
        lateral_vec = GetRightVector(real_wp.transform.rotation)
        location = real_wp.transform.location - Location(lateral_vec[0], lateral_vec[1], lateral_vec[2]) * offset
        return location, real_wp.transform.rotation

    @fix
    def get_left(self, wp):
        res = self.nava_api.get_left(wp.wp)
        res = self.transfer_waypoint(res)
        return res

    @fix
    def get_right(self, wp):
        res = self.nava_api.get_right(wp.wp)
        res = self.transfer_waypoint(res)
        return res

    def transfer(self, res):
        WaypointList = []
        for waypoint in res:
            wpt = self.transfer_waypoint(waypoint)
            WaypointList.append(wpt)
        return WaypointList

    def transfer_waypoint(self, res):
        trans = Transform(Location(res.x, res.y, res.z), Rotation(yaw=res.yaw, pitch=res.pitch, roll=res.roll))
        record = MarkRecord(type=res.type, width=res.width, lane_change=res.lane_change)
        wp2 = Waypoint(res, trans, self, record)
        return wp2


def serialization(wpt):
    dic = {}
    if isinstance(wpt, (str, float, int, list)) or not wpt:
        return wpt
    for attr, value in wpt.__dict__.items():
        if attr == 'map' or attr == 'mark_record':
            continue
        dic.update({attr: serialization(value)})
    return dic


def re_serialization(wpt):
    tf = Transform(
            Location(wpt['transform']['location']['x'],
                     wpt['transform']['location']['y'],
                     wpt['transform']['location']['z']),
            Rotation(wpt['transform']['rotation']['yaw'],
                     wpt['transform']['rotation']['pitch'],
                     wpt['transform']['rotation']['roll']))
    return Waypoint(edict(wpt['wp']), tf, map=None, mark_record=None)


class GlobalRoutePlanner(object):
    """
    This class provides a very high level route plan.
    Instantiate the class by passing a reference to
    A GlobalRoutePlannerDAO object.
    """
    def __init__(self, map):
        self._map = map

    def trace_route(self, origin, destination):
        """
        This method returns list of (carla.Waypoint, RoadOption)
        from origin to destination.
        """
        return self._map.trace_route(origin, destination)
