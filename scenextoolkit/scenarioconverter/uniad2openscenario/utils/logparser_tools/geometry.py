import math
import numpy as np


class Location:

    def __init__(self, x, y, z):
        self.x = x
        self.y = y
        self.z = z

    def __sub__(self, other):
        return Location(self.x - other.x, self.y - other.y, self.z - other.z)

    def __add__(self, other):
        return Location(self.x + other.x, self.y + other.y, self.z + other.z)

    def __truediv__(self, other):
        return Location(self.x / other, self.y / other, self.z / other)

    def __mul__(self, other):
        if isinstance(other, Location):
            return Location(self.x * other, self.y * other, self.z * other)
        elif isinstance(other, int):
            return Location(self.x * other, self.y * other, self.z * other)
        elif isinstance(other, float):
            return Location(self.x * other, self.y * other, self.z * other)
        else:
            raise TypeError

    def __eq__(self, other):
        self.x = other.x
        self.y = other.y
        self.z = other.z

    def norm(self):
        if self.x != 0 or self.y != 0:
            lon = np.sqrt(self.x ** 2 + self.y ** 2)
            self.x /= lon
            self.y /= lon

    def mul(self, other):
        return Location(self.x * other, self.y * other, self.z * other)

    def abs(self):
        return math.sqrt(self.x ** 2 + self.y ** 2)


class Rotation:

    def __init__(self, yaw, pitch=None, roll=None):
        self.yaw = yaw
        self.pitch = pitch
        self.roll = roll


class Transform:

    def __init__(self, location: Location = None, rotation=None):
        self.location = location
        self.rotation = rotation


class Vector3D:

    def __init__(self, length, width, height):
        self.x = length
        self.y = width
        self.z = height

class Vector2D:

    def __init__(self, length, width):
        self.x = length
        self.y = width


def compute_distance(location1, location2):
    """
    Returns the 2D distance from a waypoint to a vehicle

    Parameters
    ----------
    waypoint : carla.Waypoint
        Actual waypoint.

    vehicle_transform : carla.transform
        Transform of the target vehicle.
    """
    x = location1.x - location2.x
    y = location1.y - location2.y

    return math.sqrt(x * x + y * y)


def distance_angle(target_location, current_location, orientation):
    """
    Calculate the vehicle current relative distance to target location.
    """
    t_v = Location(target_location.x - current_location.x, target_location.y - current_location.y, 0)
    # t_v.norm()
    target_vector = np.array([t_v.x, t_v.y])
    norm_target = np.linalg.norm(target_vector) + 1e-10

    forward_vector = np.array(
        [math.cos(orientation),
         math.sin(orientation)])
    d_angle = math.degrees(
        math.acos(
            np.clip(
                np.dot(
                    forward_vector, target_vector) / norm_target, -1., 1.)))
    if np.cross(target_vector, forward_vector) > 0:
        add = 1
    else:
        add = -1
    return norm_target, d_angle * add


def cal_distance_angle(target_location, current_location, orientation):
    """
    Calculate the vehicle current relative distance to target location.

    Parameters
    ----------
    target_location : .Location
        The target location.

    current_location : .Location
        The current location .

    orientation : carla.Rotation
        Orientation of the reference object.

    Returns
    -------
    distance : float
        The measured distance from current location to target location.

    d_angle : float)
        The measured rotation (angle) froM current location
        to target location.
    """
    target_vector = np.array([target_location.x -
                              current_location.x, (target_location.y -
                                                   current_location.y)])
    norm_target = np.linalg.norm(target_vector) + 1e-10

    forward_vector = np.array(
        [math.sin(math.radians(orientation)),
         math.cos(math.radians(orientation))])
    d_angle = math.degrees(
        math.acos(
            np.clip(
                np.dot(
                    forward_vector, target_vector) / norm_target, -1., 1.)))
    return norm_target, d_angle


def cal_angle(target_location, current_location, orientation):
    """
    Calculate the vehicle current relative distance to target location.

    Parameters
    ----------
    target_location : carla.Location
        The target location.

    current_location : carla.Location
        The current location .

    orientation : carla.Rotation
        Orientation of the reference object.

    Returns
    -------
    distance : float
        The measured distance from current location to target location.

    d_angle : float)
        The measured rotation (angle) froM current location
        to target location.
    """
    target_vector = np.array([target_location.x -
                              current_location.x, (target_location.y -
                                                   current_location.y)])
    norm_target = np.linalg.norm(target_vector) + 1e-10
    forward_vector = np.array(
        [math.sin(math.radians(orientation)),
         math.cos(math.radians(orientation))])
    if np.cross(target_vector, forward_vector) > 0:
        add = 1
    else:
        add = -1
    d_angle = math.degrees(
        math.acos(
            np.clip(
                np.dot(
                    forward_vector, target_vector) / norm_target, -1., 1.)))

    return add * d_angle


def vector(location_1, location_2):
    """
    Returns the unit vector from location_1 to location_2.

    Parameters
    ----------
    location_1 : carla.location
        Start location of the vector.

    location_2 : carla.location
        End location of the vector.
    """
    x = location_2.x - location_1.x
    y = location_2.y - location_1.y
    z = location_2.z - location_1.z
    norm = np.linalg.norm([x, y, z]) + np.finfo(float).eps

    return [x / norm, y / norm, z / norm]


def get_forward_vector(rotation):
    cp = np.cos(np.radians(rotation.pitch))
    sp = np.sin(np.radians(rotation.pitch))
    cy = np.cos(np.radians(90 - rotation.yaw))
    sy = np.sin(np.radians(90 - rotation.yaw))
    return Vector3D(cy * cp, sy * cp, sp)


def distance_vehicle(waypoint, vehicle_loc: Location):
    """
    Returns the 2D distance from a waypoint to a vehicle

    Parameters
    ----------
    waypoint : carla.Waypoint
        Actual waypoint.

    vehicle_loc : Location
        Transform of the target vehicle.
    """
    loc = vehicle_loc
    if hasattr(waypoint, 'lane_id'):
        x = waypoint.transform.location.x - loc.x
        y = waypoint.transform.location.y - loc.y
    else:
        x = waypoint.location.x - loc.x
        y = waypoint.location.y - loc.y

    return math.sqrt(x * x + y * y)


def calculate_distance(location, other_location, global_planner=None):
    """
    Method to calculate the distance between to locations

    Note: It uses the direct distance between the current location and the
          target location to estimate the time to arrival.
          To be accurate, it would have to use the distance along the
          (shortest) route between the two locations.
    """
    if global_planner:
        distance = 0

        # Get the route
        route = global_planner.trace_route(location, other_location)

        # Get the distance of the route
        for i in range(1, len(route)):
            curr_loc = route[i][0].transform.location
            prev_loc = route[i - 1][0].transform.location

            distance += curr_loc.distance(prev_loc)

        return distance

    return compute_distance(location, other_location)


def GetForwardVector(rotation):
    cp = math.cos(math.radians(rotation.pitch))
    sp = math.sin(math.radians(rotation.pitch))
    cy = math.cos(math.radians(rotation.yaw))
    sy = math.sin(math.radians(rotation.yaw))
    return cy * cp, sy * cp, sp


def GetRightVector(rotation):
    cy = math.cos(math.radians(rotation.yaw))
    sy = math.sin(math.radians(rotation.yaw))
    cr = math.cos(math.radians(rotation.roll))
    sr = math.sin(math.radians(rotation.roll))
    cp = math.cos(math.radians(rotation.pitch))
    sp = math.sin(math.radians(rotation.pitch))
    return cy * sp * sr - sy * cr, sy * sp * sr + cy * cr, -cp * sr
