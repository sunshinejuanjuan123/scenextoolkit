# -*- coding: utf-8 -*-
# @Author: yuqian@sensetime.com
# @Date:   2025-02-18 18:48:36
# @Last Modified by:   yuqian@sensetime.com
# @Last Modified time: 2025-03-10 20:00:06
from scipy.spatial.transform import Rotation as R
from enum import Enum
import numpy as np


def pvb_extrinsics_matrix_to_params(matrix):
    """
    Returns the quaternion from a rotation matrix.
    """
    rotation_matrix = matrix[:3, :3]
    translation = matrix[:3, 3]
    r = R.from_matrix(rotation_matrix)
    return {'quaternion': {'w': r.as_quat()[3], 'x': r.as_quat()[0], 'y': r.as_quat()[1], 'z': r.as_quat()[2]},
            'translation': {'x': translation[0], 'y': translation[1], 'z': translation[2]}}


def pvb_intrinsics_matrix_to_params(intrinsic_matrix):
    """
    Returns the parameters from an intrinsic matrix.
    """
    fx = intrinsic_matrix[0][0]
    cx = intrinsic_matrix[0][2]
    fy = intrinsic_matrix[1][1]
    cy = intrinsic_matrix[1][2]
    return {'fx': fx, 'fy': fy, 'cx': cx, 'cy': cy}


class ObjectType(Enum):
    TYPE_UNSET = 0  # Invalid state, indicates an error
    TYPE_VEHICLE = 1
    TYPE_PEDESTRIAN = 2
    TYPE_CYCLIST = 3
    TYPE_OTHER = 4
    TYPE_TRUCK = 5
    TYPE_OBSTACLE = 6


def pvb_label_to_type(label):
    label = label.lower()
    if "pedestrian" in label:
        return ObjectType.TYPE_PEDESTRIAN
    elif "cycl" in label:
        return ObjectType.TYPE_CYCLIST
    elif "truck" in label:
        return ObjectType.TYPE_TRUCK
    elif "vehicle" in label:
        return ObjectType.TYPE_VEHICLE
    elif "obstacle" in label:
        return ObjectType.TYPE_OBSTACLE
    else:
        return ObjectType.TYPE_OTHER


def list_to_point(point):
    return {'x': point[0], 'y': point[1], 'z': point[2]}


def list_to_quaternion(quaternion):
    return {'w': quaternion[3], 'x': quaternion[0], 'y': quaternion[1], 'z': quaternion[2]}

# deprecated, impl to element
# def extract_matrix_from_proto_cam_ue(cam):

#     intrinsic_param = cam["intrinsic"]
#     extrinsic_param = cam["extrinsic"]

#     intrinsic_matrix = [[intrinsic_param["fx"], 0, intrinsic_param["cx"]],
#                         [0, intrinsic_param["fy"], intrinsic_param["cy"]],
#                         [0, 0, 1]]
#     distortion = [] if not "distortion" in intrinsic_param else intrinsic_param["distortion"]

#     quat = extrinsic_param["quaternion"]
#     tran = extrinsic_param["translation"]

#     extrinsic_matrix = np.identity(4)
#     extrinsic_matrix[:3, :3] = R.from_quat([quat["x"], quat["y"], quat["z"], quat["w"]]).as_matrix()
#     extrinsic_matrix[:3, 3] = [tran["x"], tran["y"], tran["z"]]
#     extrinsic_matrix[:3, :3] = np.matmul(np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]]), extrinsic_matrix[:3, :3])

#     euler = R.from_matrix(extrinsic_matrix[:3, :3]).as_euler("xyz", degrees=True)
#     extrinsic_matrix[:3, :3] = R.from_euler("xyz", [euler[0], euler[1], euler[2]], degrees=True).as_matrix()

#     print(np.array(euler))
#     print([tran["x"], -tran["y"], tran["z"]])
#     print(R.from_matrix(extrinsic_matrix[:3, :3]).as_quat())

#     return intrinsic_matrix, distortion, extrinsic_matrix


def extract_matrix_from_proto_cam(cam):

    intrinsic_param = cam["intrinsic"]
    extrinsic_param = cam["extrinsic"]

    intrinsic_matrix = [[intrinsic_param["fx"], 0, intrinsic_param["cx"]],
                        [0, intrinsic_param["fy"], intrinsic_param["cy"]],
                        [0, 0, 1]]
    distortion = [] if not "distortion" in intrinsic_param else intrinsic_param["distortion"]

    quat = extrinsic_param["quaternion"]
    tran = extrinsic_param["translation"]
    extrinsic_matrix = np.identity(4)
    extrinsic_matrix[:3, :3] = R.from_quat([quat["x"], quat["y"], quat["z"], quat["w"]]).as_matrix()
    extrinsic_matrix[:3, 3] = [tran["x"], tran["y"], tran["z"]]

    return intrinsic_matrix, distortion, extrinsic_matrix


def proto_type_to_pvb_label(obj_type):
    if obj_type == ObjectType.TYPE_PEDESTRIAN.value:
        return "PEDESTRIAN_NORMAL"
    elif obj_type == ObjectType.TYPE_CYCLIST.value:
        return "CYCLIST_MOTOR"
    elif obj_type == ObjectType.TYPE_TRUCK.value:
        return "VEHICLE_TRUCK"
    elif obj_type == ObjectType.TYPE_VEHICLE.value:
        return "VEHICLE_CAR"
    elif obj_type == ObjectType.TYPE_OBSTACLE.value:
        return "OBSTACLE"
    else:
        return "OTHER"
