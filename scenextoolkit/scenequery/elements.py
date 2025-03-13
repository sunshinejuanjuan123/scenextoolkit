#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2025/01/14 11:24:15
@Desc:

Uniscene Coordinate Define:
    X-axis: Pointing towards the front of the vehicle
    Y-axis: Left of the vehicle is positive
    Z-axis: Above the vehicle is positive
    Z
    |   Y
    |  /
    | /
    |/_____ X
'''

import json
import numpy as np
import typing

from scipy.spatial.transform import Rotation as R
import webcolors


def list3d_to_point(point: typing.List[float]) -> typing.Dict[str, float]:
    """
    将3D点转换为numpy数组
    """
    return {"x": point[0], "y": point[1], "z": point[2]}


def point_to_list3d(point: typing.Dict[str, float]) -> typing.List[float]:
    """
    将numpy数组转换为3D点
    """
    return [point['x'], point['y'], point['z']]


def rgb_to_hex(rgb_tuple):
    return webcolors.rgb_to_hex(rgb_tuple)


def hex_to_color_name_closest(hex_color):

    if not hex_color.startswith('#'):
        return "UNKNOWN"

    try:
        return webcolors.hex_to_name(hex_color)
    except ValueError:
        # Convert hex to RGB
        rgb_color = webcolors.hex_to_rgb(hex_color)
        # Find the closest color
        min_colors = {}
        for name, rgb in webcolors._definitions._CSS3_NAMES_TO_HEX.items():
            r_c, g_c, b_c = webcolors.hex_to_rgb(rgb)
            min_colors[(r_c, g_c, b_c)] = name
        closest = min(min_colors.keys(), key=lambda c: (c[0] - rgb_color[0]) ** 2 + (c[1] - rgb_color[1]) ** 2 + (c[2] - rgb_color[2]) ** 2)
        return min_colors[closest]


def color_name_to_hex(color_name):
    try:
        return webcolors.name_to_hex(color_name)
    except ValueError:
        return "UNKNOWN"


class BaseElement:

    def __str__(self) -> str:
        return json.dumps(self.get_proto_info())

    def get_proto_info(self):
        raise NotImplementedError


class Camera(BaseElement):

    def __init__(self):

        self._camera_id: int = -1
        self._camera_name: str = ''
        self._camera_model: str = ''
        self._width: int = -1
        self._height: int = -1
        self._dist_coeffs: typing.List[float] = []
        self._extrinsic_matrix: np.ndarray = np.identity(4)  # under自车右手系
        self._intrinsic_matrix: np.ndarray = np.identity(3)

    @staticmethod
    def from_nuscenes_uniad(cam_id: int, cam_name: str, cam_info: typing.Dict) -> 'Camera':
        """
        从nuScenes获取unified camera
        """
        cam = Camera()
        cam._camera_id = cam_id
        cam._camera_name = cam_name
        cam._camera_model = 'PINHOLE'

        sensor2ego_translation = np.array(cam_info['sensor2lidar_translation'])
        rotation_matrix = np.array(cam_info['sensor2lidar_rotation'])
        extrinsic = np.identity(4)
        extrinsic[:3, :3] = rotation_matrix
        extrinsic[:3, 3] = sensor2ego_translation

        # 转为世界坐标系下的sensor2lidar
        cor_matrix = np.identity(4)
        cor_matrix[:3, :3] = R.from_euler('x', 90, degrees=True).as_matrix()

        cam._intrinsic_matrix = np.array(cam_info['cam_intrinsic'])
        cam._extrinsic_matrix = cor_matrix @ extrinsic

        return cam
    

    @staticmethod
    def from_nuscenes(cam_id: int, cam_name: str, cam_info: typing.Dict, width: int, height: int) -> 'Camera':
        """
        从nuScenes获取unified camera
        """
        cam = Camera()
        cam._camera_id = cam_id
        cam._camera_name = cam_name
        cam._camera_model = 'PINHOLE'

        sensor2ego_translation = np.array(cam_info['sensor2lidar_translation'])
        rotation_matrix = np.array(cam_info['sensor2lidar_rotation'])
        extrinsic = np.identity(4)
        extrinsic[:3, :3] = rotation_matrix
        extrinsic[:3, 3] = sensor2ego_translation

        # 转为世界坐标系下的sensor2lidar
        cor_matrix = np.identity(4)
        cor_matrix[:3, :3] = R.from_euler('x', 90, degrees=True).as_matrix()
        odom_extr = cor_matrix @ extrinsic
        odom_extr[:3, 3] = np.array([extrinsic[1, 3], -extrinsic[0, 3], extrinsic[2, 3]])
        cam_extr = odom_extr

        cam._intrinsic_matrix = np.array(cam_info['cam_intrinsic'])
        cam._extrinsic_matrix =  cam_extr  # 相机到世界坐标的变换矩阵
        cam._height = height
        cam._width = width

        return cam

    @staticmethod
    def from_pvbgt(cam_id: int, cam_name: str, cam_info: typing.Dict, width: int, height: int) -> 'Camera':
        """
        从pvbgt获取unified camera
        """
        cam = Camera()
        cam._camera_id = cam_id
        cam._camera_name = cam_name
        cam._camera_model = 'PINHOLE' if not 'fov195' in cam_name else 'FISHEYE'
        cam._intrinsic_matrix = np.array(cam_info['camera_intrinsic'])
        cam._extrinsic_matrix = np.linalg.inv(np.array(cam_info['extrinsic']))
        cam._extrinsic_matrix[:3, :3] = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]]) @ cam._extrinsic_matrix[:3, :3]
        cam._dist_coeffs = np.array(cam_info['camera_dist']).flatten().tolist()
        cam._width = width
        cam._height = height

        return cam

    @staticmethod
    def from_ue_proto_info(proto_info: typing.Dict) -> 'Camera':
        """
        从ue输出的uniscene proto info获取unified camera
        """
        cam = Camera()
        cam._camera_id = proto_info['camera_id']
        cam._camera_name = proto_info['camera_name']
        cam._camera_model = proto_info['camera_model']
        cam._width = proto_info['width']
        cam._height = proto_info['height']
        cam._dist_coeffs = proto_info['intrinsic']['distortion']

        cam._extrinsic_matrix = np.identity(4)  # under自车右手系
        quat = proto_info['extrinsic']['quaternion']
        trsl = proto_info['extrinsic']['translation']

        extrinsic_matrix = np.identity(4)
        extrinsic_matrix[:3, :3] = R.from_quat([quat["x"], quat["y"], quat["z"], quat["w"]]).as_matrix()
        extrinsic_matrix[:3, 3] = [trsl["x"], trsl["y"], trsl["z"]]
        extrinsic_matrix[:3, :3] = np.matmul(np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]]), extrinsic_matrix[:3, :3])

        cam._extrinsic_matrix = extrinsic_matrix

        cam._intrinsic_matrix = np.identity(3)
        cam._intrinsic_matrix[0, 0] = proto_info['intrinsic']['fx']
        cam._intrinsic_matrix[1, 1] = proto_info['intrinsic']['fy']
        cam._intrinsic_matrix[0, 2] = proto_info['intrinsic']['cx']
        cam._intrinsic_matrix[1, 2] = proto_info['intrinsic']['cy']

        return cam

    @staticmethod
    def from_proto_info(proto_info: typing.Dict) -> 'Camera':
        """
        从标准来源的uniscene proto info获取unified camera
        """
        cam = Camera()
        cam._camera_id = proto_info['camera_id']
        cam._camera_name = proto_info['camera_name']
        cam._camera_model = proto_info['camera_model']
        cam._width = proto_info['width']
        cam._height = proto_info['height']
        cam._dist_coeffs = proto_info['intrinsic']['distortion']

        cam._extrinsic_matrix = np.identity(4)  # under自车右手系
        quat = proto_info['extrinsic']['quaternion']
        trsl = proto_info['extrinsic']['translation']
        cam._extrinsic_matrix[:3, :3] = R.from_quat([quat['x'], quat['y'], quat['z'], quat['w']]).as_matrix()
        cam._extrinsic_matrix[:3, 3] = np.array([trsl['x'], trsl['y'], trsl['z']])

        cam._intrinsic_matrix = np.identity(3)
        cam._intrinsic_matrix[0, 0] = proto_info['intrinsic']['fx']
        cam._intrinsic_matrix[1, 1] = proto_info['intrinsic']['fy']
        cam._intrinsic_matrix[0, 2] = proto_info['intrinsic']['cx']
        cam._intrinsic_matrix[1, 2] = proto_info['intrinsic']['cy']

        return cam

    def set_shape(self, width: int, height: int):

        self._width = width
        self._height = height

    def get_intrinsic_proto_param(self) -> typing.Dict:
        """
        从unified camera内参矩阵获取uniscene proto格式的内参参数
        """
        intrinsic = {}
        intrinsic['fx'] = self._intrinsic_matrix[0, 0]
        intrinsic['fy'] = self._intrinsic_matrix[1, 1]
        intrinsic['cx'] = self._intrinsic_matrix[0, 2]
        intrinsic['cy'] = self._intrinsic_matrix[1, 2]
        intrinsic['distortion'] = np.array(self._dist_coeffs).flatten().tolist()

        return intrinsic

    def get_extrinsic_proto_param(self) -> typing.Dict:
        """
        从unified camera外参矩阵获取uniscene proto格式的外参参数
        """

        extrinsic = {}
        quat = R.from_matrix(self._extrinsic_matrix[:3, :3]).as_quat()
        extrinsic['quaternion'] = {'x': quat[0], 'y': quat[1], 'z': quat[2], 'w': quat[3]}
        trsl = self._extrinsic_matrix[:3, 3]
        extrinsic['translation'] = {'x': trsl[0], 'y': trsl[1], 'z': trsl[2]}
        return extrinsic

    def get_proto_info(self) -> typing.Dict:
        """
        从unified camera获取uniscene proto格式的camera信息
        """

        cam_dict = {}
        cam_dict['camera_id'] = self._camera_id
        cam_dict['camera_name'] = self._camera_name
        cam_dict['camera_model'] = self._camera_model
        cam_dict['width'] = self._width
        cam_dict['height'] = self._height
        cam_dict['intrinsic'] = self.get_intrinsic_proto_param()
        cam_dict['extrinsic'] = self.get_extrinsic_proto_param()

        return cam_dict

    def get_camera_coordinate_extrinsic_camera_to_ego(self) -> np.ndarray:
        """
        从unified camera获取ego坐标系下的camera坐标系到ego的外参矩阵
        """
        extrinsic_matrix = self._extrinsic_matrix.copy()
        extrinsic_matrix[:3, :3] = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]]) @ extrinsic_matrix[:3, :3]
        return extrinsic_matrix
    
    def get_camera_coordinate_extrinsic_camera_to_ego2(self) -> np.ndarray:
        """
        从unified camera获取ego坐标系下的camera坐标系到ego的外参矩阵
        """
        extrinsic_matrix = self._extrinsic_matrix.copy()
        extrinsic_matrix[:3, :3] = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]]) @ extrinsic_matrix[:3, :3]
        adjustment_matrix = np.array([[ 0,  0,  1, 0],
                              [-1,  0,  0, 0],
                              [ 0, -1,  0, 0],
                              [ 0,  0,  0, 1]])
        extrinsic_matrix = adjustment_matrix @ extrinsic_matrix
        conversion_matrix = np.array([
            [-1,  0,  0,  0],  # 反转 X 轴
            [ 0, -1,  0,  0],  # 反转 Y 轴
            [ 0,  0, -1,  0],  # 反转 Z 轴
            [ 0,  0,  0,  1]
        ])

        # 通过转换矩阵来变换原始矩阵
        transformed_matrix = conversion_matrix @np.linalg.inv(extrinsic_matrix)
        print(transformed_matrix)
        return extrinsic_matrix

    def get_camera_coordinate_extrinsic_ego_to_image(self) -> np.ndarray:
        """
        从unified camera获取ego坐标系下的ego到camera到image的转换矩阵
        """
        w2c = self.get_camera_coordinate_extrinsic_camera_to_ego()
        c2i = self._intrinsic_matrix @ np.linalg.inv(w2c)
        return c2i

    @property
    def name(self) -> str:
        return self._camera_name

    @property
    def id(self) -> int:
        return self._camera_id

    @property
    def width(self) -> int:
        return self._width

    @property
    def height(self) -> int:
        return self._height

    @property
    def dist_coeffs(self) -> typing.List[float]:
        return self._dist_coeffs

    @property
    def intrinsic_matrix(self) -> np.ndarray:
        return self._intrinsic_matrix.copy()

    @property
    def extrinsic_matrix(self) -> np.ndarray:
        return self._extrinsic_matrix.copy()


class Cameras(BaseElement):
    def __init__(self):
        self._cameras: typing.Dict[str, Camera] = {}

    @staticmethod
    def from_proto_info(proto_info: typing.Dict, ue: bool = False) -> 'Cameras':
        """
        从uniscene proto info获取unified cameras
        """
        cameras = Cameras()
        for camera in proto_info:
            if not ue:
                cameras._cameras[camera['camera_name']] = Camera.from_proto_info(camera)
            else:
                cameras._cameras[camera['camera_name']] = Camera.from_ue_proto_info(camera)
        return cameras

    def get_proto_info(self) -> typing.List[typing.Dict]:
        cameras = [cam.get_proto_info() for cam in self._cameras.values()]
        return cameras

    def get_cameras(self) -> typing.List[Camera]:
        return [cam for cam in self._cameras.values()]

    def get_camera_by_name(self, name: str) -> Camera:
        return self._cameras[name]


class Lidar(BaseElement):
    def __init__(self):
        self._lidar_id: int = -1
        self._lidar_name: str = ''
        self._extrinsic_matrix: np.ndarray = np.identity(4)  # under自车右手系

    @staticmethod
    def from_pvbgt(lidar_name: str) -> 'Lidar':
        lidar = Lidar()
        lidar._lidar_id = 0
        lidar._lidar_name = lidar_name
        return lidar

    def get_proto_info(self) -> typing.Dict:
        lidar = {}
        lidar['lidar_id'] = self._lidar_id
        lidar['lidar_name'] = self._lidar_name
        lidar['extrinsic'] =  self._extrinsic_matrix
        return lidar


class SensorFrames(BaseElement):
    """
    TODO: 支持lidar、camera的per-frame内外参
    """

    def __init__(self):
        self._images_by_timestamp: typing.Dict[float, typing.Dict[int, str]] = {}
        self._lidars_by_timestamp: typing.Dict[float, str] = {}
        self._frame_ids_by_timestamp: typing.Dict[float, int] = {}

    @staticmethod
    def from_proto_info(proto_info: typing.Dict) -> 'SensorFrames':
        """
        从uniscene proto info获取unified sensor frames
        """
        sensor_frames = SensorFrames()
        for sensor_frame in proto_info:
            sensor_frames._images_by_timestamp[sensor_frame['timestamp']] = {}
            for image in sensor_frame['camera_data']:
                sensor_frames._images_by_timestamp[sensor_frame['timestamp']][image['sensor_id']] = image['file_path']
            for lidar in sensor_frame['lidar_data']:
                sensor_frames._lidars_by_timestamp[sensor_frame['timestamp']] = lidar['file_path']
            sensor_frames._frame_ids_by_timestamp[sensor_frame['timestamp']] = sensor_frame['frame_id']

        return sensor_frames

    def get_proto_info(self) -> typing.Dict:
        """
        从unified sensor frames获取uniscene proto format的sensor frames
        """
        sensor_frames = []
        for timestamp, frame_id in self._frame_ids_by_timestamp.items():
            sensor_frame = {}
            sensor_frame['frame_id'] = frame_id
            sensor_frame['timestamp'] = timestamp
            sensor_frame['camera_data'] = [{'sensor_id': cam_id, 'file_path': img}
                                           for cam_id, img in self._images_by_timestamp[timestamp].items()]
            sensor_frame['lidar_data'] = [{'sensor_id': -1, 'file_path': self._lidars_by_timestamp[timestamp]}] if timestamp in self._lidars_by_timestamp else []
            sensor_frames.append(sensor_frame)
        return sensor_frames

    def get_image_by_id_and_timestamp(self, cam_id, timestamp):
        return self._images_by_timestamp[timestamp][cam_id]

    def get_lidar_by_timestamp(self, timestamp):
        return self._lidars_by_timestamp[timestamp]

    def get_frame_id_by_timestamp(self, timestamp):
        return self._frame_ids_by_timestamp[timestamp]

    @property
    def timestamps(self) -> typing.List[float]:
        return sorted(list(self._frame_ids_by_timestamp.keys()))


class ObjectState(BaseElement):
    class ViewerActor:
        def __init__(self, obj: 'ObjectState', ue=False) -> None:

            if ue:
                ego_obj = obj.parent.ego_track.get_object_status_by_timestamp(obj._timestamp)
                self._init_from_uniscene_ue(obj, ego_obj)
            else:
                self._init_from_uniscene(obj)

            self.rotation_matrix: np.ndarray = R.from_euler('z', self.yaw).as_matrix()

            # 计算 3D 边界框的8个顶点
            self.corner_points: np.ndarray = self.get_bbox_corners(self.dx, self.dy, self.dz)

        def _init_from_uniscene(self, obj: 'ObjectState'):
            self.x, self.y, self.z = obj._position_from_ego
            self.dx, self.dy, self.dz = obj._shape
            self.roll, self.pitch, self.yaw = 0, 0, obj._heading_from_ego

        def _init_from_uniscene_ue(self, obj: 'ObjectState', ego_obj: 'ObjectState'):

            ego_rotation = R.from_euler('z', -ego_obj._heading)
            ego_matrix = np.identity(4)
            ego_matrix[:3, :3] = ego_rotation.as_matrix()
            ego_matrix[:3, 3] = np.array([ego_obj._center_pos[0], -ego_obj._center_pos[1], ego_obj._center_pos[2] - ego_obj._shape[2] / 2])

            obj_xyz = np.array([obj._center_pos[0], -obj._center_pos[1], obj._center_pos[2], 1])
            obj_xyz = np.linalg.inv(ego_matrix) @ obj_xyz

            self.x, self.y, self.z = obj_xyz[:3]
            self.dx, self.dy, self.dz = obj._shape
            self.roll, self.pitch, self.yaw = 0, 0, -(obj._heading - ego_obj._heading)

        @staticmethod
        def get_bbox_corners(dx: float, dy: float, dz: float) -> np.ndarray:
            """ 计算8个定点，对应关系
            ```py
            zip(
                [0, 1, 2, 3, 0, 1, 2, 3, 4, 5, 6, 7],
                [1, 2, 3, 0, 4, 5, 6, 7, 5, 6, 7, 4]
            )
            ```
            """
            corners = np.array([
                [-dx / 2, -dy / 2, -dz / 2],
                [dx / 2, -dy / 2, -dz / 2],
                [dx / 2, dy / 2, -dz / 2],
                [-dx / 2, dy / 2, -dz / 2],
                [-dx / 2, -dy / 2, dz / 2],
                [dx / 2, -dy / 2, dz / 2],
                [dx / 2, dy / 2, dz / 2],
                [-dx / 2, dy / 2, dz / 2],
            ])
            return corners

    def __init__(self):
        self._timestamp: float = -1
        self._center_pos: typing.List[float] = [0, 0, 0]
        self._shape: typing.List[float] = [0, 0, 0]
        self._heading: float = -1
        self._velocity: typing.List[float] = [0, 0, 0]
        self._acc: typing.List[float] = [0, 0, 0]
        self._valid: bool = False
        self._position_from_ego: typing.Dict = None
        self._velocity_from_ego: typing.Dict = None
        self._heading_from_ego: float = None
        self._pvb_attributes: typing.Dict = {}
        self._quaternion: typing.List[float] = [0, 0, 0, 1]
        self.parent: Track = None

    @staticmethod
    def from_proto_info(proto_info: typing.Dict) -> 'ObjectState':
        object_state = ObjectState()
        object_state._timestamp = proto_info['timestamp']
        object_state._center_pos = [proto_info['center_x'], proto_info['center_y'], proto_info['center_z']]
        object_state._shape = [proto_info['length'], proto_info['width'], proto_info['height']]
        object_state._heading = proto_info['heading']
        object_state._velocity = [proto_info['velocity_x'], proto_info['velocity_y'], 0]
        object_state._acc = [proto_info['acceleration_x'], proto_info['acceleration_y'], 0]
        object_state._valid = proto_info['valid']
        object_state._position_from_ego = point_to_list3d(proto_info['position_from_ego']) if 'position_from_ego' in proto_info else None
        object_state._velocity_from_ego = point_to_list3d(proto_info['velocity_from_ego']) if 'velocity_from_ego' in proto_info else None
        object_state._heading_from_ego = proto_info['heading_from_ego'] if 'heading_from_ego' in proto_info else None
        object_state._pvb_attributes = json.loads(proto_info['pvb_attributes']) if ('pvb_attributes' in proto_info and proto_info['pvb_attributes'] != "") else None
        object_state._quaternion = [proto_info['quaternion']['x'], proto_info['quaternion']['y'],
                                    proto_info['quaternion']['z'], proto_info['quaternion']['w']] if 'quaternion' in proto_info else None
        return object_state

    def get_proto_info(self) -> typing.Dict:
        object_state = {}
        object_state['timestamp'] = self._timestamp
        object_state['center_x'] = self._center_pos[0]
        object_state['center_y'] = self._center_pos[1]
        object_state['center_z'] = self._center_pos[2]
        object_state['length'] = self._shape[0]
        object_state['width'] = self._shape[1]
        object_state['height'] = self._shape[2]
        object_state['heading'] = self._heading
        object_state['velocity_x'] = self._velocity[0]
        object_state['velocity_y'] = self._velocity[1]
        object_state['acceleration_x'] = self._acc[0]
        object_state['acceleration_y'] = self._acc[1]
        object_state['valid'] = self._valid
        if self._position_from_ego is not None:
            object_state['position_from_ego'] = list3d_to_point(self._position_from_ego)
        if self._velocity_from_ego is not None:
            object_state['velocity_from_ego'] = list3d_to_point(self._velocity_from_ego)
        if self._heading_from_ego is not None:
            object_state['heading_from_ego'] = self._heading_from_ego
        if self._quaternion is not None:
            object_state['quaternion'] = {
                'x': self._quaternion[0],
                'y': self._quaternion[1],
                'z': self._quaternion[2],
                'w': self._quaternion[3]
            }
        if self._pvb_attributes is not {}:
            object_state['pvb_attributes'] = json.dumps(self._pvb_attributes)
        return object_state

    def get_bbox(self, length=9):
        """
        :res 3D bbox: [x, y, z, l, w, h, 0, 0, heading]
        """
        bbox = [*self._position_from_ego,
                *self._shape,
                0, 0, self._heading_from_ego]
        return bbox

    def get_viewer_actor(self, ue=False) -> ViewerActor:
        return self.ViewerActor(self, ue)

    @property
    def timestamp(self) -> float:
        return self._timestamp

    @property
    def obj_state_to_transform_matrix(self) -> np.ndarray:
        """
        将object state转换为transform matrix
        """
        transform = np.eye(4)
        transform[:3, :3] = R.from_quat(self._quaternion).as_matrix()
        transform[:3, 3] = np.array([self._center_pos[0], self._center_pos[1], self._center_pos[2]])

        return transform

    def calulate_state_rel_ego(self, ego_obj: 'ObjectState'):
        """
        计算相对ego的object state
        """
        obj_transform_under_enu = self.obj_state_to_transform_matrix
        ego_transform_under_enu = ego_obj.obj_state_to_transform_matrix
        obj_transform_under_ego = np.linalg.inv(ego_transform_under_enu) @ obj_transform_under_enu
        self._position_from_ego = obj_transform_under_ego[:3, 3].tolist()
        self._velocity_from_ego = np.linalg.inv(ego_transform_under_enu[:3, :3]) @ self._velocity
        self._heading_from_ego = R.from_matrix(obj_transform_under_ego[:3, :3]).as_euler('xyz')[2]


class Track(BaseElement):

    def __init__(self):
        self._object_id = -1
        self._object_type = -1
        self._object_states_by_frame = {}
        self._agent_quality = -1
        self._destination = None
        self._roads_on_route = []
        self._vehicle_light_statu = -1
        self._vehicle_door_statu = -1
        self.ego_track: Track = None
        self._pvb_label: str = ""
        self._color_hex: str = ""
        self._obj_model: str = ""

    @staticmethod
    def from_pvbgt(object_id, object_type, state):
        pass

    @staticmethod
    def from_proto_info(proto_info):
        track = Track()
        track._object_id = proto_info['object_id']
        track._object_type = proto_info['object_type']
        for object_state in proto_info['object_states']:
            track._object_states_by_frame[object_state['timestamp']] = ObjectState.from_proto_info(object_state)
            track._object_states_by_frame[object_state['timestamp']].parent = track
        track._agent_quality = proto_info['agent_quality'] if 'agent_quality' in proto_info else None
        track._destination = proto_info['destination'] if 'destination' in proto_info else None
        track._roads_on_route = proto_info['roads_on_route'] if 'roads_on_route' in proto_info else None
        track._vehicle_light_statu = proto_info['vehicle_light_status'] if 'vehicle_light_status' in proto_info else None
        track._vehicle_door_statu = proto_info['vehicle_door_status'] if 'vehicle_door_status' in proto_info else None
        track._pvb_label = proto_info['pvb_label'] if 'pvb_label' in proto_info else "UNKNOWN"
        track._color_hex = proto_info['color_hex'] if 'color_hex' in proto_info else "UNKNOWN"
        track._obj_model = proto_info['obj_model'] if 'obj_model' in proto_info else "UNKNOWN"
        return track

    def get_proto_info(self):
        track = {}
        track['object_id'] = self._object_id
        track['object_type'] = self._object_type
        track['object_states'] = [state.get_proto_info() for state in self._object_states_by_frame.values()]
        if self._agent_quality is not None:
            track['agent_quality'] = self._agent_quality
        if self._destination is not None:
            track['destination'] = self._destination
        if self._roads_on_route is not None:
            track['roads_on_route'] = self._roads_on_route
        if self._vehicle_light_statu is not None:
            track['vehicle_light_status'] = self._vehicle_light_statu
        if self._vehicle_door_statu is not None:
            track['vehicle_door_status'] = self._vehicle_door_statu
        if self._pvb_label != "UNKNOWN":
            track['pvb_label'] = self._pvb_label
        if self._color_hex != "UNKNOWN":
            track['color_hex'] = self._color_hex
        if self._color_hex != "UNKNOWN":
            track['color_hex'] = self.color_name
        if self._obj_model != "UNKNOWN":
            track['obj_model'] = self._obj_model
        return track

    def get_object_status_by_timestamp(self, timestamp):
        return self._object_states_by_frame.get(timestamp, None)

    @property
    def id(self) -> int:
        return self._object_id

    @property
    def timestamps(self) -> typing.List[float]:
        return sorted(list(self._object_states_by_frame.keys()))

    @property
    def color_name(self) -> str:
        return hex_to_color_name_closest(self._color_hex)

    @property
    def color_hex(self) -> str:
        return self._color_hex


class Scenario(BaseElement):

    def __init__(self):
        self._tracks: typing.Dict[float, Track] = {}
        self._sdc_track_index = -1

    @staticmethod
    def from_pvbgt(object_id, object_type, state):
        pass

    @staticmethod
    def from_proto_info(proto_info: typing.Dict) -> 'Scenario':
        scenario = Scenario()
        scenario._sdc_track_index = proto_info['sdc_track_index']
        for track in proto_info['tracks']:
            scenario._tracks[track['object_id']] = Track.from_proto_info(track)
        for track in scenario._tracks.values():
            track.ego_track = scenario._tracks[scenario._sdc_track_index]
        return scenario

    def get_proto_info(self):
        scenario = {}
        scenario['tracks'] = [track.get_proto_info() for track in self._tracks.values()]
        scenario['sdc_track_index'] = self._sdc_track_index
        return scenario

    def get_tracks_by_time(self, timestamp) -> typing.Dict[float, ObjectState]:
        return {track.id: track.get_object_status_by_timestamp(timestamp) for track in self._tracks.values()
                if timestamp in track.timestamps}

    @property
    def sdc_track_index(self) -> int:
        return self._sdc_track_index


class IntrCalibration(BaseElement):

    def __init__(self):
        self._dist_intr: np.ndarray = np.eye(3)
        self._dist_coeffs: np.ndarray = np.array([])
        self._undist_intr: np.ndarray = np.eye(3)

    @staticmethod
    def from_sensetime_calib(raw_data) -> 'IntrCalibration':
        calib = IntrCalibration()
        calib_data = list(raw_data)[0]['param']
        if 'cam_K' in calib_data:
            calib._dist_intr = np.array(calib_data['cam_K']['data'])
        if 'cam_dist' in calib_data:
            calib._dist_coeffs = np.array(calib_data['cam_dist']['data'])
        if 'cam_K_new' in calib_data:
            calib._undist_intr = np.array(calib_data['cam_K_new']['data'])
        return calib

    @property
    def dist_intr(self) -> np.ndarray:
        return self._dist_intr

    @property
    def dist_coeffs(self) -> np.ndarray:
        return self._dist_coeffs

    @property
    def undist_intr(self) -> np.ndarray:
        return self._undist_intr


if __name__ == '__main__':
    data = json.load(open('/data/pvbconverter_wenbo/2024_09_02_12_21_40_pilotGtParser/plannerGt/unisceneproto.json'))
    print(Scenario.from_proto_info(data).get_tracks_by_time(data['timestamps_seconds'][0]))
    print(Cameras.from_proto_info(data).get_proto_info())
    print(SensorFrames.from_proto_info(data['sensor_frames']).get_proto_info())
