import json
import numpy as np
from scipy.spatial.transform import Rotation as R
import typing


class BaseElement:

    def __str__(self) -> str:
        return json.dumps(self.get_proto_info())

    def get_proto_info(self):
        raise NotImplementedError


class Camera(BaseElement):

    def __init__(self):

        self._camera_id = -1
        self._camera_name = ''
        self._camera_model = ''
        self._width = -1
        self._height = -1
        self._dist_coeffs = []
        self._extrinsic_matrix = np.identity(4)  # under自车右手系
        self._intrinsic_matrix = np.identity(3)

    @staticmethod
    def from_nuscenes_uniad(cam_id, cam_name, cam_info):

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
    def from_pvbgt(cam_id, cam_name, cam_info):

        cam = Camera()
        cam._camera_id = cam_id
        cam._camera_name = cam_name
        cam._camera_model = 'PINHOLE' if not 'fov195' in cam_name else 'FISHEYE'
        cam._intrinsic_matrix = np.array(cam_info['camera_intrinsic'])
        cam._extrinsic_matrix = np.linalg.inv(np.array(cam_info['extrinsic']))
        cam._extrinsic_matrix[:3, :3] = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]]) @ cam._extrinsic_matrix[:3, :3]
        cam._dist_coeffs = np.array(cam_info['camera_dist']).flatten().tolist()

        return cam

    @staticmethod
    def from_ue_proto_info(proto_info):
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
    def from_proto_info(proto_info):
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

    def set_shape(self, width, height):

        self._width = width
        self._height = height

    def get_intrinsic_proto_param(self):

        intrinsic = {}
        intrinsic['fx'] = self._intrinsic_matrix[0, 0]
        intrinsic['fy'] = self._intrinsic_matrix[1, 1]
        intrinsic['cx'] = self._intrinsic_matrix[0, 2]
        intrinsic['cy'] = self._intrinsic_matrix[1, 2]
        intrinsic['distortion'] = np.array(self._dist_coeffs).flatten().tolist()

        return intrinsic

    def get_extrinsic_proto_param(self):

        extrinsic = {}
        quat = R.from_matrix(self._extrinsic_matrix[:3, :3]).as_quat()
        extrinsic['quaternion'] = {'x': quat[0], 'y': quat[1], 'z': quat[2], 'w': quat[3]}
        trsl = self._extrinsic_matrix[:3, 3]
        extrinsic['translation'] = {'x': trsl[0], 'y': trsl[1], 'z': trsl[2]}

        return extrinsic

    def get_proto_info(self):

        cam_dict = {}
        cam_dict['camera_id'] = self._camera_id
        cam_dict['camera_name'] = self._camera_name
        cam_dict['camera_model'] = self._camera_model
        cam_dict['width'] = self._width
        cam_dict['height'] = self._height
        cam_dict['intrinsic'] = self.get_intrinsic_proto_param()
        cam_dict['extrinsic'] = self.get_extrinsic_proto_param()

        return cam_dict

    def get_camera_coordinate_extrinsic_camera_to_ego(self):
        extrinsic_matrix = self._extrinsic_matrix.copy()
        extrinsic_matrix[:3, :3] = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]]) @ extrinsic_matrix[:3, :3]
        return extrinsic_matrix

    def get_camera_coordinate_extrinsic_ego_to_image(self):
        w2c = self.get_camera_coordinate_extrinsic_camera_to_ego()
        c2i = self._intrinsic_matrix @ np.linalg.inv(w2c)
        return c2i


class Cameras(BaseElement):
    def __init__(self):
        self._cameras = {}

    @staticmethod
    def from_proto_info(proto_info: dict, ue=False) -> 'Cameras':
        cameras = Cameras()
        for camera in proto_info['cameras']:
            if not ue:
                cameras._cameras[camera['camera_name']] = Camera.from_proto_info(camera)
            else:
                cameras._cameras[camera['camera_name']] = Camera.from_ue_proto_info(camera)
        return cameras

    def get_proto_info(self):
        cameras = {}
        cameras['cameras'] = [cam.get_proto_info() for cam in self._cameras.values()]
        return cameras


class SensorData(BaseElement):
    def __init__(self):
        self._images_by_timestamp = {}
        self._lidars_by_timestamp = {}
        self._frame_ids = []
        self._timestamps = []

    @staticmethod
    def from_proto_info(proto_info: typing.Dict) -> 'SensorData':
        sensor_data = SensorData()
        for sensor_frame in proto_info['sensor_frames']:
            sensor_data._images_by_timestamp[sensor_frame['timestamp']] = {}
            for image in sensor_frame['camera_data']:
                sensor_data._images_by_timestamp[sensor_frame['timestamp']][image['sensor_id']] = image['file_path']
            for lidar in sensor_frame['lidar_data']:
                sensor_data._lidars_by_timestamp[sensor_frame['timestamp']] = lidar['file_path']
            sensor_data._frame_ids.append(sensor_frame['frame_id'])
            sensor_data._timestamps.append(sensor_frame['timestamp'])
        return sensor_data

    def get_proto_info(self):
        sensor_datas = []
        for timestamp in self._timestamps:
            sensor_data = {}
            sensor_data['frame_id'] = self._frame_ids[self._timestamps.index(timestamp)]
            sensor_data['timestamp'] = timestamp
            sensor_data['camera_data'] = [{'sensor_id': cam_id, 'file_path': img}
                                          for cam_id, img in self._images_by_timestamp[timestamp].items()]
            sensor_data['lidar_data'] = [{'sensor_id': -1, 'file_path': self._lidars_by_timestamp[timestamp]}] if timestamp in self._lidars_by_timestamp else []
            sensor_datas.append(sensor_data)
        return sensor_datas

    def get_image_by_id_and_timestamp(self, cam_id, timestamp):
        return self._images_by_timestamp[timestamp][cam_id]


class Lidar(BaseElement):
    def __init__(self):
        self._lidar_id = -1
        self._lidar_name = ''
        self._extrinsic_matrix = np.identity(4)  # under自车右手系

    @staticmethod
    def from_nuscenes_uniad(lidar_id, lidar_name, lidar_info):
        # TODO: 需要实现
        raise NotImplementedError

    @staticmethod
    def from_pvbgt():
        # TODO: 需要实现
        raise NotImplementedError


class ObjectState(BaseElement):

    class ViewerActor:
        def __init__(self, obj) -> None:

            self._init_from_uniscene(obj)

            self.rotation_matrix: np.ndarray = R.from_euler('z', self.yaw).as_matrix()

            # 计算 3D 边界框的8个顶点
            self.corner_points: np.ndarray = self.get_bbox_corners(self.dx, self.dy, self.dz)

        def _init_from_uniscene(self, obj: 'ObjectState'):
            self.x, self.y, self.z = obj._position_from_ego['x'], obj._position_from_ego['y'], obj._position_from_ego['z']
            self.dx, self.dy, self.dz = obj._shape
            self.roll, self.pitch, self.yaw = 0, 0, obj._heading_from_ego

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
                [dx / 2,  dy / 2, -dz / 2],
                [-dx / 2,  dy / 2, -dz / 2],
                [-dx / 2, -dy / 2,  dz / 2],
                [dx / 2, -dy / 2,  dz / 2],
                [dx / 2,  dy / 2,  dz / 2],
                [-dx / 2,  dy / 2,  dz / 2],
            ])
            return corners

    def __init__(self):
        self._timestamp = -1
        self._center_pos = [0, 0, 0]
        self._shape = [0, 0, 0]
        self._heading = -1
        self._velocity = [0, 0, 0]
        self._acc = [0, 0, 0]
        self._valid = False
        self._position_from_ego = None
        self._velocity_from_ego = None
        self._heading_from_ego = None
        self._pvb_attributes = {}
        self.quaternion = [0, 0, 0, 1]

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
        object_state._position_from_ego = proto_info['position_from_ego'] if 'position_from_ego' in proto_info else None
        object_state._velocity_from_ego = proto_info['velocity_from_ego'] if 'velocity_from_ego' in proto_info else None
        object_state._heading_from_ego = proto_info['heading_from_ego'] if 'heading_from_ego' in proto_info else None
        object_state._pvb_attributes = json.loads(proto_info['pvb_attributes']) if ('pvb_attributes' in proto_info and proto_info['pvb_attributes'] != "") else None
        object_state.quaternion = [proto_info['quaternion']['x'], proto_info['quaternion']['y'],
                                   proto_info['quaternion']['z'], proto_info['quaternion']['w']] if 'x' in proto_info else None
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
            object_state['position_from_ego'] = self._position_from_ego
        if self._velocity_from_ego is not None:
            object_state['velocity_from_ego'] = self._velocity_from_ego
        if self._heading_from_ego is not None:
            object_state['heading_from_ego'] = self._heading_from_ego
        if self.quaternion is not None:
            object_state['quaternion'] = {
                'x': self.quaternion[0],
                'y': self.quaternion[1],
                'z': self.quaternion[2],
                'w': self.quaternion[3]
            }
        if self._pvb_attributes is not {}:
            object_state['pvb_attributes'] = json.dumps(self._pvb_attributes)
        return object_state

    def get_bbox(self, length=9):
        """
        :res 3D bbox: [x, y, z, l, w, h, 0, 0, heading]
        """
        bbox = [self._position_from_ego['x'], self._position_from_ego['y'], self._position_from_ego['z'],
                self._shape[0], self._shape[1], self._shape[2],
                0, 0, self._heading_from_ego]
        return bbox

    def get_viewer_actor(self) -> ViewerActor:
        return self.ViewerActor(self)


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
        track._agent_quality = proto_info['agent_quality'] if 'agent_quality' in proto_info else None
        track._destination = proto_info['destination'] if 'destination' in proto_info else None
        track._roads_on_route = proto_info['roads_on_route'] if 'roads_on_route' in proto_info else None
        track._vehicle_light_statu = proto_info['vehicle_light_status'] if 'vehicle_light_status' in proto_info else None
        track._vehicle_door_statu = proto_info['vehicle_door_status'] if 'vehicle_door_status' in proto_info else None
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
        return track


class Scenario(BaseElement):

    def __init__(self):
        self._tracks = {}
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
        return scenario

    def get_proto_info(self):
        scenario = {}
        scenario['tracks'] = [track.get_proto_info() for track in self._tracks.values()]
        scenario['sdc_track_index'] = self._sdc_track_index
        return scenario

    def get_tracks_by_time(self, timestamp) -> typing.Dict[float, ObjectState]:
        return {track._object_id: track._object_states_by_frame[timestamp] for track in self._tracks.values()
                if timestamp in track._object_states_by_frame}


if __name__ == '__main__':
    data = json.load(open('/data/pvbconverter_wenbo/2024_09_02_12_21_40_pilotGtParser/plannerGt/unisceneproto.json'))
    print(Scenario.from_proto_info(data).get_tracks_by_time(data['timestamps_seconds'][0]))
    print(Cameras.from_proto_info(data).get_proto_info())
    print(SensorData.from_proto_info(data).get_proto_info())
