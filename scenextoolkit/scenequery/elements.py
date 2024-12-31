import numpy as np
from scipy.spatial.transform import Rotation as R


class Camera:

    def __init__(self):

        self._camera_id = -1
        self._camera_name = ""
        self._camera_model = ""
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
        cam._camera_model = "PINHOLE"

        sensor2ego_translation = np.array(cam_info["sensor2lidar_translation"])
        rotation_matrix = np.array(cam_info["sensor2lidar_rotation"])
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
        cam._camera_model = "PINHOLE" if not "fov195" in cam_name else "FISHEYE"
        cam._intrinsic_matrix = np.array(cam_info["camera_intrinsic"])
        cam._extrinsic_matrix = np.array(cam_info["extrinsic"])
        cam._extrinsic_matrix[:3, :3] = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]]) @ cam._extrinsic_matrix[:3, :3]
        cam._dist_coeffs = np.array(cam_info["camera_dist"]).flatten().tolist()

        return cam

    @staticmethod
    def from_proto_info(proto_info):
        cam = Camera()
        cam._camera_id = proto_info["camera_id"]
        cam._camera_name = proto_info["camera_name"]
        cam._camera_model = proto_info["camera_model"]
        cam._width = proto_info["width"]
        cam._height = proto_info["height"]
        cam._dist_coeffs = proto_info["intrinsic"]["distortion"]

        cam._extrinsic_matrix = np.identity(4)  # under自车右手系
        quat = proto_info["extrinsic"]["quaternion"]
        trsl = proto_info["extrinsic"]["translation"]
        cam._extrinsic_matrix[:3, :3] = R.from_quat([quat["x"], quat["y"], quat["z"], quat["w"]]).as_matrix()
        cam._extrinsic_matrix[:3, 3] = np.array([trsl["x"], trsl["y"], trsl["z"]])

        cam._intrinsic_matrix = np.identity(3)
        cam._intrinsic_matrix[0, 0] = proto_info["intrinsic"]["fx"]
        cam._intrinsic_matrix[1, 1] = proto_info["intrinsic"]["fy"]
        cam._intrinsic_matrix[0, 2] = proto_info["intrinsic"]["cx"]
        cam._intrinsic_matrix[1, 2] = proto_info["intrinsic"]["cy"]

        return cam

    def set_shape(self, width, height):

        self._width = width
        self._height = height

    def get_intrinsic_proto_param(self):

        intrinsic = {}
        intrinsic["fx"] = self._intrinsic_matrix[0, 0]
        intrinsic["fy"] = self._intrinsic_matrix[1, 1]
        intrinsic["cx"] = self._intrinsic_matrix[0, 2]
        intrinsic["cy"] = self._intrinsic_matrix[1, 2]
        intrinsic["distortion"] = np.array(self._dist_coeffs).flatten().tolist()

        return intrinsic

    def get_extrinsic_proto_param(self):

        extrinsic = {}
        quat = R.from_matrix(self._extrinsic_matrix[:3, :3]).as_quat()
        extrinsic["quaternion"] = {"x": quat[0], "y": quat[1], "z": quat[2], "w": quat[3]}
        trsl = self._extrinsic_matrix[:3, 3]
        extrinsic["translation"] = {"x": trsl[0], "y": trsl[1], "z": trsl[2]}

        return extrinsic

    def get_proto_info(self):

        cam_dict = {}
        cam_dict["camera_id"] = self._camera_id
        cam_dict["camera_name"] = self._camera_name
        cam_dict["camera_model"] = self._camera_model
        cam_dict["width"] = self._width
        cam_dict["height"] = self._height
        cam_dict["intrinsic"] = self.get_intrinsic_proto_param()
        cam_dict["extrinsic"] = self.get_extrinsic_proto_param()

        return cam_dict

    def get_camera_coordinate_extrinsic_camera_to_ego(self):
        extrinsic_matrix = self._extrinsic_matrix.copy()
        extrinsic_matrix[:3, :3] = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]]) @ extrinsic_matrix[:3, :3]
        return extrinsic_matrix

    def get_camera_coordinate_extrinsic_ego_to_image(self):
        w2c = self.get_camera_coordinate_extrinsic_camera_to_ego()
        c2i = self._intrinsic_matrix @ np.linalg.inv(w2c)
        return c2i


class Lidar:
    def __init__(self):
        self._lidar_id = -1
        self._lidar_name = ""
        self._extrinsic_matrix = np.identity(4)  # under自车右手系

    @staticmethod
    def from_nuscenes_uniad(lidar_id, lidar_name, lidar_info):
        # TODO: 需要实现
        raise NotImplementedError

    @staticmethod
    def from_pvbgt():
        # TODO: 需要实现
        raise NotImplementedError
