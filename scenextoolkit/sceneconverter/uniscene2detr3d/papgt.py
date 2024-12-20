import pickle
import os
import sys
import io
import json
import bisect
import math
import copy
from posixpath import split
import numpy as np
import scipy.spatial as spt
from shapely.geometry import Polygon
from datetime import datetime
# from petrel_client.client import Client
from scipy.spatial.transform import Rotation
from tqdm import tqdm
# from utils import to_pap
import easydict
import yaml
from datetime import datetime
from tqdm import tqdm

from scenextoolkit.utils.aoss import WarpedClient
from scenextoolkit.utils.file import load_jsonl


# class Utils():

#     @staticmethod
#     def list_ceph_dir(client, url):
#         dir_list = []
#         file_list = []
#         contents = client.list(url)
#         for content in contents:
#             if content.endswith('/'):
#                 dir_list.append(content.rstrip('/'))
#             else:
#                 file_list.append(content)
#         return dir_list, file_list

#     @staticmethod
#     def load_ceph_json(client, url):
#         if 's3://' in url and not client.contains(url):
#             return {}
#         else:
#             file_bytes = client.get(url)
#             return json.loads(file_bytes)

#     @staticmethod
#     def load_ceph_pickle(client, url):
#         if 's3://' in url and not client.contains(url):
#             return {}
#         else:
#             file_bytes = client.get(url)
#             return pickle.loads(file_bytes)

#     @staticmethod
#     def find_nearest_ind(arr, q):
#         nearest_ind = bisect.bisect(arr, q)
#         nearest_ind = min(len(arr) - 1, nearest_ind)
#         nearest_ind = max(1, nearest_ind)
#         nearest_ind = nearest_ind if abs(arr[nearest_ind]-q) < \
#             abs(arr[nearest_ind-1]-q) else nearest_ind-1
#         return nearest_ind

#     @staticmethod
#     def compose_tf(quat, trans):
#         transform = np.eye(4)
#         transform[:3, :3] = Rotation.from_quat(quat).as_matrix()
#         transform[:3, 3] = np.array(trans)
#         return np.matrix(transform)


# class Calibration():

#     @staticmethod
#     def get_sensor_extrinsic_tf(ceph_client, calib_dir, sensor_name, base_sensor='car_center'):
#         sensor_extrinsic_calib_path = os.path.join(calib_dir, sensor_name, f'{sensor_name}-to-{base_sensor}-extrinsic.json')
#         sensor_extrinsic_calib = Utils.load_ceph_json(ceph_client, sensor_extrinsic_calib_path)
#         if len(sensor_extrinsic_calib) == 0:
#             return np.eye(4)
#         sensor_extrinsic_tf = list(sensor_extrinsic_calib.values())[0]['param']['sensor_calib']['data']
#         return sensor_extrinsic_tf

#     @staticmethod
#     def get_intrinsic(ceph_client, calib_dir, sensor_name):
#         sensor_intrinsic_path = os.path.join(calib_dir, sensor_name, f'{sensor_name}-intrinsic.json')
#         sensor_intrinsic = Utils.load_ceph_json(ceph_client, sensor_intrinsic_path)
#         if len(sensor_intrinsic) == 0:
#             return (-1, -1), -1 * np.eye(3), None
#         param = list(sensor_intrinsic.values())[0]['param']
#         img_size = [param['img_dist_w'], param['img_dist_h']]
#         cam_dist = param['cam_dist']['data']
#         if 'cam_K_new' in param:
#             cam_K = param['cam_K_new']['data']
#             cam_dist = None
#         else:
#             cam_K = param['cam_K']['data']
#         return img_size, cam_K, cam_dist


# def get_box3d(obj, lidar2cam_tf):
#     cam2lidar_tf = lidar2cam_tf.I
#     # bbox3d
#     [cam_box_x, cam_box_y, cam_box_z, w, h, l, rot1, rot2, rot3] = (
#         obj['bbox3d']['x'],
#         obj['bbox3d']['y'],
#         obj['bbox3d']['z'],
#         obj['bbox3d']['width'],
#         obj['bbox3d']['height'],
#         obj['bbox3d']['length'],
#         obj['bbox3d']['roll'],
#         obj['bbox3d']['pitch'],
#         obj['bbox3d']['yaw'],
#     )
#     # yaw_cam = Rotation.from_rotvec([rot1, rot2, rot3]).as_euler('zxy', degrees=False)[2]
#     orientation_cam = Rotation.from_rotvec([rot1, rot2, rot3]).as_matrix()
#     # convert camera_point to lidar_coord
#     point_cam = np.array([
#         [cam_box_x, cam_box_y, cam_box_z, 1],
#     ]).transpose()
#     point_lidar = cam2lidar_tf @ point_cam
#     point_lidar = point_lidar / point_lidar[3]
#     x_lidar, y_lidar, z_lidar = np.array(point_lidar)[:3, 0]
#     # convert camera_yaw to lidar_coord
#     orientation_lidar = lidar2cam_tf[:3, :3] @ orientation_cam
#     yaw_lidar = Rotation.from_matrix(orientation_lidar).as_euler('zxy', degrees=False)[2]
#     yaw_lidar = np.mod(yaw_lidar + np.pi, 2 * np.pi) - np.pi
#     gt_box = [x_lidar, y_lidar, z_lidar, w, h, l, yaw_lidar]
#     gt_box = [float(x) for x in gt_box]
#     return gt_box


# def get_coners(bbox_3d):
#     x, y, z, l, w, h, yaw = bbox_3d
#     w_half, l_half, h_half = w / 2, l / 2, h / 2
#     corners = []
#     corners.append(np.array([l_half, w_half, h_half]))
#     corners.append(np.array([l_half, -w_half, h_half]))
#     corners.append(np.array([-l_half, -w_half, h_half]))
#     corners.append(np.array([-l_half, w_half, h_half]))
#     corners.append(np.array([l_half, w_half, -h_half]))
#     corners.append(np.array([l_half, -w_half, -h_half]))
#     corners.append(np.array([-l_half, -w_half, -h_half]))
#     corners.append(np.array([-l_half, w_half, -h_half]))
#     rot = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
#     obj_center = np.array([x, y, z])
#     # project to image
#     corners = np.array(corners)
#     corners = np.dot(rot, corners.T).T + obj_center
#     return corners


# def get_cam_fov(camera_intrinsic, image_width, image_height):
#     fx, cx = camera_intrinsic[0, 0], camera_intrinsic[0, 2]
#     fy, cy = camera_intrinsic[1, 1], camera_intrinsic[1, 2]

#     # left and right might be different! [left, right], [up, down]
#     fov_x = [2 * math.atan(cx / fx) * 180 / math.pi, 2 * math.atan((image_width - cx) / fx) * 180 / math.pi]
#     fov_y = [2 * math.atan(cy / fy) * 180 / math.pi, 2 * math.atan((image_height - cy) / fy) * 180 / math.pi]
#     return fov_x, fov_y


# def refine_corners(corners, fov_x):
#     corners = np.array(corners)
#     horizontal_line_connections = [[0, 1], [1, 2], [2, 3], [3, 0], [4, 5], [5, 6], [6, 7], [7, 4]]
#     z_plane_normal_right = np.array([-math.cos(fov_x[1] / 2 / 180 * math.pi), 0, math.sin(fov_x[1] / 2 / 180 * math.pi)])
#     z_plane_normal_left = np.array([math.cos(fov_x[0] / 2 / 180 * math.pi), 0, math.sin(fov_x[0] / 2 / 180 * math.pi)])
#     for z_plane_normal in [z_plane_normal_right, z_plane_normal_left]:
#         z_plane_point = np.array([0, 0, 0])
#         new_corners = copy.deepcopy(corners)
#         for horizontal_line_connection in horizontal_line_connections:
#             start_invalid = np.sum(corners[horizontal_line_connection[0]] * z_plane_normal) < 0
#             end_invalid = np.sum(corners[horizontal_line_connection[1]] * z_plane_normal) < 0
#             if (start_invalid and end_invalid) or (not start_invalid and not end_invalid):
#                 continue
#             start_point = corners[horizontal_line_connection[0]]
#             end_point = corners[horizontal_line_connection[1]]
#             invalid_corner_id = horizontal_line_connection[1]
#             if start_invalid:
#                 start_point = corners[horizontal_line_connection[1]]
#                 end_point = corners[horizontal_line_connection[0]]
#                 invalid_corner_id = horizontal_line_connection[0]
#             # define ray
#             ray_direction = end_point - start_point
#             ndotu = z_plane_normal.dot(ray_direction)
#             if abs(ndotu) < 1e-6:
#                 continue
#             w = start_point - z_plane_point
#             si = -z_plane_normal.dot(w) / ndotu
#             # intersection_point = w + si * ray_direction + z_plane_point
#             intersection_point = start_point + si * ray_direction
#             if np.sum((intersection_point - start_point) * (intersection_point - end_point)) >= 0:
#                 continue
#             if intersection_point[2] <= 0:
#                 continue
#             new_corners[invalid_corner_id] = intersection_point
#         corners = copy.deepcopy(new_corners)
#     return np.matrix(new_corners)


# def project_to_camera(points, camera_intrinsic, sensor_extrinsic, fov_x=None):
#     """ Project points into image.

#     Args:
#         points: 4xN numpy array
#         camera_intrinsic: 3x3 numpy array
#         sensor_extrinsic: 4x4 numpy array

#     Returns:
#         List of 2d points
#         Z >= 0
#     """
#     # sensor to camera, 4xN
#     camera_points = sensor_extrinsic.dot(np.array(points))

#     # z is front in camera, 3xN
#     camera_points = camera_points[:-1]
#     if fov_x is not None:
#         # use intersection points to replace invalid corner
#         camera_points = refine_corners(camera_points.T, fov_x).T

#     # camera to image, 3xN
#     img_points = camera_intrinsic.dot(camera_points)
#     img_points = np.array(img_points)

#     img_points[0, :] /= img_points[2, :]
#     img_points[0, img_points[2, :] < 0] = -1
#     img_points[1, :] /= img_points[2, :]
#     img_points[1, img_points[2, :] < 0] = -1
#     img_points[2, :] = 1
#     img_points = img_points.transpose()  # Nx3 array
#     return img_points, camera_points[2, :] >= 0


# def lidar2image(bbox_3d, camera_intrinsic, lidar_camera_extrinsic, image_width, image_height):
#     fov_x, fov_y = get_cam_fov(np.array(camera_intrinsic), image_width, image_height)
#     # get corners
#     corners = get_coners(bbox_3d)
#     # projection
#     corners_aug = np.column_stack((corners, np.ones((len(corners), 1))))
#     image_points, are_projection_valids = project_to_camera(corners_aug.T, np.array(camera_intrinsic), lidar_camera_extrinsic, fov_x=fov_x)

#     image_points = image_points[np.array(are_projection_valids)[0]]
#     if len(image_points) <= 3:
#         return None

#     image_points = np.delete(image_points, -1, axis=1)
#     # image_points = [(int(image_point[0]), int(image_point[1]))
#     #                 for image_point in image_points]

#     return image_points


# def cal_convex_iou1(points_1, points_2, image_height, image_width):
#     hull_1 = spt.ConvexHull(points=points_1)
#     hull_2 = spt.ConvexHull(points=points_2)
#     convex_1 = points_1[hull_1.vertices]
#     convex_1[convex_1[:, 0] < 0, 0] = 0
#     convex_1[convex_1[:, 1] < 0, 1] = 0
#     convex_1[convex_1[:, 0] > image_width, 0] = image_width
#     convex_1[convex_1[:, 1] > image_height, 1] = image_height
#     convex_2 = points_2[hull_2.vertices]
#     convex_2[convex_2[:, 0] < 0, 0] = 0
#     convex_2[convex_2[:, 1] < 0, 1] = 0
#     convex_2[convex_2[:, 0] > image_width, 0] = image_width
#     convex_2[convex_2[:, 1] > image_height, 1] = image_height
#     poly1 = Polygon(convex_1).convex_hull
#     poly2 = Polygon(convex_2).convex_hull
#     if not poly1.intersects(poly2):
#         inter_area = 0
#     else:
#         inter_area = poly1.intersection(poly2).area
#     # import pdb;pdb.set_trace()
#     return inter_area / (poly1.area + poly2.area - inter_area)


# def poly_val(param, x):
#     n = len(param)
#     res = [0.0 for x in range(x.shape[0])]
#     for i in range(x.shape[0]):
#         for itr in range(len(param)):
#             res[i] = param[n - itr - 1] + res[i] * x[i]
#     return res


# def fisheye_camera_to_image(p3ds, camera_intrinsic, camera_dist):
#     aff_ = np.array([camera_intrinsic[0][0], camera_intrinsic[0][1], camera_intrinsic[1][0], camera_intrinsic[1][1]]).reshape(2, 2)
#     xc_ = camera_intrinsic[0][2]
#     yc_ = camera_intrinsic[1][2]
#     inv_poly_param_ = camera_dist[1]
#     norm = np.linalg.norm(p3ds[:, :2], axis=1)
#     invNorm = 1 / norm
#     theta = np.arctan2(-p3ds[:, 2], norm)
#     rho = poly_val(inv_poly_param_, theta)
#     xn = np.ones((2, p3ds.shape[0]))
#     xn[0] = p3ds[:, 0] * invNorm * rho
#     xn[1] = p3ds[:, 1] * invNorm * rho
#     p2ds = (np.dot(aff_, xn) + np.tile(np.array([xc_, yc_]).reshape(2, -1), (xn.shape[1]))).T
#     return p2ds


# def fisheye_lidar2image(bbox_3d, camera_intrinsic, lidar_camera_extrinsic, image_width, image_height, cam_dist):
#     # get corners
#     corners = get_coners(bbox_3d)
#     # projection
#     corners_aug = np.column_stack((corners, np.ones((len(corners), 1))))
#     # sensor to camera, 4xN
#     camera_points = lidar_camera_extrinsic.dot(np.array(corners_aug.T))
#     camera_points = np.array(camera_points)
#     image_points = fisheye_camera_to_image(camera_points[:3, :].T, camera_intrinsic, cam_dist)
#     return image_points


# def get_gt_quality(gt_box, bbox2d, intrinsic, extrinsic, image_width, image_height, cam_dist=None):
#     quality = None
#     # get 3d bbox in image
#     if cam_dist is not None:
#         bbox_3d_image = fisheye_lidar2image(gt_box, intrinsic, extrinsic, image_width, image_height, cam_dist)
#     else:
#         bbox_3d_image = lidar2image(gt_box, intrinsic, extrinsic, image_width, image_height)
#     if bbox_3d_image is None:
#         return None
#     # calculate
#     tlx_img, tly_img, brx_img, bry_img = bbox2d
#     bbox2d = []
#     bbox2d.append([tlx_img, tly_img])
#     bbox2d.append([tlx_img, bry_img])
#     bbox2d.append([brx_img, tly_img])
#     bbox2d.append([brx_img, bry_img])
#     bbox2d = np.array(bbox2d)
#     try:
#         quality = cal_convex_iou1(bbox2d, bbox_3d_image, image_height, image_width)
#     except:
#         return None
#     return quality


def proc_one_case_pvbgt2detr3d(data_root, dst_path=None):

    ceph_root = data_root

    gt_file = load_jsonl(os.path.join(data_root, "pvbGt", "gt.jsonl"))
    camera_map = {"front_wide_camera": "center_camera_fov120",
                  "front_main_camera": "center_camera_fov30", "fisheye_right_camera": "right_camera_fov195",
                  "left_front_camera": "left_front_camera", "left_rear_camera": "left_rear_camera",
                  "right_front_camera": "right_front_camera", "right_rear_camera": "right_rear_camera",
                  "rear_main_camera": "rear_camera", "fisheye_left_camera": "left_camera_fov195",
                  "fisheye_rear_camera": "rear_camera_fov195", "fisheye_front_camera": "front_camera_fov195"}

    # generate nv
    datasets = {'infos': []}
    for gt_dict in gt_file:

        if gt_dict['Objects'] is None:
            gt_dict['Objects'] = []

        timestamp = str(gt_dict['timestamp']).replace('.', '')
        timestamp += '0' * (19 - len(timestamp))
        timestamp = int(timestamp)
        tag = gt_dict.get('tag', {})

        frame_info = dict(timestamp=timestamp, vehicle_id=gt_dict['vehicle_id'], case_name=gt_dict['case_name'], tag=tag, gt_boxes=[], gt_names=[], gt_scores3d=[
        ], gt_qualities=[], velocity=[], track_id=[], attribute=[], center2lidar=np.eye(4).tolist(), radars=None, cams=dict(), scene="")
        frame_info['ego2global_translation'] = np.array(gt_dict['ego2global_transformation_matrix'])[:3, 3].tolist()
        frame_info['ego2global_rotation'] = Rotation.from_matrix(np.array(gt_dict['ego2global_transformation_matrix'])[:3, :3]).as_quat().tolist()
        frame_info['radars'] = None if 'radars' not in gt_dict['sensors'] else gt_dict['sensors']['radars']
        frame_info['ego_velocity'] = [0, 0, 0] if gt_dict['ego_velocity'] is None else gt_dict['ego_velocity']
        if 'valid' in gt_dict:
            frame_info['valid'] = gt_dict['valid']
            if not gt_dict['valid']:
                continue
        if 'manual' in gt_dict:
            frame_info['manual'] = gt_dict['manual']
        for cam_name, cam_info in gt_dict['sensors']['cameras'].items():
            if cam_name in camera_map.keys():
                cam_name = camera_map[cam_name]

            cam_timestamp = os.path.basename(cam_info['data_path']).split('.')[0]
            if cam_timestamp.startswith("camera"):
                cam_timestamp = cam_timestamp.split("_")[1]
            # cam_timestamp = str(cam_info['timestamp']).replace('.','')
            cam_timestamp += '0' * (19 - len(cam_timestamp))
            cam_timestamp = int(cam_timestamp)
            # cam_timestamp = int(cam_info['timestamp']*1e6)
            if dst_path is None:
                image_path = os.path.join(ceph_root, cam_info['data_path'])
            else:
                image_path = os.path.join(dst_path, cam_info['data_path'])
            gt_cam_dict = dict(
                data_path='',
                aws_path=image_path,
                type=cam_name,
                timestamp=cam_timestamp,  # 19, ns
                boxes_2d=[],
                boxes_2d_label=[],
                boxes_2d_score=[],
                boxes_2d_index=[],
                visible=[],
                gt_match_scores=[],
                ego_velocity=[],
                cam_intrinsic=cam_info['camera_intrinsic'],
                cam_dist=None if len(cam_info['camera_dist']) == 0 else cam_info['camera_dist'][0],
                extrinsic=cam_info['extrinsic'])
            frame_info['cams'][cam_name] = gt_cam_dict
        # objects
        for obj_info in gt_dict['Objects']:
            obj_info['bbox3d'][8] = 0 if obj_info['bbox3d'][8] is None else obj_info['bbox3d'][8]
            frame_info['gt_boxes'].append(obj_info['bbox3d'][:6] + [obj_info['bbox3d'][8]])
            # frame_info['gt_names'].append(to_pap(obj_info['label']))
            frame_info['gt_names'].append(obj_info['label'])
            frame_info['gt_scores3d'].append(obj_info['score3d'])
            frame_info['velocity'].append(obj_info['velocity'])
            frame_info['track_id'].append(obj_info['id'])
            frame_info['attribute'].append(obj_info['attribute'])
            gt_quality = {}
            if obj_info['info2d'] is not None:
                for cam_name, cam_info in obj_info['info2d'].items():
                    if cam_name in camera_map.keys():
                        cam_name = camera_map[cam_name]

                    gt_quality[cam_name] = cam_info['gt_quality']
                    frame_info['cams'][cam_name]['boxes_2d'].append(cam_info['bbox2d'])
                    # frame_info['cams'][cam_name]['boxes_2d_label'].append(to_pap(obj_info['label']))
                    frame_info['cams'][cam_name]['boxes_2d_label'].append(obj_info['label'])
                    frame_info['cams'][cam_name]['boxes_2d_score'].append(cam_info['score2d'])
                    frame_info['cams'][cam_name]['boxes_2d_index'].append(len(frame_info['gt_boxes']) - 1)
                    frame_info['cams'][cam_name]['visible'].append(cam_info['visible'])
                    frame_info['cams'][cam_name]['gt_match_scores'].append(cam_info['gt_quality'])
            frame_info['gt_qualities'].append(gt_quality)
        datasets['infos'].append(frame_info)

    return datasets


def dump_train_json_local(datasets, data_path, part=0, dst_path=None):

    os.makedirs(f'{data_path}/frame', exist_ok=True)
    os.makedirs(f'{data_path}/index', exist_ok=True)

    now = datetime.now()
    flags = []
    ann_paths = []
    clip_map = {}
    clip_index = -1
    for i, info in tqdm(enumerate(datasets['infos']), total=len(datasets['infos']), desc="dumping detr3d dataset"):
        if info['case_name'] not in clip_map:
            clip_index += 1
            clip_map[info['case_name']] = clip_index
        flags.append(clip_map[info['case_name']])

        if dst_path is None:
            ann_paths.append(os.path.join(f'{data_path}/frame/', str(i) + '.json'))
        else:
            ann_paths.append(os.path.join(f'{dst_path}/frame/', str(i) + '.json'))

        json.dump(info, open(os.path.join(f'{data_path}/frame/', str(i) + '.json'), 'w'))
    json.dump(flags, open(os.path.join(f'{data_path}/index/', 'flags.json'), 'w'))
    json.dump(ann_paths, open(os.path.join(f'{data_path}/index/', 'ann_paths.json'), 'w'))


def prepare_single_case_training_data(data_path, s3_path):

    dataset = proc_one_case_pvbgt2detr3d(data_path, os.path.join(s3_path, "pvbGt"))
    # dataset["infos"] = dataset["infos"][-201:-1]
    dump_train_json_local(dataset, os.path.join(data_path, "pvbTrain"), 0, os.path.join(s3_path, "pvbTrain"))


# if __name__ == "__main__":
#     aoss_conf_path = "/home/SENSETIME/zhangjiahao1/Desktop/Project/uniad_data/aoss.conf"
#     ceph_client = WarpedClient(aoss_conf_path)
#     data_path = sys.argv[1]
#     s3_path = sys.argv[2]
#     data_deliver = json.load(open(data_path))[0]

#     # s3_path = "private_cloud:s3://e2e-metric/zjh_metric/case_00000000"  # s3 path # None # "private_cloud:s3://e2e-metric/zjh_metric/case_00000000"

#     root = os.path.dirname(data_path)

#     os.makedirs(os.path.join(root, "pvbGt"), exist_ok=True)

#     ceph_client.download_file(ceph_client.fix_prefix(data_deliver['refine_anno']), os.path.join(root, "pvbGt", "gt.jsonl"))

#     dataset = proc_one_case_pvbgt2train(root, os.path.join(s3_path, "pvbGt"))
#     dump_train_json_local(dataset, os.path.join(os.path.dirname(data_path), "pvbTrain"), 0, os.path.join(s3_path, "pvbTrain"))

if __name__ == "__main__":

    data_path = sys.argv[1]
    s3_path = sys.argv[2]
    prepare_single_case_training_data(data_path, s3_path)
