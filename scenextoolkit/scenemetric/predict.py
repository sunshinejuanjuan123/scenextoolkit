#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-01-07 15:27:31
@Desc:
"""

import os
import cv2
import json
import numpy as np
from tqdm import tqdm

try:
    from ultralytics import YOLO
except:
    print("RUN `pip3 install ultralytics` to install YOLO")

import pandas as pd

import matplotlib.pyplot as plt

from scenextoolkit.scenemetric.model import TwinLiteNet
# from scenextoolkit.sceneviewer.papgt_viewer import PAPGTViewer
from scenextoolkit.scenemetric.uniscene_mapgt import PAPGTViewer
from scenextoolkit.sceneviewer.bbox_viewer import MapGt
from scenextoolkit.scenequery.elements import ObjectState as ObjectStateObj
from scenextoolkit.scenequery.elements import Scenario as ScenarioObj
from scenextoolkit.scenequery.elements import Camera as CameraObj
from scenextoolkit.scenequery.elements import Cameras as CamerasObj
from scenextoolkit.scenequery.elements import SensorFrames as ImagesObj

OVERLAY_ALPHA = 0.4
TLNN_RESOLUTION = (int(640 * 2), int(360 * 2))


def pred_YOLO(model: YOLO, image):
    # 运行目标检测
    results = model.predict(source=image, conf=0.5, save=False)

    # 获取预测结果
    detections = results[0]  # YOLO 只对单张图片返回一个结果

    labeled_image = image.copy()

    for box in detections.boxes:
        # 获取边框坐标
        x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
        confidence = box.conf[0].item()  # 置信度
        class_id = int(box.cls[0].item())  # 类别索引
        label = f"{model.names[class_id]} {confidence:.2f}"

        # 绘制矩形框
        cv2.rectangle(labeled_image, (x1, y1), (x2, y2), (0, 255, 0), 20)
        cv2.putText(labeled_image, label, (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 5)

    return labeled_image


def pred_TLNN(model: TwinLiteNet, image):
    DA, LL = model.predict(image)

    # 创建彩色覆盖层
    overlay = image.copy()
    overlay[DA > 100] = [255, 0, 0]  # 蓝色覆盖
    # overlay[LL > 100] = [0, 255, 0]  # 绿色覆盖
    overlay[LL > 100] = [0, 0, 255]  # 红色覆盖

    return overlay


def predict_single_image(model_TLNN, model_YOLO, image_path, save_path):
    image = cv2.imread(image_path)

    overlay = pred_TLNN(model_TLNN, cv2.resize(image, TLNN_RESOLUTION))
    image = pred_YOLO(model_YOLO, image)

    img = cv2.resize(image, TLNN_RESOLUTION)
    img = cv2.addWeighted(overlay, OVERLAY_ALPHA, img, 1 - OVERLAY_ALPHA, 0)

    cv2.imwrite(save_path, img)


def predict_batch_images(images_folder: str, result_folder="../../metric/camera2D", yolo_path: str = "yolo11x.pt"):
    # 加载预训练模型
    model_YOLO = YOLO(yolo_path)
    model_TLNN = TwinLiteNet()

    result_folder = os.path.join(images_folder, result_folder)
    os.makedirs(result_folder, exist_ok=True)

    for camera_name in os.listdir(images_folder):
        print(camera_name)
        camera_path = os.path.join(images_folder, camera_name)

        if "camera" not in camera_name:
            print(camera_name)
            continue

        if not os.path.isdir(camera_path):
            print(camera_path)
            continue

        os.makedirs(os.path.join(result_folder, camera_name), exist_ok=True)

        img_names = [img_name for img_name in os.listdir(camera_path)]
        img_names.sort()

        for img_name in img_names[:]:
            print(camera_name, img_name, end="\r")
            image_path = os.path.join(images_folder, camera_name, img_name)
            save_path = os.path.join(result_folder, camera_name, img_name)

            predict_single_image(model_TLNN, model_YOLO, image_path, save_path)


KEY_YOLO_CLASSES = ["car", "truck", "bus", "person", "bicycle"]


class Evaluator2D:

    def __init__(self, data_folder, result_folder: str, yolo_path: str, is_ue: bool = False) -> None:

        self.is_ue = is_ue

        self.model_YOLO = YOLO(yolo_path)
        self.yolo_classes = self.model_YOLO.names
        self.model_TLNN = TwinLiteNet()
        self.data_folder = data_folder
        self.result_folder = result_folder
        self.data_path = os.path.join(self.data_folder, "plannerGt/unisceneproto.json")
        with open(self.data_path) as f:
            self.datas = json.load(f)
        self.scenario = ScenarioObj.from_proto_info(self.datas)
        self.cameras = CamerasObj.from_proto_info(self.datas['cameras'], self.is_ue)
        self.images = ImagesObj.from_proto_info(self.datas['sensor_frames'])
        if os.path.exists(os.path.join(self.data_folder, "pilotGtParser/clip_hdmap.json")):
            if not os.path.exists(os.path.join(self.data_folder, "mapGt/gt.jsonl")):
                self.init_mapGt()
            self.mapgt = MapGt(os.path.join(self.data_folder, "mapGt/gt.jsonl"))
        else:
            self.mapgt = None
        self.metric = {}

    def init_mapGt(self):
        gt_label_path = os.path.join(self.data_folder, 'plannerGt', 'unisceneproto.json')
        hdmap_path = os.path.join(self.data_folder, 'pilotGtParser', 'clip_hdmap.json')
        mapgt_path = os.path.join(self.data_folder, 'mapGt', 'gt.jsonl')

        viewer = PAPGTViewer(gt_label_path, hdmap_path)
        viewer.generate_mapgt(mapgt_path)

    def run(self):
        timestamps = sorted(self.datas["timestamps_seconds"])
        for index, timestamp in tqdm(enumerate(timestamps), total=len(timestamps), desc="Eval 2D: "):
            self.metric[timestamp] = {}
            for cam_obj in self.cameras.get_cameras():
                if "fov195" in cam_obj.name:
                    continue
                self.metric[timestamp][cam_obj.name] = {}
                self.process_one_frame(timestamp, index, cam_obj, self.metric[timestamp][cam_obj.name])

            # plt.gca().clear()
            # drivable_areas = self.mapgt.get_current_submap(index)[1]
            # for lane in drivable_areas:
            #     lane = np.array(lane)
            #     plt.plot(lane[:, 0], lane[:, 1])
            # os.makedirs(os.path.join(self.result_folder, 'map'), exist_ok=True)
            # save_path = os.path.join(self.result_folder, 'map', f"{timestamp}.jpg")
            # plt.savefig(save_path)

        self.dump_metric()

    def dump_metric(self):
        json.dump(self.metric, open(os.path.join(self.data_folder, "metric/2d_metric.json"), 'w'))

        csv_metric = {}
        for timestamp, cams in self.metric.items():
            for cam, metric in cams.items():
                csv_metric.update({f"{timestamp}_{cam}": metric})
        data = pd.DataFrame.from_dict(csv_metric).transpose()

        data = pd.DataFrame({"name": data.index,
                             **{col: data[col] for col in data.columns}})

        timestamps = []
        cams = []
        for col in data["name"]:
            timestamps.append(col.split("_")[0])
            cams.append("_".join(col.split("_")[1:]))
        data["timestamp"] = timestamps
        data["camera"] = cams

        data = data[["timestamp", "camera", "iou_drivable", "iou_laneline", "iou_bbox"]]

        cams = np.unique(data["camera"])
        cam_mean_dfs = []
        for cam in cams:
            cam_df = pd.DataFrame({"timestamp": [-1], "camera": [cam + "_mean"],
                                   "iou_drivable": [np.mean(data[data["camera"] == cam]["iou_drivable"])],
                                   "iou_laneline": [np.mean(data[data["camera"] == cam]["iou_laneline"])],
                                   "iou_bbox": [np.mean(data[data["camera"] == cam]["iou_bbox"])],
                                   "iou_drivable_std": [np.std(data[data["camera"] == cam]["iou_drivable"])],
                                   "iou_laneline_std": [np.std(data[data["camera"] == cam]["iou_laneline"])],
                                   "iou_bbox_std": [np.std(data[data["camera"] == cam]["iou_bbox"])]})
            cam_mean_dfs.append(cam_df)

        all_mean_df = pd.DataFrame({"timestamp": [-1], "camera": ["all_mean"],
                                    "iou_drivable": [np.mean(data["iou_drivable"])],
                                    "iou_laneline": [np.mean(data["iou_laneline"])],
                                    "iou_bbox": [np.mean(data["iou_bbox"])],
                                    "iou_drivable_std": [np.std(data["iou_drivable"])],
                                    "iou_laneline_std": [np.std(data["iou_laneline"])],
                                    "iou_bbox_std": [np.std(data["iou_bbox"])]})

        data_stats = pd.concat([all_mean_df] + cam_mean_dfs,
                               axis=0, ignore_index=True)

        data.to_csv(os.path.join(self.data_folder, "metric/2d_metric.csv"))
        data_stats = data_stats[["timestamp", "camera", "iou_drivable", "iou_drivable_std",
                                 "iou_laneline", "iou_laneline_std", "iou_bbox", "iou_bbox_std"]]
        data_stats.to_csv(os.path.join(self.data_folder, "metric/2d_metric_stats.csv"), index_label="idx")

    def process_one_frame(self, timestamp, index, cam_obj: CameraObj, metric):

        if not self.mapgt is None:
            lane_lines, drivable_areas = self.mapgt.get_current_submap(index)
        else:
            lane_lines, drivable_areas = [], []
        image_path = os.path.join(self.data_folder,
                                  self.images.get_image_by_id_and_timestamp(cam_obj.id, timestamp))
        image = cv2.imread(image_path)

        overlay, pred_drivable, pred_laneline = self.pred_TLNN(cv2.resize(image, TLNN_RESOLUTION))
        image, yolo_bboxes = self.pred_YOLO(image)
        img = cv2.resize(image, TLNN_RESOLUTION)

        iou_drivable = self.eval_drivable(image, img, cam_obj, drivable_areas, pred_drivable)
        iou_laneline = self.eval_laneline(image, img, cam_obj, lane_lines, pred_laneline)
        iou_bbox = self.eval_2d_bbox(image, img, cam_obj, timestamp, yolo_bboxes)

        metric["iou_drivable"] = iou_drivable
        metric["iou_laneline"] = iou_laneline
        metric["iou_bbox"] = iou_bbox

        if self.mapgt is None:
            metric["iou_drivable"] *= -1
            metric["iou_laneline"] *= -1

        img = cv2.addWeighted(overlay, OVERLAY_ALPHA, img, 1 - OVERLAY_ALPHA, 0)
        os.makedirs(os.path.join(self.result_folder, cam_obj.name), exist_ok=True)
        save_path = os.path.join(self.result_folder, cam_obj.name, os.path.basename(image_path))

        cv2.imwrite(save_path, img)

    def pred_YOLO(self, image):
        # 运行目标检测
        results = self.model_YOLO.predict(source=image, conf=0.5, save=False, verbose=False)

        # 获取预测结果
        detections = results[0]  # YOLO 只对单张图片返回一个结果

        labeled_image = image.copy()

        for box in detections.boxes:
            # 获取边框坐标
            x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
            confidence = box.conf[0].item()  # 置信度
            class_id = int(box.cls[0].item())  # 类别索引
            label = f"{self.model_YOLO.names[class_id]} {confidence:.2f}"
            # 绘制矩形框
            cv2.rectangle(labeled_image, (x1, y1), (x2, y2), (0, 255, 0), 20)
            cv2.putText(labeled_image, label, (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 5)

        return labeled_image, detections.boxes

    def pred_TLNN(self, image):
        DA, LL = self.model_TLNN.predict(image)

        # 创建彩色覆盖层
        overlay = image.copy()
        overlay[DA > 100] = [255, 0, 0]  # 蓝色覆盖
        # overlay[LL > 100] = [0, 255, 0]  # 绿色覆盖
        overlay[LL > 100] = [0, 0, 255]  # 红色覆盖

        return overlay, DA > 100, LL > 100

    def eval_drivable(self, image, plot_img, cam_obj, drivable_areas, pred_drivable):
        projected_drivableareas = []
        for area in drivable_areas:
            # 将顶点投影到图像平面
            area3d = np.hstack([area, np.zeros((area.shape[0], 1))])
            points_2d = self.project_to_image(area3d, cam_obj)
            if points_2d is None:
                continue

            # 在图像上绘制3D边界框
            points_2d = points_2d.astype(int)
            projected_drivableareas.append(points_2d)

        if self.mapgt is None:
            gt_drivable = np.ones(image.shape[:2], dtype=np.uint8) * 255
        else:
            gt_drivable = np.zeros(image.shape[:2], dtype=np.uint8)

        for projected_drivablearea in projected_drivableareas:
            # 对所有点进行裁剪，超出边界的点限制到图像边界上
            clipped_area = np.array([
                self.clip_point_to_image(point, image.shape[1], image.shape[0]) for point in projected_drivablearea
            ])

            if len(clipped_area) < 3:
                # print("Not enough points to draw polygon. Skipping...")
                continue

            cv2.fillPoly(gt_drivable, [projected_drivablearea], color=(255))

        gt_drivable = cv2.resize(gt_drivable, TLNN_RESOLUTION)

        and_drivable = ((gt_drivable == 255) & pred_drivable).astype(bool)
        or_drivable = ((gt_drivable == 255) | pred_drivable).astype(bool)
        iou_drivable = and_drivable.sum() / (or_drivable.sum() + 1e-6) * 100

        # 绘图
        overlay = plot_img.copy()
        overlay[gt_drivable == 255] = (0, 255, 255)

        cv2.addWeighted(overlay, OVERLAY_ALPHA, plot_img, 1 - OVERLAY_ALPHA, 0, plot_img)

        # cv2.imshow("gt_laneline", gt_drivable.astype(np.uint8))
        # cv2.imshow("pred_laneline", pred_drivable.astype(np.uint8) * 255)
        # cv2.waitKey(0)

        return iou_drivable

    def eval_laneline(self, image, plot_img, cam_obj, lane_lines, pred_laneline):
        projected_lanelines = []

        for line in lane_lines:
            # 将顶点投影到图像平面
            line3d = np.hstack([line, np.zeros((line.shape[0], 1))])
            # print(line3d)
            points_2d = self.project_to_image(line3d, cam_obj)
            if points_2d is None:
                continue

            # 在图像上绘制3D边界框
            points_2d = points_2d.astype(int)

            for i in range(len(points_2d) - 1):
                projected_lanelines.append((tuple(points_2d[i]), tuple(points_2d[i + 1])))

        if self.mapgt is None:
            gt_laneline = np.ones(image.shape[:2], dtype=np.uint8) * 255
        else:
            gt_laneline = np.zeros(image.shape[:2], dtype=np.uint8)

        for (start_, end_) in projected_lanelines:
            # 对所有点进行裁剪，超出边界的点限制到图像边界上
            (start_, end_) = self.clip_point_to_image(start_, image.shape[1], image.shape[0]), \
                self.clip_point_to_image(end_, image.shape[1], image.shape[0])
            cv2.line(gt_laneline, start_, end_, (255), 15)

        gt_laneline = cv2.resize(gt_laneline, TLNN_RESOLUTION)

        and_laneline = ((gt_laneline == 255) & pred_laneline).astype(bool)
        or_laneline = ((gt_laneline == 255) | pred_laneline).astype(bool)
        iou_laneline = and_laneline.sum() / (or_laneline.sum() + 1e-6) * 100

        # 绘图
        overlay = plot_img.copy()
        overlay[gt_laneline == 255] = (0, 0, 0)

        cv2.addWeighted(overlay, OVERLAY_ALPHA, plot_img, 1 - OVERLAY_ALPHA, 0, plot_img)

        # cv2.imshow("gt_laneline", gt_laneline.astype(np.uint8))
        # cv2.imshow("pred_laneline", pred_laneline.astype(np.uint8) * 255)
        # cv2.waitKey(0)

        return iou_laneline

    def eval_2d_bbox(self, image, plot_img, cam_obj, timestamp, yolo_bboxes):
        objs = self.scenario.get_tracks_by_time(timestamp)

        gt_bbox_img = np.zeros(image.shape[:2], dtype=np.uint8)
        for obj in objs.values():
            actor = obj.get_viewer_actor(self.is_ue)
            center_ego = np.array([actor.x, actor.y, actor.z])  # 世界坐标中心点

            # 计算 3D 边界框的8个顶点
            rotated_corners = (actor.rotation_matrix @ actor.corner_points.T).T + center_ego  # 旋转并平移到中心点

            # 将顶点投影到图像平面
            points_2d = self.project_to_image(rotated_corners, cam_obj)
            if points_2d is None:
                continue

            # 过滤掉相机后方或图像范围外的目标
            if not self.is_within_image(points_2d, image.shape[1], image.shape[0]):
                continue

            # 在图像上绘制3D边界框
            points_2d = points_2d.astype(int)
            if len(points_2d) != 8:
                continue

            minx, miny = np.min(points_2d, axis=0)
            maxx, maxy = np.max(points_2d, axis=0)
            gt_bbox_img[miny:maxy, minx:maxx] = 255

        pred_bbox_img = np.zeros(image.shape[:2], dtype=np.uint8)
        for bbox in yolo_bboxes:
            if not self.yolo_classes[int(bbox.cls)] in KEY_YOLO_CLASSES:
                continue
            x1, y1, x2, y2 = map(int, bbox.xyxy[0].tolist())
            pred_bbox_img[y1:y2, x1:x2] = 255

        gt_bbox_img = cv2.resize(gt_bbox_img, TLNN_RESOLUTION)
        pred_bbox_img = cv2.resize(pred_bbox_img, TLNN_RESOLUTION)

        or_bbox = (gt_bbox_img == 255) | (pred_bbox_img == 255)
        and_bbox = (gt_bbox_img == 255) & (pred_bbox_img == 255)
        iou_bbox = and_bbox.sum() / (or_bbox.sum() + 1e-6) * 100

        # 绘图
        overlay = plot_img.copy()
        overlay[gt_bbox_img == 255] = (255, 255, 255)

        cv2.addWeighted(overlay, OVERLAY_ALPHA, plot_img, 1 - OVERLAY_ALPHA, 0, plot_img)

        # cv2.imshow("gt_bbox", gt_bbox_img)
        # cv2.imshow("pred_bbox", pred_bbox_img)
        # cv2.waitKey(0)

        return iou_bbox

    @staticmethod
    def project_to_image(points_3d: np.ndarray, cam_obj: CameraObj) -> np.ndarray:
        """ 投影3D点到2D图像 """

        intrinsic = cam_obj.intrinsic_matrix
        extrinsic = np.linalg.inv(cam_obj.get_camera_coordinate_extrinsic_camera_to_ego())

        points_3d_h = np.hstack((points_3d, np.ones((points_3d.shape[0], 1))))  # 转换为齐次坐标
        # 世界系转相机系
        points_cam = (extrinsic @ points_3d_h.T).T
        points_cam = points_cam[:, :3]  # 去掉齐次坐标
        # 仅保留在相机前方的点
        in_front = points_cam[:, 2] > 0
        points_cam = points_cam[in_front]

        points_2d_h = (intrinsic @ points_cam.T).T  # 相机坐标到像素坐标
        points_2d = points_2d_h[:, :2] / points_2d_h[:, 2:]  # 齐次归一化
        return points_2d

    @staticmethod
    def is_within_image(points_2d, image_width, image_height):
        """ 检查点是否在图像范围内 """
        if points_2d is None or len(points_2d) == 0:
            return False
        return np.all((0 <= points_2d[:, 0]) & (points_2d[:, 0] < image_width) &
                      (0 <= points_2d[:, 1]) & (points_2d[:, 1] < image_height))

    @staticmethod
    def clip_point_to_image(point, image_width, image_height):
        """
        将点限制在图像范围内。
        如果点超出边界，裁剪到边界上。
        """
        x, y = point
        x = max(0, min(x, image_width - 1))  # 裁剪到 [0, image_width - 1]
        y = max(0, min(y, image_height - 1))  # 裁剪到 [0, image_height - 1]
        return [x, y]


if __name__ == "__main__":
    from scenextoolkit.scenemetric.post import batch_create_grid_image, create_video_from_images
    YOLO_MODEL = './test/model/yolo11m.pt'
    print(dir(ImagesObj))

    # 假设 proto_info 是从某个地方获取的
    # proto_info = [
    #     {
    #         'timestamp': 1720329935.772,
    #         'frame_id': 1,
    #         'camera_data': [
    #             {'sensor_id': 0, 'file_path': 'path/to/image.jpg'}
    #         ],
    #         'lidar_data': []
    #     }
    # ]

    # # 使用 from_proto_info 方法初始化 ImagesObj
    # ImagesObj = ImagesObj.from_proto_info(proto_info)

    # try:
    #     image_path = ImagesObj.get_image_by_id_and_timestamp(0, 1720329935.772)
    #     print(image_path)
    # except KeyError as e:
    #     print(e)

    # images_folder = "/data/e2e/metric/GtParser01_02_3DGS_v2/GtParser/pvbGt/cameras"
    # images_folder = "/data/e2e/metric/GtParser12_27_UE_UE/GtParser/pvbGt/cameras"
    # images_folder = "/data/e2e/metric/pvb_output_new_wm/parsed_data/cameras"
    # images_folder = "/data/e2e/metric/Gt/2024_07_05_15_10_35_pilotGtParser/pvbGt/cameras"
    # images_folder = "/data/e2e/metric/rgb"
    # images_folder = "/data/e2e/metric/GtParser01_07_UE_v2/GtParser/pvbGt/cameras"
    # images_folder = "/data/e2e/test_uniscene/2024_09_09_13_05_01_pilotGtParser/pvbGt/cameras"
    # images_folder = "/data/e2e/test_uniscene/2024_07_19_22_43_17_j6eGtParser/pvbGt/cameras"

    uniscene_root = "/home/SENSETIME/yuqian/simulation/scenextoolkit/test/data/pvbconverter_all/2024_07_07_13_25_35_j6eGtParser"

    images_folder = os.path.join(uniscene_root, "pvbGt/cameras")
    result_folder = os.path.join(uniscene_root, "metric/camera2D")

    # 预测
    # predict_batch_images(images_folder, result_folder=result_folder, yolo_path=YOLO_MODEL)
    Evaluator2D(uniscene_root, result_folder, YOLO_MODEL).run()

    save_folder = os.path.join(uniscene_root, "metric/camera2D-combine")
    save_video = save_folder + '.mp4'

    # 合并7V图片
    batch_create_grid_image(result_folder, save_folder)

    # 转换视频
    create_video_from_images(save_folder, save_video)
