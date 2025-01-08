#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-01-07 15:27:31
@Desc: 
"""

import os
import cv2

from ultralytics import YOLO

from scenextoolkit.scenemetric.model import TwinLiteNet


OVERLAY_ALPHA = 0.4
TLNN_RESOLUTION = (int(640*2), int(360*2))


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


if __name__ == "__main__":
    from scenextoolkit.scenemetric.post import batch_create_grid_image, create_video_from_images
    YOLO_MODEL = '/home/SENSETIME/lihan1/YOLO/yolo11m.pt'

    # images_folder = "/data/e2e/metric/GtParser01_02_3DGS_v2/GtParser/pvbGt/cameras"
    # images_folder = "/data/e2e/metric/GtParser12_27_UE_UE/GtParser/pvbGt/cameras"
    # images_folder = "/data/e2e/metric/pvb_output_new_wm/parsed_data/cameras"
    # images_folder = "/data/e2e/metric/Gt/2024_07_05_15_10_35_pilotGtParser/pvbGt/cameras"
    # images_folder = "/data/e2e/metric/rgb"
    # images_folder = "/data/e2e/metric/GtParser01_07_UE_v2/GtParser/pvbGt/cameras"
    # images_folder = "/data/e2e/test_uniscene/2024_09_09_13_05_01_pilotGtParser/pvbGt/cameras"
    # images_folder = "/data/e2e/test_uniscene/2024_07_19_22_43_17_j6eGtParser/pvbGt/cameras"

    uniscene_root = "/data/e2e/test_uniscene/2024_07_19_10_45_21_j6eGtParser"

    images_folder = os.path.join(uniscene_root, "pvbGt/cameras")
    result_folder = os.path.join(uniscene_root, "metric/camera2D")

    # 预测
    predict_batch_images(images_folder, result_folder=result_folder, yolo_path=YOLO_MODEL)

    save_folder = os.path.join(uniscene_root, "metric/camera2D-combine")
    save_video = save_folder + '.mp4'

    # 合并7V图片
    batch_create_grid_image(result_folder, save_folder)

    # 转换视频
    create_video_from_images(save_folder, save_video)
