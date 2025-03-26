#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-01-07 17:09:05
@Desc: 
"""

import os
import cv2
import subprocess

import numpy as np

TLNN_RESOLUTION = (int(640*2), int(360*2))


def create_grid_image(image_paths, grid_size=(3, 3), cell_size=TLNN_RESOLUTION):
    """
    将7张图片按三行三列拼接为一张图片。
    :param image_paths: 图片路径列表
    :param grid_size: 网格大小 (行, 列)
    :param cell_size: 每个单元格的大小 (宽, 高)
    :return: 拼接后的图片
    """
    # 确保图片数量足够，少于网格数量则填充黑色图片
    total_cells = grid_size[0] * grid_size[1]
    if len(image_paths) < total_cells:
        print(f"Warning: {total_cells - len(image_paths)} cells will be filled with black.")

        while len(image_paths) < total_cells:
            image_paths.append(None)

    # 调整每张图片的大小并存储
    resized_images = []
    for path in image_paths:
        if path is None:
            # 创建黑色占位图片
            img = np.zeros((cell_size[1], cell_size[0], 3), dtype=np.uint8)
        else:
            # 读取并调整图片大小
            img = cv2.imread(path)
            img = cv2.resize(img, cell_size)

        resized_images.append(img)

    # 拼接图片
    rows = []
    for i in range(grid_size[0]):
        row_images = resized_images[i * grid_size[1]:(i + 1) * grid_size[1]]
        row = np.hstack(row_images)
        rows.append(row)

    grid_image = np.vstack(rows)

    return grid_image


def create_video_from_images(image_folder, output_path, framerate=10, resolution=(1920, 1080)):
    """
    使用 ffmpeg 将图片合成为视频。

    :param image_folder: 图片所在文件夹路径
    :param output_path: 输出视频文件路径
    :param framerate: 视频帧率
    :param resolution: 视频分辨率 (宽, 高)
    """
    # 图片路径通配符
    image_pattern = os.path.join(image_folder, "*.jpg")

    # 构造 ffmpeg 命令
    command = [
        "ffmpeg",
        "-framerate", str(framerate),
        "-pattern_type", "glob",
        "-i", image_pattern,
        "-qscale:v", "10",
        # "-c:v", "libx264",
        # "-crf", "18",
        # "-preset", "slow",
        "-pix_fmt", "yuv420p",
        # "-vf", f"scale={resolution[0]}:{resolution[1]}:force_original_aspect_ratio=decrease,pad={resolution[0]}:{resolution[1]}:(ow-iw)/2:(oh-ih)/2",
        "-r", str(framerate),
        "-y",
        output_path
    ]

    # 执行 ffmpeg 命令
    subprocess.run(command, check=True)
    print(" ".join(command))
    print(f"Video saved to {output_path}")


def batch_create_grid_image(images_folder, save_folder):

    os.makedirs(save_folder, exist_ok=True)

    images_holder = {}

    camera_names = [
        "",
        "center_camera_fov30",
        "",
        "left_front_camera",
        "center_camera_fov120",
        "right_front_camera",
        "right_rear_camera",
        "rear_camera",
        "left_rear_camera",
    ]

    frames = float("inf")
    for camera_name in camera_names:
        if camera_name == "":
            continue

        files = sorted(list(os.listdir(os.path.join(images_folder, camera_name))))
        images_holder.update({camera_name: files})
        frames = min(frames, len(files))

    for index in range(frames):
        image_paths = []

        for camera_name in camera_names:
            if camera_name == "":
                image_paths.append(None)
                continue

            image_paths.append(os.path.join(images_folder, camera_name, images_holder[camera_name][index]))

        # 生成拼接图片
        grid_image = create_grid_image(image_paths)

        # 保存拼接结果
        output_path = os.path.join(save_folder, images_holder[camera_name][index])
        cv2.imwrite(output_path, grid_image)
        print(f"Image saved to {output_path}", end='\r')


if __name__ == "__main__":
    # images_folder = "/data/e2e/metric/GtParser01_07_UE_v2/GtParser/pvbGt/cameras/metric"
    # images_folder = "/data/e2e/metric/Gt/2024_07_05_15_10_35_pilotGtParser/pvbGt/cameras/metric"
    # images_folder = "/data/e2e/metric/Gt/2024_07_05_15_10_35_pilotGtParser/pvbGt/cameras/metric"
    images_folder = "/home/SENSETIME/yuqian/simulation/scenextoolkit/test/data/pvbconverter_all/2024_07_07_13_25_35_j6eGtParser/metric"

    save_folder = images_folder+"-combine"

    # 合并7V图片
    batch_create_grid_image(images_folder, save_folder)

    # 转换视频
    create_video_from_images(save_folder, save_folder+'.mp4')
