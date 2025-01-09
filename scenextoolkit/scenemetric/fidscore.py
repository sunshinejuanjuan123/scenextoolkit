#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-01-09 15:50:13
@Desc: 
"""

import os

from scenextoolkit.scenemetric.model.fidscore.fid_score import (
    calculate_fid_given_paths,
    save_fid_stats,
)


def compute_fid_stats(image_folder: str,
                      save_stats_path: str = None,
                      batch_size: int = 1,
                      device: str = "cpu",
                      dims: int = 2048,
                      num_workers: int = 1
                      ) -> None:
    """ 计算一组图片中的中间参数
    * `dims`: 64, 192, 768, 2048
    * `device`: cpu, cuda, cuda:0
    """

    if save_stats_path is None:
        save_stats_path = image_folder + ".npz"

    assert save_stats_path.endswith(".npz")

    if os.path.exists(save_stats_path):
        os.system(f"rm -rf {save_stats_path}")

    save_fid_stats([image_folder, save_stats_path], batch_size, device, dims, num_workers=num_workers)


def compute_fid_score(path1: str,
                      path2: str,
                      batch_size: int = 1,
                      device: str = "cpu",
                      dims: int = 2048,
                      num_workers: int = 1
                      ) -> float:
    """ 比较两组图片的 FID,

    - 当 path 为图片的文件夹时，采用后续参数计算；
    - 当 path 参数为已计算的 fid_stats 时，直接加载计算；

    * `dims`: 64, 192, 768, 2048
    * `device`: cpu, cuda, cuda:0
    """
    fid_value = calculate_fid_given_paths([path1, path2], batch_size, device, dims, num_workers=num_workers)

    return fid_value


def batch_compute_fid_stats(images_folder: str, result_folder="../../metric/fid"):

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

        save_path = os.path.join(result_folder, camera_name+".npz")
        compute_fid_stats(camera_path, save_path)


def test_single_compute():
    folder1 = "/data/e2e/metric/FID/gt_all"
    folder2 = "/data/e2e/metric/FID/sg_all"

    compute_fid_stats(folder1, batch_size=5)
    compute_fid_stats(folder2, batch_size=5)

    fid = compute_fid_score(folder1+".npz", folder2+".npz")

    print(fid)


if __name__ == "__main__":
    # test_single_compute()

    images_folder = "/data/e2e/metric/GtParser01_07_UE_v2/GtParser/pvbGt/cameras"

    batch_compute_fid_stats(images_folder)
