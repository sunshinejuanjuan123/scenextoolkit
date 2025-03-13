#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-01-09 15:50:13
@Desc: 
"""

import os
import numpy as np

os.environ["OPENBLAS_NUM_THREADS"] = '1'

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


def batch_compute_fid_stats(images_folder: str, result_folder: str = "../../metric/fid"):

    result_folder = os.path.join(images_folder, result_folder)
    os.makedirs(result_folder, exist_ok=True)

    for camera_name in os.listdir(images_folder):

        camera_path = os.path.join(images_folder, camera_name)

        if "camera" not in camera_name:
            continue

        if "fov195" in camera_name:
            continue

        if not os.path.isdir(camera_path):
            continue

        print(camera_name)
        save_path = os.path.join(result_folder, camera_name + ".npz")
        compute_fid_stats(camera_path, save_path)


def batch_compute_fid_score(rebuild_fid_folder: str, gt_fid_folder: str, save_csv_path: str):

    fids = {}

    camera_files = sorted(os.listdir(rebuild_fid_folder))
    for camera_file in camera_files:
        camera_name, ext = os.path.splitext(camera_file)

        if ext != ".npz":
            continue

        if "fov195" in camera_name:
            continue

        rebuild_path = os.path.join(rebuild_fid_folder, camera_file)
        gt_path = os.path.join(gt_fid_folder, camera_file)

        fid = compute_fid_score(rebuild_path, gt_path)
        print(f"{camera_name:20s}: {fid:.3f}")

        fids.update({camera_name: fid})

    if len(fids) == 0:
        return

    scores = np.array(list(fids.values()))
    mean = np.mean(scores)
    std = np.std(scores)

    with open(save_csv_path, 'w') as f:
        f.write("camera,fid,fid_std\n")
        f.write(f"all_mean,{mean},{std}\n")
        for k, v in fids.items():
            f.write(f"{k},{v},\n")


def test_single_compute():
    folder1 = "/data/e2e/metric/FID/gt_all"
    folder2 = "/data/e2e/metric/FID/sg_all"

    compute_fid_stats(folder1, batch_size=5)
    compute_fid_stats(folder2, batch_size=5)

    fid = compute_fid_score(folder1 + ".npz", folder2 + ".npz")

    print(fid)


if __name__ == "__main__":
    # ====================
    # test_single_compute()

    # ====================
    # images_folder = "/data/e2e/metric/GtParser01_07_UE_v2/GtParser/pvbGt/cameras"
    # batch_compute_fid_stats(images_folder)

    # ====================
    rebuild_folder = "/home/SENSETIME/yuqian/simulation/scenextoolkit/test/data/pvbconverter_all/2024_07_05_15_00_19_j6eGtParser_3dgs"
    gt_folder = "/home/SENSETIME/yuqian/simulation/scenextoolkit/test/data/pvbconverter_all/2024_07_05_15_00_19_j6eGtParser_GT"

    rebuild_folder = os.path.join(rebuild_folder, 'metric/fid')
    gt_folder = os.path.join(gt_folder, 'metric/fid')
    save_csv_path = os.path.join(rebuild_folder, '../fid.csv')

    batch_compute_fid_score(rebuild_folder, gt_folder, save_csv_path)
