#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-02-11 17:01:26
@Desc: 
"""

import os
import shutil

import traceback
from scenextoolkit.utils.aoss import WarpedClient as BaseWarpedClient


class WarpedClient(BaseWarpedClient):

    def list(self, path: str):
        if "s3://" in path:
            return super().list(path)
        return os.listdir(path)

    def download_file(self, src: str, dst: str):
        if "s3://" in src:
            print("Downloading: {}".format(src))
            super().download_file(src, dst)
            return

        print("Copying: {}".format(src))
        shutil.copy(src, dst)


aoss_conf = "scenextoolkit/config/aoss.conf"

metric_group = "private_cloud:s3://e2e-metric/wm_benchmark/wm/"
save_folder = "report.tmp/WM"

metric_group = "private_cloud:s3://e2e-metric/wm_benchmark/3dgs_shift_1m_15cases"
save_folder = "report.tmp/WM_L1m"

# metric_group = "/run/user/840499475/gvfs/sftp:host=10.151.149.165/media/sensetime/D6BC7B32A0B04502/Share/pvbconverter_18"
metric_group = "private_cloud:s3://e2e-metric/pvb18_gt_metric"
save_folder = "report.tmp/GT"

# metric_group = "/run/user/840499475/gvfs/sftp:host=10.151.149.165/media/sensetime/D6BC7B32A0B04502/Share/pvbconverter_18_3dgs"
metric_group = "private_cloud:s3://e2e-metric/pvb18_3dgs_metric"
save_folder = "report.tmp/GS"

metric_group = "private_cloud:s3://e2e-metric/ue_scene"
save_folder = "report.tmp/UE"

metric_group = "private_cloud:s3://e2e-metric/ue_scene_shift_l1m"
save_folder = "report.tmp/UE_L1m"

client = WarpedClient(aoss_conf)

os.makedirs(save_folder, exist_ok=True)

for task in client.list(metric_group):
    task_report = os.path.join(metric_group, task, "metric/report.csv")
    save_report = os.path.join(save_folder, str(task).rstrip("/")+".csv")

    try:
        client.download_file(task_report, save_report)

    except:
        traceback.print_exc()
        continue
