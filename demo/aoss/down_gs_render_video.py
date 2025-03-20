#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-03-20 14:18:26
@Desc: 
"""

import os

from scenextoolkit.utils.aoss import WarpedClient

s3_root = "private_cloud:s3://scenex-data-3dgs/GS/"
data_set = "ZHIJI_200_4_degrade"
camera_name = "center_camera_fov120"

save_root = os.path.join("/data/e2e/zhiji_200", data_set)
os.makedirs(save_root, exist_ok=True)

client = WarpedClient()

for item in client.list(os.path.join(s3_root, data_set)):
    print(item)

    street_gaussians_path = os.path.join(s3_root, data_set, item, "v1/street-gaussians-ns")

    test_names = list(client.list(street_gaussians_path))
    test_names.sort()

    video_path = os.path.join(street_gaussians_path, test_names[-1], "renders/all/gt-rgb", camera_name+".mp4")

    client.aws_copy(video_path, os.path.join(save_root, item.rstrip("/")+".mp4"))
