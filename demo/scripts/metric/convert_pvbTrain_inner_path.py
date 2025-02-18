#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-02-18 09:54:38
@Desc: 
"""


import os
import shutil

import traceback
from scenextoolkit.utils.aoss import WarpedClient

# 替换设置
aoss_uniscene_path = "private_cloud:s3://e2e-metric/ue_scene/2024_07_05_14_59_49_3DGS_UE"
local_uniscene_path = aoss_uniscene_path.replace(":s3:/", ".tmp")

old_prefix = "/root/code/detr3d/work_dirs/uniscene/"
new_prefix = "private_cloud:s3://e2e-metric/ue_scene/"

# 默认配置
aoss_conf = "scenextoolkit/config/aoss.conf"

# INIT
client = WarpedClient(aoss_conf)

os.makedirs(local_uniscene_path, exist_ok=True)

aoss_pvbTrain_path = os.path.join(aoss_uniscene_path, "pvbTrain")
local_pvbTrain_path = os.path.join(local_uniscene_path, "pvbTrain")

# DOWN
client.aws_sync(aoss_pvbTrain_path, local_pvbTrain_path)

# REPLACE


def replace_local_file(frame_path: str):
    print(frame_path, end='\r')

    with open(frame_path, "r") as file:
        content = file.read()

    content = content.replace(old_prefix, new_prefix)

    with open(frame_path, "w") as file:
        file.write(content)


replace_local_file(os.path.join(local_pvbTrain_path, "index", "ann_paths.json"))

for frame in os.listdir(os.path.join(local_pvbTrain_path, "frame")):
    frame_path = os.path.join(os.path.join(local_pvbTrain_path, "frame", frame))
    replace_local_file(frame_path)


# UPLOAD
client.aws_sync(local_pvbTrain_path, aoss_pvbTrain_path)
