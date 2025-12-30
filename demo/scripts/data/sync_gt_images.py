#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2025/08/07 10:23:38
@Desc:

    从gt.jsonl中拉取图片和Lidar

'''


import os
import jsonlines
from scenextoolkit.utils.aoss import WarpedClient

import sys
unisceneroot = sys.argv[1]

client = WarpedClient()

gt_jsonlf = os.path.join(unisceneroot, "pvbGt/gt.jsonl")
gt_jsonls = jsonlines.Reader(open(gt_jsonlf, "r"))

remote_local_dict = {}
for line in gt_jsonls:
    for img in line["sensors"]["cameras"].values():
        key = client.fix_prefix(img["data_path"])
        value = f"{unisceneroot}/pvbGt/camera/" + "/".join(img["data_path"].split("/")[-2:])
        remote_local_dict[key] = value
    for lidar in line["sensors"]["lidar"].values():
        key = client.fix_prefix(lidar["data_path"])
        value = f"{unisceneroot}/pvbGt/lidar/" + "/".join(lidar["data_path"].split("/")[-2:])
        remote_local_dict[key] = value


def worker(pack):
    key, value = pack
    os.makedirs(os.path.dirname(value), exist_ok=True)
    client.download_file(key, value)


from multiprocessing import Pool
with Pool(processes=16) as pool:
    pool.map(worker, remote_local_dict.items())
