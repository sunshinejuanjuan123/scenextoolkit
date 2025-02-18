#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2025/02/18 14:42:22
@Desc:

'''


import os
import datetime

try:
    from scenextoolkit.scenequery.slicer import uniscene_proto_slicer
    from scenextoolkit.utils.json_to_env import json_to_source_bash
except:
    print("Please install scenextoolkit to use slicer and env configuration")

UPLOAD_CMD = "python3 demo/scripts/upload.py scenextoolkit/config/aoss.conf {0} {1}"

RUN_CMD = """ssh spetr-docker \" flock /tmp/metric.lock bash -c 'cd /root/code/detr3d; \
            bash -x run_metric_all_with_config.sh \
            {0} /root/code/detr3d/work_dirs/uniscene/{1} {2} \
            2>&1|tee scenextoolkit_logs/metric-{3}.log' \" """

# REUPLOAD_CMD = """ssh spetr-docker \" flock /tmp/metric.lock bash -c 'cd /root/code/detr3d; \
#                 source /usr/local/lib/miniconda3/bin/activate s3; \
#                 python -m awscli s3 sync /root/code/detr3d/work_dirs/uniscene/{0} \
#                 {1} --only-show-errors --profile private \
#                 --endpoint-url=http://aoss-business-v2.st-sh-01.sensecoreapi-oss.cn;' \" """

# REMOVE_CMD = """ssh spetr-docker \" flock /tmp/metric.lock bash -c 'cd /root/code/detr3d; \
#                 rm -rf /root/code/detr3d/work_dirs/uniscene/{0};' \" """


def run_one_case(uniscene_root: str, slice_index: slice = slice(0, None), is_ue: bool = False, s3_prefix: str = "private_cloud:s3://e2e-metric/full_scene_test"):

    if uniscene_root.endswith("/"):
        uniscene_root = uniscene_root[:-1]

    if is_ue:
        ue_cmd = 'true'
    else:
        ue_cmd = 'false'

    scene_name = os.path.basename(uniscene_root)
    s3_with_cluster = os.path.join(s3_prefix, scene_name)
    s3_without_cluster = ":".join(s3_with_cluster.split(":")[1:])
    time_string = '{date:%Y-%m-%d_%H:%M:%S}'.format(date=datetime.datetime.now())

    if 'uniscene_proto_slicer' in globals():
        uniscene_proto_slicer(os.path.join(uniscene_root, "plannerGt/unisceneproto.json"), slice_index=slice_index)

    if 'json_to_source_bash' in globals():

        import json
        config = {}

        config["S3Path"] = s3_without_cluster
        config["LocalPath"] = os.path.join("/root/code/detr3d/work_dirs/uniscene", scene_name)
        config["is_ue"] = is_ue
        config["timestamp"] = time_string

        json.dump(config, open(os.path.join(uniscene_root, "env_config.json"), 'w'))
        json_to_source_bash(os.path.join(uniscene_root, "env_config.json"), os.path.join(uniscene_root, "env_config.sh"))

    os.makedirs(os.path.join(uniscene_root, "log"), exist_ok=True)
    os.system(UPLOAD_CMD.format(uniscene_root, s3_with_cluster))
    os.system(RUN_CMD.format(s3_without_cluster, scene_name, ue_cmd, time_string))
    # os.system(REUPLOAD_CMD.format(scene_name, s3_without_cluster))
    # os.system(REMOVE_CMD.format(scene_name))


if __name__ == "__main__":

    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument('-u', '--uniscene-root', type=str)
    parser.add_argument('-s', '--start', type=int, default=0)
    parser.add_argument('-e', '--end', type=int, default=None)
    parser.add_argument('--ue', action='store_true')

    args = parser.parse_args()
    run_one_case(args.uniscene_root, slice(args.start, args.end), args.ue)

    # uniscenes_root = "/data/pvbconverter_wm/metric_test"
    # for case in os.listdir(uniscenes_root):
    #     print("===============")
    #     print(case)
    #     print("===============")
    #     run_one_case(os.path.join(uniscenes_root, case))
