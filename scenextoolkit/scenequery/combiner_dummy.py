#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-04-10 15:52:30
@Desc: 

Combiner for WM Multi-route

"""

import os
import json
import copy
import typing


def uniscene_proto_combiner(input_files: typing.List[str], output_file: str):

    datas = []
    for input_file in input_files:
        with open(input_file, 'r') as f:
            datas.append(json.load(f))

    data: typing.Dict[str, list] = copy.deepcopy(datas[0])

    dummy_timestamp = 0.0
    for idx in range(1, len(datas)):
        for frame_i, frame in enumerate(datas[idx]["sensor_frames"]):
            frame["timestamp"] = dummy_timestamp
            datas[idx]["ego_status"][frame_i]["timestamp"] = dummy_timestamp
            data["timestamps_seconds"].append(dummy_timestamp)
            dummy_timestamp += 0.1
            for cam in frame["camera_data"]:
                cam["file_path"] = cam["file_path"].replace("pvbGt/camera/", "pvbGt/camera_right3/")

        data["ego_status"].extend(datas[idx]["ego_status"])
        data["sensor_frames"].extend(datas[idx]["sensor_frames"])

    for idx in range(len(data["sensor_frames"])):
        data["sensor_frames"][idx]["frame_id"] = idx

    os.makedirs(os.path.dirname(output_file), exist_ok=True)

    with open(output_file, 'w') as f:
        json.dump(data, f)


if __name__ == '__main__':
    input_files = [
        "/data/wm_infer/2025_01_10_09_28_45_pilotGtParser/plannerGt/unisceneproto_origin.json",
        "/data/wm_infer/2025_01_10_09_28_45_pilotGtParser/plannerGt/unisceneproto_shifted_right_3.json",
    ]
    output_file = "/data/wm_infer/2025_01_10_09_28_45_pilotGtParser/plannerGt/unisceneproto.json"

    uniscene_proto_combiner(input_files, output_file)
