#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-04-10 15:52:30
@Desc: 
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

    for idx in range(1, len(datas)):
        assert datas[idx]["enu_origin"] == data["enu_origin"]
        data["timestamps_seconds"].extend(datas[idx]["timestamps_seconds"])
        data["sensor_frames"].extend(datas[idx]["sensor_frames"])
        data["ego_status"].extend(datas[idx]["ego_status"])

    for idx in range(len(data["sensor_frames"])):
        data["sensor_frames"][idx]["frame_id"] = idx

    os.makedirs(os.path.dirname(output_file), exist_ok=True)

    with open(output_file, 'w') as f:
        json.dump(data, f)


if __name__ == '__main__':
    input_files = [
        "/data/e2e/PVB_CHEZHAN_DEMO_18CASE_OPT_coor/2025_04_03_15_38_59_AutoCollect_pilotGtParser/plannerGt/unisceneproto.json",
        "/data/e2e/PVB_CHEZHAN_DEMO_18CASE_OPT_coor/2025_04_03_16_00_40_AutoCollect_pilotGtParser/plannerGt/unisceneproto.json",
        "/data/e2e/PVB_CHEZHAN_DEMO_18CASE_OPT_coor/2025_04_03_16_08_31_AutoCollect_pilotGtParser/plannerGt/unisceneproto.json",
    ]
    output_file = "/data/e2e/PVB_CHEZHAN_DEMO_18CASE_OPT_coor/2025_04_03_15_38_59_success_left_right/plannerGt/unisceneproto.json"

    input_files = [
        "/data/e2e/PVB_CHEZHAN_DEMO_18CASE_OPT_coor/2025_04_03_16_02_27_AutoCollect_pilotGtParser/plannerGt/unisceneproto.json",
        "/data/e2e/PVB_CHEZHAN_DEMO_18CASE_OPT_coor/2025_04_03_16_06_40_AutoCollect_pilotGtParser/plannerGt/unisceneproto.json",
        "/data/e2e/PVB_CHEZHAN_DEMO_18CASE_OPT_coor/2025_04_03_16_10_15_AutoCollect_pilotGtParser/plannerGt/unisceneproto.json",
        "/data/e2e/PVB_CHEZHAN_DEMO_18CASE_OPT_coor/2025_04_03_16_22_22_AutoCollect_pilotGtParser/plannerGt/unisceneproto.json",
    ]
    output_file = "/data/e2e/PVB_CHEZHAN_DEMO_18CASE_OPT_coor/2025_04_03_16_02_27_pass_left_right_break/plannerGt/unisceneproto.json"

    uniscene_proto_combiner(input_files, output_file)
