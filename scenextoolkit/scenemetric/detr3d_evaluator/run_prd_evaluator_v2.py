#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-02-19 16:37:04
@Desc:

$ pip show numpy                                                                                                          
Name: numpy
Version: 1.21.6

"""

import os
import sys
import json

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))  # noqa


from prd_evaluator_v2 import PRDEvaluator

gop_names = [
    'CONE', 'ISOLATION_BARRER', 'POLE',
    'BARRIER', 'TRIANGLE_WARNING', 'CONSTRUCTION_SIGN',
    'PARKING_LOCK', 'BARRIER_GATE', 'CART',
    'ANIMAL']

pvb_names = ['VEHICLE_CAR', 'VEHICLE_TRUCK', 'BIKE_BICYCLE', 'PEDESTRIAN']

class_names = pvb_names+gop_names

sub_class_names = [
    'VEHICLE_CAR',
    'VEHICLE_SUV',
    'VEHICLE_MPV',

    'SMALL_TRUCK',
    'SMALL_VAN',
    'HUGE_TRUCK',

    'VEHICLE_BUS',
    'SHEDLESS_TRIKE',  # VEHICLE_ADAS_TRICYCLE （无车顶蓬三轮车&人力三轮车等）
    'COVERED_TRIKE',  # VEHICLE_ADAS_CYCLE_CAR （带车顶篷三轮车&快递车等）

    'SPECIAL_VEHICLE',  # VEHICLE_ADAS_OTHERS （其他，特种车辆、异形载重货车）
    'BIKE_BICYCLE',
    'PEDESTRIAN'
]

sub_class_names = sub_class_names+gop_names


def format_pred_result(result_path: str) -> list:
    with open(result_path) as f:
        result = json.load(f)

    for i in range(len(result)):
        for j in range(len(result[i]['pts_bbox']['labels_3d'])):
            if result[i]['pts_bbox']['labels_3d'][j] == 1:  # "VEHICLE_SUV"
                result[i]['pts_bbox']['labels_3d'][j] = 0  # "VEHICLE_CAR"

        result[i]['pts_bbox']['scores_3d'] = np.array(result[i]['pts_bbox']['scores_3d'])
        result[i]['pts_bbox']['boxes_3d'] = np.array(result[i]['pts_bbox']['boxes_3d'])
        result[i]['pts_bbox']['labels_3d'] = np.array(result[i]['pts_bbox']['labels_3d'])

    return result


def format_gt_result(gt_folder: str) -> list:
    result = []
    for file in os.listdir(gt_folder):
        with open(os.path.join(gt_folder, file)) as f:
            r = json.load(f)

        # for i in range(len(r['gt_names'])):
        #     if r['gt_names'][i] == "VEHICLE_TRUCK":
        #         r['gt_names'][i] = "VEHICLE_CAR"

        result.append(r)

    result.sort(key=lambda x: x['timestamp'])

    return {"infos": result}


if __name__ == '__main__':
    import json

    root_folder = "/data/e2e/2024_07_05_15_00_19_3DGS_UE"
    root_folder = "/run/user/840499475/gvfs/sftp:host=10.151.149.88/home/SENSETIME/lihan1/hdd/e2e/direct_metric/2024_07_05_14_59_49_j6eGtParser_GT/"
    # root_folder = "/run/user/840499475/gvfs/sftp:host=10.151.149.88/home/SENSETIME/lihan1/hdd/e2e/direct_metric/2024_07_05_14_59_49_3DGS_UE"

    gt_label = format_gt_result(os.path.join(root_folder, "pvbTrain/frame"))
    pr_label = format_pred_result(os.path.join(root_folder, "metric/ouput_results/results.json"))

    classes = ['VEHICLE_CAR', 'VEHICLE_SUV', 'VEHICLE_MPV',
               'SMALL_TRUCK', 'SMALL_VAN', 'CYCLIST_MOTOR',
               'VEHICLE_BUS', 'SHEDLESS_TRIKE', 'COVERED_TRIKE',
               'SPECIAL_VEHICLE', 'BIKE_BICYCLE', 'PEDESTRIAN',
               'CONE', 'ISOLATION_BARRER', 'POLE',
               'BARRIER', 'TRIANGLE_WARNING', 'CONSTRUCTION_SIGN',
               'PARKING_LOCK', 'BARRIER_GATE', 'CART',
               'ANIMAL']
    classes = ['VEHICLE_CAR', 'VEHICLE_TRUCK', 'BIKE_BICYCLE', 'PEDESTRIAN']
    classes = ['VEHICLE_CAR']

    metric = "AP Recall Precision ASE_L1 ATE_X ATE_Y AOE F1 mAP Macro-F1 Micro-F1 AllClass-Precision AllClass-Recall CenterErr DirErr SizeErr BEVAlignNearestCornerErr"

    point_cloud_range = [-100, -50, -5.0, 100, 50, 3.0]
    # point_cloud_range = [-100, -50, -5.0, 150, 50, 3.0]
    label_format = 'class x y z l w h r score vx vy'
    label_format = 'class x y z l w h r score'

    internal_evaluator = PRDEvaluator(gt_label, pr_label, point_cloud_range=point_cloud_range, metric=metric, class_mapping=sub_class_names)

    # internal_evaluator.run_nuscene_evaluation()
    # internal_evaluator.evaluate_internal_data()
    internal_evaluator.evaluate_main_class()
