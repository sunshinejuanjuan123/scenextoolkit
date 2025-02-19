#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-02-18 16:05:29
@Desc: 
class x y z l w h r score vx vy
0.2
['VEHICLE_CAR', 'VEHICLE_SUV', 'VEHICLE_MPV', 'SMALL_TRUCK', 'SMALL_VAN', 'HUGE_TRUCK', 'VEHICLE_BUS', 'SHEDLESS_TRIKE', 'COVERED_TRIKE', 'SPECIAL_VEHICLE', 'BIKE_BICYCLE', 'PEDESTRIAN', 'CONE', 'ISOLATION_BARRER', 'POLE', 'BARRIER', 'TRIANGLE_WARNING', 'CONSTRUCTION_SIGN', 'PARKING_LOCK', 'BARRIER_GATE', 'CART', 'ANIMAL']
0.0
[-100, -50, -5.0, 100, 50, 3.0]
full_zone
[]
None
None

----------------------------------
Calculating metrics for VEHICLE_CAR class
----------------------------------
Number of ground truth labels:  2559
Number of detections:   1314
Number of true positives:   306
Number of false positives:   1008
Recall: 0.120 
Precision: 0.233 
Mean AP: 0.041 
F1 Score: 0.158 
"""

import os
import sys
import json

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))  # noqa

from nuscenes_eval_core import NuScenesEval

gop_names = [
    'CONE', 'ISOLATION_BARRER', 'POLE',
    'BARRIER', 'TRIANGLE_WARNING', 'CONSTRUCTION_SIGN',
    'PARKING_LOCK', 'BARRIER_GATE', 'CART', 'ANIMAL']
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


gt_label_found = set()
pr_label_found = set()


def format_pred_result(result_path: str) -> list:
    new_result = []
    with open(result_path) as f:
        result = json.load(f)

    for r in result:
        labels = [sub_class_names[l] for l in r['pts_bbox']['labels_3d']]
        scores = r['pts_bbox']['scores_3d']
        boxes = r['pts_bbox']['boxes_3d']

        for i in range(len(boxes)):
            boxes[i].insert(0, labels[i])
            boxes[i].insert(-1, scores[i])
            boxes[i] = np.array(boxes[i])

        boxes = [box for box in boxes if box[0] not in gop_names]

        new_result.append(np.array(boxes))

    return np.array(new_result)


def format_gt_result(gt_folder: str) -> list:
    result = []
    for file in os.listdir(gt_folder):
        with open(os.path.join(gt_folder, file)) as f:
            r = json.load(f)

        result.append(r)

    result.sort(key=lambda x: x['timestamp'])

    new_result = []
    for r in result:
        labels = r['gt_names']
        boxes = r['gt_boxes']

        for i in range(len(boxes)):
            boxes[i].insert(0, labels[i])
            boxes[i] = np.array(boxes[i])

        new_result.append(np.array(boxes))

    return np.array(new_result)


gt_path = "/data/e2e/2024_07_05_15_00_19_3DGS_UE/gt_label_path.npy"
pr_path = "/data/e2e/2024_07_05_15_00_19_3DGS_UE/pred_label_path.npy"

# gt_label = np.load(gt_path, allow_pickle=True)
# pr_label = np.load(pr_path, allow_pickle=True)

gt_label = format_gt_result("/data/e2e/2024_07_05_15_00_19_3DGS_UE/pvbTrain/frame")
pr_label = format_pred_result("/data/e2e/2024_07_05_15_00_19_3DGS_UE/result.json")

print(len(gt_label))
print(len(pr_label))

for i in range(len(gt_label)):
    for j in range(len(gt_label[i])):
        gt_label_found.add(gt_label[i][j][0])

        if gt_label[i][j][0] == "CYCLIST_MOTOR":
            gt_label[i][j][0] = "BIKE_BICYCLE"
        if gt_label[i][j][0] == "PEDESTRIAN_NORMAL":
            gt_label[i][j][0] = "PEDESTRIAN"

for i in range(len(pr_label)):
    for j in range(len(pr_label[i])):

        if pr_label[i][j][0] in [
            'VEHICLE_SUV',
            'VEHICLE_MPV',
            'SMALL_TRUCK',
            'SMALL_VAN',
            'HUGE_TRUCK',
            'VEHICLE_BUS',
        ]:
            pr_label[i][j][0] = "VEHICLE_CAR"

        pr_label_found.add(pr_label[i][j][0])
        pr_label[i][j][-1] = 0  # 测试是否影响评测
        # print(pr_label[i][j])

print(gt_label_found, pr_label_found)

classes = ['VEHICLE_CAR', 'VEHICLE_SUV', 'VEHICLE_MPV',
           'SMALL_TRUCK', 'SMALL_VAN', 'CYCLIST_MOTOR',
           'VEHICLE_BUS',
           'SHEDLESS_TRIKE', 'COVERED_TRIKE', 'SPECIAL_VEHICLE',
           'BIKE_BICYCLE', 'PEDESTRIAN',
           'CONE', 'ISOLATION_BARRER', 'POLE', 'BARRIER', 'TRIANGLE_WARNING', 'CONSTRUCTION_SIGN', 'PARKING_LOCK', 'BARRIER_GATE', 'CART', 'ANIMAL']
classes = ['VEHICLE_CAR', 'VEHICLE_TRUCK', 'BIKE_BICYCLE', 'PEDESTRIAN']
classes = ['VEHICLE_CAR']

metric = "AP Recall Precision ASE_L1 ATE_X ATE_Y AOE F1 mAP Macro-F1 Micro-F1 AllClass-Precision AllClass-Recall CenterErr DirErr SizeErr BEVAlignNearestCornerErr"

point_cloud_range = [-100, -50, -5.0, 100, 50, 3.0]
point_cloud_range = [-100, -50, -5.0, 150, 50, 3.0]
label_format = 'class x y z l w h r score vx vy'
label_format = 'class x y z l w h r score'

evaluator = NuScenesEval(pr_label,
                         gt_label,
                         label_format,
                         '',
                         #  metric=metric,
                         classes=classes,
                         point_cloud_range=point_cloud_range,
                         run=True
                         )

with open(gt_path.replace('.npy', '.json'), 'w') as f:
    json.dump([g.tolist() for g in gt_label], f)


with open(pr_path.replace('.npy', '.json'), 'w') as f:
    json.dump([g.tolist() for g in pr_label], f)

print(0)
