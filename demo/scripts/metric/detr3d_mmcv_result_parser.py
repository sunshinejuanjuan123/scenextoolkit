#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-02-19 10:03:57
@Desc: 
"""


def parse_detr_mmcv_result(result_path: str, save_path: str = None):
    import json
    import mmcv

    if save_path is None:
        save_path = result_path.replace(".pkl", ".json")

    print("loading: {}".format(result_path))

    result = mmcv.load(result_path)

    print("type: {}, len: {}, keys: {}, {}".format(type(result), len(result), result[0].keys(), result[0]['pts_bbox'].keys()))

    new_result = []
    for r in result:
        r['pts_bbox']['labels_3d'] = r['pts_bbox']['labels_3d'].tolist()
        r['pts_bbox']['scores_3d'] = r['pts_bbox']['scores_3d'].tolist()
        r['pts_bbox']['boxes_3d'] = r['pts_bbox']['boxes_3d'].tensor.tolist()
        new_result.append(r)

    with open(save_path, 'w') as f:
        json.dump(new_result, f)

    print("save to: {}".format(save_path))


if __name__ == "__main__":
    import sys
    parse_detr_mmcv_result(sys.argv[1])
