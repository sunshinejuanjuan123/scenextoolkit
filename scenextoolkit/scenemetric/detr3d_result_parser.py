#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2025/01/08 11:05:54
@Desc:

'''


import os
import typing
import tempfile
import csv
import json
import pandas as pd

from scenextoolkit.utils.exception import exception_handler
from scenextoolkit.config.common import CommonSettings

KEY_STRING = "%PLACEHOLDER%"


@exception_handler
def generate_infer_script(uniscene_root: str) -> typing.Tuple[str, str]:
    """Generate the template file for inference"""

    srcfile = os.path.join(CommonSettings.scenextoolkit_root, "test/data/infer_test_template.txt")
    dstfile = tempfile.mkstemp(suffix=".py", prefix="infer_test_")[1]

    if uniscene_root.endswith("/"):
        uniscene_root = uniscene_root[:-1]

    target_s3 = "private_cloud:s3://e2e-metric/metric_test/{}/".format(os.path.basename(uniscene_root))
    if target_s3.endswith("/"):
        target_s3 = target_s3[:-1]

    with open(srcfile, "r") as f:
        content = f.read()
        content = content.replace(KEY_STRING, target_s3)

    with open(dstfile, "w") as f:
        f.write(content)

    return dstfile, target_s3


@exception_handler
def parse_detr3d_result(uniscene_root):
    json_file = os.path.join(uniscene_root, "metric/ouput_results/eval_results_4cls.json")
    result_dict = json.load(open(json_file, "r"))

    json_file_name = os.path.basename(json_file)
    csv_file_name = json_file_name.replace(".json", ".csv")
    with open(json_file.replace(json_file_name, csv_file_name), "w") as f:
        car_data = result_dict["VEHICLE_CAR"]
        BaseInfoRow = {
            "Name": "VEHICLE_CAR",
            "Gt Num": car_data.get("gt_num", 0),
            "Pred Num": car_data.get("pred_num", 0),
            "True-pred Num": car_data.get("tp_num", 0),
            "Precision": car_data.get("precision", -1),
            "Recall": car_data.get("recall", -1),
            "Accuracy": car_data.get("ap", -1),
            "F1 Score": car_data.get("f1_score", -1),
            "Ave Trans Error": car_data.get("ate_3d", -1),
            "Ave Orient Error": car_data.get("aoe", -1),
            "Ave Shape Error": car_data.get("ase", -1)
        }
        DistancedInfoRow = [{"Name": "VEHICLE_CAR_{}".format(i * 10),
                            "Gt Num": car_data.get("gt", [0] * 20)[i],
                             "Pred Num": car_data.get("pred", [0] * 20)[i],
                             "True-pred Num": car_data.get("fp_pred", [0] * 20)[i],
                             "Precision": car_data.get("precision_ring", [-1] * 20)[i],
                             "Recall": car_data.get("recall_ring", [-1] * 20)[i],
                             }for i in range(20)]
        df_all = pd.DataFrame([BaseInfoRow] + DistancedInfoRow)
        df_all.to_csv(f, index_label="idx")
