#!/usr/bin/python3
# -*- coding:utf-8 -*-
'''
@Author: zhangjiahao1@senseauto.com
@Date: 2025/01/08 11:05:54
@Desc:

'''


import json
import csv
import os

import pandas as pd

json_file = os.path.join(os.path.dirname(__file__), "eval_results_4cls.json")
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
# with open(json_file.replace(json_file_name, csv_file_name), "w") as f:
#     csv_writer = csv.writer(f)
#     BaseInfoRow = ["Class Name", "Gt Num", "Pred Num", "True-pred Num", \
#                     "Recall", "Precision", "Accuracy", "F1 Score", \
#                     "Ave Trans Error", "Ave Orient Error", "Ave Shape Error",]
#     DistancedInfoRow = ["Gt Num {}m".format(str(i * 10)) for i in range(20)] + \
#                         ["Pred Num {}m".format(str(i * 10)) for i in range(20)] + \
#                         ["True-pred Num {}m".format(str(i * 10)) for i in range(20)] + \
#                         ["Recall {}m".format(str(i * 10)) for i in range(20)] + \
#                         ["Precision {}m".format(str(i * 10)) for i in range(20)]
#     csv_writer.writerow(BaseInfoRow + DistancedInfoRow)
#                         # "ase_length", "ase_width", "ase_height", \
#                         # "ase_length (Percent)", "ase_width (Percent)", "ase_height (Percent)", \
#                         # "ate_x", "ate_y","ate_x (Percent)", "ate_y (Percent)",
#     for class_name, result in result_dict.items():
#         if not isinstance(result, dict) or not class_name == "VEHICLE_CAR":
#             continue
#         base_info: list = [class_name, result.get("gt_num", 0), result.get("pred_num", 0), result.get("tp_num", 0), \
#                             result.get("recall", -1), result.get("precision", -1), result.get("ap", -1), result.get("f1_score", -1), \
#                             result.get("ate_3d", -1), result.get("aoe", -1), result.get("ase", -1)]
#         distanced_info: list = result.get("gt", [0] * 20) + result.get("pred", [0] * 20) + result.get("fp_pred", [0] * 20) + \
#                             result.get("recall_ring", [-1] * 20) + result.get("precision_ring", [-1] * 20)
#         csv_writer.writerow(base_info + distanced_info)
