#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-01-10 16:05:38
@Desc: 
"""

import os
import pandas as pd
from scenextoolkit.config.metric import MetricSettings


def merge_report_in_single_case_3dgs(uniscene_folder: str, casename: str = None):

    if casename is None:
        casename = uniscene_folder.split("/")[-1]

    metric_folder = os.path.join(uniscene_folder, "metric")
    output_file = os.path.join(metric_folder, "report.csv")
    output_file2 = os.path.join(MetricSettings.report_path, f"{casename}_3dgs.csv")
    # output_file2 = os.path.join("/data/report", f"{casename}.csv")

    csv_files = {
        "3D": "ouput_results/eval_results_4cls.csv",
        "2D": "2d_metric_stats.csv",
        "FID": "fid.csv",
        "TB": "training.csv",
    }

    use_cols = {
        "3D": list(range(12)),
        "2D": list(range(2, 9)),
        "FID": list(range(3)),
        "TB": list(range(2, 6)),
    }

    # 合并顺序
    metric_order = ["2D", "3D", "TB", "FID"]

    dataframes = []

    for metric in metric_order:
        file_path = os.path.join(metric_folder, csv_files[metric])
        df = pd.read_csv(file_path, usecols=use_cols[metric])
        dataframes.append(df)

    # 横向合并所有DataFrame
    merged_df = pd.concat(dataframes, axis=1)

    # 圆整小数
    # merged_df = merged_df.round(2)

    # 保存到新的CSV文件
    merged_df.insert(0, "casename", casename + '_3dgs')
    merged_df.to_csv(output_file, index=False)
    merged_df.to_csv(output_file2, index=False)

    print(f"saved to: {output_file}")


def merge_report_in_single_case(uniscene_folder: str, casename: str = None):

    if casename is None:
        casename = uniscene_folder.split("/")[-1]

    metric_folder = os.path.join(uniscene_folder, "metric")
    output_file = os.path.join(metric_folder, "report.csv")
    # output_file2 = os.path.join(MetricSettings.report_path, f"{casename}.csv")

    csv_files = {
        "3D": "ouput_results/eval_results_4cls.csv",
        "2D": "2d_metric_stats.csv",
        "FID": "fid.csv",
        "TB": "training.csv",
    }

    use_cols = {
        "3D": list(range(12)),
        "2D": list(range(2, 9)),
        "FID": list(range(3)),
        "TB": list(range(2, 6)),
    }

    # 合并顺序
    metric_order = ["2D", "3D"]

    dataframes = []

    for metric in metric_order:
        file_path = os.path.join(metric_folder, csv_files[metric])
        df = pd.read_csv(file_path, usecols=use_cols[metric])
        dataframes.append(df)

    # 横向合并所有DataFrame
    merged_df = pd.concat(dataframes, axis=1)

    # 圆整小数
    # merged_df = merged_df.round(2)

    # 保存到新的CSV文件
    merged_df.insert(0, "casename", casename)
    merged_df.to_csv(output_file, index=False)
    # merged_df.to_csv(output_file2, index=False)

    print(f"saved to: {output_file}")


def merge_reports_in_single_folder(uniscenes_folder: str):
    case_folders = os.listdir(uniscenes_folder)
    for folder in case_folders:
        if uniscenes_folder.endswith("_3dgs"):
            merge_report_in_single_case_3dgs(os.path.join(uniscenes_folder, folder))
        else:
            merge_report_in_single_case(os.path.join(uniscenes_folder, folder))


def merge(target_folder):
    import pandas as pd
    import os

    datas_gt = []
    datas_3dgs = []
    for csv_file in sorted(os.listdir(target_folder)):
        print(csv_file)
        if csv_file.endswith("_3dgs.csv"):
            data = pd.read_csv(csv_file)
            datas_3dgs.append(data)
        elif csv_file.endswith(".csv"):
            if csv_file.endswith("gt.csv") or csv_file.endswith("3dgs.csv"):
                print("skip")
                continue
            data = pd.read_csv(csv_file)
            datas_gt.append(data)

    pd.concat(datas_gt).to_csv("gt.csv", index=False)
    pd.concat(datas_3dgs).to_csv("3dgs.csv", index=False)


if __name__ == "__main__":
    # uniscene_folder = "/data/e2e/metric/2024_07_05_15_10_35_pilotGtParser_3dgs"
    # merge_report_in_single_case(uniscene_folder)
    import sys
    if len(sys.argv) > 1:
        uniscenes_folder = sys.argv[-1]
    else:
        uniscenes_folder = "/data/pvbconverter_ue/batch_metric"
    merge_report_in_single_case(uniscenes_folder)
    # uniscenes_folder = "/data/pvbconverter_18_3dgs"
    # merge_reports_in_single_folder(uniscenes_folder)
