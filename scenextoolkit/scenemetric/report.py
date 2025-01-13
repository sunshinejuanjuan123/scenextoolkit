#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-01-10 16:05:38
@Desc: 
"""

import os
import pandas as pd


def merge_report_in_single_case(uniscene_folder: str, casename: str = None):

    if casename is None:
        casename = uniscene_folder.split("/")[-1]

    metric_folder = os.path.join(uniscene_folder, "metric")
    output_file = os.path.join(metric_folder, "report.csv")

    csv_files = {
        "3D": "eval_results_4cls.csv",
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
    merged_df = merged_df.round(2)

    # 保存到新的CSV文件
    merged_df.insert(0, "casename", casename)
    merged_df.to_csv(output_file, index=False)

    print(f"saved to: {output_file}")


if __name__ == "__main__":
    uniscene_folder = "/data/e2e/metric/2024_07_05_15_10_35_pilotGtParser_3dgs"
    merge_report_in_single_case(uniscene_folder)
