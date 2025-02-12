#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-02-12 09:56:01
@Desc: 
"""

import os
import pandas as pd


def merge_group_report(report_folder: str):
    report_path = report_folder + ".csv"
    group_type = os.path.basename(report_folder)

    reports = []
    for csv_file in sorted(os.listdir(report_folder)):

        if not csv_file.endswith(".csv"):
            continue

        print(csv_file)

        data = pd.read_csv(os.path.join(report_folder, csv_file))
        reports.append(data)

    merged_df = pd.concat(reports)
    merged_df = merged_df.round(2)
    merged_df.insert(0, "group", group_type)
    merged_df.to_csv(report_path, index=False)


def merge_groups(group_root: str):
    combine_report_name = 'report.csv'
    reports = []
    for csv_file in sorted(os.listdir(group_root)):

        if not csv_file.endswith(".csv"):
            continue

        if csv_file == combine_report_name:
            continue

        print(csv_file)

        data = pd.read_csv(os.path.join(group_root, csv_file))
        reports.append(data)

    merged_df = pd.concat(reports)
    merged_df.to_csv(os.path.join(group_root, combine_report_name), index=False)


if __name__ == "__main__":
    report_folder = "report.tmp"
    
    for folder in os.listdir(report_folder):
        folder_path = os.path.join(report_folder, folder)
        if not os.path.isdir(folder_path):
            continue
        merge_group_report(folder_path)

    merge_groups(report_folder)
