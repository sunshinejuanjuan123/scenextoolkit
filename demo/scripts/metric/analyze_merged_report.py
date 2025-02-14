#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-02-12 10:47:31
@Desc: 
"""

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt


def casename_mapper(casename: str) -> list:

    mapper = {
        "2024_07_05_14_59_49": ["daytime", "city"],
        "2024_07_05_15_00_19": ["daytime", "city"],
        "2024_07_05_15_01_19": ["daytime", "city"],
        "2024_07_05_15_10_05": ["daytime", "city"],
        "2024_07_07_00_58_39": ["night", "highway"],
        "2024_07_07_11_15_27": ["daytime", "highway"],
        "2024_07_07_12_32_45": ["daytime", "highway"],
        "2024_07_07_13_27_05": ["daytime", "highway"],
        "2024_07_07_13_28_35": ["daytime", "city"],
        "2024_07_07_13_30_35": ["daytime", "highway"],
        "2024_07_07_13_32_05": ["daytime", "highway"],
        "2024_07_07_15_16_52": ["daytime", "highway"],
        "2024_07_07_17_26_33": ["daytime", "city"],
        "2024_07_12_01_02_36": ["night", "highway"],
        "2024_07_12_01_23_36": ["night", "highway"],
        "2024_07_12_01_56_42": ["night", "highway"],
        "2024_07_12_19_10_38": ["night", "highway"],
    }
    for key, val in mapper.items():
        if casename.startswith(key):
            return val

    return "unknow", "unknow",


def scenario_mapper(casename: str) -> str:
    return casename_mapper(casename)[1]


def daytime_mapper(casename: str) -> str:
    return casename_mapper(casename)[0]


def get_report(report_path) -> pd.DataFrame:

    report = pd.read_csv(report_path)

    report["scenario"] = report["casename"].apply(scenario_mapper)
    report["daynight"] = report["casename"].apply(daytime_mapper)

    # print(report.head())

    return report


def calc_mean(report: pd.DataFrame):
    # 筛选 idx=0 的数据
    report_filtered = report[report["idx"] == 0]

    # 计算不同 group 的平均 Precision 和 Recall
    group_avg = report_filtered.groupby("group")[["Precision", "Recall"]].mean()

    # 输出结果
    print(group_avg.round(3))


def plot_pr_rc_by_dis(df: pd.DataFrame, title_ext: str = "", save_fig_path: str = None, show_fig: bool = True):

    print(title_ext)
    calc_mean(df)

    # 筛选 idx 在 0 到 15 之间，并计算 group 内 Precision 和 Recall 的平均值
    df_avg = df[(df["idx"] >= 0) & (df["idx"] <= 14)].groupby(["group", "idx"], as_index=False)[["Precision", "Recall"]].mean()

    # 获取所有唯一的 group 和颜色映射
    groups = df_avg["group"].unique()
    # colors = plt.cm.get_cmap("tab20b", len(groups))  # 生成颜色映射
    colors = ["tab:red", "k", "tab:green", "tab:blue", "tab:purple", "tab:orange", ]

    # 创建图表
    fig, ax = plt.subplots(figsize=(10, 6))

    # 画 Precision 和 Recall 折线，相同 group 采用相同颜色
    for i, group in enumerate(groups):
        df_group = df_avg[df_avg["group"] == group]
        try:
            color = colors(i)  # 获取 group 对应的颜色
        except:
            color = colors[i]  # 获取 group 对应的颜色

        ax.plot(df_group["idx"], df_group["Precision"], linestyle="-", color=color, label=f"{group} Precision")
        ax.plot(df_group["idx"], df_group["Recall"], linestyle="--", color=color, label=f"{group} Recall")

    # 设置图例、标题、坐标轴标签
    ax.set_xlabel("Index (10m), 0 for mean")
    ax.set_ylabel("Score")
    ax.set_title("Precision and Recall for Different Groups (dis. 0~150)" + title_ext)
    ax.set_xlim([-0.5, 14.5])
    ax.set_ylim([-0.05, 1])
    ax.legend()
    ax.grid(True, linestyle="--", alpha=0.6)

    plt.tight_layout()

    if save_fig_path is not None:
        plt.savefig(save_fig_path, pad_inches=0.1)

    if show_fig:
        plt.show()
    else:
        plt.close()


def plot_pr_rc_by_case(df: pd.DataFrame, title_ext: str = "", save_fig_path: str = None, show_fig: bool = True):

    # 假设已经有一个 DataFrame 'df'，并筛选出 idx=0 的数据
    df_filtered = df[df['idx'] == 0]
    df_filtered.loc[:, 'casename'] = df_filtered['casename'].str[:19]  # 截取前19个字符

    # 获取所有不同的 casename 和方法
    casenames = df_filtered['casename'].unique()
    methods = df_filtered['group'].unique()

    # colors = plt.cm.get_cmap("tab20b", len(methods))  # 生成颜色映射
    colors = ["tab:red", "k", "tab:green", "tab:blue", "tab:purple", "tab:orange", ]

    # 创建画布
    plt.figure(figsize=(16, 9))

    # 绘制不同方法的 Precision 和 Recall
    for i, method in enumerate(methods):

        try:
            color = colors(i)  # 获取 group 对应的颜色
        except:
            color = colors[i]  # 获取 group 对应的颜色

        method_data = df_filtered[df_filtered['group'] == method]

        method_data = method_data.drop_duplicates(subset=['casename'])
        # 确保 casename 的顺序一致
        method_data = method_data.set_index('casename').reindex(casenames).reset_index()

        # 绘制 Precision
        plt.plot(casenames, method_data['Precision'], label=f'{method} - Precision', linestyle="-", color=color)

        # 绘制 Recall
        plt.plot(casenames, method_data['Recall'], label=f'{method} - Recall', linestyle="--", color=color)

    # 添加标题和标签
    plt.title('Precision and Recall for Different Methods (idx=0)' + title_ext)
    plt.xlabel('Casename')
    plt.ylabel('Precision / Recall')

    # 设置x轴标签角度，避免重叠
    plt.xticks(rotation=90)

    # 添加图例
    plt.legend()

    # 显示图表
    plt.tight_layout()

    if save_fig_path is not None:
        plt.savefig(save_fig_path, pad_inches=0.1)

    if show_fig:
        plt.show()
    else:
        plt.close()


def plot_iou(df: pd.DataFrame, title_ext: str = "", save_fig_path: str = None, show_fig: bool = True):

    df = df[df['idx'] == 0]

    # 计算每个指标的均值和标准差
    groups = df['group'].unique()

    df.loc[:, 'iou_drivable'] = df['iou_drivable'].where(df['iou_drivable'] <= 1000, 0)
    df.loc[:, 'iou_drivable_std'] = df['iou_drivable_std'].where(df['iou_drivable'] <= 1000, 0)

    df.loc[:, 'iou_laneline'] = df['iou_laneline'].where(df['iou_laneline'] <= 1000, 0)
    df.loc[:, 'iou_laneline_std'] = df['iou_laneline_std'].where(df['iou_laneline'] <= 1000, 0)

    # 提取每个指标的均值和标准差
    iou_drivable_means = df.groupby('group')['iou_drivable'].mean()
    iou_drivable_stds = df.groupby('group')['iou_drivable_std'].mean()

    iou_laneline_means = df.groupby('group')['iou_laneline'].mean()
    iou_laneline_stds = df.groupby('group')['iou_laneline_std'].mean()

    iou_bbox_means = df.groupby('group')['iou_bbox'].mean()
    iou_bbox_stds = df.groupby('group')['iou_bbox_std'].mean()

    # 创建单个图形
    plt.figure(figsize=(10, 6))

    # 设置条形图的宽度
    bar_width = 0.25

    # 设置条形图的x位置
    index = np.arange(len(groups))

    # 绘制 IoU Drivable 的条形图 + 错误条
    plt.bar(index - bar_width, iou_drivable_means, yerr=iou_drivable_stds, capsize=5, color='skyblue', edgecolor='black', width=bar_width, label='IoU Drivable')

    # 绘制 IoU Laneline 的条形图 + 错误条
    plt.bar(index, iou_laneline_means, yerr=iou_laneline_stds, capsize=5, color='lightgreen', edgecolor='black', width=bar_width, label='IoU Laneline')

    # 绘制 IoU BBox 的条形图 + 错误条
    plt.bar(index + bar_width, iou_bbox_means, yerr=iou_bbox_stds, capsize=5, color='lightcoral', edgecolor='black', width=bar_width, label='IoU BBox')

    # 添加标题和标签
    plt.title('IoU Comparison Across Different Groups' + title_ext)
    plt.xlabel('Group')
    plt.ylabel('IoU Values')

    # 设置x轴的刻度位置
    plt.xticks(index, groups)

    # 添加图例
    plt.legend()

    # 显示图表
    plt.tight_layout()

    if save_fig_path is not None:
        plt.savefig(save_fig_path, pad_inches=0.1)

    if show_fig:
        plt.show()
    else:
        plt.close()


def batch_run(report: pd.DataFrame):

    show_fig = True

    title_ext = ""
    save_fig_path = report_path.replace(".csv", "{}.png").format(" All PR RC" + title_ext)
    plot_pr_rc_by_dis(report, title_ext=title_ext, save_fig_path=save_fig_path, show_fig=show_fig)
    save_fig_path = report_path.replace(".csv", "{}.png").format(" All IoU" + title_ext)
    plot_iou(report, title_ext=title_ext, save_fig_path=save_fig_path, show_fig=show_fig)

    report2 = report[(report["scenario"] == "city") & (report["daynight"] == "daytime")]  # city highway & daytime night
    title_ext = " (daytime, city)"
    save_fig_path = report_path.replace(".csv", "{}.png").format(" All PR RC" + title_ext)
    plot_pr_rc_by_dis(report2, title_ext=title_ext, save_fig_path=save_fig_path, show_fig=show_fig)
    save_fig_path = report_path.replace(".csv", "{}.png").format(" All IoU" + title_ext)
    plot_iou(report2, title_ext=title_ext, save_fig_path=save_fig_path, show_fig=show_fig)

    report2 = report[(report["scenario"] == "highway") & (report["daynight"] == "daytime")]  # city highway & daytime night
    title_ext = " (daytime, highway)"
    save_fig_path = report_path.replace(".csv", "{}.png").format(" All PR RC" + title_ext)
    plot_pr_rc_by_dis(report2, title_ext=title_ext, save_fig_path=save_fig_path, show_fig=show_fig)
    save_fig_path = report_path.replace(".csv", "{}.png").format(" All IoU" + title_ext)
    plot_iou(report2, title_ext=title_ext, save_fig_path=save_fig_path, show_fig=show_fig)

    report2 = report[(report["scenario"] == "highway") & (report["daynight"] == "night")]  # city highway & daytime night
    title_ext = " (night, highway)"
    save_fig_path = report_path.replace(".csv", "{}.png").format(" All PR RC" + title_ext)
    plot_pr_rc_by_dis(report2, title_ext=title_ext, save_fig_path=save_fig_path, show_fig=show_fig)
    save_fig_path = report_path.replace(".csv", "{}.png").format(" All IoU" + title_ext)
    plot_iou(report2, title_ext=title_ext, save_fig_path=save_fig_path, show_fig=show_fig)

    report2 = report[(report["daynight"] == "daytime")]  # city highway & daytime night
    title_ext = " (daytime)"
    save_fig_path = report_path.replace(".csv", "{}.png").format(" All PR RC" + title_ext)
    plot_pr_rc_by_dis(report2, title_ext=title_ext, save_fig_path=save_fig_path, show_fig=show_fig)
    save_fig_path = report_path.replace(".csv", "{}.png").format(" All IoU" + title_ext)
    plot_iou(report2, title_ext=title_ext, save_fig_path=save_fig_path, show_fig=show_fig)


if __name__ == "__main__":
    report_path = "report.tmp/report.csv"
    report = get_report(report_path)

    calc_mean(report)

    batch_run(report)

    title_ext = ""
    save_fig_path = report_path.replace(".csv", "{}.png").format(" All Case" + title_ext)
    plot_pr_rc_by_case(report, title_ext=title_ext, save_fig_path=save_fig_path)
