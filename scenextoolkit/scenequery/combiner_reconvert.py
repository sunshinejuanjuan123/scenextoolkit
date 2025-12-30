#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: lihan1@senseauto.com
@Date: 2025-04-10 15:52:30
@Desc: 

先Merge文件和gtjsonls, 再重新生成proto

"""

import os
import json
import jsonlines
import copy
import typing
import pandas

DUMMY_INDEX_MULT = 1000

from scenextoolkit.utils.map_getter import get_tencent_hdmap_from_csv, is_in_sensetime_hdmap_boundary, get_sensetime_hdmap, hdmap_tencent_to_sensetime
from scenextoolkit.utils.exception import exception_handler
from scenextoolkit.config.map import delivery_mapping, SenseautoHDMap
from scenextoolkit.sceneconverter.papgt2uniscene.convert import process_one_scene_papgt2uniscene
from scenextoolkit.config.sceneconverter import update_productline, PapGt2UnisceneConfig

import shutil


def uniscene_proto_combiner(input_files: typing.List[str], output_file: str, boundary=None):

    update_productline("zhiji_papgt_prelabel")

    # 1.merge gt jsonl
    os.makedirs(os.path.join(output_file, "pvbGt"), exist_ok=True)
    for case_index, uniscene_dir in enumerate(input_files):
        gt_jsonl = jsonlines.open(os.path.join(uniscene_dir, "pvbGt/gt.jsonl"))
        for gt in gt_jsonl:
            for obj in gt["Objects"]:
                obj["id"] += case_index * DUMMY_INDEX_MULT
            jsonlines.open(os.path.join(output_file, "pvbGt/gt.jsonl"), mode="a").write(gt)

    # 2.merge bynav_inspva.csv
    os.makedirs(os.path.join(output_file, "pilotGtParser/ved"), exist_ok=True)
    dfs = []
    for uniscene_dir in input_files:
        df = pandas.read_csv(os.path.join(uniscene_dir, "pilotGtParser/ved", "bynav_inspva.csv"))
        dfs += [df]
    pandas.concat(dfs).to_csv(os.path.join(output_file, "pilotGtParser/ved", "bynav_inspva.csv"), index=False)

    dfs = []
    for uniscene_dir in input_files:
        df = pandas.read_csv(os.path.join(uniscene_dir, "pilotGtParser/ved", "slam_pose.csv"))
        dfs += [df]
    pandas.concat(dfs).to_csv(os.path.join(output_file, "pilotGtParser/ved", "slam_pose.csv"), index=False)

    # 使用全局统一地图 (如果启用)
    GLOBAL_HDMAP_PATH = PapGt2UnisceneConfig.GLOBAL_HDMAP_PATH
    if PapGt2UnisceneConfig.USE_GLOBAL_HDMAP and os.path.exists(GLOBAL_HDMAP_PATH):
        print(f"[INFO]  使用全局统一地图: {GLOBAL_HDMAP_PATH}")
        shutil.copy(GLOBAL_HDMAP_PATH, os.path.join(output_file, "pilotGtParser/clip_hdmap.json"))
    else:
        # 降级: 使用老的硬编码路径
        legacy_map_path = "/home/SENSETIME/zhangjiahao1/Desktop/Project/uniad_data/scenextoolkit/waichdmap.json"
        if os.path.exists(legacy_map_path):
            print(f"[WARNING]   全局地图未配置,使用遗留路径: {legacy_map_path}")
            shutil.copy(legacy_map_path, os.path.join(output_file, "pilotGtParser/clip_hdmap.json"))
        else:
            raise FileNotFoundError(f"地图文件未找到: {GLOBAL_HDMAP_PATH} 和 {legacy_map_path}")
    
    hdmap_tencent_to_sensetime(os.path.join(output_file, "pilotGtParser/clip_hdmap.json"))

    # if is_in_sensetime_hdmap_boundary(os.path.join(output_file, "pilotGtParser/ved", "bynav_inspva.csv")) or SenseautoHDMap.force_target_map is True:
    #     get_sensetime_hdmap(os.path.join(output_file, "pilotGtParser/ved", "bynav_inspva.csv"), dst_path=os.path.join(output_file, "pilotGtParser/clip_hdmap.json"))
    # else:
    #     # raise NotImplementedError
    #     try:
    #         get_tencent_hdmap_from_csv(os.path.join(output_file, "pilotGtParser/ved", "bynav_inspva.csv"), os.path.join(output_file, "pilotGtParser/clip_hdmap.json"))
    #         hdmap_tencent_to_sensetime(os.path.join(output_file, "pilotGtParser/clip_hdmap.json"))
    #     except Exception as e:
    #         print(e, "no map found")

    # 3.merge 文件
    for uniscene_dir in input_files:
        os.system(f"cp -r {uniscene_dir}/pvbGt/camera {output_file}/pvbGt/")
        os.system(f"cp -r {uniscene_dir}/pvbGt/lidar {output_file}/pvbGt/")
        os.system(f"cp -r {uniscene_dir}/pvbGt/calib {output_file}/pvbGt/")
        os.system(f"cp -r {uniscene_dir}/pilotGtParser/calib {output_file}/pilotGtParser/")

    data_tags = []
    for uniscene_dir in input_files:
        data_tag = json.load(open(os.path.join(f"{uniscene_dir}/pvbGt/data-tag.json"), "r"))
        data_tags.append(data_tag["data_parsed"])
    json.dump(data_tags, open(os.path.join(f"{output_file}/pvbGt/data-tag.json"), "w"))

    # data_tag = json.load(open(os.path.join(f"{uniscene_dir}/pvbGt/data-tag.json"), "r"))
    # for line in data_tag:
    #     os.system(f"sads-cli sync {line}/camera {uniscene_dir}/pvbGt/")
    #     os.system(f"sads-cli sync {line}/lidar {uniscene_dir}/pvbGt/")

    # 4.reconvert
    process_one_scene_papgt2uniscene(output_file, boundary=boundary)


if __name__ == '__main__':
    import glob
    input_files = glob.glob("/data/pvbconverter_WAIC_ALL_ORIGIN3/*")
    output_file = "/data/pvbconverter_WAIC_CN013_ONE"
    uniscene_proto_combiner(input_files, output_file)

    # input_files = glob.glob("/data/pvbconverter_WAIC_ALL_ORIGIN/2025_07_10_11_04_18_AutoCollect_pilotGtParser_pvb_pre_*")
    # input_files = ["/data/pvbconverter_WAIC_ALL_ORIGIN/2025_07_10_09_32_50_pilotGtParser_pvb_pre_1752111171972_1752111191972",
    #                "/data/pvbconverter_WAIC_ALL_ORIGIN/2025_07_10_09_32_50_pilotGtParser_pvb_pre_1752111192072_1752111212071",
    #                "/data/pvbconverter_WAIC_ALL_ORIGIN/2025_07_10_09_32_50_pilotGtParser_pvb_pre_1752111212171_1752111226072"]
    # input_files = ["/data/pvbconverter_WAIC_ALL_ORIGIN/2025_07_10_09_58_55_pilotGtParser_pvb_pre_1752112737956_1752112757955",
    #                "/data/pvbconverter_WAIC_ALL_ORIGIN/2025_07_10_09_32_50_pilotGtParser_pvb_pre_1752111171972_1752111191972"]
    # output_file = "/data/pvbconverter_WAIC_long_SEGv3_case2"
    # uniscene_proto_combiner(input_files, output_file)

    # input_files = [
    #     "/data/pvbconverter_ZHIJI_0605/2025_05_16_17_06_24_pilotGtParser",
    #     "/data/pvbconverter_ZHIJI_0605/2025_05_16_16_59_07_pilotGtParser",
    #     "/data/pvbconverter_ZHIJI_0605/2025_05_16_16_58_51_pilotGtParser"
    # ]
    # output_file = "/data/pvbconverter_ZHIJI_0605_merged/CHUANGZHI"

    # uniscene_proto_combiner(input_files, output_file)

    # input_files = [
    #     "/data/pvbconverter_ZHIJI_0605/2025_05_16_17_04_40_pilotGtParser",
    #     "/data/pvbconverter_ZHIJI_0605/2025_05_16_17_00_08_pilotGtParser",
    #     "/data/pvbconverter_ZHIJI_0605/2025_05_16_17_04_45_pilotGtParser"
    # ]
    # output_file = "/data/pvbconverter_ZHIJI_0605_merged/SHUANGYUXUEXIAO"

    # uniscene_proto_combiner(input_files, output_file)

    # input_files = [
    #     "/data/pvbconverter_ZHIJI_0605/2025_05_16_17_03_54_pilotGtParser",
    #     "/data/pvbconverter_ZHIJI_0605/2025_05_16_17_04_07_pilotGtParser",
    #     "/data/pvbconverter_ZHIJI_0605/2025_05_16_17_00_57_pilotGtParser"
    # ]
    # output_file = "/data/pvbconverter_ZHIJI_0605_merged/QICHECHENG"

    # uniscene_proto_combiner(input_files, output_file)
