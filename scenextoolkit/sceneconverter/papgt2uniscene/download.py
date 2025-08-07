#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: zhangjiahao1@senseauto.com
@Date: 2024/12/04 17:40:05
@Desc:

临时下载

"""
import os
import shutil

import json

from scenextoolkit.utils.log import get_uniscene_logger
from scenextoolkit.utils.time import is_daytime
from scenextoolkit.utils.aoss import WarpedClient
from scenextoolkit.utils.file import load_dict_data
from scenextoolkit.utils.map_getter import get_tencent_hdmap_from_csv, is_in_sensetime_hdmap_boundary, get_sensetime_hdmap, hdmap_tencent_to_sensetime
from scenextoolkit.utils.exception import exception_handler
from scenextoolkit.config.map import delivery_mapping, SenseautoHDMap
from scenextoolkit.config.sceneconverter import PapGt2UnisceneConfig


def download_parser_data(parser_path: str, save_path: str, client: WarpedClient, download_sensor: bool = False):
    """
    下载解析数据
    :param parser_path: 解析器路径
    :param anno_path: 标注路径
    :param save_path: 保存路径
    :param client: WarpedClient实例
    :param download_sensor: 是否下载传感器数据
    :return:
    """

    os.makedirs(save_path, exist_ok=True)

    # 1 下载传感器数据
    if download_sensor:
        client.copy_tree_2_local(os.path.join(parser_path, "camera"), os.path.join(save_path, "camera"), include=["*.png", ".jpg"])
        client.copy_tree_2_local(os.path.join(parser_path, "lidar"), os.path.join(save_path, "lidar"), include=["*.pcd"])

    # 2 下载传感器校准
    client.copy_tree_2_local(os.path.join(parser_path, "calib"), os.path.join(save_path, "calib"))

    # 3 下载定位信息
    client.copy_tree_2_local(os.path.join(parser_path, "ved"), os.path.join(save_path, "ved"))

    # zhiji
    if not os.path.exists(os.path.join(save_path, "ved", "bynav_inspva.csv")):
        shutil.copy(os.path.join(save_path, "ved", "nav_inspva.csv"), os.path.join(save_path, "ved", "bynav_inspva.csv"))

    # 4 下载切片地图
    # if client.contains(os.path.join(parser_path, "clip_hdmap.json")):
    #     client.download_file(os.path.join(parser_path, "clip_hdmap.json"), os.path.join(save_path, "clip_hdmap.json"))
    # else:
    #     raise NotImplementedError

    if is_in_sensetime_hdmap_boundary(os.path.join(save_path, "ved", "bynav_inspva.csv")) or SenseautoHDMap.force_target_map is True:
        get_sensetime_hdmap(os.path.join(save_path, "ved", "bynav_inspva.csv"), dst_path=os.path.join(save_path, "clip_hdmap.json"))
    else:
        # shutil.copy("/home/SENSETIME/zhangjiahao1/Desktop/Project/uniad_data/scenextoolkit/waichdmap.json", os.path.join(save_path, "clip_hdmap.json"))
        # hdmap_tencent_to_sensetime(os.path.join(save_path, "clip_hdmap.json"))
        if client.contains(os.path.join(parser_path, "clip_hdmap.json")):
            client.download_file(os.path.join(parser_path, "clip_hdmap.json"), os.path.join(save_path, "clip_hdmap.json"))
            hdmap_tencent_to_sensetime(os.path.join(save_path, "clip_hdmap.json"))
        else:
            # raise NotImplementedError
            try:
                get_tencent_hdmap_from_csv(os.path.join(save_path, "ved", "bynav_inspva.csv"), os.path.join(save_path, "clip_hdmap.json"))
                hdmap_tencent_to_sensetime(os.path.join(save_path, "clip_hdmap.json"))
            except Exception as e:
                print("no map found")

    # 5 下载自车信息
    client.copy_tree_2_local(os.path.join(parser_path, "canbus"), os.path.join(save_path, "canbus"))

    # 6 下载解析数据数据血缘
    client.download_file(os.path.join(parser_path, "data-tag.json"), os.path.join(save_path, "data-tag.json"))


@exception_handler
def download_papgt_data(item: dict, save_path: str, client: WarpedClient, download_sensor: bool = False):
    """
    下载papgt的传感器数据
    :param parser_path: 解析器路径
    :param anno_path: 标注路径
    :param save_path: 保存路径
    :param client: WarpedClient实例
    :param download_sensor: 是否下载传感器数据
    :return:
    """
    try:

        if "refine_anno" in item:
            anno_path = client.fix_prefix(item["refine_anno"])
        else:
            anno_path = client.fix_prefix(item["anno"])

        if not PapGt2UnisceneConfig.IS_PRELABEL == 2 or not "anno_backflow" in item:
            anno_gt_path = anno_path
        else:
            anno_gt_path = client.fix_prefix(item["meta_json"].replace("meta.json", "meta_pvb_post_process.jsonl"))

        if not PapGt2UnisceneConfig.IS_PRELABEL == 1:
            datatag_json = json.load(client.get_text_file_by_s3_key(client.fix_prefix(
                item["meta_json"].replace("meta.json", "data-tag.json"))))
            parser_s3Path = client.fix_prefix(datatag_json["father_data_link"])
        else:
            datatag_json = json.load(client.get_text_file_by_s3_key(client.fix_prefix(item["meta_json"])))
            parser_s3Path = client.fix_prefix(datatag_json["data_parsed"])
            anno_path = os.path.join(parser_s3Path, "dummyfile.txt")

        parser_name = parser_s3Path.split("/")[-1] + "_" + item["anno"].split("/")[-1].split(".")[0]
        localPath = os.path.join(save_path, parser_name)
        pvbLocalPath = os.path.join(localPath, "pvbGt")

        if PapGt2UnisceneConfig.DAYTIME_ONLY and not is_daytime(parser_name) == True:
            raise ValueError("Only convert Day time data")

        os.makedirs(localPath, exist_ok=True)
        logger = get_uniscene_logger(localPath)
        if item["root"] == "":
            item["root"] = parser_s3Path
        with open(os.path.join(localPath, "data-src.json"), "w") as f:
            json.dump(item, f)

        os.makedirs(pvbLocalPath, exist_ok=True)
        with open(os.path.join(pvbLocalPath, "data-tag.json"), "w") as f:
            json.dump(datatag_json, f)

        os.makedirs(localPath, exist_ok=True)

        # 1 下载解析数据
        download_parser_data(parser_s3Path, os.path.join(localPath, "pilotGtParser"), client, False)

        # 2 下载标注数据
        client.download_file(anno_gt_path, os.path.join(localPath, "pvbGt", "gt.jsonl"))

        # 3 下载pvb传感器数据

        # check 是否使用pilotGtParser作为传感器
        usePilotGt = False
        gt_json = json.loads(open(os.path.join(localPath, "pvbGt", "gt.jsonl"), "r").readlines()[0])
        if "sensors" in gt_json:
            usePilotGt = gt_json["sensors"]["cameras"]["center_camera_fov120"]["data_path"].startswith("camera/") or \
                "/camera/" in gt_json["sensors"]["cameras"]["center_camera_fov120"]["data_path"]
        if not usePilotGt:
            anno_path = client.fix_prefix(item["anno"])

        if not usePilotGt:
            logger.info("Use sensor data from pvbGt")
            client.copy_tree_2_local(os.path.join(os.path.dirname(anno_path), "calib"), os.path.join(localPath, "pvbGt", "calib"))
            if download_sensor:
                client.copy_tree_2_local(os.path.join(os.path.dirname(anno_path), "cameras"),
                                         os.path.join(localPath, "pvbGt", "cameras"), include=["*.png", ".jpg"])
                client.copy_tree_2_local(os.path.join(os.path.dirname(anno_path), "lidar"),
                                         os.path.join(localPath, "pvbGt", "lidar"), include=["*.pcd"])
            else:
                for cam in client.list(os.path.join(os.path.dirname(anno_path), "cameras")):
                    client.download_first_object(os.path.join(os.path.dirname(anno_path), "cameras", cam),
                                                 os.path.join(localPath, "pvbGt", "cameras", cam))
        else:
            logger.info("Use sensor data from pilotGtParser")
            client.copy_tree_2_local(os.path.join(os.path.dirname(anno_path), "calib"), os.path.join(localPath, "pvbGt", "calib"))
            if download_sensor:
                client.copy_tree_2_local(os.path.join(os.path.dirname(anno_path), "camera"),
                                         os.path.join(localPath, "pvbGt", "camera"), include=["*.png", "*.jpg"])
                client.copy_tree_2_local(os.path.join(os.path.dirname(anno_path), "lidar"),
                                         os.path.join(localPath, "pvbGt", "lidar"), include=["*.pcd"])
            else:
                for cam in client.list(os.path.join(os.path.dirname(anno_path), "camera")):
                    client.download_first_object(os.path.join(os.path.dirname(anno_path), "camera", cam),
                                                 os.path.join(localPath, "pvbGt", "camera", cam))
    except Exception as e:
        print("Processing Error", e)
        cmd = f"mv {localPath} {localPath}_download_failure"
        print(cmd)
        os.system(cmd)
        raise e


def download_papgt_data_muti(args):
    return download_papgt_data(*args)


def download_papgt_scene_by_yaml(yaml_path: str, save_path: str, aoss_conf_path: str, use_multithread: bool = False):
    """
    下载yaml文件指定场景下的所有数据
    :param yaml_path: yaml文件路径
    :param save_path: 保存路径
    :param client: WarpedClient实例
    :param use_multithread: 是否使用多线程下载
    :return:
    """

    client = WarpedClient(aoss_conf_path)

    for key in delivery_mapping:
        if key in yaml_path:
            SenseautoHDMap.map_path = delivery_mapping[key]
            SenseautoHDMap.force_target_map = True

    yaml_dict = load_dict_data(yaml_path)

    if isinstance(yaml_dict[0], str):
        # new format patch
        new_delivery = []
        for s3_sub_delivery in yaml_dict:
            new_delivery.extend(json.loads(client.get(client.fix_prefix(s3_sub_delivery))))
        yaml_dict = new_delivery

    if not use_multithread:
        for item in yaml_dict:
            download_papgt_data(item, save_path, client, True)
    else:
        import multiprocessing as mp
        from tqdm import tqdm

        pool = mp.Pool(8)
        for res in tqdm(pool.imap_unordered(download_papgt_data_muti,
                                            [(clip_data, save_path, client, True) for clip_data in yaml_dict]),
                        total=len(yaml_dict), desc='Downloading files'):
            pass
        pool.close()


if __name__ == "__main__":

    yaml_path = "test/pvbjson/pvb_deliver.json"  # ends with .jsonl/ .json .yaml/
    root_path = "/data/pvbconverter_all/uniscene"
    aoss_conf_path = "/home/SENSETIME/zhangjiahao1/Desktop/Project/uniad_data/aoss.conf"

    download_papgt_scene_by_yaml(
        yaml_path, root_path, aoss_conf_path, use_multithread=False)
