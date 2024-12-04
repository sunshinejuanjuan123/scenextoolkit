#!/usr/bin/python3
# -*- coding:utf-8 -*-
"""
@Author: zhangjiahao1@senseauto.com
@Date: 2024/12/04 17:40:05
@Desc:

临时下载

"""
import os
from scenextoolkit.utils.aoss_utils import WarpedClient
from scenextoolkit.utils.file_utils import load_yaml
import json


def download_papgt_data(parser_path, anno_path, save_path, client: WarpedClient, download_sensor=False):
    """
    下载papgt的传感器数据
    :param parser_path: 解析器路径
    :param anno_path: 标注路径
    :param save_path: 保存路径
    :param client: WarpedClient实例
    :param download_sensor: 是否下载传感器数据
    :return:
    """
    # 1 下载传感器数据
    if download_sensor:
        client.copy_tree_2_local(os.path.join(parser_path, "camera"), os.path.join(save_path, "camera"))
        client.copy_tree_2_local(os.path.join(parser_path, "lidar"), os.path.join(save_path, "lidar"))

    # 2 下载标注数据
    client.download_file(anno_path, os.path.join(save_path, "gt.jsonl"))

    # 3 下载切片地图
    client.download_file(os.path.join(parser_path, "clip_hdmap.json"), os.path.join(save_path, "clip_hdmap.json"))

    # 4 下载定位信息
    client.copy_tree_2_local(os.path.join(parser_path, "ved"), os.path.join(save_path, "ved"))


def download_papgt_scene_by_yaml(yaml_path, save_path, client: WarpedClient, use_multithread=False):
    """
    下载yaml文件指定场景下的所有数据
    :param yaml_path: yaml文件路径
    :param save_path: 保存路径
    :param client: WarpedClient实例
    :param use_multithread: 是否使用多线程下载
    :return:
    """
    yaml_dict = load_yaml(yaml_path)
    if not use_multithread:
        for item in yaml_dict:
            datatag_json = json.load(client.get_text_file_by_s3_key(client.fix_prefix(\
                yaml_dict[item]["meta_json"].replace("meta.json", "data-tag.json"))))

            anno_path = client.fix_prefix(yaml_dict[item]["anno"])
            parser_s3Path = client.fix_prefix(datatag_json["father_data_link"])
            parser_name = parser_s3Path.split("/")[-1]
            parser_localPath = os.path.join(save_path, parser_name)

            os.makedirs(parser_localPath, exist_ok=True)
            with open(os.path.join(parser_localPath, "data-tag.json"), "w") as f:
                json.dump(datatag_json, f)
            with open(os.path.join(parser_localPath, "data.json"), "w") as f:
                json.dump(yaml_dict[item], f)

            download_papgt_data(parser_s3Path, anno_path,\
                                parser_localPath, client)
    else:
        raise NotImplementedError


if __name__ == "__main__":

    yaml_path = "test/pvbyaml/temp.yaml"
    root_path = "/data/pvbconverter_test/uniscene"
    aoss_conf_path = "/home/SENSETIME/zhangjiahao1/Desktop/Project/uniad_data/aoss.conf"
    client = WarpedClient(aoss_conf_path)

    download_papgt_scene_by_yaml(yaml_path, root_path, client, use_multithread=False)
